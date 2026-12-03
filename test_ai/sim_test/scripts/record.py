#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_ai/sim_test 场景驱动 + 同步记录器。

在一个进程里完成：
  1. 等待 /odom、/joint_states、/gazebo/model_states 就绪；
  2. 调用 /gazebo/unpause_physics 让世界开始跑（记录从落地开始）；
  3. 按仿真时间执行 scenario JSON 里的各个阶段，向 /cmd_vel 连续发布（或只发一次）；
  4. 以 200 Hz 墙钟采样，把 /odom、/joint_states、/gazebo/model_states、/tf、
     四路 PID state 以及“自己发出的 cmd_vel”写进同一个 CSV；
  5. 结束时写 meta.json（消息计数、仿真/墙钟时长、实时因子等）。

CSV 每行都带各源的 header.stamp，分析脚本据此判断数据新鲜度。
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from gazebo_msgs.msg import ModelStates
from tf2_msgs.msg import TFMessage
from control_msgs.msg import PidState
from std_srvs.srv import Empty


WHEELS = ["lf", "lb", "rf", "rb"]
JOINT_NAMES = {
    "left_front_wheel_joint": "lf",
    "left_back_wheel_joint": "lb",
    "right_front_wheel_joint": "rf",
    "right_back_wheel_joint": "rb",
}
PID_TOPICS = {
    "lf": "/controller/hero_chassis_controller/left_front_wheel_pid/state",
    "lb": "/controller/hero_chassis_controller/left_back_wheel_pid/state",
    "rf": "/controller/hero_chassis_controller/right_front_wheel_pid/state",
    "rb": "/controller/hero_chassis_controller/right_back_wheel_pid/state",
}


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class Recorder(object):
    def __init__(self, args):
        self.args = args
        self.scenario = json.load(open(args.scenario))
        self.phases = self.scenario["phases"]
        self.t_total = sum(float(p["dur"]) for p in self.phases)

        # latest messages
        self.odom = None
        self.joints = {}
        self.joint_pos = {}
        self.joint_effort = {}
        self.gt_pose = None
        self.gt_twist = None
        self.tf_pose = None
        self.tf_stamp = None
        self.pid = {w: None for w in WHEELS}

        self.count = {"odom": 0, "joints": 0, "gt": 0, "tf_odom": 0,
                      "pid_lf": 0, "pid_lb": 0, "pid_rf": 0, "pid_rb": 0,
                      "cmd_pub": 0}
        self.stamp_first = {}
        self.stamp_last = {}

        self.cmd = Twist()
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

        rospy.Subscriber("/odom", Odometry, self.cb_odom, queue_size=20)
        rospy.Subscriber("/joint_states", JointState, self.cb_joints, queue_size=20)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.cb_gt, queue_size=20)
        rospy.Subscriber("/tf", TFMessage, self.cb_tf, queue_size=50)
        for w, topic in PID_TOPICS.items():
            rospy.Subscriber(topic, PidState,
                             lambda msg, w=w: self.cb_pid(w, msg), queue_size=20)

        self.tf_buffer = []
        self.t0 = None

    # ---------------- callbacks ----------------
    def _count(self, key, stamp):
        c = self.count
        c[key] = c.get(key, 0) + 1
        s = stamp.to_sec()
        if key not in self.stamp_first:
            self.stamp_first[key] = s
        self.stamp_last[key] = s

    def cb_odom(self, msg):
        self.odom = msg
        self._count("odom", msg.header.stamp)

    def cb_joints(self, msg):
        for i, name in enumerate(msg.name):
            w = JOINT_NAMES.get(name)
            if w is None:
                continue
            if i < len(msg.velocity):
                self.joints[w] = msg.velocity[i]
            if i < len(msg.position):
                self.joint_pos[w] = msg.position[i]
            if i < len(msg.effort):
                self.joint_effort[w] = msg.effort[i]
        self._count("joints", msg.header.stamp)

    def cb_gt(self, msg):
        try:
            idx = msg.name.index("hero")
        except ValueError:
            return
        p = msg.pose[idx]
        self.gt_pose = (p.position.x, p.position.y, p.position.z,
                        yaw_from_quat(p.orientation))
        t = msg.twist[idx]
        self.gt_twist = (t.linear.x, t.linear.y, t.angular.z)
        if not msg.name:
            return
        self._count("gt", rospy.Time.now())

    def cb_tf(self, msg):
        for tr in msg.transforms:
            if tr.header.frame_id == "odom" and tr.child_frame_id == "base_link":
                q = tr.transform.rotation
                self.tf_pose = (tr.transform.translation.x,
                                tr.transform.translation.y,
                                yaw_from_quat(q))
                self.tf_stamp = tr.header.stamp.to_sec()
                self._count("tf_odom", tr.header.stamp)
                break

    def cb_pid(self, w, msg):
        self.pid[w] = msg
        self._count("pid_" + w, msg.header.stamp)

    # ---------------- helpers ----------------
    def wait_topics(self, timeout=60.0):
        wall0 = time.time()
        while not rospy.is_shutdown():
            ok = (self.odom is not None and len(self.joints) == 4
                  and self.gt_pose is not None)
            if ok:
                return True
            if time.time() - wall0 > timeout:
                rospy.logerr("等待话题超时: odom=%s joints=%d gt=%s",
                             self.odom is not None, len(self.joints),
                             self.gt_pose is not None)
                return False
            time.sleep(0.1)
        return False

    def unpause(self):
        try:
            rospy.wait_for_service("/gazebo/unpause_physics", timeout=10.0)
            rospy.ServiceProxy("/gazebo/unpause_physics", Empty)()
            return True
        except Exception as exc:  # noqa
            rospy.logerr("unpause 失败: %s", exc)
            return False

    def publish_cmd(self, phase):
        self.cmd.linear.x = float(phase.get("vx", 0.0))
        self.cmd.linear.y = float(phase.get("vy", 0.0))
        self.cmd.linear.z = 0.0
        self.cmd.angular.z = float(phase.get("wz", 0.0))
        self.cmd_pub.publish(self.cmd)
        self.count["cmd_pub"] += 1

    def phase_at(self, t):
        acc = 0.0
        for i, p in enumerate(self.phases):
            acc += float(p["dur"])
            if t < acc:
                return i, p
        return len(self.phases) - 1, self.phases[-1]

    def tick(self, writer, t_sim, t_wall_rel, phase_idx, phase_name):
        row = [t_wall_rel, t_sim, phase_idx, phase_name]
        # cmd
        row += [self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z]
        # odom
        if self.odom is not None:
            o = self.odom
            row += [o.header.seq, o.header.stamp.to_sec(),
                    o.pose.pose.position.x, o.pose.pose.position.y,
                    yaw_from_quat(o.pose.pose.orientation),
                    o.twist.twist.linear.x, o.twist.twist.linear.y,
                    o.twist.twist.angular.z]
        else:
            row += [0, 0.0] + [float("nan")] * 6
        # ground truth
        if self.gt_pose is not None:
            row += [self.gt_pose[0], self.gt_pose[1], self.gt_pose[2], self.gt_pose[3]]
        else:
            row += [float("nan")] * 4
        if self.gt_twist is not None:
            row += list(self.gt_twist)
        else:
            row += [float("nan")] * 3
        # joints (velocity, position, effort)
        for w in WHEELS:
            row.append(self.joints.get(w, float("nan")))
        for w in WHEELS:
            row.append(self.joint_pos.get(w, float("nan")))
        for w in WHEELS:
            row.append(self.joint_effort.get(w, float("nan")))
        # pid (output, error, i_error, timestamp)
        for w in WHEELS:
            m = self.pid[w]
            if m is not None:
                row += [m.output, m.error, m.i_error, m.header.stamp.to_sec()]
            else:
                row += [float("nan")] * 4
        # tf
        if self.tf_pose is not None:
            row += [self.tf_pose[0], self.tf_pose[1], self.tf_pose[2], self.tf_stamp]
        else:
            row += [float("nan")] * 4
        writer.writerow(row)


HEADER = ["t_wall", "t_sim", "phase_idx", "phase_name",
          "cmd_vx", "cmd_vy", "cmd_wz",
          "odom_seq", "odom_stamp", "odom_x", "odom_y", "odom_yaw",
          "odom_vx", "odom_vy", "odom_wz",
          "gt_x", "gt_y", "gt_z", "gt_yaw",
          "gt_wx", "gt_wy", "gt_wz",
          "w_lf", "w_lb", "w_rf", "w_rb",
          "p_lf", "p_lb", "p_rf", "p_rb",
          "e_lf", "e_lb", "e_rf", "e_rb"]
for _w in WHEELS:
    HEADER += ["pid_%s_out" % _w, "pid_%s_err" % _w,
               "pid_%s_ierr" % _w, "pid_%s_stamp" % _w]
HEADER += ["tf_x", "tf_y", "tf_yaw", "tf_stamp"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--out", required=True, help="输出前缀（不含扩展名）")
    ap.add_argument("--record-hz", type=float, default=200.0)
    ap.add_argument("--cmd-hz", type=float, default=50.0)
    ap.add_argument("--no-unpause", action="store_true")
    args = ap.parse_args()

    rospy.init_node("test_ai_recorder", anonymous=False, disable_signals=True)
    rec = Recorder(args)

    # Gazebo 暂停时 /odom、/joint_states、/gazebo/model_states 全部不发布
    # （gazebo_ros_control 的 update 只在世界 update 回调里跑），所以必须
    # 先 unpause，等话题起来后再把 t0 定为 0，否则永远等不到数据。
    unpause_wall = time.time()
    if not args.no_unpause:
        if not rec.unpause():
            sys.exit(3)
        for _ in range(500):
            if rospy.Time.now().to_sec() > 0.02:
                break
            time.sleep(0.005)
    if not rec.wait_topics(timeout=30.0):
        sys.exit(2)

    out_csv = args.out + ".csv"
    os.makedirs(os.path.dirname(os.path.abspath(out_csv)), exist_ok=True)
    f = open(out_csv, "w", newline="")
    writer = csv.writer(f)
    writer.writerow(HEADER)

    wall_start = time.time()
    rec.t0 = rospy.Time.now()

    rospy.loginfo("scenario=%s  phases=%d  total=%.1fs(sim)",
                  rec.scenario["name"], len(rec.phases), rec.t_total)

    period = 1.0 / args.record_hz
    cmd_period = 1.0 / args.cmd_hz
    next_tick = time.time()
    next_cmd = 0.0
    last_phase = -1
    published_once = set()
    rows = 0

    try:
        while not rospy.is_shutdown():
            now = time.time()
            if now < next_tick:
                time.sleep(max(0.0, next_tick - now))
            next_tick += period
            if next_tick < time.time() - 1.0:   # 落后太多就重新对齐
                next_tick = time.time() + period

            t_sim = (rospy.Time.now() - rec.t0).to_sec()
            idx, phase = rec.phase_at(t_sim)
            name = phase.get("name", "phase%d" % idx)

            if idx != last_phase:
                last_phase = idx
                if phase.get("publish", "stream") == "stream":
                    rec.publish_cmd(phase)   # 立刻发第一帧，减少相位边界延迟
                    next_cmd = time.time() + cmd_period
                elif idx not in published_once:
                    rec.publish_cmd(phase)
                    published_once.add(idx)
                rospy.loginfo("  -> phase[%d] %s @ t=%.2fs cmd=(%.3f,%.3f,%.3f)",
                              idx, name, t_sim, phase.get("vx", 0.0),
                              phase.get("vy", 0.0), phase.get("wz", 0.0))

            if (phase.get("publish", "stream") == "stream"
                    and time.time() >= next_cmd):
                rec.publish_cmd(phase)
                next_cmd = time.time() + cmd_period

            rec.tick(writer, t_sim, now - wall_start, idx, name)
            rows += 1
            f.flush()

            if t_sim >= rec.t_total:
                break

            if rows % int(args.record_hz * 10) == 0:
                rospy.loginfo("  t=%.1f/%.1f s(sim) wall=%.1fs",
                              t_sim, rec.t_total, now - wall_start)
    except KeyboardInterrupt:
        pass
    finally:
        # 收尾：显式发 0，避免“最后一条 cmd 保持”影响结束姿态（记录之外）
        rec.cmd = Twist()
        for _ in range(20):
            rec.cmd_pub.publish(rec.cmd)
            time.sleep(0.01)
        f.close()

    wall_end = time.time()
    sim_end = (rospy.Time.now() - rec.t0).to_sec()
    meta = {
        "run": os.path.basename(args.out),
        "scenario": rec.scenario.get("name"),
        "scenario_desc": rec.scenario.get("description", ""),
        "params": rec.scenario.get("params", ""),
        "spawn_z": rec.scenario.get("spawn_z", 0.5),
        "phases": rec.phases,
        "rows": rows,
        "record_hz": args.record_hz,
        "cmd_hz": args.cmd_hz,
        "wall_duration": wall_end - wall_start,
        "sim_duration": sim_end,
        "sim_time_at_record_start": rec.t0.to_sec(),
        "unpause_to_record_delay": max(0.0, wall_start - unpause_wall),
        "real_time_factor": (sim_end / (wall_end - wall_start)) if wall_end > wall_start else 0.0,
        "msg_counts": rec.count,
        "stamp_first": rec.stamp_first,
        "stamp_last": rec.stamp_last,
        "started_wall": wall_start,
        "finished_wall": wall_end,
    }
    with open(args.out + ".json", "w") as jf:
        json.dump(meta, jf, indent=2, sort_keys=True)

    rospy.loginfo("done: rows=%d sim=%.2fs wall=%.2fs rtf=%.3f -> %s",
                  rows, meta["sim_duration"], meta["wall_duration"],
                  meta["real_time_factor"], out_csv)
    # 保证 csv 落盘后再退出
    sys.stdout.flush()


if __name__ == "__main__":
    main()
