#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实车链路场景驱动 + 同步记录器（没有 Gazebo，时间基准是墙钟）。

订阅：/odom、/joint_states、/actuator_states、/tf、四路 PID state
发布：/cmd_vel
特殊：can_pause 相位会在 pause-file 路径创建文件，电机模拟器看到后停发反馈，
      用于验证 rm_hw 的 100 ms 失联保护与恢复。

CSV 每行同时带 odom/joint/actuator/tf 的原始时间戳，分析脚本据此判断新鲜度。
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
from tf2_msgs.msg import TFMessage
from control_msgs.msg import PidState
from rm_msgs.msg import ActuatorState


JOINTS = {
    "left_front_wheel_joint": "lf",
    "left_back_wheel_joint": "lb",
    "right_front_wheel_joint": "rf",
    "right_back_wheel_joint": "rb",
}
ACTUATORS = {
    "left_front_wheel_motor": "lf",
    "left_back_wheel_motor": "lb",
    "right_front_wheel_motor": "rf",
    "right_back_wheel_motor": "rb",
}
PID_TOPICS = {
    "lf": "/controller/hero_chassis_controller/left_front_wheel_pid/state",
    "lb": "/controller/hero_chassis_controller/left_back_wheel_pid/state",
    "rf": "/controller/hero_chassis_controller/right_front_wheel_pid/state",
    "rb": "/controller/hero_chassis_controller/right_back_wheel_pid/state",
}
WHEELS = ["lf", "lb", "rf", "rb"]


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Recorder(object):
    def __init__(self, args):
        self.args = args
        self.scenario = json.load(open(args.scenario))
        self.phases = self.scenario["phases"]
        self.total = sum(float(p["dur"]) for p in self.phases)

        self.odom = None
        self.joints = {}
        self.jpos = {}
        self.jeff = {}
        self.jstamp = None
        self.act = {w: None for w in WHEELS}
        self.act_names = set()
        self.pid = {w: None for w in WHEELS}
        self.tf_pose = None
        self.tf_stamp = None

        self.count = {"odom": 0, "joints": 0, "actuator": 0, "tf_odom": 0,
                      "pid_lf": 0, "pid_lb": 0, "pid_rf": 0, "pid_rb": 0,
                      "cmd_pub": 0}
        self.cmd = Twist()
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

        rospy.Subscriber("/odom", Odometry, self.cb_odom, queue_size=20)
        rospy.Subscriber("/joint_states", JointState, self.cb_joints, queue_size=20)
        rospy.Subscriber("/actuator_states", ActuatorState, self.cb_act, queue_size=20)
        rospy.Subscriber("/tf", TFMessage, self.cb_tf, queue_size=50)
        for w, topic in PID_TOPICS.items():
            rospy.Subscriber(topic, PidState,
                             lambda msg, w=w: self.cb_pid(w, msg), queue_size=20)
        self.t0 = None
        self.events = []

    def cb_odom(self, msg):
        self.odom = msg
        self.count["odom"] += 1

    def cb_joints(self, msg):
        for i, name in enumerate(msg.name):
            w = JOINTS.get(name)
            if w is None:
                continue
            if i < len(msg.velocity):
                self.joints[w] = msg.velocity[i]
            if i < len(msg.position):
                self.jpos[w] = msg.position[i]
            if i < len(msg.effort):
                self.jeff[w] = msg.effort[i]
        self.jstamp = msg.header.stamp.to_sec()
        self.count["joints"] += 1

    def cb_act(self, msg):
        for i, name in enumerate(msg.name):
            w = ACTUATORS.get(name)
            if w is None:
                continue
            self.act_names.add(name)
            self.act[w] = {
                "rawpos": msg.position_raw[i] if i < len(msg.position_raw) else float("nan"),
                "rawvel": msg.velocity_raw[i] if i < len(msg.velocity_raw) else float("nan"),
                "temp": msg.temperature[i] if i < len(msg.temperature) else float("nan"),
                "freq": msg.frequency[i] if i < len(msg.frequency) else float("nan"),
                "halted": int(msg.halted[i]) if i < len(msg.halted) else 0,
                "pos": msg.position[i] if i < len(msg.position) else float("nan"),
                "vel": msg.velocity[i] if i < len(msg.velocity) else float("nan"),
                "eff": msg.effort[i] if i < len(msg.effort) else float("nan"),
                "cmd_eff": msg.commanded_effort[i] if i < len(msg.commanded_effort) else float("nan"),
                "exe_eff": msg.executed_effort[i] if i < len(msg.executed_effort) else float("nan"),
                "stamp": msg.stamp[i].to_sec() if i < len(msg.stamp) else float("nan"),
                "id": msg.id[i] if i < len(msg.id) else -1,
                "bus": msg.bus[i] if i < len(msg.bus) else "",
            }
        self.count["actuator"] += 1

    def cb_pid(self, w, msg):
        self.pid[w] = msg
        self.count["pid_" + w] += 1

    def cb_tf(self, msg):
        for tr in msg.transforms:
            if tr.header.frame_id == "odom" and tr.child_frame_id == "base_link":
                self.tf_pose = (tr.transform.translation.x, tr.transform.translation.y,
                                yaw_from_quat(tr.transform.rotation))
                self.tf_stamp = tr.header.stamp.to_sec()
                self.count["tf_odom"] += 1
                break

    def wait_topics(self, timeout=30.0):
        wall0 = time.time()
        while not rospy.is_shutdown():
            ok = (self.odom is not None and len(self.joints) == 4
                  and len(self.act_names) == 4 and self.tf_pose is not None)
            if ok:
                return True
            if time.time() - wall0 > timeout:
                rospy.logerr("等待话题超时: odom=%s joints=%d acts=%d tf=%s",
                             self.odom is not None, len(self.joints),
                             len(self.act_names), self.tf_pose is not None)
                return False
            time.sleep(0.05)
        return False

    def publish_cmd(self, phase):
        self.cmd.linear.x = float(phase.get("vx", 0.0))
        self.cmd.linear.y = float(phase.get("vy", 0.0))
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


HEADER = ["t_wall", "t_rel", "phase_idx", "phase_name",
          "cmd_vx", "cmd_vy", "cmd_wz",
          "odom_seq", "odom_stamp", "odom_x", "odom_y", "odom_yaw",
          "odom_vx", "odom_vy", "odom_wz",
          "j_lf", "j_lb", "j_rf", "j_rb", "jstamp",
          "jp_lf", "jp_lb", "jp_rf", "jp_rb",
          "je_lf", "je_lb", "je_rf", "je_rb",
          "tf_x", "tf_y", "tf_yaw", "tf_stamp"]
for _w in WHEELS:
    HEADER += ["act_%s_halted" % _w, "act_%s_rawpos" % _w, "act_%s_rawvel" % _w,
               "act_%s_temp" % _w, "act_%s_freq" % _w, "act_%s_pos" % _w,
               "act_%s_vel" % _w, "act_%s_eff" % _w, "act_%s_cmd_eff" % _w,
               "act_%s_exe_eff" % _w, "act_%s_stamp" % _w, "act_%s_id" % _w]
for _w in WHEELS:
    HEADER += ["pid_%s_out" % _w, "pid_%s_err" % _w, "pid_%s_ierr" % _w,
               "pid_%s_stamp" % _w]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--record-hz", type=float, default=200.0)
    ap.add_argument("--cmd-hz", type=float, default=50.0)
    ap.add_argument("--pause-file", default="")
    args = ap.parse_args()

    rospy.init_node("real_chain_recorder", anonymous=False, disable_signals=True)
    rec = Recorder(args)
    if not rec.wait_topics():
        sys.exit(2)

    out_csv = args.out + ".csv"
    os.makedirs(os.path.dirname(os.path.abspath(out_csv)), exist_ok=True)
    f = open(out_csv, "w", newline="")
    wr = csv.writer(f)
    wr.writerow(HEADER)

    wall_start = time.time()
    rec.t0 = rospy.Time.now()
    rospy.loginfo("real-chain scenario=%s phases=%d total=%.1fs",
                  rec.scenario["name"], len(rec.phases), rec.total)

    period = 1.0 / args.record_hz
    cmd_period = 1.0 / args.cmd_hz
    next_tick = time.time()
    next_cmd = 0.0
    last_idx = -1
    rows = 0
    published_once = set()

    try:
        while not rospy.is_shutdown():
            now = time.time()
            if now < next_tick:
                time.sleep(max(0.0, next_tick - now))
            next_tick += period
            if next_tick < time.time() - 0.5:
                next_tick = time.time() + period

            t = (rospy.Time.now() - rec.t0).to_sec()
            idx, phase = rec.phase_at(t)
            name = phase.get("name", "phase%d" % idx)

            if idx != last_idx:
                # 离开上一个 can_pause 相位时恢复反馈
                if last_idx >= 0:
                    prev = rec.phases[last_idx]
                    if prev.get("can_pause") and args.pause_file:
                        try:
                            os.remove(args.pause_file)
                        except OSError:
                            pass
                        rec.events.append({"type": "can_resume", "t_rel": t,
                                           "t_wall": time.time()})
                last_idx = idx
                if phase.get("can_pause") and args.pause_file:
                    with open(args.pause_file, "w") as pf:
                        pf.write("pause\n")
                    rec.events.append({"type": "can_pause", "t_rel": t,
                                       "t_wall": time.time()})
                if phase.get("publish", "stream") == "stream":
                    rec.publish_cmd(phase)
                    next_cmd = time.time() + cmd_period
                elif idx not in published_once:
                    rec.publish_cmd(phase)
                    published_once.add(idx)
                rospy.loginfo("  -> phase[%d] %s @ t=%.2fs cmd=(%.3f,%.3f,%.3f)",
                              idx, name, t, phase.get("vx", 0.0),
                              phase.get("vy", 0.0), phase.get("wz", 0.0))

            if (phase.get("publish", "stream") == "stream"
                    and time.time() >= next_cmd):
                rec.publish_cmd(phase)
                next_cmd = time.time() + cmd_period

            row = [now, t, idx, name,
                   rec.cmd.linear.x, rec.cmd.linear.y, rec.cmd.angular.z]
            o = rec.odom
            if o is not None:
                row += [o.header.seq, o.header.stamp.to_sec(),
                        o.pose.pose.position.x, o.pose.pose.position.y,
                        yaw_from_quat(o.pose.pose.orientation),
                        o.twist.twist.linear.x, o.twist.twist.linear.y,
                        o.twist.twist.angular.z]
            else:
                row += [0, 0.0] + [float("nan")] * 6
            for w in WHEELS:
                row.append(rec.joints.get(w, float("nan")))
            row.append(rec.jstamp if rec.jstamp is not None else float("nan"))
            for w in WHEELS:
                row.append(rec.jpos.get(w, float("nan")))
            for w in WHEELS:
                row.append(rec.jeff.get(w, float("nan")))
            if rec.tf_pose is not None:
                row += [rec.tf_pose[0], rec.tf_pose[1], rec.tf_pose[2], rec.tf_stamp]
            else:
                row += [float("nan")] * 4
            for w in WHEELS:
                a = rec.act[w]
                if a is None:
                    row += [float("nan")] * 12
                else:
                    row += [a["halted"], a["rawpos"], a["rawvel"], a["temp"], a["freq"],
                            a["pos"], a["vel"], a["eff"], a["cmd_eff"], a["exe_eff"],
                            a["stamp"], a["id"]]
            for w in WHEELS:
                m = rec.pid[w]
                if m is None:
                    row += [float("nan")] * 4
                else:
                    row += [m.output, m.error, m.i_error, m.header.stamp.to_sec()]
            wr.writerow(row)
            rows += 1
            if rows % 20 == 0:
                f.flush()

            if t >= rec.total:
                break
            if rows % int(args.record_hz * 5) == 0:
                rospy.loginfo("  t=%.1f/%.1f s", t, rec.total)
    except KeyboardInterrupt:
        pass
    finally:
        if args.pause_file and os.path.exists(args.pause_file):
            os.remove(args.pause_file)
        rec.cmd = Twist()
        for _ in range(20):
            rec.cmd_pub.publish(rec.cmd)
            time.sleep(0.01)
        f.flush()
        f.close()

    wall_end = time.time()
    dur = wall_end - wall_start
    meta = {
        "run": os.path.basename(args.out),
        "scenario": rec.scenario.get("name"),
        "description": rec.scenario.get("description", ""),
        "rows": rows,
        "record_hz": args.record_hz,
        "cmd_hz": args.cmd_hz,
        "wall_duration": dur,
        "sim_duration": (rospy.Time.now() - rec.t0).to_sec(),
        "msg_counts": rec.count,
        "msg_rates_hz": {k: (v / dur if dur > 0 else None) for k, v in rec.count.items()},
        "phases": rec.phases,
        "events": rec.events,
        "pause_file": args.pause_file,
        "actuators": {w: rec.act[w] for w in WHEELS},
        "started_wall": wall_start,
        "finished_wall": wall_end,
    }
    with open(args.out + ".json", "w") as jf:
        json.dump(meta, jf, indent=2, sort_keys=True)
    rospy.loginfo("done: rows=%d wall=%.2fs -> %s", rows, dur, out_csv)


if __name__ == "__main__":
    main()
