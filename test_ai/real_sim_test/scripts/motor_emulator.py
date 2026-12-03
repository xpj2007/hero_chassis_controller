#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""M3508/C620 CAN 电机模拟器（实车链路测试用，单个脚本）。

它只做一件事：在 SocketCAN 总线上假装自己是 4 个 M3508。

  * 接收 rm_hw 发出的 0x200 帧（4 个电流指令，大端 int16）；
  * 每个电机按 J*w_dot = Kt*I - b*w - tau_c*sign(w) 积分转速；
  * 发送 0x201~0x204 反馈帧：
        [0:2] 编码器 0~8191   (大端 uint16)
        [2:4] 转速 rpm        (大端 int16)
        [4:6] 实际电流 raw    (大端 int16)
        [6]   温度 ℃
        [7]   0
  * 把每个周期的指令/转速/电流写成 CSV，退出时写 summary.json。

硬件参数从正式 config/hero_hw.yaml 和 rm_hw/config/actuator_coefficient.yaml
读取，和真实 rm_hw 用的系数保持一致；本脚本不修改任何源码/配置。

用法示例：
  python3 motor_emulator.py --can can0 \
      --hw-config .../config/hero_hw.yaml \
      --coeff-file .../rm_hw/config/actuator_coefficient.yaml \
      --log data/chain_steps_emulator.csv --summary data/chain_steps_emulator.json \
      --pause-file data/can_pause.flag --duration 120
"""
import argparse
import csv
import json
import math
import os
import signal
import socket
import struct
import sys
import time

import yaml

CAN_FRAME = struct.Struct("=IB3x8s")
CMD_ID_BASE = 0x200          # 0x200 -> 0x201..0x204, 0x1FF -> 0x205..0x208
FB_ID_BASE = 0x201
TWO_PI = 2.0 * math.pi


def sign(x):
    return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)


def load_configs(hw_path, coeff_path, bus):
    doc = yaml.safe_load(open(hw_path))
    hw = doc["rm_hw"]
    types = set()
    motors = []
    for name, cfg in hw.get("actuators", {}).items():
        if cfg.get("bus") != bus:
            continue
        mid = int(str(cfg["id"]), 0) if isinstance(cfg["id"], str) else int(cfg["id"])
        motors.append({"name": name, "id": mid, "type": cfg["type"],
                       "lp_cutoff_frequency": cfg.get("lp_cutoff_frequency")})
        types.add(cfg["type"])
    motors.sort(key=lambda m: m["id"])
    coeffs = yaml.safe_load(open(coeff_path))["actuator_coefficient"]
    for m in motors:
        if m["type"] not in coeffs:
            raise RuntimeError("coefficient for %s not found" % m["type"])
        m["coeff"] = coeffs[m["type"]]
    if not motors:
        raise RuntimeError("no actuators on bus %s in %s" % (bus, hw_path))
    return motors


class Motor(object):
    def __init__(self, spec, args):
        self.name = spec["name"]
        self.id = spec["id"]
        self.type = spec["type"]
        c = spec["coeff"]
        self.act2pos = float(c["act2pos"])
        self.act2vel = float(c["act2vel"])
        self.act2effort = float(c["act2effort"])
        self.effort2act = float(c["effort2act"])
        self.max_out = float(c["max_out"])
        self.reduction = args.reduction
        # 电机模型
        self.J = args.inertia
        self.b = args.damping
        self.tau_c = args.coulomb
        self.omega = 0.0             # 电机转子 rad/s
        self.angle = 0.0             # 电机转子 rad
        self.cmd_raw = 0             # rm_hw 下发的原始电流
        self.cur_raw_f = 0.0         # 实际电流（一阶滤波）
        self.temp = args.ambient
        self.cmd_stamp = None
        self.q_raw = 0
        self.qd_raw = 0
        self.cur_raw = 0
        self.tx_count = 0
        self.rx_count = 0
        self.sat_count = 0

    def set_command(self, raw, now):
        raw = max(-int(self.max_out), min(int(self.max_out), int(raw)))
        if abs(raw) >= int(self.max_out) - 1:
            self.sat_count += 1
        self.cmd_raw = raw
        self.cmd_stamp = now
        self.rx_count += 1

    def step(self, dt, now, cmd_timeout):
        if self.cmd_stamp is None or (now - self.cmd_stamp) > cmd_timeout:
            eff_cmd = 0
        else:
            eff_cmd = self.cmd_raw
        tau = eff_cmd * self.act2effort
        tau -= self.b * self.omega
        if abs(self.omega) > 1e-4:
            tau -= self.tau_c * sign(self.omega)
        self.omega += dt * tau / self.J
        if self.omega > 1200.0:
            self.omega = 1200.0
        elif self.omega < -1200.0:
            self.omega = -1200.0
        self.angle += self.omega * dt

        # 电流反馈（一阶滞后 2 ms）
        a = dt / (0.002 + dt)
        self.cur_raw_f += a * (eff_cmd - self.cur_raw_f)
        self.cur_raw = int(round(self.cur_raw_f))
        # 编码器与转速反馈
        self.q_raw = int(round(self.angle / self.act2pos)) % 8192
        qd = int(round(self.omega / self.act2vel))
        self.qd_raw = max(-32768, min(32767, qd))
        # 温度：|I|^2 加热 + 向环境散热
        i_norm = min(1.0, abs(self.cur_raw_f) / max(1.0, self.max_out))
        self.temp += (i_norm * i_norm * 2.0 - (self.temp - 30.0) * 0.01) * dt
        self.temp = min(95.0, max(30.0, self.temp))

    def feedback(self):
        data = struct.pack(">HhhBB", self.q_raw & 0xFFFF, self.qd_raw,
                           max(-32768, min(32767, self.cur_raw)),
                           max(0, min(255, int(round(self.temp)))), 0)
        self.tx_count += 1
        return data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--can", default="can0")
    ap.add_argument("--hw-config", required=True)
    ap.add_argument("--coeff-file", required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--summary", required=True)
    ap.add_argument("--rate", type=float, default=1000.0)
    ap.add_argument("--duration", type=float, default=0.0, help="0=一直跑，直到 SIGTERM")
    ap.add_argument("--inertia", type=float, default=2.0e-5)
    ap.add_argument("--damping", type=float, default=3.5e-4)
    ap.add_argument("--coulomb", type=float, default=0.004)
    ap.add_argument("--ambient", type=float, default=30.0)
    ap.add_argument("--reduction", type=float, default=19.2032,
                    help="仅用于日志里的轮速换算；控制器侧由 URDF 决定")
    ap.add_argument("--cmd-timeout", type=float, default=0.02)
    ap.add_argument("--pause-file", default="", help="该文件存在时不发反馈（模拟 CAN 反馈丢失）")
    args = ap.parse_args()

    motors = load_configs(args.hw_config, args.coeff_file, args.can)
    m_by_id = {m["id"]: Motor(m, args) for m in motors}
    print("[emulator] bus=%s motors=%s" % (
        args.can, ", ".join("%s(0x%03X,%s)" % (m["name"], m["id"], m["type"]) for m in motors)))
    for m in motors:
        mm = m_by_id[m["id"]]
        print("[emulator]   %s: act2pos=%.10g act2vel=%.10g act2effort=%.10g effort2act=%.6g max_out=%g"
              % (m["name"], mm.act2pos, mm.act2vel, mm.act2effort, mm.effort2act, mm.max_out))

    os.makedirs(os.path.dirname(os.path.abspath(args.log)) or ".", exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(args.summary)) or ".", exist_ok=True)

    try:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((args.can,))
        sock.setblocking(False)
    except Exception as exc:
        print("[emulator] cannot open %s: %s" % (args.can, exc))
        return 1

    stop = {"flag": False}

    def on_signal(_sig, _frm):
        stop["flag"] = True

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    hdr = ["t_rel", "t_wall", "dt_ms", "cmd_age_ms", "paused", "rx_cmd", "tx_fb"]
    for m in motors:
        n = m["name"]
        hdr += ["cmd_%s" % n, "omega_motor_%s" % n, "omega_wheel_%s" % n,
                "cur_%s" % n, "temp_%s" % n, "q_%s" % n]
    f = open(args.log, "w", newline="")
    wr = csv.writer(f)
    wr.writerow(hdr)

    period = 1.0 / args.rate
    t0 = time.monotonic()
    last = t0
    next_t = t0
    cycles = 0
    rx_cmd = 0
    tx_fb = 0
    tx_drop = 0
    paused_cycles = 0
    paused_time = 0.0
    cmd_timeouts = 0
    dt_list = []
    last_cmd_wall = None

    try:
        while not stop["flag"]:
            now = time.monotonic()
            if now < next_t:
                time.sleep(max(0.0, next_t - now))
            now = time.monotonic()
            dt = now - last
            last = now
            if dt <= 0:
                dt = 1e-6
            dt_list.append(dt)

            # ---- 收命令帧 ----
            while True:
                try:
                    raw = sock.recv(16)
                except (BlockingIOError, InterruptedError):
                    break
                except OSError:
                    break
                if len(raw) < 16:
                    continue
                cid, dlc, data = CAN_FRAME.unpack(raw)
                cid &= 0x1FFFFFFF
                base = None
                if cid == 0x200:
                    base = 0x201
                elif cid == 0x1FF:
                    base = 0x205
                if base is None or dlc < 8:
                    continue
                for i in range(4):
                    mid = base + i
                    if mid not in m_by_id:
                        continue
                    val = struct.unpack(">h", data[2 * i:2 * i + 2])[0]
                    m_by_id[mid].set_command(val, time.time())
                    rx_cmd += 1
                    last_cmd_wall = time.time()

            # ---- 下发命令到模型 ----
            now_wall = time.time()
            for mid, mm in m_by_id.items():
                if mm.cmd_stamp is not None and (now_wall - mm.cmd_stamp) > args.cmd_timeout:
                    if mm.cmd_raw != 0:
                        mm.cmd_raw = 0
                        cmd_timeouts += 1

            paused = bool(args.pause_file) and os.path.exists(args.pause_file)
            if paused:
                paused_cycles += 1
                paused_time += dt

            # ---- 积分 + 反馈 ----
            for mid, mm in m_by_id.items():
                mm.step(dt, now_wall, args.cmd_timeout)
                if not paused:
                    try:
                        sock.send(CAN_FRAME.pack(mid, 8, mm.feedback()))
                        tx_fb += 1
                    except (BlockingIOError, OSError):
                        tx_drop += 1

            # ---- CSV ----
            age = 0.0 if last_cmd_wall is None else (now_wall - last_cmd_wall) * 1000.0
            row = [now - t0, now_wall, dt * 1000.0, age, int(paused), rx_cmd, tx_fb]
            for m in motors:
                mm = m_by_id[m["id"]]
                row += [mm.cmd_raw, mm.omega, mm.omega / args.reduction if args.reduction else 0.0,
                        mm.cur_raw, mm.temp, mm.q_raw]
            wr.writerow(row)
            cycles += 1
            if cycles % 200 == 0:
                f.flush()

            next_t += period
            if next_t < now - 0.05:
                next_t = now + period

            if args.duration > 0 and (now - t0) >= args.duration:
                break
    finally:
        f.flush()
        f.close()
        sock.close()
        dur = time.monotonic() - t0
        dts = sorted(dt_list)
        def pct(p):
            return dts[min(len(dts) - 1, int(len(dts) * p))] if dts else 0.0
        summary = {
            "bus": args.can,
            "rate": args.rate,
            "duration": dur,
            "cycles": cycles,
            "avg_rate": cycles / dur if dur > 0 else 0.0,
            "dt_mean_ms": 1000.0 * sum(dt_list) / len(dt_list) if dt_list else 0.0,
            "dt_p99_ms": pct(0.99) * 1000.0,
            "dt_max_ms": max(dt_list) * 1000.0 if dt_list else 0.0,
            "rx_cmd": rx_cmd,
            "tx_fb": tx_fb,
            "tx_drop": tx_drop,
            "paused_cycles": paused_cycles,
            "paused_seconds": paused_time,
            "cmd_timeouts": cmd_timeouts,
            "model": {"inertia": args.inertia, "damping": args.damping,
                      "coulomb": args.coulomb, "reduction": args.reduction},
            "motors": [{
                "name": m["name"], "id": m["id"], "type": m["type"],
                "final_omega_motor": m_by_id[m["id"]].omega,
                "final_omega_wheel": m_by_id[m["id"]].omega / args.reduction if args.reduction else None,
                "final_temp": m_by_id[m["id"]].temp,
                "saturated_cycles": m_by_id[m["id"]].sat_count,
                "rx_frames": m_by_id[m["id"]].rx_count,
            } for m in motors],
        }
        with open(args.summary, "w") as jf:
            json.dump(summary, jf, indent=2, sort_keys=True)
        print("[emulator] done: cycles=%d avg_rate=%.1fHz p99_dt=%.2fms max_dt=%.2fms "
              "rx_cmd=%d tx_fb=%d paused=%.2fs"
              % (cycles, summary["avg_rate"], summary["dt_p99_ms"], summary["dt_max_ms"],
                 rx_cmd, tx_fb, paused_time))
    return 0


if __name__ == "__main__":
    sys.exit(main())
