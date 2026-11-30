#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实车链路测试分析：controller <-> rm_hw <-> CAN 模拟电机。

输入:
  data/<case>.csv            记录器（/odom /joint_states /actuator_states /tf /pid）
  data/<case>.json           记录器 meta
  data/<case>_emulator.csv   模拟电机自己的 1 kHz 日志
  data/<case>_emulator.json  模拟电机 summary
  data/<case>_rosparams.yaml 运行时参数
  data/<case>_cpu.json       rm_hw / emulator CPU
输出:
  analysis/<case>/summary.json + *.png
  analysis/summary_all.json, analysis/aggregate.md
"""
import csv
import json
import math
import os
import re

import numpy as np
import yaml

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
DATA = os.path.join(ROOT, "data")
ANA = os.path.join(ROOT, "analysis")
CASES = ["chain_static", "chain_steps", "chain_official", "chain_timeout", "chain_can_loss"]
WHEELS = ["lf", "lb", "rf", "rb"]
ACT = {"lf": "left_front_wheel_motor", "lb": "left_back_wheel_motor",
       "rf": "right_front_wheel_motor", "rb": "right_back_wheel_motor"}
RED = {"lf": 19.2032, "lb": 19.2032, "rf": -19.2032, "rb": -19.2032}
ID = {"lf": 513, "lb": 515, "rf": 514, "rb": 516}

plt.rcParams.update({"figure.dpi": 110, "savefig.dpi": 110, "font.size": 9,
                     "axes.grid": True, "grid.alpha": 0.3, "figure.autolayout": True})


def load_csv(path, string_cols=("phase_name",)):
    if not os.path.exists(path):
        return None
    cols = {}
    names = []
    with open(path) as f:
        rd = csv.DictReader(f)
        for k in rd.fieldnames:
            cols[k] = []
        for row in rd:
            for k in rd.fieldnames:
                v = row[k]
                if k in string_cols:
                    names.append(v)
                else:
                    cols[k].append(float(v) if v not in ("", "nan") else np.nan)
    d = {k: np.asarray(v, dtype=float) for k, v in cols.items() if k not in string_cols}
    d["phase_name"] = np.asarray(names)
    return d


def load_case(case):
    d = load_csv(os.path.join(DATA, case + ".csv"))
    if d is None:
        return None
    d["meta"] = json.load(open(os.path.join(DATA, case + ".json")))
    p = os.path.join(DATA, case + "_rosparams.yaml")
    d["params"] = yaml.safe_load(open(p))["controller"]["hero_chassis_controller"] if os.path.exists(p) else {}
    p = os.path.join(DATA, case + "_emulator.json")
    d["emu_meta"] = json.load(open(p)) if os.path.exists(p) else {}
    p = os.path.join(DATA, case + "_cpu.json")
    d["cpu"] = json.load(open(p)) if os.path.exists(p) else {}
    d["launch_log"] = os.path.join(ROOT, "logs", case + "_launch.log")
    d["state_txt"] = os.path.join(ROOT, "logs", case + "_state_before.txt")
    return d


def kin(params):
    r = params.get("wheel_radius_effective") or params.get("wheel_radius") or 0.07625
    k = params.get("k_effective") or ((params.get("wheel_base", 0.4) + params.get("wheel_track", 0.4)) / 2.0)
    return float(r), float(k)


def ik(params, vx, vy, wz):
    r, k = kin(params)
    return {"lf": (vx - vy - k * wz) / r, "lb": (vx + vy - k * wz) / r,
            "rf": (vx + vy + k * wz) / r, "rb": (vx - vy + k * wz) / r}


def fk(params, w):
    r, k = kin(params)
    return ((w["lf"] + w["lb"] + w["rf"] + w["rb"]) * r / 4.0,
            (-w["lf"] + w["lb"] + w["rf"] - w["rb"]) * r / 4.0,
            (-w["lf"] - w["lb"] + w["rf"] + w["rb"]) * r / (4.0 * k))


def phase_bounds(meta):
    out = {}
    t = 0.0
    for p in meta.get("phases", []):
        out[p["name"]] = (t, t + float(p["dur"]))
        t += float(p["dur"])
    return out


def sel(d, name, skip=1.0, tail=0.2):
    b = phase_bounds(d["meta"]).get(name)
    if b is None:
        return np.zeros_like(d["t_rel"], dtype=bool)
    dur = b[1] - b[0]
    sk = min(skip, 0.4 * dur)
    tl = min(tail, 0.1 * dur)
    return (d["t_rel"] >= b[0] + sk) & (d["t_rel"] <= b[1] - tl)


def norm_angle(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def step_metrics(t, x, target, t0, t1):
    m = (t >= t0) & (t <= t1)
    tt, xx = t[m], x[m]
    if len(tt) < 10 or abs(target) < 1e-9:
        return {}
    s = 1.0 if target >= 0 else -1.0
    v = abs(target)
    ax = np.abs(xx)
    a10 = ax >= 0.1 * v
    a90 = ax >= 0.9 * v
    i10 = int(np.argmax(a10)) if a10.any() else None
    i90 = int(np.argmax(a90)) if a90.any() else None
    rise = float(tt[i90] - tt[i10]) if i10 is not None and i90 is not None and i90 > i10 else float("nan")
    imax = int(np.argmax(ax))
    overshoot = float(ax[imax] / v - 1.0)
    band = 0.05 * v
    outside = np.flatnonzero(np.abs(ax - v) > band)
    settle = float(tt[outside[-1]] - tt[0]) if len(outside) else 0.0
    slope = float("nan")
    if i10 is not None and i90 is not None and i90 > i10:
        seg = slice(i10, i90 + 1)
        if tt[seg][-1] > tt[seg][0]:
            slope = float(np.polyfit(tt[seg], ax[seg], 1)[0])
    ss = tt >= tt[0] + max(1.0, 0.5 * (tt[-1] - tt[0]))
    return {"target": float(target), "rise_time": rise, "overshoot": overshoot,
            "settle_time": settle, "slope": slope,
            "ss_mean": float(np.mean(xx[ss])) if ss.any() else float("nan"),
            "ss_err": float(np.mean(xx[ss]) - target) if ss.any() else float("nan")}


def base_metrics(case, d):
    meta = d["meta"]
    t = d["t_rel"]
    wall = float(meta.get("wall_duration", t[-1] if len(t) else 0))
    m = {"case": case, "scenario": meta.get("scenario"),
         "description": meta.get("description", ""),
         "wall_duration": wall, "rows": int(meta.get("rows", len(t))),
         "capture_rates_hz": {k: round(v, 2) for k, v in meta.get("msg_rates_hz", {}).items()},
         "counts": meta.get("msg_counts", {}),
         "params": {k: d["params"].get(k) for k in
                    ("mode", "wheel_radius", "wheel_radius_effective", "k_effective",
                     "effort_limit", "chassis_line_accel_limit", "chassis_angular_accel_limit",
                     "low_pass_filter_fc", "pid_rest_enter_threshold", "odom_rest_enter_threshold")},
         "emulator": d["emu_meta"], "cpu": d["cpu"]}
    m["kin"] = {"r": kin(d["params"])[0], "k": kin(d["params"])[1]}

    # 实际消息间隔（用 stamp，不受 Python 采样率影响）
    for name, col in (("odom", "odom_stamp"), ("joint", "jstamp"), ("tf", "tf_stamp")):
        v = d[col][np.isfinite(d[col])]
        dt = np.diff(v)
        dt = dt[(dt > 0) & (dt < 0.1)]
        m["%s_dt_median_ms" % name] = float(np.median(dt) * 1000) if len(dt) else None
        m["%s_rate_from_stamp_hz" % name] = float(1.0 / np.median(dt)) if len(dt) else None

    # 四个电机的身份/反馈
    acts = {}
    for w in WHEELS:
        acts[w] = {"id": int(d["act_%s_id" % w][-1]) if np.isfinite(d["act_%s_id" % w][-1]) else None,
                   "freq_mean": float(np.nanmean(d["act_%s_freq" % w])),
                   "freq_min": float(np.nanmin(d["act_%s_freq" % w])),
                   "temp_max": float(np.nanmax(d["act_%s_temp" % w])),
                   "halted_fraction": float(np.nanmean(d["act_%s_halted" % w]))}
    m["actuators"] = acts
    m["actuator_publish_rate_hz"] = float(meta.get("msg_counts", {}).get("actuator", 0) / wall) if wall > 0 else None
    m["all_actuators_present"] = all(acts[w]["id"] == ID[w] for w in WHEELS)

    # 控制器状态 / 日志
    try:
        txt = open(d["state_txt"]).read()
        import re as _re
        names_ = set(_re.findall(r'name: "(controller/[^"]+)"', txt))
        m["controllers_running"] = len(names_) if 'state: "running"' in txt else 0
        m["controller_claims_4_joints"] = txt.count("_wheel_joint") >= 4
    except Exception:
        m["controllers_running"] = 0
        m["controller_claims_4_joints"] = False
    try:
        log = open(d["launch_log"]).read()
        m["cycle_time_warnings"] = log.count("Cycle time exceeded")
        m["rt_priority_warning"] = log.count("Failed to set threads priority")
        m["fatal_errors"] = log.count("ERROR") + log.count("FATAL")
        m["can_connected"] = log.count("Successfully connected to can0")
    except Exception:
        m["cycle_time_warnings"] = None
        m["rt_priority_warning"] = None
        m["fatal_errors"] = None
        m["can_connected"] = None

    # 链路一致性：joint velocity = actuator velocity / reduction
    for w in WHEELS:
        act = d["act_%s_vel" % w]
        joint = d["j_%s" % w]
        halt = d["act_%s_halted" % w]
        mask = (np.abs(act) > 10.0) & (halt < 0.5) & np.isfinite(joint)
        if mask.any():
            ratio = joint[mask] / (act[mask] / RED[w])
            m["joint_act_ratio_%s" % w] = float(np.median(ratio))
            m["joint_act_err_%s" % w] = float(np.percentile(np.abs(ratio - 1.0), 99))
        else:
            m["joint_act_ratio_%s" % w] = None
            m["joint_act_err_%s" % w] = None

    # 链路一致性：joint effort = executed_effort * reduction
    for w in WHEELS:
        exe = d["act_%s_exe_eff" % w]
        je = d["je_%s" % w]
        mask = (np.abs(exe) > 0.005) & (np.abs(je) > 0.05) & np.isfinite(je)
        if mask.any():
            ratio = je[mask] / (exe[mask] * RED[w])
            m["effort_ratio_%s" % w] = float(np.median(ratio))
        else:
            m["effort_ratio_%s" % w] = None

    # odom twist 与 joint FK 的一致性
    wv = {w: d["j_%s" % w] for w in WHEELS}
    fvx, fvy, fwz = fk(d["params"], wv)
    m["odom_fk_err"] = {
        "vx": float(np.nanmean(np.abs(d["odom_vx"] - fvx))),
        "vy": float(np.nanmean(np.abs(d["odom_vy"] - fvy))),
        "wz": float(np.nanmean(np.abs(d["odom_wz"] - fwz))),
    }
    m["nan_cells"] = int(np.isnan(np.column_stack(
        [d["odom_vx"], d["j_lf"], d["act_lf_vel"], d["tf_x"]])).sum())
    return m


def phase_stats(case, d, m):
    t = d["t_rel"]
    stats = []
    for name in phase_bounds(d["meta"]):
        ph = next(p for p in d["meta"]["phases"] if p["name"] == name)
        if all(abs(float(ph.get(k, 0.0))) < 1e-9 for k in ("vx", "vy", "wz")):
            continue
        mm = sel(d, name)
        if mm.sum() < 10:
            continue
        cmd = [float(ph.get("vx", 0.0)), float(ph.get("vy", 0.0)), float(ph.get("wz", 0.0))]
        tgt = ik(d["params"], cmd[0], cmd[1], cmd[2])
        st = {"phase": name, "cmd": cmd, "t0": float(phase_bounds(d["meta"])[name][0])}
        st["odom"] = [float(np.mean(d["odom_vx"][mm])), float(np.mean(d["odom_vy"][mm])),
                      float(np.mean(d["odom_wz"][mm]))]
        st["joint"] = {w: float(np.mean(d["j_%s" % w][mm])) for w in WHEELS}
        st["target"] = tgt
        st["joint_err"] = {w: float(np.mean(d["j_%s" % w][mm]) - tgt[w]) for w in WHEELS}
        st["act_motor"] = {w: float(np.mean(d["act_%s_vel" % w][mm])) for w in WHEELS}
        st["act_freq_mean"] = float(np.nanmean([d["act_%s_freq" % w][mm] for w in WHEELS]))
        st["halted_fraction"] = float(np.mean([d["act_%s_halted" % w][mm] for w in WHEELS]))
        # PID 新鲜样本
        pid = {}
        fresh_any = np.zeros_like(t, dtype=bool)
        for w in WHEELS:
            st_ = d["pid_%s_stamp" % w]
            f = np.zeros_like(mm) if not np.isfinite(st_).any() else \
                np.isfinite(st_) & (np.abs(d["t_wall"] - np.nan_to_num(st_, nan=-1.0)) < 0.01) & mm
            fresh_any |= f
            pid[w] = {"out": float(np.mean(d["pid_%s_out" % w][f])) if f.any() else None,
                      "err": float(np.mean(d["pid_%s_err" % w][f])) if f.any() else None,
                      "ierr": float(np.mean(d["pid_%s_ierr" % w][f])) if f.any() else None,
                      "max_out": float(np.nanmax(np.abs(d["pid_%s_out" % w][f]))) if f.any() else None}
        st["pid"] = pid
        st["pid_fresh_fraction"] = float(np.mean(fresh_any[mm]))
        # 阶跃指标（用 lf 轮速和 odom 主轴）
        if name in ("vx_pos", "vx_neg", "vy_pos", "wz_pos", "vx_fast"):
            b0, b1 = phase_bounds(d["meta"])[name]
            st["step_joint"] = step_metrics(t, d["j_lf"], tgt["lf"], b0, b1)
            if cmd[0] != 0:
                st["step_odom"] = step_metrics(t, d["odom_vx"], cmd[0], b0, b1)
            elif cmd[1] != 0:
                st["step_odom"] = step_metrics(t, d["odom_vy"], cmd[1], b0, b1)
            else:
                st["step_odom"] = step_metrics(t, d["odom_wz"], cmd[2], b0, b1)
        # 末尾 0.5 s 的均值
        b0, b1 = phase_bounds(d["meta"])[name]
        em = (t >= max(b0, b1 - 0.5)) & (t <= b1)
        if em.sum() > 3:
            st["odom_end"] = [float(np.mean(d["odom_vx"][em])), float(np.mean(d["odom_vy"][em])),
                              float(np.mean(d["odom_wz"][em]))]
            st["joint_end"] = {w: float(np.mean(d["j_%s" % w][em])) for w in WHEELS}
            st["joint_err_end"] = {w: st["joint_end"][w] - tgt[w] for w in WHEELS}
        stats.append(st)
    m["phase_stats"] = stats
    return m


def analyze_static(case, d, m):
    t = d["t_rel"]
    m["static"] = {
        "odom_pose_max": [float(np.nanmax(np.abs(d["odom_x"]))),
                          float(np.nanmax(np.abs(d["odom_y"]))),
                          float(np.nanmax(np.abs(d["odom_yaw"])))],
        "joint_abs_max": {w: float(np.nanmax(np.abs(d["j_%s" % w]))) for w in WHEELS},
        "motor_abs_max": {w: float(np.nanmax(np.abs(d["act_%s_vel" % w]))) for w in WHEELS},
        "pid_messages": int(sum(m["counts"].get("pid_" + w, 0) for w in WHEELS)),
        "act_freq_mean": float(np.nanmean([d["act_%s_freq" % w] for w in WHEELS])),
        "temp_max": float(np.nanmax([d["act_%s_temp" % w] for w in WHEELS])),
    }
    return m


def analyze_timeout(case, d, m):
    b = phase_bounds(d["meta"])
    t0, t1 = b["single_cmd_then_silence"]
    i0 = np.searchsorted(d["t_rel"], t0 + 1.0)
    i1 = np.searchsorted(d["t_rel"], t1 - 0.02)
    mm = (d["t_rel"] > t1 - 3.0) & (d["t_rel"] < t1)
    z0 = b["explicit_zero"][0]
    stop = None
    for i in range(np.searchsorted(d["t_rel"], z0), len(d["t_rel"])):
        if abs(d["odom_vx"][i]) < 0.01:
            stop = float(d["t_rel"][i] - z0)
            break
    m["timeout"] = {
        "cmd": [float(d["cmd_vx"][i0]), float(d["cmd_vy"][i0]), float(d["cmd_wz"][i0])],
        "odom_vx_mean_after_1s": float(np.mean(d["odom_vx"][i0:i1])),
        "odom_vx_last3s": float(np.mean(d["odom_vx"][mm])),
        "distance_m": float(d["odom_x"][i1] - d["odom_x"][i0]),
        "joint_lf_last3s": float(np.mean(d["j_lf"][mm])),
        "stop_after_zero_s": stop,
        "has_watchdog": bool(abs(np.mean(d["odom_vx"][mm])) < 0.02),
    }
    return m


def analyze_can_loss(case, d, m):
    ev = {e["type"]: e for e in d["meta"].get("events", [])}
    if "can_pause" not in ev or "can_resume" not in ev:
        m["can_loss"] = {"error": "no events"}
        return m
    tp, tr = ev["can_pause"]["t_rel"], ev["can_resume"]["t_rel"]
    t = d["t_rel"]
    halted = d["act_lf_halted"]
    ih = np.flatnonzero((t >= tp) & (halted > 0.5))
    iu = np.flatnonzero((t >= tr) & (halted < 0.5))
    target = (0.2 - 0.0 - kin(d["params"])[1] * 0.0) / kin(d["params"])[0]
    post = t >= tr
    jmax = float(np.nanmax(np.abs(d["j_lf"][post])))
    # 恢复：j_lf 回到目标 ±10% 并保持 0.3s
    rec = None
    idx = np.flatnonzero(post)
    for k in idx:
        if k + 60 >= len(t):
            break
        if np.all(np.abs(d["j_lf"][k:k + 60] - target) < 0.1 * target):
            rec = float(t[k] - tr)
            break
    # 暂停段的 odom 位移与真实（模拟电机）轮速积分
    a = np.searchsorted(t, tp)
    b = np.searchsorted(t, tr)
    odom_dist = float(d["odom_x"][b - 1] - d["odom_x"][a])
    emu_dist = None
    try:
        ec = load_csv(os.path.join(DATA, case + "_emulator.csv"))
        tw = ec["t_wall"]
        sel_ = (tw >= ev["can_pause"]["t_wall"]) & (tw <= ev["can_resume"]["t_wall"])
        # 右轮 reduction 为负，日志里的 omega_wheel 用了 +reduction；转回统一前进方向
        sp = (ec["omega_wheel_left_front_wheel_motor"] +
              -ec["omega_wheel_right_front_wheel_motor"] +
              ec["omega_wheel_left_back_wheel_motor"] +
              -ec["omega_wheel_right_back_wheel_motor"]) / 4.0
        tt = tw[sel_]
        ss = sp[sel_]
        emu_dist = float(np.sum(0.5 * (ss[1:] + ss[:-1]) * np.diff(tt)) * kin(d["params"])[0])
        emu_max_pause = float(np.max(np.abs(ss)))
        sel2 = (tw >= ev["can_resume"]["t_wall"]) & (tw <= ev["can_resume"]["t_wall"] + 1.0)
        emu_max_after = float(np.max(np.abs(sp[sel2])))
        cmd_pause = ec["cmd_left_front_wheel_motor"][sel_]
        cmd_after = ec["cmd_left_front_wheel_motor"][sel2]
    except Exception:
        emu_dist = emu_max_pause = emu_max_after = None
        cmd_pause = cmd_after = None
    m["can_loss"] = {
        "pause_t": tp, "resume_t": tr, "pause_duration": tr - tp,
        "halt_after_pause_s": float(t[ih[0]] - tp) if len(ih) else None,
        "unhalt_after_resume_s": float(t[iu[0]] - tr) if len(iu) else None,
        "halted_fraction_case": float(np.mean(halted)),
        "pid_out_max_pause": float(np.nanmax(d["pid_lf_out"][(t >= tp) & (t <= tr)])),
        "pid_ierr_end_pause": float(d["pid_lf_ierr"][np.searchsorted(t, tr) - 1]),
        "joint_max_after_resume": jmax,
        "recover_time_s": rec,
        "odom_dist_pause_m": odom_dist,
        "emulator_dist_pause_m": emu_dist,
        "emulator_max_wheel_pause": emu_max_pause,
        "emulator_max_wheel_after": emu_max_after,
        "emulator_cmd_max_pause": float(np.max(np.abs(cmd_pause))) if cmd_pause is not None else None,
        "emulator_cmd_max_after": float(np.max(np.abs(cmd_after))) if cmd_after is not None else None,
    }
    return m


def plot_case(case, d, m, outdir):
    t = d["t_rel"]
    meta = d["meta"]
    pb = phase_bounds(meta)
    tgt = {w: np.zeros_like(t) for w in WHEELS}
    for i in range(len(t)):
        ph = meta["phases"][int(d["phase_idx"][i])]
        tgt_i = ik(d["params"], float(ph.get("vx", 0)), float(ph.get("vy", 0)), float(ph.get("wz", 0)))
        for w in WHEELS:
            tgt[w][i] = tgt_i[w]

    # joints
    fig, axs = plt.subplots(4, 1, figsize=(8.2, 7.0), sharex=True)
    for ax, w in zip(axs, WHEELS):
        ax.plot(t, d["j_%s" % w], lw=0.7, label="joint measured")
        ax.plot(t, tgt[w], "k--", lw=0.8, label="IK target")
        for a, _ in pb.values():
            if a > 0:
                ax.axvline(a, color="0.75", lw=0.5)
        ax.set_ylabel("%s [rad/s]" % w); ax.legend(fontsize=7, ncol=2)
    axs[-1].set_xlabel("wall time [s]")
    fig.suptitle("Joint velocity tracking: %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "joints.png")); plt.close(fig)

    # twist
    fig, axs = plt.subplots(3, 1, figsize=(8.2, 6.2), sharex=True)
    for ax, key, cmd in zip(axs, ("odom_vx", "odom_vy", "odom_wz"),
                            ("cmd_vx", "cmd_vy", "cmd_wz")):
        ax.plot(t, d[cmd], "k:", lw=0.9, label="cmd")
        ax.plot(t, d[key], lw=0.8, label="odom")
        for a, _ in pb.values():
            if a > 0:
                ax.axvline(a, color="0.75", lw=0.5)
        ax.set_ylabel(key); ax.legend(fontsize=7, ncol=2)
    axs[-1].set_xlabel("wall time [s]")
    fig.suptitle("Odometry twist: %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "twist.png")); plt.close(fig)

    # motor velocity vs joint*reduction, and halted
    fig, axs = plt.subplots(2, 1, figsize=(8.2, 5.6), sharex=True)
    for w in WHEELS:
        axs[0].plot(t, d["act_%s_vel" % w], lw=0.6, label="%s motor" % w)
        axs[0].plot(t, d["j_%s" % w] * RED[w], "k--", lw=0.4, alpha=0.6)
    axs[0].set_ylabel("motor rad/s"); axs[0].legend(fontsize=6, ncol=4)
    for w in WHEELS:
        axs[1].plot(t, d["act_%s_halted" % w], lw=0.8, label=w)
    axs[1].set_ylabel("halted"); axs[1].set_xlabel("wall time [s]")
    axs[1].legend(fontsize=7, ncol=4)
    fig.suptitle("CAN feedback -> actuator state: %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "motor.png")); plt.close(fig)

    # pid
    fig, axs = plt.subplots(2, 1, figsize=(8.2, 5.4), sharex=True)
    for w in WHEELS:
        stt = d["pid_%s_stamp" % w]
        fresh = np.isfinite(stt) & (np.abs(d["t_wall"] - np.nan_to_num(stt, nan=-1.0)) < 0.01)
        out = np.where(fresh, d["pid_%s_out" % w], np.nan)
        err = np.where(fresh, d["pid_%s_err" % w], np.nan)
        axs[0].plot(t, out, lw=0.6, label=w)
        axs[1].plot(t, err, lw=0.6, label=w)
    axs[0].axhline(5, color="r", ls=":", lw=0.7); axs[0].axhline(-5, color="r", ls=":", lw=0.7)
    axs[0].set_ylabel("PID output [N m]"); axs[0].legend(fontsize=7, ncol=4)
    axs[1].set_ylabel("PID error [rad/s]"); axs[1].set_xlabel("wall time [s]")
    axs[1].legend(fontsize=7, ncol=4)
    fig.suptitle("PID state: %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "pid.png")); plt.close(fig)

    # effort chain
    fig, axs = plt.subplots(2, 1, figsize=(8.2, 5.2), sharex=True)
    for w in WHEELS:
        axs[0].plot(t, d["je_%s" % w], lw=0.6, label="joint %s" % w)
        axs[0].plot(t, d["act_%s_exe_eff" % w] * RED[w], "k--", lw=0.4, alpha=0.6)
        axs[1].plot(t, d["act_%s_exe_eff" % w], lw=0.6, label="motor %s" % w)
    axs[0].set_ylabel("joint effort [N m]"); axs[0].legend(fontsize=6, ncol=4)
    axs[1].set_ylabel("motor effort [N m]"); axs[1].set_xlabel("wall time [s]")
    axs[1].legend(fontsize=6, ncol=4)
    fig.suptitle("Effort chain (joint = actuator * reduction): %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "effort.png")); plt.close(fig)

    # steps
    if case in ("chain_steps", "chain_official"):
        fig, axs = plt.subplots(2, 3, figsize=(10, 5.0))
        names = [("vx_pos", "j_lf", "odom_vx"), ("vx_neg", "j_lf", "odom_vx"),
                 ("vy_pos", "j_lf", "odom_vy"), ("wz_pos", "j_lf", "odom_wz"),
                 ("vx_fast", "j_lf", "odom_vx")]
        for ax, (name, jk, ok) in zip(axs.ravel(), names):
            b0, b1 = pb[name]
            mm = (t >= b0 - 0.2) & (t <= b0 + 1.8)
            ax.plot(t[mm] - b0, d[jk][mm], lw=0.8, color="#1f77b4", label="joint lf [rad/s]")
            ax.set_ylabel("joint [rad/s]", color="#1f77b4")
            ax2 = ax.twinx()
            ax2.plot(t[mm] - b0, d[ok][mm], lw=0.8, color="#d95f02", label=ok + " [m/s]")
            ax2.set_ylabel(ok + " [m/s]", color="#d95f02")
            ax.set_title(name, fontsize=8); ax.set_xlabel("t since step [s]")
            ax.legend(loc="upper left", fontsize=6); ax2.legend(loc="lower right", fontsize=6)
        axs.ravel()[-1].axis("off")
        fig.suptitle("Step response: %s" % case, y=1.0)
        fig.savefig(os.path.join(outdir, "steps.png")); plt.close(fig)

    # timeout
    if case == "chain_timeout":
        b = pb["single_cmd_then_silence"]
        fig, axs = plt.subplots(2, 1, figsize=(8.2, 4.8), sharex=True)
        axs[0].plot(t, d["odom_vx"], label="odom vx")
        axs[0].plot(t, d["cmd_vx"], "k:", label="cmd vx")
        axs[0].axvline(b[0], color="r", ls="--", lw=0.8)
        axs[0].axvline(b[1], color="r", ls="--", lw=0.8)
        axs[0].set_ylabel("vx [m/s]"); axs[0].legend(fontsize=8)
        axs[1].plot(t, d["odom_x"], label="odom x")
        axs[1].axvline(b[0], color="r", ls="--", lw=0.8)
        axs[1].axvline(b[1], color="r", ls="--", lw=0.8)
        axs[1].set_ylabel("x [m]"); axs[1].set_xlabel("wall time [s]")
        axs[1].legend(fontsize=8)
        fig.suptitle("cmd_vel timeout (single frame then silence)", y=1.0)
        fig.savefig(os.path.join(outdir, "timeout.png")); plt.close(fig)

    # can loss
    if case == "chain_can_loss":
        cl = m.get("can_loss", {})
        tp, tr = cl.get("pause_t"), cl.get("resume_t")
        mm = (t >= tp - 1.5) & (t <= tr + 2.0)
        fig, axs = plt.subplots(3, 1, figsize=(8.4, 6.4), sharex=True)
        axs[0].plot(t[mm], d["j_lf"][mm], label="joint lf")
        axs[0].plot(t[mm], np.full(mm.sum(), 0.2 / kin(d["params"])[0]), "k:", label="target")
        axs[0].axvline(tp, color="r", ls="--", lw=0.8, label="feedback loss")
        axs[0].axvline(tr, color="g", ls="--", lw=0.8, label="resume")
        axs[0].set_ylabel("joint rad/s"); axs[0].legend(fontsize=7)
        axs[1].plot(t[mm], d["act_lf_halted"][mm], label="halted")
        axs[1].set_ylabel("halted"); axs[1].legend(fontsize=7)
        axs[2].plot(t[mm], d["odom_vx"][mm], label="odom vx")
        axs[2].plot(t[mm], d["pid_lf_out"][mm], label="PID out [N m]")
        axs[2].axvline(tp, color="r", ls="--", lw=0.8)
        axs[2].axvline(tr, color="g", ls="--", lw=0.8)
        axs[2].set_ylabel("m/s or N m"); axs[2].set_xlabel("wall time [s]")
        axs[2].legend(fontsize=7)
        fig.suptitle("CAN feedback loss: halt, windup, recovery", y=1.0)
        fig.savefig(os.path.join(outdir, "can_loss.png")); plt.close(fig)

    # static
    if case == "chain_static":
        fig, ax = plt.subplots(figsize=(8.0, 3.2))
        for w in WHEELS:
            ax.plot(t, d["j_%s" % w], lw=0.8, label=w)
        ax.set_ylabel("joint rad/s"); ax.set_xlabel("wall time [s]")
        ax.set_title("chain_static: all joints / odometry at zero"); ax.legend(fontsize=7, ncol=4)
        fig.savefig(os.path.join(outdir, "static.png")); plt.close(fig)


def analyze(case):
    d = load_case(case)
    if d is None:
        print("[skip] %s" % case)
        return None
    m = base_metrics(case, d)
    if case == "chain_static":
        analyze_static(case, d, m)
    elif case == "chain_timeout":
        analyze_timeout(case, d, m)
    elif case == "chain_can_loss":
        analyze_can_loss(case, d, m)
        phase_stats(case, d, m)
    else:
        phase_stats(case, d, m)
    outdir = os.path.join(ANA, case)
    os.makedirs(outdir, exist_ok=True)
    plot_case(case, d, m, outdir)
    with open(os.path.join(outdir, "summary.json"), "w") as f:
        json.dump(m, f, indent=2, sort_keys=True)
    print("[ok] %s rows=%d" % (case, m["rows"]))
    return m


def fmt(x, nd=3):
    return "%.*f" % (nd, x) if isinstance(x, (int, float)) and x == x else "—"


def main():
    os.makedirs(ANA, exist_ok=True)
    out = {}
    for c in CASES:
        try:
            m = analyze(c)
            if m:
                out[c] = m
        except Exception as exc:
            import traceback
            traceback.print_exc()
            print("[fail] %s: %s" % (c, exc))
    with open(os.path.join(ANA, "summary_all.json"), "w") as f:
        json.dump(out, f, indent=2, sort_keys=True)

    md = []
    md.append("# 实车链路测试汇总（controller <-> rm_hw <-> CAN 模拟电机）\n")
    md.append("## 运行与链路健康\n")
    md.append("| 用例 | 正式 launch | wall(s) | 行数 | CSV 采样间隔(odom) | CSV 采样间隔(joint) | actuator 发布率 | "
              "actuator 反馈频率 | 温度max | halted占比 | 控制器数 | Cycle 警告 | rm_hw CPU |")
    md.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for c in CASES:
        if c not in out:
            continue
        m = out[c]
        cpu = (m.get("cpu") or {}).get("rm_hw_cores_avg")
        md.append("| %s | %s | %.1f | %d | %s ms | %s ms | %.1f Hz | %.0f Hz | %.0f | %.3f | %d | %d | %s |" % (
            c, "是" if c == "chain_official" else "否(等价)", m["wall_duration"], m["rows"],
            fmt(m.get("odom_dt_median_ms"), 2), fmt(m.get("joint_dt_median_ms"), 2),
            m.get("actuator_publish_rate_hz") or 0,
            np.nanmean([a["freq_mean"] for a in m["actuators"].values()]),
            max(a["temp_max"] for a in m["actuators"].values()),
            np.nanmean([a["halted_fraction"] for a in m["actuators"].values()]),
            m.get("controllers_running", 0), m.get("cycle_time_warnings", 0),
            ("%.2f" % cpu) if cpu is not None else "—"))
    md.append("")
    md.append("## 链路换算一致性\n")
    md.append("| 用例 | joint/actuator 比值（应为 1） | 最大偏差 | joint effort / (motor effort×reduction) | odom-FK 误差 vx/vy/wz |")
    md.append("|---|---|---|---|---|")
    for c in CASES:
        if c not in out:
            continue
        m = out[c]
        ratios = [m.get("joint_act_ratio_%s" % w) for w in WHEELS]
        errs = [m.get("joint_act_err_%s" % w) for w in WHEELS]
        eff = [m.get("effort_ratio_%s" % w) for w in WHEELS]
        errs_ok = [x for x in errs if x is not None]
        md.append("| %s | %s | %s | %s | %.4f / %.4f / %.4f |" % (
            c, "/".join(fmt(x, 4) for x in ratios), fmt(max(errs_ok), 5) if errs_ok else "—",
            "/".join(fmt(x, 3) for x in eff),
            m["odom_fk_err"]["vx"], m["odom_fk_err"]["vy"], m["odom_fk_err"]["wz"]))
    md.append("")
    md.append("## 运动跟踪（稳态/末尾）\n")
    md.append("| 用例 | 相位 | 指令 | 关节目标 | 关节实测 | 关节误差 | odom 实测 | odom 误差 | 上升时间 | 斜率 | PID峰值 |")
    md.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for c in CASES:
        if c not in out:
            continue
        for st in out[c].get("phase_stats", []):
            cmd = st["cmd"]
            axes = [i for i in range(3) if abs(cmd[i]) > 1e-9]
            if not axes:
                continue
            for axis in axes:
                w = "lf"
                tgt = st["target"][w]
                j = st.get("joint_end", st["joint"])[w]
                o = (st.get("odom_end") or st["odom"])[axis]
                spj = st.get("step_joint", {})
                pido = st["pid"].get("lf", {}).get("max_out")
                label = st["phase"] if len(axes) == 1 else st["phase"] + "/" + ("vx", "vy", "wz")[axis]
                md.append("| %s | %s | %.3f | %.3f | %.3f | %.4f | %.3f | %.4f | %s | %s | %s |" % (
                    c, label, cmd[axis], tgt, j, j - tgt, o, o - cmd[axis],
                    fmt(spj.get("rise_time")), fmt(spj.get("slope")), fmt(pido)))
    md.append("")
    md.append("## 超时与 CAN 丢失\n")
    md.append("| 项目 | 值 |")
    md.append("|---|---|")
    if "chain_timeout" in out:
        t = out["chain_timeout"]["timeout"]
        md.append("| 超时：单帧后 8s 的 odom vx | %.4f m/s |" % t["odom_vx_last3s"])
        md.append("| 超时：位移 | %.3f m |" % t["distance_m"])
        md.append("| 超时：显式 0 后停车 | %s s |" % fmt(t["stop_after_zero_s"]))
        md.append("| 超时：有看门狗 | %s |" % ("是" if t["has_watchdog"] else "否"))
    if "chain_can_loss" in out:
        c = out["chain_can_loss"]["can_loss"]
        md.append("| CAN：反馈丢失后 rm_hw halted 延迟 | %s s |" % fmt(c["halt_after_pause_s"]))
        md.append("| CAN：反馈恢复后 unhalt 延迟 | %s s |" % fmt(c["unhalt_after_resume_s"]))
        md.append("| CAN：暂停期间 PID 原始输出峰值 | %.3f N·m |" % c["pid_out_max_pause"])
        md.append("| CAN：暂停末 i_error | %.3f |" % c["pid_ierr_end_pause"])
        md.append("| CAN：恢复后关节速度峰值 | %.3f rad/s |" % c["joint_max_after_resume"])
        md.append("| CAN：恢复时间（±10%% 保持 0.3s） | %s s |" % fmt(c["recover_time_s"]))
        md.append("| CAN：暂停期间 odom 位移 / 电机实际位移 | %.4f / %s m |" % (
            c["odom_dist_pause_m"], fmt(c["emulator_dist_pause_m"], 4)))
        md.append("| CAN：暂停期间电机轮速峰值 / 恢复后峰值 | %s / %s rad/s |" % (
            fmt(c["emulator_max_wheel_pause"]), fmt(c["emulator_max_wheel_after"])))
    md.append("")
    with open(os.path.join(ANA, "aggregate.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    print("aggregate ->", os.path.join(ANA, "aggregate.md"))


if __name__ == "__main__":
    main()
