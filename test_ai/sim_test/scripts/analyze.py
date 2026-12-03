#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_ai/sim_test 数据分析：把 data/*.csv 变成指标 JSON + 图。

用法（容器内或宿主机均可，只要装了 numpy/matplotlib/PyYAML）:
    python3 analyze.py              # 分析所有已存在的用例
    python3 analyze.py mode0_steps  # 只分析某几个
输出:
    analysis/<case>/summary.json, *.png
    analysis/summary_all.json
"""
import csv
import json
import math
import os
import sys

import numpy as np
import yaml

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
DATA = os.path.join(ROOT, "data")
ANA = os.path.join(ROOT, "analysis")
WHEELS = ["lf", "lb", "rf", "rb"]

ALL_CASES = ["default_static", "lowspawn_static", "pidzero_static",
             "mode0_steps", "mode0_sweep", "mode0_square", "mode0_circle",
             "mode1_world", "mode1_arc", "cmd_timeout", "mode0_stress"]

plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 110, "font.size": 9,
    "axes.grid": True, "grid.alpha": 0.3, "figure.autolayout": True,
})


# --------------------------------------------------------------------------
# 数据读取
# --------------------------------------------------------------------------
def load_case(case):
    path = os.path.join(DATA, case + ".csv")
    if not os.path.exists(path):
        return None
    cols = {}
    phases = []
    with open(path) as f:
        rd = csv.DictReader(f)
        for name in rd.fieldnames:
            cols[name] = []
        for row in rd:
            for name in rd.fieldnames:
                v = row[name]
                if name == "phase_name":
                    phases.append(v)
                else:
                    cols[name].append(float(v) if v not in ("", "nan") else np.nan)
    d = {k: np.asarray(v, dtype=float) for k, v in cols.items() if k != "phase_name"}
    d["phase_name"] = np.asarray(phases)
    meta_path = os.path.join(DATA, case + ".json")
    meta = json.load(open(meta_path)) if os.path.exists(meta_path) else {}
    d["meta"] = meta
    return d


def load_params(case):
    path = os.path.join(DATA, case + "_rosparams.yaml")
    if os.path.exists(path):
        doc = yaml.safe_load(open(path))
        return doc["controller"]["hero_chassis_controller"]
    return {}


def phase_bounds(meta):
    out = {}
    t = 0.0
    for ph in meta.get("phases", []):
        out[ph["name"]] = (t, t + float(ph["dur"]))
        t += float(ph["dur"])
    return out


def ph_mask(d, name):
    return d["phase_name"] == name


def sel(d, name, t_skip=0.8, t_tail=0.1):
    b = phase_bounds(d["meta"]).get(name)
    if b is None:
        return np.zeros_like(d["t_sim"], dtype=bool)
    dur = b[1] - b[0]
    skip = min(t_skip, 0.35 * dur)
    tail = min(t_tail, 0.1 * dur)
    return (d["t_sim"] >= b[0] + skip) & (d["t_sim"] <= b[1] - tail)


def ik(params, vx, vy, wz):
    r = params.get("wheel_radius_effective") or params.get("wheel_radius")
    k = params.get("k_effective") or (params["wheel_base"] + params["wheel_track"]) / 2.0
    return {
        "lf": (vx - vy - k * wz) / r,
        "lb": (vx + vy - k * wz) / r,
        "rf": (vx + vy + k * wz) / r,
        "rb": (vx - vy + k * wz) / r,
    }


def body_cmd(d, params):
    """把 /cmd_vel 转到本体系（mode=1 时指令是 odom 系）。"""
    vx = d["cmd_vx"].copy()
    vy = d["cmd_vy"].copy()
    if int(params.get("mode", 0)) == 1:
        yaw = d["odom_yaw"]
        bx = vx * np.cos(yaw) + vy * np.sin(yaw)
        by = -vx * np.sin(yaw) + vy * np.cos(yaw)
        return bx, by
    return vx, vy


def gt_base_velocity(d):
    yaw = d["gt_yaw"]
    c, s = np.cos(yaw), np.sin(yaw)
    return (d["gt_wx"] * c + d["gt_wy"] * s,
            -d["gt_wx"] * s + d["gt_wy"] * c)


def fresh(d, w, thresh=0.01):
    # gazebo_ros_control 传给 controller 的 update_time 比 rospy 的 /clock 略超前
    # （实测 ~23ms），所以用 odom_stamp 的中位偏移把两边对齐，再判断 PID 状态是否新鲜。
    off = d.get("_stamp_offset", 0.0)
    age = (d["t_sim"] + off) - d["pid_%s_stamp" % w]
    return (age >= -2e-3) & (age < thresh)


def longest_true_run(mask):
    if not mask.any():
        return None
    idx = np.flatnonzero(mask)
    splits = np.flatnonzero(np.diff(idx) > 1)
    starts = np.r_[0, splits + 1]
    ends = np.r_[splits, len(idx) - 1]
    lens = idx[ends] - idx[starts] + 1
    k = int(np.argmax(lens))
    return int(idx[starts[k]]), int(idx[ends[k]])


def norm_angle(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def step_metrics(t, x, v, t0, t1):
    """阶跃响应指标：x 为响应量，v 为目标值。"""
    m = (t >= t0) & (t <= t1)
    tt, xx = t[m], x[m]
    if len(tt) < 10 or abs(v) < 1e-9:
        return {}
    s = 1.0 if v >= 0 else -1.0
    v = abs(v)
    # 用绝对值算上升时间（负阶跃同样处理）
    ax = np.abs(xx)
    i10 = np.argmax(ax >= 0.1 * v) if np.any(ax >= 0.1 * v) else None
    i90 = np.argmax(ax >= 0.9 * v) if np.any(ax >= 0.9 * v) else None
    rise = float(tt[i90] - tt[i10]) if (i10 is not None and i90 is not None and i90 > i10) else float("nan")
    imax = int(np.argmax(ax))
    peak = float(ax[imax])
    overshoot = float(peak / v - 1.0)
    band = 0.05 * v
    outside = np.flatnonzero(np.abs(ax - v) > band)
    settle = float(tt[outside[-1]] - tt[0]) if len(outside) else 0.0
    # 10%-90% 区间线性拟合斜率（只取单调上升段）
    slope = float("nan")
    if i10 is not None and i90 is not None and i90 > i10:
        seg = slice(i10, i90 + 1)
        if tt[seg][-1] > tt[seg][0]:
            slope = float(np.polyfit(tt[seg], ax[seg], 1)[0])
    ss = tt >= tt[0] + max(1.0, 0.5 * (tt[-1] - tt[0]))
    ss_mean = float(np.mean(xx[ss])) if ss.any() else float("nan")
    ss_std = float(np.std(xx[ss])) if ss.any() else float("nan")
    return {
        "target": float(s * v), "rise_time": rise, "overshoot": overshoot,
        "settle_time": settle, "peak": float(s * peak),
        "slope_10_90": slope, "ss_mean": ss_mean, "ss_std": ss_std,
        "ss_err": float(ss_mean - s * v),
        "ss_err_rel": float((ss_mean - s * v) / v),
    }



def freeze_runs(d, min_dur=0.3):
    """找 odom 位姿完全不变的时间段（闩锁生效的证据）。"""
    same = np.r_[False, (np.diff(d["odom_x"]) == 0) & (np.diff(d["odom_y"]) == 0)
                 & (np.diff(d["odom_yaw"]) == 0)]
    idx = np.flatnonzero(same)
    if len(idx) == 0:
        return []
    splits = np.flatnonzero(np.diff(idx) > 1)
    starts = np.r_[0, splits + 1]
    ends = np.r_[splits, len(idx) - 1]
    out = []
    for a, b in zip(starts, ends):
        i0, i1 = idx[a], idx[b]
        dur = float(d["t_sim"][i1] - d["t_sim"][i0])
        if dur >= min_dur:
            out.append({"start": float(d["t_sim"][i0]), "end": float(d["t_sim"][i1]),
                        "duration": dur,
                        "gt_drift_dist": float(math.hypot(d["gt_x"][i1] - d["gt_x"][i0],
                                                          d["gt_y"][i1] - d["gt_y"][i0])),
                        "gt_drift_yaw_deg": float(math.degrees(
                            norm_angle(d["gt_yaw"][i1] - d["gt_yaw"][i0])))})
    return out


# --------------------------------------------------------------------------
# 通用指标
# --------------------------------------------------------------------------
def base_metrics(case, d, params):
    meta = d["meta"]
    t = d["t_sim"]
    sim_dur = meta.get("sim_duration", float(t[-1]))
    m = {"case": case, "scenario": meta.get("scenario"),
         "description": meta.get("scenario_desc", ""),
         "sim_duration": float(sim_dur),
         "wall_duration": float(meta.get("wall_duration", 0)),
         "real_time_factor": float(meta.get("real_time_factor", 0)),
         "rows": int(meta.get("rows", len(t))),
         "gzserver_cpu_cores_avg": meta.get("gzserver_cpu_cores_avg"),
         "params": {k: params.get(k) for k in
                    ("mode", "wheel_radius", "wheel_radius_effective", "k_effective",
                     "effort_limit", "chassis_line_accel_limit",
                     "chassis_angular_accel_limit", "low_pass_filter_fc",
                     "pid_rest_enter_threshold", "pid_rest_exit_threshold",
                     "pid_rest_debounce", "pid_rest_rot_enter_threshold",
                     "odom_rest_enter_threshold", "odom_rest_exit_threshold",
                     "odom_rest_debounce")},
         "spawn_z": meta.get("spawn_z")}

    rates = {}
    for k, n in meta.get("msg_counts", {}).items():
        rates[k] = round(n / sim_dur, 2) if sim_dur > 0 else None
    m["msg_rates_hz"] = rates
    m["msg_counts"] = meta.get("msg_counts", {})

    # update_time 与 /clock 的固定偏移（用于判断 PID state 是否新鲜）
    off = d["odom_stamp"] - d["t_sim"]
    off = off[np.isfinite(off)]
    d["_stamp_offset"] = float(np.median(off)) if len(off) else 0.0
    m["stamp_offset_median"] = d["_stamp_offset"]

    # TF 与 odom 的一致性
    m["tf_odom_pos_diff_max"] = float(np.nanmax(np.hypot(d["tf_x"] - d["odom_x"],
                                                         d["tf_y"] - d["odom_y"])))
    m["tf_odom_yaw_diff_max"] = float(np.nanmax(np.abs(norm_angle(d["tf_yaw"] - d["odom_yaw"]))))
    m["tf_stamp_odom_stamp_diff_max"] = float(np.nanmax(np.abs(d["tf_stamp"] - d["odom_stamp"])))

    # NaN
    m["nan_cells"] = int(np.isnan(np.column_stack(
        [d[k] for k in ("odom_x", "odom_vx", "gt_x", "w_lf")])).sum())

    # GT 与本体系速度
    gtbx, gtby = gt_base_velocity(d)
    body_vx, body_vy = body_cmd(d, params)

    # PID 活跃度（用时间戳新鲜度判断，而不是数值）
    pid_fresh_any = np.zeros_like(t, dtype=bool)
    for w in WHEELS:
        pid_fresh_any |= fresh(d, w)
    m["pid_fresh_fraction"] = float(np.mean(pid_fresh_any))
    # PID state 与 /odom 同为 1kHz：两者消息数之比 ≈ PID 真正在计算的 update 占比
    odom_n = meta.get("msg_counts", {}).get("odom", 0)
    pid_n = meta.get("msg_counts", {}).get("pid_lf", 0)
    m["pid_active_update_fraction"] = float(pid_n / odom_n) if odom_n else None
    m["pid_active_seconds_est"] = float(pid_n / 1000.0)

    m["_arrays"] = (gtbx, gtby, body_vx, body_vy)
    return m


def static_metrics(case, d, m):
    t = d["t_sim"]
    same = (np.diff(d["odom_x"]) == 0) & (np.diff(d["odom_y"]) == 0) & \
           (np.diff(d["odom_yaw"]) == 0)
    same = np.r_[False, same]
    run = longest_true_run(same)
    freeze = {}
    if run is not None:
        i0, i1 = run
        freeze = {"start": float(t[i0]), "end": float(t[i1]),
                  "duration": float(t[i1] - t[i0])}
        j0, j1 = i0, -1
        gx = d["gt_x"][j0] - d["gt_x"][j0]
        drift_x = float(d["gt_x"][j1] - d["gt_x"][j0])
        drift_y = float(d["gt_y"][j1] - d["gt_y"][j0])
        drift_yaw = float(norm_angle(d["gt_yaw"][j1] - d["gt_yaw"][j0]))
        freeze.update({"gt_drift_x": drift_x, "gt_drift_y": drift_y,
                       "gt_drift_dist": float(math.hypot(drift_x, drift_y)),
                       "gt_drift_yaw_deg": float(math.degrees(drift_yaw)),
                       "odom_pose": [float(d["odom_x"][i0]), float(d["odom_y"][i0]),
                                     float(d["odom_yaw"][i0])],
                       "gt_pose_at_freeze": [float(d["gt_x"][i0]), float(d["gt_y"][i0]),
                                             float(d["gt_yaw"][i0])]})
        wsum = np.abs(d["w_lf"]) + np.abs(d["w_lb"]) + np.abs(d["w_rf"]) + np.abs(d["w_rb"])
        freeze["wheel_sum_after_freeze_max"] = float(np.max(wsum[i0:]))
        freeze["wheel_sum_after_freeze_mean"] = float(np.mean(wsum[i0:]))
        fresh_any = np.zeros_like(t, dtype=bool)
        for w in WHEELS:
            fresh_any |= fresh(d, w)
        freeze["pid_fresh_fraction_after_freeze"] = float(np.mean(fresh_any[i0:]))
        # 落地瞬态
        k2 = np.searchsorted(t, 2.0)
        freeze["startup_wheel_sum_max_0_2s"] = float(np.max(wsum[:k2])) if k2 > 0 else None
    m["static"] = freeze

    # 启动阶段 odom 与 GT 的偏差（1s 时）
    for tt in (1.0, 2.0):
        k = np.searchsorted(t, tt)
        if 0 < k < len(t):
            m["odom_gt_offset_at_%.0fs" % tt] = {
                "dx": float(d["odom_x"][k] - d["gt_x"][k]),
                "dy": float(d["odom_y"][k] - d["gt_y"][k]),
                "dyaw_deg": float(math.degrees(norm_angle(d["odom_yaw"][k] - d["gt_yaw"][k]))),
                "dist": float(math.hypot(d["odom_x"][k] - d["gt_x"][k],
                                         d["odom_y"][k] - d["gt_y"][k]))}
    return m


def phase_stats(case, d, m):
    params = m["params"]
    t = d["t_sim"]
    gtbx, gtby, body_vx, body_vy = m["_arrays"]
    stats = []
    for name in phase_bounds(d["meta"]):
        ph = next(p for p in d["meta"]["phases"] if p["name"] == name)
        if all(abs(float(ph.get(k, 0))) < 1e-9 for k in ("vx", "vy", "wz")):
            continue
        mm = sel(d, name)
        if mm.sum() < 10:
            continue
        cmd = np.array([float(ph.get("vx", 0)), float(ph.get("vy", 0)), float(ph.get("wz", 0))])
        st = {"phase": name, "t0": float(phase_bounds(d["meta"])[name][0]),
              "cmd": cmd.tolist()}
        st["odom_mean"] = [float(np.mean(d["odom_vx"][mm])),
                            float(np.mean(d["odom_vy"][mm])),
                            float(np.mean(d["odom_wz"][mm]))]
        st["odom_std"] = [float(np.std(d["odom_vx"][mm])),
                           float(np.std(d["odom_vy"][mm])),
                           float(np.std(d["odom_wz"][mm]))]
        st["gt_mean"] = [float(np.mean(gtbx[mm])), float(np.mean(gtby[mm])),
                         float(np.mean(d["gt_wz"][mm]))]
        st["cmd_body_mean"] = [float(np.mean(body_vx[mm])), float(np.mean(body_vy[mm])),
                               float(np.mean(d["cmd_wz"][mm]))]
        # 轮速与目标
        tgt = ik(params, body_vx[mm], body_vy[mm], d["cmd_wz"][mm])
        wheel = {}
        wsum = 0.0
        for w in WHEELS:
            wt = tgt["lf" if w == "lf" else w]
            meas = float(np.mean(d["w_%s" % w][mm]))
            tgtm = float(np.mean(wt))
            wheel[w] = {"meas": meas, "target": tgtm,
                        "err": meas - tgtm,
                        "err_rel": (meas - tgtm) / tgtm if abs(tgtm) > 1e-6 else None}
            wsum += abs(meas)
        st["wheels"] = wheel
        st["wheel_sum_mean"] = wsum
        # 新鲜 PID
        fr = np.zeros_like(t, dtype=bool)
        outs, errs, ierrs = [], [], []
        for w in WHEELS:
            f = fresh(d, w) & mm
            fr |= f
            outs.append(np.abs(d["pid_%s_out" % w][f]))
            errs.append(np.abs(d["pid_%s_err" % w][f]))
            ierrs.append(np.abs(d["pid_%s_ierr" % w][f]))
        st["pid_fresh_frac"] = float(np.mean(fr[mm]))
        allout = np.concatenate(outs) if outs else np.array([np.nan])
        st["pid_out_abs_max"] = float(np.nanmax(allout)) if len(allout) else None
        st["pid_err_abs_mean"] = float(np.nanmean(np.concatenate(errs))) if errs else None
        st["pid_ierr_abs_max"] = float(np.nanmax(np.concatenate(ierrs))) if ierrs else None
        st["effort_clamped_frac"] = float(np.mean(allout >= float(params.get("effort_limit", 5.0)) - 1e-6)) if len(allout) else 0.0
        # 整个 phase（含阶跃瞬间）的 PID 原始输出，用于判断控制器是否在 5 N·m 处饱和
        b0, b1 = phase_bounds(d["meta"])[name]
        fall = (t >= b0) & (t <= b1)
        outs_all = []
        for w in WHEELS:
            f = fresh(d, w) & fall
            if f.any():
                outs_all.append(np.abs(d["pid_%s_out" % w][f]))
        if outs_all:
            oa = np.concatenate(outs_all)
            st["pid_out_abs_max_full"] = float(np.nanmax(oa))
            st["effort_clamped_frac_full"] = float(np.mean(
                oa >= float(params.get("effort_limit", 5.0)) - 1e-6))
        else:
            st["pid_out_abs_max_full"] = None
            st["effort_clamped_frac_full"] = 0.0
        # 阶跃指标
        if name in ("vx_pos", "vx_neg"):
            st["step"] = step_metrics(t, d["odom_vx"], cmd[0], *phase_bounds(d["meta"])[name])
        elif name in ("vy_pos", "vy_neg"):
            st["step"] = step_metrics(t, d["odom_vy"], cmd[1], *phase_bounds(d["meta"])[name])
        elif name in ("wz_pos", "wz_neg"):
            st["step"] = step_metrics(t, d["odom_wz"], cmd[2], *phase_bounds(d["meta"])[name])
        # 交叉耦合
        # phase 末尾 0.35s 的均值（对 3s 短相位更公平，能看到稳态/饱和后的终值）
        e0 = max(b0, b1 - 0.35)
        em = (t >= e0) & (t <= b1)
        if em.sum() > 3:
            st["odom_end"] = [float(np.mean(d["odom_vx"][em])),
                              float(np.mean(d["odom_vy"][em])),
                              float(np.mean(d["odom_wz"][em]))]
            st["gt_end"] = [float(np.mean(gtbx[em])), float(np.mean(gtby[em])),
                            float(np.mean(d["gt_wz"][em]))]
        st["cross_coupling"] = {
            "odom_vy_abs_mean": float(np.mean(np.abs(d["odom_vy"][mm]))),
            "odom_vx_abs_mean": float(np.mean(np.abs(d["odom_vx"][mm]))),
            "odom_wz_abs_mean": float(np.mean(np.abs(d["odom_wz"][mm]))),
        }
        stats.append(st)
    m["phase_stats"] = stats
    return m


def trajectory_metrics(case, d, m, ref_t, motion_t):
    t = d["t_sim"]
    i_ref = int(np.searchsorted(t, ref_t))
    i_end = len(t) - 1
    odom = np.array([d["odom_x"] - d["odom_x"][i_ref],
                     d["odom_y"] - d["odom_y"][i_ref]])
    gt = np.array([d["gt_x"] - d["gt_x"][i_ref],
                   d["gt_y"] - d["gt_y"][i_ref]])
    m["trajectory"] = {
        "ref_time": float(t[i_ref]),
        "odom_end": odom[:, -1].tolist(),
        "gt_end": gt[:, -1].tolist(),
        "end_pos_err": float(np.linalg.norm(gt[:, -1] - odom[:, -1])),
        "odom_yaw_end": float(norm_angle(d["odom_yaw"][i_end] - d["odom_yaw"][i_ref])),
        "gt_yaw_end": float(norm_angle(d["gt_yaw"][i_end] - d["gt_yaw"][i_ref])),
        "yaw_err_deg": float(math.degrees(norm_angle(
            d["odom_yaw"][i_end] - d["gt_yaw"][i_end] -
            (d["odom_yaw"][i_ref] - d["gt_yaw"][i_ref])))),
        "gt_path_len": float(np.sum(np.hypot(np.diff(d["gt_x"][i_ref:]),
                                             np.diff(d["gt_y"][i_ref:])))),
        "odom_path_len": float(np.sum(np.hypot(np.diff(d["odom_x"][i_ref:]),
                                              np.diff(d["odom_y"][i_ref:])))),
    }
    return m


def yaw_scale_metrics(d, m):
    """纯自转阶段的 odom/GT 偏航比例（检验 k_effective 标定）。"""
    out = {}
    for name in ("wz_pos", "wz_neg", "rot_to_90", "rot_to_180", "sq1_rot", "sq2_rot", "sq3_rot", "sq4_rot", "arc"):
        if name not in phase_bounds(d["meta"]):
            continue
        mm = sel(d, name, t_skip=0.4, t_tail=0.2)
        if mm.sum() < 10:
            continue
        cmd = float(np.mean(d["cmd_wz"][mm]))
        o = float(np.mean(d["odom_wz"][mm]))
        g = float(np.mean(d["gt_wz"][mm]))
        out[name] = {"cmd": cmd, "odom": o, "gt": g,
                     "odom_over_cmd": o / cmd if abs(cmd) > 1e-9 else None,
                     "gt_over_cmd": g / cmd if abs(cmd) > 1e-9 else None,
                     "odom_over_gt": o / g if abs(g) > 1e-9 else None}
    m["yaw_scale"] = out
    return m


# --------------------------------------------------------------------------
# 专项分析
# --------------------------------------------------------------------------
def analyze_static(case, d, m):
    static_metrics(case, d, m)
    # 静止用例的 PID 只在启动段连续计算，用首/末 PID state 时间戳估计时长
    sf = d["meta"].get("stamp_first", {}).get("pid_lf")
    sl = d["meta"].get("stamp_last", {}).get("pid_lf")
    if sf is not None and sl is not None:
        m["pid_active_span_s"] = float(sl - sf)
        m["pid_active_span_fraction"] = float((sl - sf) / m["sim_duration"])
    # 全段漂移（前 5s 之后）
    t = d["t_sim"]
    i5 = np.searchsorted(t, 5.0)
    if i5 < len(t) - 10:
        dx = float(d["gt_x"][-1] - d["gt_x"][i5])
        dy = float(d["gt_y"][-1] - d["gt_y"][i5])
        m["gt_drift_5s_to_end"] = {
            "x": dx, "y": dy, "dist": float(math.hypot(dx, dy)),
            "yaw_deg": float(math.degrees(norm_angle(d["gt_yaw"][-1] - d["gt_yaw"][i5])))}
    return m


def analyze_steps(case, d, m):
    phase_stats(case, d, m)
    yaw_scale_metrics(d, m)
    m["freeze_runs"] = freeze_runs(d, 0.5)
    t = d["t_sim"]
    tail = t > t[-1] - 2.0
    wsum = (np.abs(d["w_lf"][tail]) + np.abs(d["w_lb"][tail]) +
            np.abs(d["w_rf"][tail]) + np.abs(d["w_rb"][tail]))
    m["final_rest"] = {
        "odom_pose_frozen": bool(np.all(np.diff(d["odom_x"][tail]) == 0)),
        "wheel_sum_mean": float(np.mean(wsum)),
        "odom_speed_mean": float(np.mean(np.hypot(d["odom_vx"][tail], d["odom_vy"][tail]))),
    }
    first = next(p for p in d["meta"]["phases"] if p["name"] == "vx_pos")
    ref_t = phase_bounds(d["meta"])["vx_pos"][0] - 0.5
    trajectory_metrics(case, d, m, ref_t, ref_t + 1.0)
    return m


def analyze_sweep(case, d, m):
    phase_stats(case, d, m)
    return m


def _pose_at(d, t):
    i = int(np.searchsorted(d["t_sim"], t))
    i = min(max(i, 0), len(d["t_sim"]) - 1)
    return np.array([d["odom_x"][i], d["odom_y"][i], d["odom_yaw"][i]]), \
           np.array([d["gt_x"][i], d["gt_y"][i], d["gt_yaw"][i]])


def analyze_square(case, d, m):
    b = phase_bounds(d["meta"])
    ref_t = b["sq1_fwd"][0]
    # 起始点在 settle 结束
    o0, g0 = _pose_at(d, ref_t - 0.01)
    corners_o, corners_g = [], []
    yaws_o, yaws_g = [], []
    for n in range(1, 5):
        te = b["sq%d_rest2" % n][1] - 0.1
        o, g = _pose_at(d, te)
        corners_o.append(o)
        corners_g.append(g)
        yaws_o.append(o[2])
        yaws_g.append(g[2])
    # 边长与夹角
    def sides(cs):
        out = []
        prev = np.r_[0.0, 0.0]
        for c in cs:
            dv = c[:2] - prev
            out.append({"vec": dv.tolist(), "len": float(np.linalg.norm(dv)),
                        "heading_deg": float(math.degrees(math.atan2(dv[1], dv[0])))})
            prev = c[:2]
        return out
    sides_o, sides_g = sides(corners_o), sides(corners_g)
    ang_g = []
    for i in range(1, 4):
        a1 = sides_g[i - 1]["heading_deg"]
        a2 = sides_g[i]["heading_deg"]
        ang_g.append(float((a2 - a1 + 540) % 360 - 180))
    m["square"] = {
        "ref_pose_odom": o0.tolist(), "ref_pose_gt": g0.tolist(),
        "corners_odom": [c.tolist() for c in corners_o],
        "corners_gt": [c.tolist() for c in corners_g],
        "sides_odom": sides_o, "sides_gt": sides_g,
        "corner_angles_deg_gt": ang_g,
        "closure_err_gt": float(np.linalg.norm(corners_g[-1][:2] - g0[:2])),
        "closure_err_odom": float(np.linalg.norm(corners_o[-1][:2] - o0[:2])),
        "yaw_total_gt_deg": float(math.degrees(norm_angle(yaws_g[-1] - g0[2]))),
        "yaw_total_odom_deg": float(math.degrees(norm_angle(yaws_o[-1] - o0[2]))),
        "odom_gt_end_pos_err": float(np.linalg.norm(corners_g[-1][:2] - corners_o[-1][:2])),
        "odom_gt_end_yaw_err_deg": float(math.degrees(norm_angle(corners_o[-1][2] - corners_g[-1][2]))),
    }
    yaw_scale_metrics(d, m)
    return m


def analyze_circle(case, d, m):
    mm = ph_mask(d, "circle")
    x = d["gt_x"][mm]
    y = d["gt_y"][mm]
    # Kasa 圆拟合
    A = np.c_[2 * x, 2 * y, np.ones(len(x))]
    bb = x ** 2 + y ** 2
    sol, *_ = np.linalg.lstsq(A, bb, rcond=None)
    cx, cy = sol[0], sol[1]
    r = math.sqrt(sol[2] + cx ** 2 + cy ** 2)
    # 起始朝向与圆心方向的偏差（应从圆心看是切线）
    b = phase_bounds(d["meta"])["circle"]
    o0, g0 = _pose_at(d, b[0])
    o1, g1 = _pose_at(d, b[1] - 0.05)
    m["circle"] = {
        "fit_center_gt": [float(cx), float(cy)], "fit_radius_gt": float(r),
        "expected_radius": 0.6,
        "radius_err": float(r - 0.6),
        "yaw_total_gt_deg": float(math.degrees(norm_angle(g1[2] - g0[2]))),
        "yaw_total_odom_deg": float(math.degrees(norm_angle(o1[2] - o0[2]))),
        "closure_err_gt": float(np.linalg.norm(g1[:2] - g0[:2])),
        "closure_err_odom": float(np.linalg.norm(o1[:2] - o0[:2])),
        "odom_gt_end_pos_err": float(np.linalg.norm(o1[:2] - g1[:2])),
        "odom_gt_end_yaw_err_deg": float(math.degrees(norm_angle(o1[2] - g1[2]))),
        "mean_speed_gt": float(np.mean(np.hypot(d["gt_wx"][mm], d["gt_wy"][mm]))),
        "mean_wz_gt": float(np.mean(d["gt_wz"][mm])),
        "mean_wz_odom": float(np.mean(d["odom_wz"][mm])),
    }
    yaw_scale_metrics(d, m)
    c = m["circle"]
    m.setdefault("yaw_scale", {})["circle"] = {
        "cmd": 0.5, "odom": c["mean_wz_odom"], "gt": c["mean_wz_gt"],
        "odom_over_cmd": c["mean_wz_odom"] / 0.5,
        "gt_over_cmd": c["mean_wz_gt"] / 0.5,
        "odom_over_gt": c["mean_wz_odom"] / c["mean_wz_gt"],
    }
    return m


def analyze_mode1(case, d, m):
    b = phase_bounds(d["meta"])
    # mode=1 下 cmd 是 odom(世界)系速度：+x 永远指向 odom +x，与当前 yaw 无关；
    # 控制器应把 odom 速度用 tf 旋到本体系，所以本体系实测速度会随 yaw 改变。
    exp = {"world_vx_at90": 0.0, "world_vy_at90": 90.0,
           "world_vx_at180": 0.0, "world_vy_at180": 90.0}
    out = {}
    for name, deg in exp.items():
        if name not in b:
            continue
        t0, t1 = b[name]
        i0 = np.searchsorted(d["t_sim"], t0 + 0.5)
        i1 = np.searchsorted(d["t_sim"], t1 - 0.05)
        dg = np.array([d["gt_x"][i1] - d["gt_x"][i0], d["gt_y"][i1] - d["gt_y"][i0]])
        do = np.array([d["odom_x"][i1] - d["odom_x"][i0], d["odom_y"][i1] - d["odom_y"][i0]])
        ang_g = math.degrees(math.atan2(dg[1], dg[0]))
        ang_o = math.degrees(math.atan2(do[1], do[0]))
        # tf 变换验证：odom 系 cmd 旋到本体系后，实测本体系速度应等于 R(-yaw)*cmd
        yaw0 = float(d["gt_yaw"][i0])
        cx, cy = float(d["cmd_vx"][i0]), float(d["cmd_vy"][i0])
        n = max(1, i1 - i0)
        mvx = float(np.mean(d["odom_vx"][i0:i1 + 1]))
        mvy = float(np.mean(d["odom_vy"][i0:i1 + 1]))
        sb = math.sin(-yaw0); cb = math.cos(-yaw0)
        ex, ey = cb * cx - sb * cy, sb * cx + cb * cy
        eb_ang = math.degrees(math.atan2(ey, ex))
        mb_ang = math.degrees(math.atan2(mvy, mvx))
        out[name] = {
            "expected_dir_deg": deg,
            "gt_disp": dg.tolist(), "odom_disp": do.tolist(),
            "gt_dir_deg": ang_g if np.linalg.norm(dg) > 1e-4 else None,
            "odom_dir_deg": ang_o if np.linalg.norm(do) > 1e-4 else None,
            "gt_dir_err_deg": float((ang_g - deg + 540) % 360 - 180) if np.linalg.norm(dg) > 1e-4 else None,
            "odom_dir_err_deg": float((ang_o - deg + 540) % 360 - 180) if np.linalg.norm(do) > 1e-4 else None,
            "yaw_start_deg": float(math.degrees(yaw0)),
            "cmd_odom": [cx, cy],
            "expected_body": [ex, ey],
            "mean_odom_body": [mvx, mvy],
            "body_dir_err_deg": float((mb_ang - eb_ang + 540) % 360 - 180),
            "body_speed_ratio": float(math.hypot(mvx, mvy) / max(1e-9, math.hypot(ex, ey))),
        }
    m["mode1"] = out
    yaw_scale_metrics(d, m)
    phase_stats(case, d, m)
    # 世界系 vx / vy 指令下本体系应有的轮速构成，仅记录 cmd 与 odom 的比值
    ratios = {}
    for name in out:
        mm = sel(d, name)
        ratios[name] = {"cmd": [float(np.mean(d["cmd_vx"][mm])), float(np.mean(d["cmd_vy"][mm]))],
                        "odom": [float(np.mean(d["odom_vx"][mm])), float(np.mean(d["odom_vy"][mm]))]}
    m["mode1_twist"] = ratios
    return m



def analyze_mode1_arc(case, d, m):
    """mode=1 边走边转：cmd 是 odom 系 +x，yaw 持续变化，检验 tf 变换是否仍保持世界 +x。"""
    b = phase_bounds(d["meta"])["arc"]
    t = d["t_sim"]
    i0 = np.searchsorted(t, b[0] + 1.0)
    i1 = np.searchsorted(t, b[1] - 0.1)
    yaw = d["odom_yaw"]
    c, s = np.cos(yaw), np.sin(yaw)
    # odom 本体系速度旋回 odom 世界系
    wx = c * d["odom_vx"] - s * d["odom_vy"]
    wy = s * d["odom_vx"] + c * d["odom_vy"]
    # 期望本体系速度 = R(-yaw)*cmd，cmd=(0.3,0)
    ex = c[i0:i1] * 0.3
    ey = -s[i0:i1] * 0.3
    mb_ang = np.degrees(np.arctan2(d["odom_vy"][i0:i1], d["odom_vx"][i0:i1]))
    eb_ang = np.degrees(np.arctan2(ey, ex))
    # GT 世界速度方向
    gt_ang = np.degrees(np.arctan2(d["gt_wy"][i0:i1], d["gt_wx"][i0:i1]))
    od_ang = np.degrees(np.arctan2(wy[i0:i1], wx[i0:i1]))
    dg = np.array([d["gt_x"][i1] - d["gt_x"][i0], d["gt_y"][i1] - d["gt_y"][i0]])
    do = np.array([d["odom_x"][i1] - d["odom_x"][i0], d["odom_y"][i1] - d["odom_y"][i0]])
    # 整个 arc 相位（不是 1s 窗口）的偏航变化，便于与指令 0.5*8-0.0625 rad 对比
    iy0 = np.searchsorted(t, b[0] + 0.02)
    iy1 = np.searchsorted(t, b[1] - 0.02)
    gt_un = np.unwrap(d["gt_yaw"])
    odom_un = np.unwrap(d["odom_yaw"])
    tail = t > t[-1] - 1.5
    wsum = (np.abs(d["w_lf"][tail]) + np.abs(d["w_lb"][tail]) +
            np.abs(d["w_rf"][tail]) + np.abs(d["w_rb"][tail]))
    m["mode1_arc"] = {
        "window": [float(t[i0]), float(t[i1])],
        "cmd_odom": [0.3, 0.0, 0.5],
        "gt_world_dir_deg": float(np.mean(gt_ang)),
        "gt_world_dir_std_deg": float(np.std(gt_ang)),
        "gt_world_dir_err_deg": float((np.mean(gt_ang) - 0.0 + 540) % 360 - 180),
        "odom_world_dir_deg": float(np.mean(od_ang)),
        "odom_world_dir_err_deg": float((np.mean(od_ang) - 0.0 + 540) % 360 - 180),
        "body_dir_err_mean_deg": float(np.mean((mb_ang - eb_ang + 540) % 360 - 180)),
        "gt_disp": dg.tolist(), "odom_disp": do.tolist(),
        "gt_disp_dir_deg": float(math.degrees(math.atan2(dg[1], dg[0]))),
        "odom_disp_dir_deg": float(math.degrees(math.atan2(do[1], do[0]))),
        "gt_speed_mean": float(np.mean(np.hypot(d["gt_wx"][i0:i1], d["gt_wy"][i0:i1]))),
        "gt_yaw_window_deg": float(math.degrees(norm_angle(d["gt_yaw"][i1] - d["gt_yaw"][i0]))),
        "odom_yaw_window_deg": float(math.degrees(norm_angle(d["odom_yaw"][i1] - d["odom_yaw"][i0]))),
        "gt_yaw_phase_deg": float(math.degrees(gt_un[iy1] - gt_un[iy0])),
        "odom_yaw_phase_deg": float(math.degrees(odom_un[iy1] - odom_un[iy0])),
        "gt_yaw_phase_expected_deg": 225.61,
        "final_odom_frozen": bool(np.all(np.diff(d["odom_x"][tail]) == 0)),
        "final_wheel_sum_mean": float(np.mean(wsum)),
    }
    yaw_scale_metrics(d, m)
    phase_stats(case, d, m)
    return m



def analyze_timeout(case, d, m):
    b = phase_bounds(d["meta"])
    t0, t1 = b["single_cmd_then_silence"]
    i0 = np.searchsorted(d["t_sim"], t0 + 1.0)
    i1 = np.searchsorted(d["t_sim"], t1 - 0.01)
    dg = math.hypot(d["gt_x"][i1] - d["gt_x"][i0], d["gt_y"][i1] - d["gt_y"][i0])
    mm = (d["t_sim"] > t1 - 3.0) & (d["t_sim"] < t1)
    m["timeout"] = {
        "cmd_sent": [float(d["cmd_vx"][i0]), float(d["cmd_vy"][i0]), float(d["cmd_wz"][i0])],
        "odom_after_1s_mean": [float(np.mean(d["odom_vx"][i0:i1])),
                               float(np.mean(d["odom_vy"][i0:i1])),
                               float(np.mean(d["odom_wz"][i0:i1]))],
        "gt_dist_1s_to_end": float(dg),
        "gt_dist_last3s": float(math.hypot(d["gt_x"][-1] - d["gt_x"][np.searchsorted(d["t_sim"], t1)],
                                          d["gt_y"][-1] - d["gt_y"][np.searchsorted(d["t_sim"], t1)])),
        "odom_speed_last3s": float(np.mean(np.hypot(d["odom_vx"][mm], d["odom_vy"][mm]))),
        "has_watchdog": bool(np.mean(np.hypot(d["odom_vx"][mm], d["odom_vy"][mm])) < 0.02),
        "gt_dist_while_silent": float(dg),
    }
    return m


def analyze_stress(case, d, m):
    phase_stats(case, d, m)
    t = d["t_sim"]
    mm = t < (phase_bounds(d["meta"])["final_stop"][0] - 0.2)
    maxw = 0.0
    for w in WHEELS:
        maxw = max(maxw, float(np.nanmax(np.abs(d["w_%s" % w][mm]))))
    maxout = 0.0
    ii = 0
    for w in WHEELS:
        f = fresh(d, w)
        if f.any():
            maxout = max(maxout, float(np.nanmax(np.abs(d["pid_%s_out" % w][f]))))
    m["stress"] = {
        "max_odom_speed": float(np.nanmax(np.hypot(d["odom_vx"], d["odom_vy"]))),
        "max_odom_wz": float(np.nanmax(np.abs(d["odom_wz"]))),
        "max_wheel_speed": maxw,
        "max_pid_out_abs": maxout,
        "effort_limit": float(m["params"].get("effort_limit", 5.0)),
        "effort_clamped": bool(maxout >= float(m["params"].get("effort_limit", 5.0)) - 1e-6),
        "nan_cells": m["nan_cells"],
    }
    # 结束恢复
    tail = t > t[-1] - 2.0
    m["stress"]["recovered_wheel_sum"] = float(np.mean(
        np.abs(d["w_lf"][tail]) + np.abs(d["w_lb"][tail]) +
        np.abs(d["w_rf"][tail]) + np.abs(d["w_rb"][tail])))
    return m


# --------------------------------------------------------------------------
# 画图
# --------------------------------------------------------------------------
def phase_lines(ax, meta, t_end):
    for name, (a, b) in phase_bounds(meta).items():
        if a > 0 and a < t_end:
            ax.axvline(a, color="0.7", lw=0.5, zorder=0)


def plot_case(case, d, m, outdir):
    meta = d["meta"]
    t = d["t_sim"]
    gtbx, gtby, body_vx, body_vy = m["_arrays"]
    params = m["params"]

    # ---- 轨迹 ----
    fig, ax = plt.subplots(figsize=(5.2, 4.6))
    ax.plot(d["gt_x"], d["gt_y"], color="#d95f02", lw=1.6, label="Gazebo ground truth")
    ax.plot(d["odom_x"], d["odom_y"], color="#1f77b4", lw=1.0, ls="--", label="odometry")
    ax.plot(d["gt_x"][0], d["gt_y"][0], "ko", ms=4, label="start")
    ax.plot(d["gt_x"][-1], d["gt_y"][-1], "k^", ms=6, label="end (GT)")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_title("Trajectory: %s" % case)
    ax.axis("equal"); ax.legend(loc="best", fontsize=8)
    fig.savefig(os.path.join(outdir, "trajectory.png")); plt.close(fig)

    # ---- cmd / odom / GT twist ----
    fig, axs = plt.subplots(3, 1, figsize=(8.2, 6.4), sharex=True)
    lab = [("vx", "odom_vx", gtbx, body_vx, "cmd_vx"),
           ("vy", "odom_vy", gtby, body_vy, "cmd_vy"),
           ("wz", "odom_wz", d["gt_wz"], d["cmd_wz"], "cmd_wz")]
    for ax, (nm, ok, gk, ck, ck_name) in zip(axs, lab):
        ax.plot(t, d[ck_name], color="k", lw=1.0, ls=":", label="cmd (body)")
        ax.plot(t, d[ok], color="#1f77b4", lw=1.0, label="odom")
        ax.plot(t, gk, color="#d95f02", lw=0.8, alpha=0.8, label="GT (body)")
        phase_lines(ax, meta, t[-1])
        ax.set_ylabel(nm); ax.legend(loc="upper right", fontsize=7, ncol=3)
    axs[-1].set_xlabel("sim time [s]")
    fig.suptitle("Twist tracking: %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "twist.png")); plt.close(fig)

    # ---- 轮速 ----
    fig, axs = plt.subplots(4, 1, figsize=(8.2, 7.2), sharex=True)
    tgts = ik(params, body_vx, body_vy, d["cmd_wz"])
    for ax, w in zip(axs, WHEELS):
        ax.plot(t, d["w_%s" % w], color="#1f77b4", lw=0.7, label="measured")
        ax.plot(t, tgts[w], color="k", lw=0.8, ls="--", label="IK(cmd), before accel-limit")
        phase_lines(ax, meta, t[-1])
        ax.set_ylabel("%s [rad/s]" % w)
        ax.legend(loc="upper right", fontsize=7, ncol=2)
    axs[-1].set_xlabel("sim time [s]")
    fig.suptitle("Wheel speed tracking: %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "wheels.png")); plt.close(fig)

    # ---- PID ----
    fig, axs = plt.subplots(4, 1, figsize=(8.2, 7.2), sharex=True)
    for ax, w in zip(axs, WHEELS):
        f = fresh(d, w)
        out = np.where(f, d["pid_%s_out" % w], np.nan)
        err = np.where(f, d["pid_%s_err" % w], np.nan)
        ax.plot(t, out, color="#2ca02c", lw=0.7, label="output [N m]")
        ax.plot(t, err, color="#9467bd", lw=0.6, alpha=0.8, label="error [rad/s]")
        lim = float(params.get("effort_limit", 5.0))
        ax.axhline(lim, color="r", lw=0.6, ls=":"); ax.axhline(-lim, color="r", lw=0.6, ls=":")
        phase_lines(ax, meta, t[-1])
        ax.set_ylabel(w); ax.legend(loc="upper right", fontsize=7, ncol=2)
    axs[-1].set_xlabel("sim time [s]")
    fig.suptitle("PID state (stale samples hidden): %s" % case, y=1.0)
    fig.savefig(os.path.join(outdir, "pid.png")); plt.close(fig)

    # ---- 静态专项 ----
    if "static" in case or case in ("lowspawn_static", "pidzero_static"):
        fig, axs = plt.subplots(3, 1, figsize=(8.2, 6.0), sharex=True)
        axs[0].plot(t, (d["gt_x"] - d["gt_x"][0]) * 1000, label="GT x")
        axs[0].plot(t, (d["odom_x"] - d["odom_x"][0]) * 1000, label="odom x")
        axs[0].set_ylabel("x [mm]"); axs[0].legend(fontsize=8)
        axs[1].plot(t, (d["gt_y"] - d["gt_y"][0]) * 1000, label="GT y")
        axs[1].plot(t, (d["odom_y"] - d["odom_y"][0]) * 1000, label="odom y")
        axs[1].set_ylabel("y [mm]"); axs[1].legend(fontsize=8)
        axs[2].plot(t, np.degrees(norm_angle(d["gt_yaw"] - d["gt_yaw"][0])), label="GT yaw")
        axs[2].plot(t, np.degrees(norm_angle(d["odom_yaw"] - d["odom_yaw"][0])), label="odom yaw")
        axs[2].set_ylabel("yaw [deg]"); axs[2].set_xlabel("sim time [s]"); axs[2].legend(fontsize=8)
        fig.suptitle("Static drift: %s" % case, y=1.0)
        fig.savefig(os.path.join(outdir, "static.png")); plt.close(fig)

    # ---- 阶跃放大图 ----
    if case == "mode0_steps":
        b = phase_bounds(meta)
        fig, axs = plt.subplots(2, 3, figsize=(10, 5.2), sharex=False)
        pairs = [("vx_pos", "odom_vx", 0.3, 0), ("vx_neg", "odom_vx", -0.3, 1),
                 ("vy_pos", "odom_vy", 0.3, 2), ("vy_neg", "odom_vy", -0.3, 3),
                 ("wz_pos", "odom_wz", 0.5, 4), ("wz_neg", "odom_wz", -0.5, 5)]
        for name, key, val, idx in pairs:
            ax = axs.ravel()[idx]
            t0, t1 = b[name]
            mm = (t >= t0 - 0.3) & (t <= t0 + 1.6)
            ax.plot(t[mm] - t0, d[key][mm], color="#1f77b4", label="odom")
            ax.plot(t[mm] - t0, np.full(mm.sum(), val), "k:", lw=0.9, label="target")
            ax.set_title(name, fontsize=9); ax.set_xlabel("t since step [s]")
            ax.legend(fontsize=7)
        fig.suptitle("Step response (mode0_steps)", y=1.0)
        fig.savefig(os.path.join(outdir, "steps.png")); plt.close(fig)

    # ---- 扫频汇总 ----
    if case == "mode0_sweep":
        fig, axs = plt.subplots(1, 3, figsize=(10, 3.4))
        for ax, axis, key in zip(axs, ("vx", "vy", "wz"),
                                 ("odom_vx", "odom_vy", "odom_wz")):
            xs, ys = [], []
            for st in m.get("phase_stats", []):
                if abs(st["cmd"][{"vx": 0, "vy": 1, "wz": 2}[axis]]) > 1e-9:
                    xs.append(st["cmd"][{"vx": 0, "vy": 1, "wz": 2}[axis]])
                    ys.append(st["odom_mean"][{"vx": 0, "vy": 1, "wz": 2}[axis]])
            ax.plot(xs, ys, "o-", label="odom")
            ax.plot([min(xs + [0]), max(xs + [0])], [min(xs + [0]), max(xs + [0])],
                    "k:", lw=0.8, label="ideal")
            ax.set_xlabel("cmd %s" % axis); ax.set_ylabel("measured %s" % axis)
            ax.legend(fontsize=7)
        fig.suptitle("Steady-state sweep (mode0_sweep)", y=1.02)
        fig.savefig(os.path.join(outdir, "sweep.png")); plt.close(fig)

    # ---- mode1 方向 ----
    if case == "mode1_world":
        names = list(m.get("mode1", {}).keys())
        fig, axs = plt.subplots(2, 2, figsize=(7.6, 6.4))
        for ax, name in zip(axs.ravel(), names):
            st = m["mode1"][name]
            dg = st["gt_disp"]; do = st["odom_disp"]; eb = st["expected_body"]
            ax.arrow(0, 0, dg[0], dg[1], color="#d95f02", width=0.012,
                     length_includes_head=True, alpha=0.9, label="GT")
            ax.arrow(0, 0, do[0], do[1], color="#1f77b4", width=0.005,
                     length_includes_head=True, alpha=0.9, label="odom")
            # 期望世界方向
            L = math.hypot(dg[0], dg[1])
            ang = math.radians(st["expected_dir_deg"])
            ax.plot([0, L * math.cos(ang)], [0, L * math.sin(ang)],
                    "k:", lw=1.0, label="expected dir")
            ax.set_title("%s  (yaw=%.1f°, GT err=%.2f°)" % (
                name, st["yaw_start_deg"], st["gt_dir_err_deg"]), fontsize=8)
            ax.set_xlabel("world x [m]"); ax.set_ylabel("world y [m]")
            ax.axis("equal"); ax.legend(fontsize=7)
        fig.suptitle("mode=1: cmd is in odom frame, tf rotates it into base_link", y=1.0)
        fig.savefig(os.path.join(outdir, "mode1.png")); plt.close(fig)

    # ---- mode1 边走边转 ----
    if case == "mode1_arc":
        b = phase_bounds(meta)["arc"]
        mm = (t >= b[0]) & (t <= b[1] + 0.2)
        yaw = d["odom_yaw"]
        wx = np.cos(yaw) * d["odom_vx"] - np.sin(yaw) * d["odom_vy"]
        wy = np.sin(yaw) * d["odom_vx"] + np.cos(yaw) * d["odom_vy"]
        fig, axs = plt.subplots(2, 1, figsize=(8.2, 5.2), sharex=True)
        axs[0].plot(t[mm], d["cmd_vx"][mm], "k:", lw=0.9, label="cmd odom vx")
        axs[0].plot(t[mm], wx[mm], label="odom world vx")
        axs[0].plot(t[mm], d["gt_wx"][mm], label="GT world vx")
        axs[0].plot(t[mm], wy[mm], label="odom world vy")
        axs[0].plot(t[mm], d["gt_wy"][mm], label="GT world vy")
        axs[0].set_ylabel("world velocity [m/s]"); axs[0].legend(fontsize=7, ncol=2)
        axs[1].plot(t[mm], np.degrees(np.unwrap(d["gt_yaw"]))[mm], label="GT yaw (unwrapped)")
        axs[1].plot(t[mm], np.degrees(np.unwrap(d["odom_yaw"]))[mm], label="odom yaw (unwrapped)")
        axs[1].set_ylabel("yaw [deg]"); axs[1].set_xlabel("sim time [s]")
        axs[1].legend(fontsize=7)
        fig.suptitle("mode=1 arc: world +x command while yaw changes", y=1.0)
        fig.savefig(os.path.join(outdir, "arc.png")); plt.close(fig)

    # ---- 饱和振荡放大 ----
    if case == "mode0_stress":
        b = phase_bounds(meta)["diag_fast"]
        mm = (t >= b[0] + 0.2) & (t <= b[1] + 0.5)
        fig, axs = plt.subplots(4, 1, figsize=(8.2, 7.0), sharex=True)
        axs[0].plot(t[mm], d["cmd_vx"][mm], "k:", lw=0.9)
        axs[0].plot(t[mm], d["odom_vx"][mm], label="odom vx")
        axs[0].plot(t[mm], gtbx[mm], label="GT vx")
        axs[0].plot(t[mm], d["cmd_vy"][mm], "k:", lw=0.9)
        axs[0].plot(t[mm], d["odom_vy"][mm], label="odom vy")
        axs[0].plot(t[mm], gtby[mm], label="GT vy")
        axs[0].set_ylabel("m/s"); axs[0].legend(fontsize=7, ncol=2)
        axs[1].plot(t[mm], d["cmd_wz"][mm], "k:", lw=0.9)
        axs[1].plot(t[mm], d["odom_wz"][mm], label="odom wz")
        axs[1].plot(t[mm], d["gt_wz"][mm], label="GT wz")
        axs[1].set_ylabel("rad/s"); axs[1].legend(fontsize=7, ncol=2)
        for ax, w in zip(axs[2:], ("lf", "rb")):
            ax.plot(t[mm], d["w_%s" % w][mm], lw=0.7, label="wheel %s" % w)
            ax.set_ylabel("rad/s"); ax.legend(fontsize=7)
        axs[-1].set_xlabel("sim time [s]")
        fig.suptitle("Saturation limit cycle: diag_fast (rf target 49.9 rad/s, effort clamp 5 N·m)", y=1.0)
        fig.savefig(os.path.join(outdir, "stress.png")); plt.close(fig)

    # ---- 超时专项 ----
    if case == "cmd_timeout":
        b = phase_bounds(meta)["single_cmd_then_silence"]
        fig, axs = plt.subplots(2, 1, figsize=(8.2, 4.8), sharex=True)
        axs[0].plot(t, d["odom_vx"], label="odom vx")
        axs[0].plot(t, d["cmd_vx"], "k:", label="last cmd_vx")
        axs[0].axvline(b[0], color="r", ls="--", lw=0.8)
        axs[0].axvline(b[1], color="r", ls="--", lw=0.8)
        axs[0].set_ylabel("vx [m/s]"); axs[0].legend(fontsize=8)
        axs[1].plot(t, np.hypot(d["gt_x"] - d["gt_x"][0], d["gt_y"] - d["gt_y"][0]),
                    label="GT displacement")
        axs[1].axvline(b[0], color="r", ls="--", lw=0.8)
        axs[1].axvline(b[1], color="r", ls="--", lw=0.8)
        axs[1].set_ylabel("distance [m]"); axs[1].set_xlabel("sim time [s]")
        axs[1].legend(fontsize=8)
        fig.suptitle("cmd_vel watchdog test (single cmd then silence)", y=1.0)
        fig.savefig(os.path.join(outdir, "timeout.png")); plt.close(fig)


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------
def analyze(case):
    d = load_case(case)
    if d is None:
        print("[skip] %s 无数据" % case)
        return None
    params = load_params(case)
    m = base_metrics(case, d, params)

    if "static" in case:
        m = analyze_static(case, d, m)
    elif case == "mode0_steps":
        m = analyze_steps(case, d, m)
    elif case == "mode0_sweep":
        m = analyze_sweep(case, d, m)
    elif case == "mode0_square":
        m = analyze_square(case, d, m)
    elif case == "mode0_circle":
        m = analyze_circle(case, d, m)
    elif case == "mode1_world":
        m = analyze_mode1(case, d, m)
    elif case == "mode1_arc":
        m = analyze_mode1_arc(case, d, m)
    elif case == "cmd_timeout":
        m = analyze_timeout(case, d, m)
    elif case == "mode0_stress":
        m = analyze_stress(case, d, m)
    else:
        phase_stats(case, d, m)

    outdir = os.path.join(ANA, case)
    os.makedirs(outdir, exist_ok=True)
    plot_case(case, d, m, outdir)
    m.pop("_arrays", None)
    with open(os.path.join(outdir, "summary.json"), "w") as f:
        json.dump(m, f, indent=2, sort_keys=True, ensure_ascii=False)
    print("[ok] %s: rows=%d rtf=%.3f" % (case, m["rows"], m["real_time_factor"]))
    return m


def main(argv):
    cases = argv[1:] or ALL_CASES
    os.makedirs(ANA, exist_ok=True)
    summary = {}
    for c in cases:
        try:
            m = analyze(c)
            if m:
                summary[c] = m
        except Exception as exc:  # noqa
            import traceback
            traceback.print_exc()
            print("[fail] %s: %s" % (c, exc))
    if len(summary) > 1:
        with open(os.path.join(ANA, "summary_all.json"), "w") as f:
            json.dump(summary, f, indent=2, sort_keys=True, ensure_ascii=False)
    print("done: %d cases" % len(summary))


if __name__ == "__main__":
    main(sys.argv)
