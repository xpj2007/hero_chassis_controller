#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把各用例的 analysis/<case>/summary.json 汇总成表格 + 对比图。

输出:
    analysis/aggregate.json
    analysis/aggregate.md      （中文 markdown 表，可直接贴进报告）
    analysis/compare_*.png
"""
import json
import os

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
ANA = os.path.join(ROOT, "analysis")

ORDER = ["default_static", "lowspawn_static", "pidzero_static",
         "mode0_steps", "mode0_sweep", "mode0_square", "mode0_circle",
         "mode1_world", "mode1_arc", "cmd_timeout", "mode0_stress"]

plt.rcParams.update({"figure.dpi": 110, "savefig.dpi": 110, "font.size": 9,
                     "axes.grid": True, "grid.alpha": 0.3,
                     "figure.autolayout": True})


def load_all():
    out = {}
    for c in ORDER:
        p = os.path.join(ANA, c, "summary.json")
        if os.path.exists(p):
            out[c] = json.load(open(p))
    return out


def f3(x):
    return "%.3f" % x if isinstance(x, (int, float)) and x == x else "—"


def pct(x):
    return "%+.2f%%" % (100.0 * x) if isinstance(x, (int, float)) and x == x else "—"


def main():
    A = load_all()
    md = []
    md.append("## 1. 运行环境与数据质量\n")
    md.append("| 用例 | 参数 | 时长(sim) | 墙钟(s) | 实时因子 | gzserver CPU(核) | 行数 |")
    md.append("|---|---|---|---|---|---|---|")
    for c in ORDER:
        m = A.get(c)
        if not m:
            continue
        md.append("| %s | mode=%s | %.1f | %.1f | %.3f | %.2f | %d |" % (
            c, m["params"].get("mode"), m["sim_duration"], m["wall_duration"],
            m["real_time_factor"], m.get("gzserver_cpu_cores_avg") or 0, m["rows"]))
    md.append("")

    md.append("### 消息频率（Hz）与 TF/odom 一致性\n")
    md.append("| 用例 | /odom | /joint_states | /gazebo/model_states | /tf(odom→base) | PID state | "
              "TF-odom 位置差 max | 时间戳差 max |")
    md.append("|---|---|---|---|---|---|---|---|")
    for c in ORDER:
        m = A.get(c)
        if not m:
            continue
        r = m.get("msg_rates_hz", {})
        md.append("| %s | %.1f | %.1f | %.1f | %.1f | %.1f | %.2e m | %.1f ms |" % (
            c, r.get("odom", 0), r.get("joints", 0), r.get("gt", 0), r.get("tf_odom", 0),
            r.get("pid_lf", 0), m["tf_odom_pos_diff_max"],
            1000 * m["tf_stamp_odom_stamp_diff_max"]))
    md.append("")

    # ---------------- 静态 ----------------
    md.append("## 2. 启动/静止（odom 静止闩锁）\n")
    md.append("| 用例 | spawn z | 闩锁开始(s) | 闩锁时长(s) | 闩锁后 GT 漂移 | GT 偏航漂移 | 闩锁后轮速均值(rad/s) | "
              "PID 计算时段 | 1s 时 odom-GT 偏差 |")
    md.append("|---|---|---|---|---|---|---|---|---|")
    for c in ("default_static", "lowspawn_static", "pidzero_static"):
        m = A.get(c)
        if not m:
            continue
        s = m.get("static", {})
        md.append("| %s | %.4f | %s | %s | %.2f mm | %+.3f° | %.3f | %s s | %.2f mm |" % (
            c, m.get("spawn_z") or 0, f3(s.get("start")), f3(s.get("duration")),
            1000 * s.get("gt_drift_dist", float("nan")), s.get("gt_drift_yaw_deg", float("nan")),
            s.get("wheel_sum_after_freeze_mean", float("nan")),
            f3(m.get("pid_active_span_s")),
            1000 * (m.get("odom_gt_offset_at_1s", {}) or {}).get("dist", float("nan"))))
    md.append("")

    # ---------------- 跟踪 ----------------
    md.append("## 3. 速度跟踪（阶跃 / 扫频 / 饱和）\n")
    md.append("稳态误差 = 实测 - 指令，百分数相对指令；GT 表示 Gazebo 真值（本体系）。\n")
    md.append("| 用例 | 相位 | 指令 | odom 稳态/终值 | odom 误差 | GT 终值 | GT 误差 | 上升时间(s) | 10–90% 斜率 | PID 峰值 | 5 N·m 饱和占比 |")
    md.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for c in ("mode0_steps", "mode0_sweep", "mode0_stress"):
        m = A.get(c)
        if not m:
            continue
        for st in m.get("phase_stats", []):
            cmd = st["cmd"]
            axes = [i for i in range(3) if abs(cmd[i]) > 1e-9]
            if not axes:
                continue
            if len(axes) == 1:
                axes = [int(np.argmax(np.abs(cmd)))]
            o = st.get("odom_end") or st.get("odom_mean")
            g = st.get("gt_end") or st.get("gt_mean")
            sp = st.get("step", {})
            for axis in axes:
                label = st["phase"] if len(axes) == 1 else "%s/%s" % (
                    st["phase"], ("vx", "vy", "wz")[axis])
                md.append("| %s | %s | %.3f | %.3f | %s | %.3f | %s | %s | %s | %s | %s |" % (
                    c, label, cmd[axis], o[axis],
                    pct((o[axis] - cmd[axis]) / cmd[axis]) if abs(cmd[axis]) > 1e-9 else "—",
                    g[axis],
                    pct((g[axis] - cmd[axis]) / cmd[axis]) if abs(cmd[axis]) > 1e-9 else "—",
                    f3(sp.get("rise_time")) if len(axes) == 1 else "—",
                    f3(sp.get("slope_10_90")) if len(axes) == 1 else "—",
                    f3(st.get("pid_out_abs_max_full")),
                    "%.2f%%" % (100 * (st.get("effort_clamped_frac_full") or 0))))
    md.append("")

    # ---------------- 偏航比例 ----------------
    md.append("## 4. 偏航比例（odom / GT）\n")
    md.append("| 用例 | 相位 | 指令 wz | odom wz | GT wz | odom/指令 | GT/指令 | odom/GT |")
    md.append("|---|---|---|---|---|---|---|---|")
    for c in ORDER:
        m = A.get(c)
        if not m:
            continue
        for name, y in (m.get("yaw_scale") or {}).items():
            md.append("| %s | %s | %.3f | %.3f | %.3f | %.4f | %.4f | %.4f |" % (
                c, name, y["cmd"], y["odom"], y["gt"], y["odom_over_cmd"],
                y["gt_over_cmd"], y["odom_over_gt"]))
    md.append("")

    # ---------------- 运动学比例 ----------------
    def phase_axis(c, name, axis):
        m = A.get(c)
        if not m:
            return None
        for st in m.get("phase_stats", []):
            if st["phase"] == name:
                o = (st.get("odom_end") or st.get("odom_mean"))[axis]
                g = (st.get("gt_end") or st.get("gt_mean"))[axis]
                return st["cmd"][axis], o, g
        return None

    groups = [
        ("前进 vx=±0.3", [("mode0_steps", "vx_pos", 0), ("mode0_steps", "vx_neg", 0),
                         ("mode0_sweep", "vx_0p3", 0), ("mode0_sweep", "vx_0p5", 0)]),
        ("横移 vy=±0.3", [("mode0_steps", "vy_pos", 1), ("mode0_steps", "vy_neg", 1),
                         ("mode0_sweep", "vy_0p3", 1), ("mode0_sweep", "vy_0p5", 1)]),
        ("自转 wz>0", [("mode0_steps", "wz_pos", 2), ("mode0_sweep", "wz_0p5", 2),
                      ("mode1_world", "rot_to_90", 2), ("mode0_square", "sq1_rot", 2),
                      ("mode0_square", "sq2_rot", 2)]),
        ("自转 wz<0", [("mode0_steps", "wz_neg", 2)]),
        ("斜向组合", [("mode0_steps", "diag", 0), ("mode0_steps", "diag", 1),
                     ("mode0_stress", "diag_fast", 0), ("mode0_stress", "diag_fast", 1)]),
    ]
    md.append("## 5. 运动学比例（物理真值 / 轮式里程计）\n")
    md.append("> `GT/指令` 反映滑移；`odom/GT` 反映运动学标定误差（越接近 1 越好）；`odom/指令` 反映控制器跟踪。\n")
    md.append("| 运动类型 | 样本数 | GT/指令 | odom/指令 | odom/GT |")
    md.append("|---|---|---|---|---|")
    for gname, items in groups:
        rows = []
        for c, name, axis in items:
            r = phase_axis(c, name, axis)
            if r and abs(r[0]) > 1e-9 and abs(r[2]) > 1e-9:
                rows.append(r)
        if rows:
            gt_cmd = np.mean([r[2] / r[0] for r in rows])
            od_cmd = np.mean([r[1] / r[0] for r in rows])
            od_gt = np.mean([r[1] / r[2] for r in rows])
            md.append("| %s | %d | %.4f | %.4f | %.4f |" % (gname, len(rows), gt_cmd, od_cmd, od_gt))
    cc = A.get("mode0_circle", {}).get("yaw_scale", {}).get("circle")
    if cc:
        md.append("| 边走边转（圆，wz） | 1 | %.4f | %.4f | %.4f |" % (
            cc["gt_over_cmd"], cc["odom_over_cmd"], cc["odom_over_gt"]))
    md.append("")

    # ---------------- 轨迹 ----------------
    md.append("## 6. 轨迹闭合\n")
    for c in ("mode0_square", "mode0_circle"):
        m = A.get(c)
        if not m:
            continue
        s = m.get("square") or m.get("circle")
        md.append("### %s\n" % c)
        for k, v in s.items():
            if isinstance(v, (int, float)):
                md.append("- `%s` = %.6g" % (k, v))
        md.append("")

    # ---------------- mode1 ----------------
    md.append("## 7. mode=1 世界系速度（tf 变换）\n")
    md.append("| 相位 | 起始 yaw | cmd(odom) | 期望本体系速度 | 实测本体系速度 | 本体系方向误差 | "
              "GT 世界位移 | GT 世界方向 | 方向误差 |")
    md.append("|---|---|---|---|---|---|---|---|---|")
    m = A.get("mode1_world")
    if m:
        for name, v in m.get("mode1", {}).items():
            dg = v["gt_disp"]
            md.append("| %s | %.2f° | (%.2f, %.2f) | (%.3f, %.3f) | (%.3f, %.3f) | %.2f° | (%.3f, %.3f) | %.2f° | %.2f° |" % (
                name, v["yaw_start_deg"], v["cmd_odom"][0], v["cmd_odom"][1],
                v["expected_body"][0], v["expected_body"][1],
                v["mean_odom_body"][0], v["mean_odom_body"][1], v["body_dir_err_deg"],
                dg[0], dg[1], v["gt_dir_deg"], v["gt_dir_err_deg"]))
    md.append("")

    m1a = A.get("mode1_arc")
    if m1a:
        a = m1a["mode1_arc"]
        md.append("### mode=1 边走边转（odom 系 vx=0.3 + wz=0.5，8 s）\n")
        md.append("- 相位内 GT 航向变化 **%.2f°**（指令应到 %.2f°），odom **%.2f°**" % (
            a["gt_yaw_phase_deg"], a["gt_yaw_phase_expected_deg"], a["odom_yaw_phase_deg"]))
        md.append("- 世界系速度方向：GT **%.2f°**（逐样本 std %.2f°），odom **%.2f°**；"
                  "本体系方向误差均值 %.2f°" % (
            a["gt_world_dir_err_deg"], a["gt_world_dir_std_deg"],
            a["odom_world_dir_err_deg"], a["body_dir_err_mean_deg"]))
        md.append("- 位移：GT (%.3f, %.3f) m（方向 %.2f°），odom (%.3f, %.3f) m（方向 %.2f°）" % (
            a["gt_disp"][0], a["gt_disp"][1], a["gt_disp_dir_deg"],
            a["odom_disp"][0], a["odom_disp"][1], a["odom_disp_dir_deg"]))
        md.append("- GT 平均合速度 %.3f m/s；停车后 odom 冻结：%s，轮速和 %.3f rad/s\n" % (
            a["gt_speed_mean"], a["final_odom_frozen"], a["final_wheel_sum_mean"]))
    md.append("")

    # ---------------- 超时 ----------------
    md.append("## 8. cmd_vel 超时\n")
    m = A.get("cmd_timeout")
    if m:
        t = m["timeout"]
        md.append("- 单帧指令: `%s`" % t["cmd_sent"])
        md.append("- 沉默 12s 后 odom 速度: `%.4f m/s`" % t["odom_after_1s_mean"][0])
        md.append("- 沉默期间 GT 位移: `%.3f m`" % t["gt_dist_while_silent"])
        md.append("- 最后 3s 平均速度: `%.4f m/s`" % t["odom_speed_last3s"])
        md.append("- 是否有看门狗: **%s**" % ("有" if t["has_watchdog"] else "没有"))
    md.append("")

    # ---------------- 压力 ----------------
    md.append("## 9. 饱和/压力测试\n")
    m = A.get("mode0_stress")
    if m:
        s = m["stress"]
        md.append("- odom 最大合速度: `%.3f m/s`，最大 wz: `%.3f rad/s`" % (
            s["max_odom_speed"], s["max_odom_wz"]))
        md.append("- 轮速峰值: `%.2f rad/s`（URDF max_velocity=50，rf 轮在斜向指令下 49.9 rad/s 目标）" % s["max_wheel_speed"])
        md.append("- PID 原始输出峰值: `%.2f N·m`，限幅 5 N·m 是否触发: **%s**" % (
            s["max_pid_out_abs"], "是" if s["effort_clamped"] else "否"))
        md.append("- 停车 2s 后轮速和: `%.3f rad/s`，NaN: `%d`" % (
            s["recovered_wheel_sum"], s["nan_cells"]))
    md.append("")

    # ---------------- 总体 ----------------
    md.append("## 10. 总体结论要素\n")
    md.append("- odom 输出频率 / TF 频率: 1 kHz；joint_states 200 Hz；model_states 1 kHz。")
    md.append("- 实时因子约 0.50–0.55，gzserver 约 1.15–1.18 核（64 个 roller 连续关节）。")
    md.append("- TF 与 /odom 同源：位置差 < 1e-4 m，时间戳差 ≤ 2 ms（采样所致）。")
    md.append("")

    with open(os.path.join(ANA, "aggregate.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    with open(os.path.join(ANA, "aggregate.json"), "w") as f:
        json.dump(A, f, indent=2, sort_keys=True, ensure_ascii=False)

    # ---------------- 对比图 ----------------
    # 静态漂移
    cases = [c for c in ("default_static", "lowspawn_static", "pidzero_static") if c in A]
    if cases:
        fig, ax = plt.subplots(figsize=(6.4, 3.2))
        vals = [A[c]["static"].get("gt_drift_dist", 0) * 1000 for c in cases]
        yaw = [A[c]["static"].get("gt_drift_yaw_deg", 0) for c in cases]
        ax.bar(cases, vals, color="#d95f02")
        for i, v in enumerate(vals):
            ax.text(i, v, "%.1f mm / %+.2f°" % (v, yaw[i]), ha="center", va="bottom", fontsize=8)
        ax.set_ylabel("GT drift after odom latch [mm]")
        ax.set_title("Static drift (odom frozen while chassis creeps)")
        fig.savefig(os.path.join(ANA, "compare_static_drift.png"))
        plt.close(fig)

    # 指令 vs 实测（所有跟踪相位）
    fig, axs = plt.subplots(1, 3, figsize=(10, 3.2))
    for ax, axis in zip(axs, (0, 1, 2)):
        xs, ys = [], []
        for c in ("mode0_steps", "mode0_sweep", "mode0_stress"):
            m = A.get(c)
            if not m:
                continue
            for st in m.get("phase_stats", []):
                cmd = st["cmd"][axis]
                if abs(cmd) < 1e-9:
                    continue
                o = (st.get("odom_end") or st.get("odom_mean"))[axis]
                xs.append(cmd)
                ys.append(o)
        if xs:
            lim = max(max(map(abs, xs)), max(map(abs, ys))) * 1.08
            ax.plot([-lim, lim], [-lim, lim], "k:", lw=0.8)
            ax.plot(xs, ys, "o", color="#1f77b4")
            ax.set_xlim(-lim, lim)
            ax.set_ylim(-lim, lim)
        ax.set_xlabel("cmd %s" % ("vx", "vy", "wz")[axis])
        ax.set_ylabel("odom [m/s]" if axis < 2 else "rad/s")
        ax.set_title(("vx", "vy", "wz")[axis])
    fig.suptitle("Steady/end-of-phase tracking (all cases)", y=1.02)
    fig.savefig(os.path.join(ANA, "compare_tracking.png"))
    plt.close(fig)

    # odom/GT 比例
    labels, ratios = [], []
    for c in ORDER:
        m = A.get(c)
        if not m:
            continue
        for name, y in (m.get("yaw_scale") or {}).items():
            if y.get("odom_over_gt"):
                labels.append("%s/%s" % (c, name))
                ratios.append(y["odom_over_gt"])
    if labels:
        short = [l.replace("mode0_", "").replace("mode1_", "").replace("_world", "")
                 for l in labels]
        fig, ax = plt.subplots(figsize=(8.6, 3.2))
        bars = ax.bar(range(len(labels)), ratios, color="#7570b3")
        ax.axhline(1.0, color="k", lw=0.8, ls=":")
        ax.set_ylim(0.95, 1.04)
        for b, v in zip(bars, ratios):
            ax.text(b.get_x() + b.get_width() / 2, v + 0.001, "%.3f" % v,
                    ha="center", va="bottom", fontsize=7)
        ax.set_xticks(range(len(labels)))
        ax.set_xticklabels(short, rotation=45, ha="right", fontsize=7)
        ax.set_ylabel("odom wz / GT wz")
        ax.set_title("Yaw scale (1.0 = perfect odometry; <1 under-reports, >1 over-reports)")
        fig.savefig(os.path.join(ANA, "compare_yaw_scale.png"))
        plt.close(fig)

    print("aggregate: %d cases -> %s" % (len(A), os.path.join(ANA, "aggregate.md")))


if __name__ == "__main__":
    main()
