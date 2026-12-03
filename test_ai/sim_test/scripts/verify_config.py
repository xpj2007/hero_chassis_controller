#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测试完整性核对：确认测试用的就是当前源码/配置，且没有改动它们。

检查项：
  1. git status（包内）为空 —— 源码/配置未被修改；
  2. 正式 config/controllers_sim.yaml 与运行时 rosparam dump 逐项一致；
  3. 控制器插件 .so 的 mtime 不早于源码，且包含本次源码里的参数名；
  4. 控制器在 controller_manager 中是 running，且占用 4 个 EffortJointInterface 关节；
  5. 记录到的 topic 频率（/odom 1kHz、/joint_states ~200Hz 等）。
输出 analysis/config_check.json。
"""
import json
import os
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
PKG = os.path.abspath(os.path.join(ROOT, "..", ".."))
CFG = os.path.join(PKG, "config", "controllers_sim.yaml")
CASE = "default_static"
DUMP = os.path.join(ROOT, "data", CASE + "_rosparams.yaml")
CTRL_LOG = os.path.join(ROOT, "logs", CASE + "_controllers.txt")
META = os.path.join(ROOT, "data", CASE + ".json")


def flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        key = prefix + str(k)
        if isinstance(v, dict):
            out.update(flatten(v, key + "."))
        else:
            out[key] = v
    return out


def git_status():
    try:
        # 只看已跟踪文件：test_ai/ 是本次新增的未跟踪目录，不算改动源码/配置
        r = subprocess.run(["git", "-C", PKG, "status", "--porcelain", "--untracked-files=no"],
                           capture_output=True, text=True, timeout=20)
        u = subprocess.run(["git", "-C", PKG, "status", "--porcelain", "--untracked-files=normal"],
                           capture_output=True, text=True, timeout=20)
        return {"clean": r.stdout.strip() == "", "porcelain_tracked": r.stdout.strip(),
                "untracked": [l for l in u.stdout.splitlines() if l.startswith("??")],
                "head": subprocess.run(["git", "-C", PKG, "rev-parse", "HEAD"],
                                       capture_output=True, text=True).stdout.strip()}
    except Exception as exc:  # noqa
        return {"error": str(exc)}


def main():
    cfg = yaml.safe_load(open(CFG))
    dump = yaml.safe_load(open(DUMP))
    src = flatten(cfg["controller"]["hero_chassis_controller"], "")
    run = flatten(dump["controller"]["hero_chassis_controller"], "")
    diffs = {}
    for k, v in src.items():
        if k not in run:
            diffs[k] = {"config": v, "runtime": "<missing>"}
        elif str(run[k]) != str(v):
            diffs[k] = {"config": v, "runtime": run[k]}

    missing = [k for k in ("mode", "wheel_radius", "wheel_base", "wheel_track",
                           "k_effective", "wheel_radius_effective", "effort_limit")
               if k not in run]

    so = os.path.join(PKG, "..", "..", "devel", "lib", "libhero_chassis_controller.so")
    so = os.path.abspath(so)
    so_info = {}
    try:
        st = os.stat(so)
        so_info["path"] = so
        so_info["mtime"] = st.st_mtime
        so_info["size"] = st.st_size
        newest = 0.0
        for d, _, files in os.walk(os.path.join(PKG, "src")):
            for f in files:
                newest = max(newest, os.stat(os.path.join(d, f)).st_mtime)
        for d, _, files in os.walk(os.path.join(PKG, "include")):
            for f in files:
                newest = max(newest, os.stat(os.path.join(d, f)).st_mtime)
        so_info["newest_source_mtime"] = newest
        so_info["newer_than_sources"] = st.st_mtime >= newest
        out = subprocess.run(["strings", so], capture_output=True, text=True).stdout
        so_info["has_current_param_strings"] = all(
            s in out for s in ("pid_rest_rot_enter_threshold", "odom_rest_exit_threshold",
                               "low_pass_filter_fc"))
    except Exception as exc:  # noqa
        so_info["error"] = str(exc)

    ctrl_text = open(CTRL_LOG).read() if os.path.exists(CTRL_LOG) else ""
    running = ("name: \"controller/hero_chassis_controller\"" in ctrl_text and
               "state: \"running\"" in ctrl_text)
    joints = [j for j in ("left_front_wheel_joint", "left_back_wheel_joint",
                          "right_front_wheel_joint", "right_back_wheel_joint")
              if j in ctrl_text]
    meta = json.load(open(META)) if os.path.exists(META) else {}

    result = {
        "git": git_status(),
        "config_source": CFG,
        "config_vs_runtime_diff": diffs,
        "config_keys_checked": len(src),
        "config_missing_runtime_keys": missing,
        "plugin_so": so_info,
        "controller_running": running,
        "controller_claimed_joints": joints,
        "recorded_msg_rates_hz": {k: round(v / meta["sim_duration"], 2)
                                  for k, v in meta.get("msg_counts", {}).items()}
        if meta.get("sim_duration") else {},
        "pass": (not diffs and not missing and so_info.get("newer_than_sources", False)
                 and so_info.get("has_current_param_strings", False) and running
                 and len(joints) == 4),
    }
    out = os.path.join(ROOT, "analysis", "config_check.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(result, open(out, "w"), indent=2, sort_keys=True, ensure_ascii=False)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print("\nPASS" if result["pass"] else "\nFAIL")
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
