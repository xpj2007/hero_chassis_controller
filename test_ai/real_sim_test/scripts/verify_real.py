#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实车链路测试完整性核对：测的就是当前源码/配置，且没有改动它们。"""
import json
import os
import re
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
PKG = os.path.abspath(os.path.join(ROOT, "..", ".."))
WS = os.path.abspath(os.path.join(PKG, "..", ".."))
CTRL_CFG = os.path.join(PKG, "config", "controllers_real.yaml")
HW_CFG = os.path.join(PKG, "config", "hero_hw.yaml")
COEFF = os.path.join(WS, "src", "rm_hw", "config", "actuator_coefficient.yaml")
DUMP = os.path.join(ROOT, "data", "chain_official_rosparams.yaml")
STATE = os.path.join(ROOT, "logs", "chain_official_state_before.txt")
SO = os.path.join(WS, "devel", "lib", "libhero_chassis_controller.so")


def flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        key = prefix + str(k)
        if isinstance(v, dict):
            out.update(flatten(v, key + "."))
        else:
            out[key] = v
    return out


def main():
    dump = yaml.safe_load(open(DUMP))
    ctrl_cfg = yaml.safe_load(open(CTRL_CFG))["controller"]["hero_chassis_controller"]
    ctrl_run = dump["controller"]["hero_chassis_controller"]
    src = flatten(ctrl_cfg)
    run = flatten(ctrl_run)
    ctrl_diff = {k: {"config": v, "runtime": run.get(k, "<missing>")}
                 for k, v in src.items() if str(run.get(k, "<missing>")) != str(v)}

    hw_cfg = yaml.safe_load(open(HW_CFG))["rm_hw"]
    hw_run = dump["rm_hw"]
    hw_src = flatten(hw_cfg)
    hw_run_flat = flatten(hw_run)
    hw_diff = {k: {"config": v, "runtime": hw_run_flat.get(k, "<missing>")}
               for k, v in hw_src.items() if str(hw_run_flat.get(k, "<missing>")) != str(v)}

    coeff_cfg = yaml.safe_load(open(COEFF))["actuator_coefficient"]["rm_3508"]
    coeff_run = dump["rm_hw"].get("actuator_coefficient", {}).get("rm_3508", {})
    coeff_diff = {k: {"config": v, "runtime": coeff_run.get(k, "<missing>")}
                  for k, v in coeff_cfg.items() if str(coeff_run.get(k, "<missing>")) != str(v)}

    r = subprocess.run(["git", "-C", PKG, "status", "--porcelain", "--untracked-files=no"],
                       capture_output=True, text=True)
    u = subprocess.run(["git", "-C", PKG, "status", "--porcelain", "--untracked-files=normal"],
                       capture_output=True, text=True)
    head = subprocess.run(["git", "-C", PKG, "rev-parse", "HEAD"],
                          capture_output=True, text=True).stdout.strip()

    so = {}
    try:
        st = os.stat(SO)
        newest = 0.0
        for sub in ("src", "include"):
            for d_, _, files in os.walk(os.path.join(PKG, sub)):
                for f in files:
                    newest = max(newest, os.stat(os.path.join(d_, f)).st_mtime)
        out = subprocess.run(["strings", SO], capture_output=True, text=True).stdout
        so = {"path": SO, "mtime": st.st_mtime, "newest_source": newest,
              "newer_than_sources": st.st_mtime >= newest,
              "has_param_strings": all(s in out for s in
                                       ("pid_rest_rot_enter_threshold", "odom_rest_exit_threshold"))}
    except Exception as exc:  # noqa
        so = {"error": str(exc)}

    txt = open(STATE).read() if os.path.exists(STATE) else ""
    names = sorted(set(re.findall(r'name: "(controller/[^"]+)"', txt)))
    running = txt.count('state: "running"') >= 2
    joints = [j for j in ("left_front_wheel_joint", "left_back_wheel_joint",
                          "right_front_wheel_joint", "right_back_wheel_joint") if j in txt]

    can_virtual = False
    try:
        can_virtual = "virtual" in os.path.realpath("/sys/class/net/can0")
    except Exception:
        pass

    result = {
        "git": {"head": head, "tracked_clean": r.stdout.strip() == "",
                "tracked_porcelain": r.stdout.strip(),
                "untracked": [l for l in u.stdout.splitlines() if l.startswith("??")]},
        "controller_config": {"path": CTRL_CFG, "leaves": len(src), "diff": ctrl_diff},
        "hero_hw_config": {"path": HW_CFG, "leaves": len(hw_src), "diff": hw_diff},
        "actuator_coefficients": {"path": COEFF, "diff": coeff_diff},
        "plugin_so": so,
        "controller_state": {"names": names, "running": running, "claimed_joints": joints},
        "can_interface": {"can0_virtual": can_virtual},
        "pass": (r.stdout.strip() == "" and not ctrl_diff and not hw_diff and not coeff_diff
                 and so.get("newer_than_sources") and so.get("has_param_strings")
                 and running and len(names) == 2 and len(joints) == 4 and can_virtual),
    }
    out = os.path.join(ROOT, "analysis", "verify_real.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(result, open(out, "w"), indent=2, sort_keys=True, ensure_ascii=False)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print("\nPASS" if result["pass"] else "\nFAIL")
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
