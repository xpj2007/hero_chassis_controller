#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从正式 config/controllers_sim.yaml 生成 test_ai 专用参数副本（只读原配置，不修改它）。

用法:
    python3 make_params.py
生成:
    params/default_copy.yaml   —— 与正式配置逐项相同（用于核对“测试跑的就是正式参数”）
    params/mode0.yaml          —— mode: 0（本体系速度模式，用于纯运动学/PID 测试）
    params/pidzero.yaml        —— 四轮 PID 全部 p=i=d=0（诊断：把 PID 力矩和接触蠕动分开）
"""
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SRC = os.path.join(PKG, "config", "controllers_sim.yaml")
OUT = os.path.abspath(os.path.join(HERE, "..", "params"))


def load():
    with open(SRC) as f:
        return yaml.safe_load(f)


def dump(doc, name, note):
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, name)
    with open(path, "w") as f:
        f.write("# 由 test_ai/sim_test/scripts/make_params.py 生成，勿手改\n")
        f.write("# 源: config/controllers_sim.yaml\n")
        f.write("# 用途: %s\n" % note)
        yaml.safe_dump(doc, f, allow_unicode=True, sort_keys=False,
                       default_flow_style=False)
    return path


def main():
    base = load()
    ctrl = base["controller"]["hero_chassis_controller"]
    print("源参数: mode=%s k_eff=%s r_eff=%s fc=%s" % (
        ctrl.get("mode"), ctrl.get("k_effective"),
        ctrl.get("wheel_radius_effective"), ctrl.get("low_pass_filter_fc")))

    dump(load(), "default_copy.yaml", "正式配置逐项副本，用于一致性核对")

    d = load()
    d["controller"]["hero_chassis_controller"]["mode"] = 0
    dump(d, "mode0.yaml", "本体系速度模式（mode=0），测运动学/PID/加减速")

    d = load()
    for w in ("left_front", "right_front", "left_back", "right_back"):
        pid = d["controller"]["hero_chassis_controller"][w + "_wheel_pid"]
        pid["p"] = 0.0
        pid["i"] = 0.0
        pid["d"] = 0.0
    dump(d, "pidzero.yaml", "四轮 PID 全 0：诊断静止漂移里 PID 制动的贡献")

    print("已生成:", sorted(os.listdir(OUT)))


if __name__ == "__main__":
    sys.exit(main())
