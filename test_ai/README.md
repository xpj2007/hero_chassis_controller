# test_ai 分类索引

`test_ai/` 现在按**轮次**分成两块，块内再按**用途**分目录。旧报告与旧 `analysis/` 保持同级，
所以报告里的图片相对链接仍然有效。

```
test_ai/
├── README.md                     # 本文件：分类索引
├── .gitignore                    # 运行产物忽略规则（两轮共用）
├── sim_test/                     # ① 当前有效套件（2026-11-29）
│   ├── REPORT.md                 #    完整测试报告
│   ├── README.md                 #    目录说明与复现方法
│   ├── launch/                   #    测试 bringup
│   ├── scenarios/                #    11 个用例的相位表
│   ├── params/                   #    正式配置副本 / mode0 / pidzero
│   ├── scripts/                  #    record/run/analyze/summarize/verify
│   ├── data/                     #    原始 CSV/JSON/参数快照（gitignored）
│   ├── analysis/                 #    summary/图/aggregate（gitignored）
│   ├── logs/                     #    roslaunch/控制器状态（gitignored）
│   └── .ros/                     #    测试用 ROS_HOME（gitignored）
└── legacy_20251123/              # ② 历史归档（2026-11-23 ~ 11-28）
    ├── README.md                 #    归档说明（旧脚本为何不能直接跑）
    ├── 仿真偏差分析与测试报告.md   #    旧报告 ×4
    ├── 修复后复测报告.md
    ├── 重测与标定报告.md
    ├── 最优参数.md
    ├── scripts/                  #    旧脚本 ×10（analyze/calibrate/record/run_*）
    ├── launch/                   #    旧 test_bringup.launch
    ├── params/                   #    旧 A/B 参数副本
    ├── calib/                    #    旧标定结果 k.json / r.json
    ├── opt/                      #    旧参数寻优（README/打分脚本/20 个参数 yaml，共 45 个文件）
    ├── data/                     #    旧原始数据（约 721 MB，gitignored）
    ├── analysis/                 #    旧图表（gitignored；旧报告链接指向这里）
    ├── logs/                     #    旧日志（gitignored）
    └── .ros/                     #    旧 ROS_HOME（gitignored）
```

## 我该看哪个？

| 需求 | 入口 |
|---|---|
| 看**当前**控制器的测试结论 | [`sim_test/REPORT.md`](sim_test/REPORT.md) |
| 复现当前 11 个用例 | [`sim_test/README.md`](sim_test/README.md) 的 `scripts/run_all.sh` |
| 看跨用例汇总表 | [`sim_test/analysis/aggregate.md`](sim_test/analysis/aggregate.md) |
| 核对“测的就是正式配置/当前源码” | [`sim_test/analysis/config_check.json`](sim_test/analysis/config_check.json) |
| 查 2026-11-23 那一轮的旧结论 | [`legacy_20251123/仿真偏差分析与测试报告.md`](legacy_20251123/仿真偏差分析与测试报告.md) |
| 查旧参数扫描/标定结果 | `legacy_20251123/opt/`、`legacy_20251123/calib/` |

## 按类型速查（跨两轮）

| 类型 | 当前（sim_test） | 历史（legacy_20251123） |
|---|---|---|
| 报告 | `REPORT.md` | 根下 4 个 `*.md` |
| 脚本 | `scripts/*.py`、`scripts/*.sh` | `scripts/*.py`、`scripts/*.sh` |
| 参数/标定/寻优 | `params/`（正式副本、mode0、pidzero） | `params/`、`calib/`、`opt/` |
| 用例定义 | `scenarios/*.json`、`launch/bringup.launch` | `launch/test_bringup.launch` |
| 原始数据 | `data/*.csv|json`（约 143 MB） | `data/*.csv|json`（约 721 MB） |
| 图表/指标 | `analysis/<case>/`、`analysis/aggregate.md` | `analysis/<case>/` |
| 日志 | `logs/`、`.ros/` | `logs/`、`.ros/` |

## 两轮的边界

| | sim_test | legacy_20251123 |
|---|---|---|
| 时间 | 2026-11-29 | 2026-11-23 ~ 11-28 |
| 对应当前配置 | `config/controllers_sim.yaml`（mode=1） | 旧 `config/controllers.yaml`（已删除） |
| 用例数 | 11 | 7（main/stale/pidzero/thr1/spawnlow/mode0/fc20 + A/B） |
| 数据量 | 约 150 MB | 约 730 MB |
| 是否可直接复跑 | 是 | **否**：脚本硬编码旧路径，旧参数文件已不存在 |

旧一轮的结论（例如“无 cmd_vel 看门狗”“静止漂移 68.5 mm”）仍是重要背景，但**数值和参数以
`sim_test/` 为准**；两轮对同一问题的结论并不冲突（新一套用当前配置复现了看门狗问题）。

## 维护约定

- 新一轮测试不要直接堆在 `test_ai/` 根目录：放 `sim_test/`（迭代）或新建 `20260101_主题/`。
- 运行产物已由 `.gitignore` 忽略：`data/ analysis/ logs/ .ros/ __pycache__/`。
- 报告、脚本、参数、scenario/launch 才是应该进 git 的内容。
