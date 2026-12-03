# hero_chassis_controller 仿真测试套件（test_ai/sim_test）

> `test_ai/` 的整体分类见 [`../README.md`](../README.md)。

本目录是 2026-11-29 对 `src/hero_chassis_controller`（HEAD `49bad32`）做的完整仿真测试（11 个用例）。
**没有修改任何源码、头文件或 `config/` / `launch/` 下的正式文件**；所有脚本、参数副本、原始数据、
图表和报告都在 `test_ai/sim_test/` 里。

主报告：[`REPORT.md`](REPORT.md)

## 一键复现

在容器 `ros1` 里（工作区已 bind mount 到 `/home/ros/catkin_ws`）：

```bash
# 全部 11 个用例，串行，约 16 min 墙钟
/home/ros/catkin_ws/src/hero_chassis_controller/test_ai/sim_test/scripts/run_all.sh

# 只跑某个用例
T=/home/ros/catkin_ws/src/hero_chassis_controller/test_ai/sim_test
$T/scripts/run_case.sh mode0_steps $T/params/mode0.yaml 0.5 800

# 重新生成分析图表
python3 $T/scripts/analyze.py
python3 $T/scripts/summarize.py
# 核对“测的就是正式配置/当前源码”
python3 $T/scripts/verify_config.py
```

`run_case.sh` 每次都会先清掉残留的 roslaunch/gzserver/rosmaster，再用独立的 `ROS_HOME`
启动 headless Gazebo，等待控制器加载，跑场景，最后彻底清理；用例之间不会互相污染。

## 目录

| 路径 | 内容 |
|---|---|
| `launch/bringup.launch` | 测试专用 bringup：模型/世界/控制器与 `run_sim.launch` 等价，但 gui=false、不启动 key/rviz，参数文件可替换 |
| `scenarios/*.json` | 10 个用例的相位表（按仿真时间）；`params` 决定用正式配置还是副本 |
| `params/` | 由 `make_params.py` 从正式 `config/controllers_sim.yaml` 生成：`default_copy`（逐项相同）、`mode0`（只改 mode=0）、`pidzero`（只把 PID 置 0） |
| `scripts/record.py` | 场景驱动 + 200 Hz 同步记录（`/odom`、`/joint_states`、`/gazebo/model_states`、`/tf`、4 路 PID state、自己发出的 `/cmd_vel`） |
| `scripts/run_case.sh` | 单用例编排（启动/等待/记录/收集参数与控制器状态/清理） |
| `scripts/run_all.sh` | 全部用例串行执行 |
| `scripts/analyze.py` | 单用例指标 + 图（`analysis/<case>/`） |
| `scripts/summarize.py` | 跨用例汇总表 + 对比图（`analysis/aggregate.md`） |
| `scripts/verify_config.py` | 完整性核对：git 已跟踪文件无改动、运行时参数与正式配置逐项一致、.so 不旧于源码、控制器 running 且认领 4 个关节 |
| `scripts/probe_paused.sh` / `smoke.sh` | 两个诊断脚本：分别验证“暂停时话题/服务行为”和“最小冒烟链路” |
| `data/` | 每个用例的 `*.csv`（原始同步数据）、`*.json`（meta：时长/RTF/消息计数/CPU）、`*_rosparams.yaml`（运行时参数快照） |
| `logs/` | roslaunch 日志、控制器状态、进程表、`run_all.log` |
| `analysis/` | 每个用例的 `summary.json` + 图；`aggregate.md/json`；`config_check.json` |
| `.ros/` | 测试用 ROS_HOME（roslaunch/rosout 日志） |

## 数据口径

- **时间**：Gazebo 仿真时间；场景相位按 `rospy.Time.now()`（sim）推进。recorder 的 `/clock`
  回调在 Python 高负载订阅下会比消息头时间戳晚约 23 ms，分析时用 `odom_stamp - t_sim` 的
  中位数对齐 PID 新鲜度判定；稳态窗口和全程统计不受影响。
- **真值**：`/gazebo/model_states` 中 `hero` 的位姿/速度（模型原点即 `base_link`，落地后
  z≈0.1447 m）。`odom` 的 z 恒为 0（二维里程计）。
- **轮速**：`joint_states.velocity` 就是轮子角速度（实测 vx=0.3 m/s 时 ≈3.93 rad/s
  = 0.3/0.0761），与控制器内部单位一致。
- **PID**：`control_msgs/PidState` 只在 PID 真正计算时发布；静止闩锁后停发，因此 CSV 里的
  PID 列可能是旧值，分析时按时间戳新鲜度屏蔽。
- **RTF**：64 个 roller 连续关节使实时因子只有 0.50–0.55，但控制器用的是仿真时间，
  控制/积分结果不受墙钟快慢影响。

## 注意

- 暂停状态下 Gazebo 不发布 `/odom`、`/joint_states`、`/gazebo/model_states`，
  且 `controller_manager` 的 service 会永久阻塞（已用 `probe_paused.sh` 验证）。
  所以 recorder 必须**先 unpause 再等话题**；`run_case.sh` 的 `list_controllers` 也放在
  跑完之后调用。
- 所有测试都用原始 `config/controllers_sim.yaml`（mode=1）；纯运动学/PID 测试用
  `params/mode0.yaml`（只改 `mode`），诊断用 `params/pidzero.yaml`。正式配置和源码始终只读。
