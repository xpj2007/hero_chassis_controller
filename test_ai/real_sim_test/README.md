# 实车链路模拟测试（test_ai/real_sim_test）

本目录验证**实车链路**能否从头到尾跑通：

```
/cmd_vel -> HeroChassisController(1kHz) -> ros_control -> rm_hw(1kHz)
        -> CAN 0x200 -> 模拟 M3508/C620 -> CAN 0x201~0x204
        -> rm_hw(SimpleTransmission, 19.2032) -> joint_states -> 控制器 PID/odom/tf
```

**没有真实电机**：`can0` 是 Linux `vcan`，`scripts/motor_emulator.py` 在 CAN 总线上假装
自己是 4 个 M3508，按真实 C620 反馈格式回帧。这样能验证 `run_real.launch` / `rm_hw` /
CAN 协议 / 传动比 / 控制器闭环整条链路，但**不验证底盘地面动力学**。

**没有修改任何源码或正式配置**：`config/controllers_real.yaml`、`config/hero_hw.yaml`、
`rm_hw/config/actuator_coefficient.yaml` 都是只读加载。`analysis/verify_real.json` 会核对
运行时参数与它们逐项一致。

主报告：[`REPORT.md`](REPORT.md)

## 前提：can0 必须是 vcan

当前环境里宿主机已有 `can0`（`ip -d link show can0` 显示 `vcan`），容器用 host network，
所以直接可用。若换机器需要先建：

```bash
sudo modprobe vcan
sudo ip link add dev can0 type vcan    # 注意正式 hero_hw.yaml 里 bus 写的是 can0
sudo ip link set up can0
```

> 确认它是 vcan 再用！**不要**在连接真实电机的 CAN 口上跑本模拟器，否则会往真实总线灌
> 0x201~0x204 反馈帧。

## 一键复现

```bash
T=/home/ros/catkin_ws/src/hero_chassis_controller/test_ai/real_sim_test

# 5 个用例（静置 / 阶跃 / 正式 launch / 超时 / CAN 丢失），约 2 min
$T/scripts/run_chain_case.sh chain_static 100
$T/scripts/run_chain_case.sh chain_steps 160
$T/scripts/run_chain_case.sh chain_official 160 official   # 用正式 run_real.launch
$T/scripts/run_chain_case.sh chain_timeout 110
$T/scripts/run_chain_case.sh chain_can_loss 140

# 分析 + 汇总 + 完整性核对
python3 $T/scripts/analyze.py
python3 $T/scripts/verify_real.py
```

也可以单跑模拟电机（不启动 ROS）做 CAN 回环测试：

```bash
WS=/home/ros/catkin_ws
python3 $T/scripts/motor_emulator.py \
  --can can0 \
  --hw-config $WS/src/hero_chassis_controller/config/hero_hw.yaml \
  --coeff-file $WS/src/rm_hw/config/actuator_coefficient.yaml \
  --log $T/data/emu_manual.csv --summary $T/data/emu_manual.json --duration 5
```

## 目录

| 路径 | 内容 |
|---|---|
| `launch/bringup_real.launch` | 与 `run_real.launch` 等价的测试 bringup（rviz/key 关闭，参数文件原样加载） |
| `scripts/motor_emulator.py` | **唯一的模拟电机脚本**：4×M3508 + C620 反馈、1 kHz、可注入反馈丢失 |
| `scripts/recorder.py` | 场景驱动 + 200 Hz 记录 `/odom` `/joint_states` `/actuator_states` `/tf` `/pid` |
| `scripts/run_chain_case.sh` | 单用例编排（先起模拟电机，再起 rm_hw/控制器，记录，清理，统计 CPU） |
| `scripts/env_real.sh` / `cleanup_real.sh` | 环境与进程清理（**不删除 can0**） |
| `scripts/analyze.py` | 指标 + 图 + `analysis/aggregate.md` |
| `scripts/verify_real.py` | 源码/配置/插件/控制器状态/ can0 类型核对 |
| `scenarios/*.json` | 5 个用例的相位表；`can_pause` 相位会让模拟器停发反馈 |
| `data/` | `*.csv`（控制器侧）、`*_emulator.csv`（电机侧 1 kHz）、`*.json`、参数快照、CPU |
| `logs/` | rm_hw/roslaunch/记录器/模拟电机日志、控制器状态、进程信息 |
| `analysis/` | 每用例 summary+图，`aggregate.md`、`summary_all.json`、`verify_real.json` |

## 用例

| 用例 | 内容 |
|---|---|
| `chain_static` | 2 s 建立 + 8 s 零指令：验证反馈、零速、odom 冻结、PID 闩锁 |
| `chain_steps` | vx±0.3 / vy0.3 / wz0.5 / vx1.0 阶跃，验证四轮符号、传动比、PID、odom |
| `chain_official` | 同 `chain_steps`，但用正式 `launch/run_real.launch`（`rviz:=false keyboard:=false`） |
| `chain_timeout` | 只发 1 帧 0.3 m/s 后沉默 8 s |
| `chain_can_loss` | 0.2 m/s 行驶中停发 2 s 反馈，验证 `rm_hw` halted、控制器积分/恢复 |

## 模拟电机参数

从 `actuator_coefficient.yaml` 读 `rm_3508` 的 `act2pos=2π/8192`、`act2vel=2π/60`、
`act2effort=1.907e-5`、`effort2act=52437.6`、`max_out=16384`。电机模型：

```
J = 2e-5 kg·m², b = 3.5e-4 N·m·s/rad, tau_c = 0.004 N·m
J*w_dot = Kt*I - b*w - tau_c*sign(w)
```

反馈：编码器积分、rpm、电流（2 ms 一阶）、温度。参数可用命令行改，报告里会打印实际值。

## 注意

- 这是**链路级** HIL：四个轮子互不耦合、没有地面反力，轮速/odom 能反映 CAN 与控制器链路，
  但不代表实车轨迹精度。
- `can0` 是 vcan，不模拟 CAN 位速率、仲裁、错误帧、总线负载。
- 模拟器是 Python，1 kHz 平均可达但 p99≈1 ms、偶发 3–23 ms；`rm_hw` 的
  `cycle_time_error_threshold=0.001` 在最终矩阵里没有报 cycle warning，但不能当作硬实时保证。
