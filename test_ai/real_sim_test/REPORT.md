# 英雄底盘控制器实车链路模拟测试报告

> **被测对象**：`src/hero_chassis_controller`，git HEAD `5374702`。
> `git diff 49bad32..5374702 -- src include config launch` 为空——本报告对应的控制器代码/配置
> 与上一轮仿真测试（`sim_test/`，HEAD `49bad32`）**完全相同**，新增提交只动了 `test_ai/`。
> **测试日期**：2026-11-29
> **环境**：Docker 容器 `ros1`（ROS Noetic），`rm_hw` 0.1.20，`can0` = Linux `vcan`，
> 正式 `launch/run_real.launch` + `config/controllers_real.yaml` + `config/hero_hw.yaml`。
> **约束**：未修改任何源码/头文件/正式配置。所有新增文件在 `test_ai/real_sim_test/`。
> **数据规模**：5 个用例、102.2 s 墙钟、20 205 行控制器侧同步数据、122 325 帧 0x200 指令、
> 578 832 帧电机反馈、68 MB 原始数据。

---

## 0. 结论速览

### 0.1 实车链路是否完整跑通？

**完整跑通，而且是用正式 `run_real.launch` 跑的。** 链路每一环都有实测证据：

| 环节 | 实测证据 |
|---|---|
| 正式 launch → `rm_hw` | `Successfully connected to can0`，1 kHz 控制循环，无 fatal |
| `rm_hw` → 4 个 M3508 | `0x200` 指令帧 122 325 帧；4 个电机 ID `0x201~0x204` 全部在线 |
| 模拟电机 → `rm_hw` | 反馈 578 832 帧；`/actuator_states.frequency` **997–1003 Hz**，温度 30–31 °C，`halted=false` |
| 传动/单位换算 | `joint_velocity = actuator_velocity / 19.2032` 中位数 **1.0000**；`joint_effort = motor_effort × 19.2032` 中位数 **1.000** |
| 控制器 → ros_control | 2 个控制器 `running`，控制器认领 4 个 `EffortJointInterface` 关节 |
| 闭环 → odom/tf | 0.3 m/s 指令：关节 3.883 rad/s、odom 0.296 m/s；odom 与 joint FK 误差 ≤1.5 mm/s |
| 故障行为 | 反馈中断 2 s：`rm_hw` 在 **0.110 s** 置 `halted`；恢复后 **0.005 s** 解除 |

### 0.2 链路本身之外发现的问题

| 级别 | 问题 | 证据 |
|---|---|---|
| **P0** | 仍然没有 cmd_vel 看门狗 | 只发 1 帧 0.3 m/s 后沉默 8 s，odom 仍以 **0.2976 m/s** 走 **2.057 m**，显式 0 后 0.217 s 才停 |
| **P1** | CAN 反馈丢失时控制器积分饱和，恢复瞬间“窜车” | 反馈丢 2 s → PID 原始输出 7.095 N·m（被限幅到 5）；恢复后关节速度冲到 **6.722 rad/s**（目标 2.623，**2.56×**），0.165 s 才回到 ±10% |
| **P1** | 实车配置的 `k_effective=0`、`wheel_radius_effective=0`，运行时回退到名义值 | `controllers_real.yaml` 未标定；odom 比例是否匹配实车未知，建议实测标定 |
| **P2** | `i_clamp=±0.8` 在本次电机模型负载下限制了积分补偿 | 0.3 m/s 稳态误差 −1.3%；1.0 m/s 误差 −2.9%；1.0 m/s 时负载约 1.72 N·m > 0.8，P 项无法完全补足 |
| **P2** | `rm_hw` 在全部电机 `halted` 时**不发 0x200**，电机按“无指令”处理 | 反馈丢失期间模拟器在 20 ms 后把电流归零；真实 C620 在丢帧时的行为需上机确认 |
| **P2** | 实时优先级未建立 + Python 模拟器抖 | `Failed to set threads priority`；p99 1.02–1.04 ms，max 3.38–23.4 ms；最终矩阵 0 次 cycle warning，但不能当硬实时 |
| **P3** | `/actuator_states` 数组顺序来自 `unordered_map`，不是固定顺序 | 实测顺序 right_front/right_back/left_front/left_back；必须按 `name` 映射（测试已这样做） |

### 0.3 一句话总结

**CAN/传动/ros_control/控制器这条实车链路已经证明能完整闭环，单位、符号、传动比、力矩换算全部对得上；
但上实车前必须补 cmd_vel 看门狗和 CAN 反馈丢失时的抗积分饱和策略，并完成实车 `k/r` 标定。**

---

## 1. 实车链路与代码解读

### 1.1 数据流

```
/cmd_vel (geometry_msgs/Twist)
   │  50 Hz
   ▼
HeroChassisController::doCmdVelCallback
   │
   ▼  1 kHz（由 rm_hw 的 RmRobotHWLoop 驱动 controller_manager->update）
HeroChassisController::update
   │  getTargetVelocity(mode=0) → 低通 → 正运动学 → 加速度限幅
   │  静止判断 → odom 积分/冻结 → 广播 odom->base_link
   │  IK → 4×PID → setCommand(effort, N·m @ joint)
   ▼
hardware_interface::EffortJointInterface（4 个 wheel joint）
   ▼
RmRobotHW::write
   │  jnt_to_act_effort_->propagate()   // SimpleTransmission
   │  enforceLimits(period)             // joint effort limit = 5 N·m
   │  CAN: minAbs(effort2act * act_effort, 16384)
   ▼
CanBus::write  →  can0: 0x200, 8 bytes, int16×4（大端）
   ▼
motor_emulator.py（4×M3508/C620 模型，1 kHz）
   ▼
can0: 0x201~0x204, [q_raw, qd_raw, cur_raw, temp, 0]（大端）
   ▼
CanBus::read  →  ActData{q, qd, cur, temp, pos, vel, effort}
   │  act2pos=2π/8192, act2vel=2π/60, act2effort=1.907e-5
   │  LP 150 Hz；多圈展开；age>0.1 s 或 temp>99 → halted
   ▼
ActuatorToJointStateInterface（SimpleTransmission: joint = act/19.2032）
   ▼
joint_state_controller (200 Hz) + EffortJointInterface 反馈
   ▼
控制器：PID/odom/tf
```

另外 `/actuator_states` 以约 **95 Hz** 发布每个电机的原始编码器/转速/电流/温度/频率/
`commanded_effort`/`executed_effort`/`halted`，是排查实车链路最有用的原始遥测。

### 1.2 `rm_hw` 的 1 kHz 循环

`RmRobotHWLoop::update()` 固定顺序：

```
read(ros::Time::now(), elapsed)      // CAN 读 + act→joint 传播 + 把 joint cmd 清 0
controller_manager_->update(...)     // 控制器写 joint effort
write(...)                            // joint→act 传播 + 限幅 + CAN 写
sleep_until(current_time + 1/loop_hz) // 1 ms
```

- `cycle_time_error_threshold=0.001`：单周期超过 2 ms 会打 WARN。
- `read()` 里把 4 个 joint command 清 0，是为了“没有控制器时不会保持旧力矩”；随后
  `controller_manager_->update()` 会重新写入。
- 本测试最终矩阵 **0 次 cycle warning**；之前手工探针在高负载瞬间出现过 2 次 2.2/3.6 ms 警告。

### 1.3 CAN 协议与换算（`can_bus.cpp`）

**指令帧 0x200（ID 1–4）**：

```
data[2i]   = (int16_t)cmd >> 8
data[2i+1] = (int16_t)cmd & 0xFF
cmd = minAbs(effort2act * act_effort, max_out)
```

`rm_3508`：`effort2act=52437.561519`、`max_out=16384`。
控制器关节力矩 5 N·m → 经过 19.2032 传动 → 电机 0.2604 N·m → raw ≈ **13653**，
与 CAN 丢失恢复时模拟器抓到的 13653 完全一致。

**反馈帧 0x201~0x204**：

| 字节 | 内容 | 换算 |
|---|---|---|
| 0–1 | 编码器 q_raw（uint16, 0–8191） | `pos = 2π/8192 × (q_raw + 8191×circle)` |
| 2–3 | 转速 qd_raw（int16, rpm） | `vel = 2π/60 × qd_raw` |
| 4–5 | 电流 cur_raw（int16, ±16384） | `effort = 1.90702994e-5 × cur` |
| 6 | 温度（uint8） | `>99 °C` → halted |
| 7 | 0 | — |

`rm_hw` 对同一电机两帧间隔 <0.5 ms 会丢弃；`frequency=1/(stamp-last)`；
速度再经过 `lp_cutoff_frequency=150 Hz` 的一阶低通。

### 1.4 传动：`SimpleTransmission` 19.2032

URDF 里四个轮子的 transmission 是：

```xml
<type>transmission_interface/SimpleTransmission</type>
<actuator name="left_front_wheel_motor">
  <mechanicalReduction>19.2032</mechanicalReduction>
</actuator>
<joint name="left_front_wheel_joint"> ...
```

右侧两个轮子的 reduction 为 **负值**（`right_front=-19.2032`、`right_back=-19.2032`）。因此：

```
joint_velocity = actuator_velocity / reduction
joint_effort   = actuator_effort   × reduction
```

- 前进时左电机 +74.98 rad/s、右电机 −74.98 rad/s，四个 joint 都是 +3.904 rad/s。
- 电机力矩左 +0.03027 N·m、右 −0.03027 N·m，四个 joint 都是 +0.580 N·m。
- 实测 joint/actuator 比值中位数 **1.0000**，effort 比值 **1.000**。

> 注意：`rm_description_for_task` 用的是标准 `SimpleTransmission`，不是 `rm_hw` 自带的
> `MultiActuatorTransmission`。`TransmissionInterfaceLoader` 会按 URDF 的 `<type>` 加载
> 标准 `SimpleTransmissionLoader`，所以链路能跑通；这也意味着 `rm_hw` 的 MultiActuator
> 插件（要求 `<role>main</role>`）在本套 URDF 下没有被使用。

### 1.5 控制器侧（正式实车配置）

`controllers_real.yaml`：

| 参数 | 值 |
|---|---|
| mode | **0**（本体系速度） |
| wheel_radius / wheel_radius_effective | 0.07625 / **0.0（未标定）** |
| wheel_base / wheel_track | 0.4 / 0.4 |
| k_effective | **0.0（未标定）** |
| effort_limit | 5.0 N·m |
| line / angular accel | 1.5 m/s² / 2.0 rad/s² |
| fc | 10 Hz |
| PID | p=2.4, i=0.8, i_clamp=±0.8, antiwindup=true |
| rest | pid 1.0/1.5/0.10/rot0.3；odom 0.5/1.0/0.05 |

`k_effective=0`、`wheel_radius_effective=0` 在代码里会回退为：

```
k = (wheel_base + wheel_track)/2 = 0.4
r = wheel_radius = 0.07625
```

所以本次测试所有 IK/FK 都按 `k=0.4, r=0.07625` 计算。**实车 odom 比例完全取决于这两个名义值，
没有经过实车标定**——这是上实车前需要补的（P1/P2）。

### 1.6 失联/饱和保护（本次故障测试的关键）

- `RmRobotHW::read()`：`halted = (now - stamp) > 0.1 || temp > 99`；halted 时把 `seq=0`、
  `vel=0`、`effort=0`、`calibrated=false`。
- `CanBus::write()`：**`if (item.second.halted) continue;`**；如果四个电机全部 halted，
  `has_write_frame0=false`，**整个 0x200 帧都不发**。
- 因此反馈丢失 0.1 s 后：`rm_hw` 上报的 joint 速度变 0（odom 冻结），同时不再向电机发电流指令；
  电机（按本次模拟器）在 20 ms 无指令后电流归零、滑行。
- 但控制器收到的 joint 速度是 0，目标仍是 0.2 m/s → PID 积分继续累积到限幅。
  反馈恢复瞬间，`rm_hw` 把积压的 5 N·m 指令一次性发出去（13653 raw，持续约 9 ms），
  造成速度尖峰。这个“上报 0 + 停发指令 + 控制器积分”的组合是 P1 的根因。

> 真实 C620 在“完全没有 0x200 帧”时是保持最后电流、归零还是进入保护，取决于电调固件；
> 本次模拟器按“20 ms 无指令 → 电流 0”处理。上实车前应在台架上确认这一行为。

---

## 2. 模拟电机脚本（唯一的电机模拟文件）

`scripts/motor_emulator.py`，一个 Python 文件，不依赖 ROS，只依赖 PyYAML + SocketCAN。

### 2.1 配置来源

- 从正式 `config/hero_hw.yaml` 读 `rm_hw.actuators`，只模拟 `bus: can0` 上的 4 个电机：
  `0x201 left_front`、`0x202 right_front`、`0x203 left_back`、`0x204 right_back`。
- 从 `rm_hw/config/actuator_coefficient.yaml` 读 `rm_3508` 的 5 个系数，和 `rm_hw` 完全一致。
- 因此如果正式配置改了电机 ID/类型/系数，模拟器会自动跟随，不用改脚本。

### 2.2 协议实现

- 打开 `socket(AF_CAN, SOCK_RAW, CAN_RAW)` 并 bind `can0`；
- 非阻塞收帧：解析 `0x200`（ID 1–4）/`0x1FF`（ID 5–8），大端 int16，按 `2*i` 取第 i 个电机；
- 每 1 ms 给 4 个电机各发一帧反馈 `>HhhBB`（q_raw, qd_raw, cur_raw, temp, 0）；
- 指令超过 20 ms 未更新 → 电流归零（模拟 C620 丢帧保护）；
- `--pause-file` 存在时**只停发反馈**，仍然接收指令/积分（用于 CAN 丢失测试）。

### 2.3 电机模型

```
J·ω̇ = Kt·I − b·ω − τ_c·sign(ω)
Kt·I = raw × act2effort
J = 2e-5 kg·m², b = 3.5e-4 N·m·s/rad, τ_c = 0.004 N·m
```

- 转速上限 1200 rad/s；
- 编码器 `angle/act2pos mod 8192`；
- 电流反馈一阶滞后 2 ms；
- 温度：`|I|²` 加热 + 向 30 °C 散热，上限 95 °C。

> 这是**单个电机**模型：四个轮子互不耦合、没有地面反力/车体惯量。它验证的是
> “CAN 指令→电机→反馈→rm_hw→控制器”的链路，不是底盘轨迹动力学。

### 2.4 时序与日志

- 1 kHz 目标；实测 146 708 个周期，平均 **1000.0 Hz**，p99 **1.02–1.04 ms**，
  max **3.38–23.4 ms**（max 出现在启动/退出瞬间）；
- CSV 每周期一行：指令 raw、电机转速、轮速换算、电流、温度、编码器；
- summary JSON：周期数、平均频率、p99/max dt、收/发帧数、暂停秒数、每电机最终状态；
- 5 个用例合计：**122 325 帧 0x200 指令、578 832 帧反馈、2 s 反馈暂停**。

---

## 3. 测试方法

### 3.1 环境与启动

- `can0` 是宿主机已有的 `vcan`（`/sys/devices/virtual/net/can0`）；容器 host network，
  模拟器与 `rm_hw` 都 bind 同一个 `can0`。
- 测试 bringup（`launch/bringup_real.launch`）与正式 `run_real.launch` 等价：
  同一 `robot_description`（`use_simulation:=false, roller_type:=realistic`）、
  同一 `hero_hw.yaml`、同一 `controllers_real.yaml`、同一 `rm_hw` 节点；
  只是 rviz/keyboard 关闭、参数文件只读加载。
- `chain_official` 用例直接调用正式：
  `roslaunch hero_chassis_controller run_real.launch rviz:=false keyboard:=false spawn:=true`。
- 启动顺序：先起模拟电机（保证 `rm_hw` 初始化时已有反馈）→ 起 rm_hw/控制器 →
  等控制器和 `/actuator_states` 就绪 → 起场景记录器。
- 每个用例结束都杀干净 rm_hw/roslaunch/模拟器，不动 `can0`。

### 3.2 记录

`scripts/recorder.py`（200 Hz，墙钟）：

- 订阅 `/odom`、`/joint_states`、`/actuator_states`、`/tf`、4 路 PID state；
- 发布 `/cmd_vel`（50 Hz，`publish: once` 的相位只发 1 帧）；
- 记录每行带 `t_wall`、`t_rel` 和各类消息的原始 stamp；
- `can_pause` 相位在 `pause-file` 路径创建/删除文件，模拟器据此停/恢复反馈；
- 结束时写 meta（消息计数、事件、行数、时长）。

### 3.3 用例矩阵

| 用例 | 时长 | 内容 |
|---|---|---|
| `chain_static` | 10 s | 2 s 建立 + 8 s 零指令 |
| `chain_steps` | 32 s | 0.3 前进/后退、0.3 横移、0.5 自转、1.0 高速 |
| `chain_official` | 32 s | 同 `chain_steps`，但走正式 `run_real.launch` |
| `chain_timeout` | 13 s | 单帧 0.3 m/s 后沉默 8 s，再显式 0 |
| `chain_can_loss` | 14 s | 0.2 m/s 行驶中停发 2 s 反馈，再恢复 |

### 3.4 数据可信度

- `analysis/verify_real.json`（`scripts/verify_real.py`）：
  - git 已跟踪文件 **clean**，只有未跟踪的 `test_ai/real_sim_test/`；
  - 运行时 `rosparam dump` 与 `controllers_real.yaml` **50 个叶子键零差异**；
  - 与 `hero_hw.yaml` **20 个叶子键零差异**；
  - 与 `actuator_coefficient.yaml` 的 `rm_3508` 系数零差异；
  - `.so` 晚于全部源码，含当前参数名；
  - 2 个控制器 `running`，认领 4 个 wheel joint；
  - `can0` 为虚拟网卡。
  - **PASS**。

---

## 4. 测试结果

### 4.1 链路健康

| 用例 | wall | 行数 | actuator 发布 | 反馈频率 | 温度 | halted | 控制器 | Cycle WARN | rm_hw CPU |
|---|---|---|---|---|---|---|---|---|---|
| chain_static | 10.2 s | 2 001 | 95.3 Hz | 1003 Hz | 30 °C | 0 | 2 running | 0 | — |
| chain_steps | 32.2 s | 6 401 | 94.7 Hz | 1002 Hz | 31 °C | 0 | 2 running | 0 | — |
| chain_official | 32.3 s | 6 401 | 94.8 Hz | 1002 Hz | 31 °C | 0 | 2 running | 0 | **0.23 核** |
| chain_timeout | 13.2 s | 2 601 | 95.0 Hz | 1000 Hz | 30 °C | 0 | 2 running | 0 | — |
| chain_can_loss | 14.2 s | 2 801 | 94.8 Hz | 997 Hz | 30 °C | 0.135 | 2 running | 0 | — |

- 5 个用例都满足：4 个电机 ID `0x201~0x204` 全部在线、`halted=false`（正常段）、
  无 NaN、无 fatal、控制器 2 个 running、4 个关节被认领。
- `/joint_states` 回调 200 Hz；`/odom`/`/tf` 由 rm_hw 1 kHz 循环驱动，记录器回调约 950 Hz，
  CSV 采样间隔 5.27 ms；`/actuator_states` 约 95 Hz。
- 模拟器 p99 1.02–1.04 ms，平均 1000.0 Hz。

### 4.2 静置（`chain_static`）

![chain_static](analysis/chain_static/static.png)

- odom 位姿最大绝对值为 **0 / 0 / 0**；四个 joint 速度最大 **0**；四个电机转速最大 **0**。
- `halted=0`，反馈频率 1003 Hz，温度 30 °C。
- **PID state 消息数 = 0**：零指令 + 零轮速 → `pid_rest` 闩锁，PID 不计算，符合设计。
- 说明“零指令下反馈/odom/静止闩锁”在实车链路上也正常。

### 4.3 六向阶跃与高速（`chain_steps` / `chain_official`）

![joint tracking](analysis/chain_steps/joints.png)

| 相位 | 指令 | 关节目标 | 关节实测(末尾0.5s) | 关节误差 | odom 实测 | odom 误差 | 上升时间 | 斜率 | PID峰值 |
|---|---|---|---|---|---|---|---|---|---|
| vx_pos | +0.300 | 3.934 | 3.883 | −0.052 (−1.3%) | 0.296 | −0.004 (−1.3%) | 0.160 s | 18.44 | 0.580 |
| vx_neg | −0.300 | −3.934 | −3.883 | +0.052 (+1.3%) | −0.296 | +0.004 | 0.160 s | 18.47 | 0.580 |
| vy_pos | +0.300 (vy) | −3.934 (lf) | −3.883 | +0.052 | 0.296 (vy) | −0.004 | 0.160 s | 18.34 | 0.581 |
| wz_pos | +0.500 | −2.623 (lf) | −2.586 | +0.037 (−1.4%) | 0.493 | −0.007 (−1.4%) | 0.210 s | 9.91 | 0.413 |
| vx_fast | +1.000 | 13.115 | 12.731 | −0.384 (−2.9%) | 0.971 | −0.029 (−2.9%) | 0.550 s | 18.85 | 1.723 |

- **四轮符号全部正确**：前进四轮同号；横移 lf/rb 为负、lb/rf 为正；自转 lf/lb 为负、
  rf/rb 为正。目标与实际同号，说明 URDF 传动符号、CAN ID 映射、轮序都正确。
- 理论 10–90% 上升：`0.3/1.5` 对应 0.16 s，实测 0.160 s；`1.0/1.5` 对应 0.56 s，实测 0.550 s；
  `0.5/2.0` 对应 0.20 s，实测 0.210 s。
- 斜率：前进理论 `1.5/0.07625=19.67 rad/s²`，实测 18.44（−6.3%）；自转理论
  `2.0×0.4/0.07625=10.49`，实测 9.91（−5.6%）。差异来自控制器 10 Hz 低通和
  `rm_hw` 150 Hz 低通，不是限幅失效。
- **稳态误差 −1.3%（0.3 m/s）/−2.9%（1.0 m/s）**：见 4.6 分析；这是本次电机模型负载 +
  `i_clamp=0.8` 的结果，不是 CAN/传动问题（odom 与 joint 同比例偏低）。
- PID 原始输出峰值 0.41–1.72 N·m，远低于 5 N·m 限幅，正常工况没有削顶。

![step response](analysis/chain_steps/steps.png)

**正式 launch 对照**：`chain_official` 的关节/odom/上升时间与 `chain_steps` 完全一致
（差异 <0.001 / <0.01 s），说明正式 `run_real.launch` 与测试 bringup 行为一致。

### 4.4 传动与力矩链一致性

![effort chain](analysis/chain_steps/effort.png)

| 检查 | 结果 |
|---|---|
| `joint / (actuator / reduction)` | 四个轮子中位数 **1.0000**；p99 偏差 0.068–0.117（来自 100 Hz actuator 与 200 Hz joint 的采样错位，不是真实换算误差） |
| `joint_effort / (executed_effort × reduction)` | 中位数 **1.000**（`chain_can_loss` 0.999，瞬态采样） |
| odom twist vs joint FK | 均值误差 vx **1.4–1.5 mm/s**、vy **0.3 mm/s**、wz **0.9 mrad/s**（约 0.5%） |
| 电机 effort 示例 | 前进 0.3 m/s：motor ±0.03027 N·m × 19.2032 = joint **0.580 N·m**，与 `joint_states.effort` 一致 |

### 4.5 cmd_vel 超时（P0）

![timeout](analysis/chain_timeout/timeout.png)

- 只发 **1 帧** `vx=0.3`，随后 8 s 不再发任何 `/cmd_vel`。
- 最后 3 s odom vx **0.2976 m/s**；8 s 位移 **2.057 m**；`joint_lf` 3.904 rad/s。
- 直到 10 s 显式发 0，才在 **0.217 s** 内按 1.5 m/s² 斜坡停到 0。
- **没有看门狗**，与仿真测试结论一致；实车键盘 teleop 按一下 `w` 会一直跑。

### 4.6 CAN 反馈丢失（P1）

![can loss](analysis/chain_can_loss/can_loss.png)

场景：0.2 m/s 行驶中，`can_pause` 相位让模拟器停发反馈 2 s（`0x200` 指令仍在发），然后恢复。

| 指标 | 实测 |
|---|---|
| `rm_hw` 置 `halted` 延迟 | **0.110 s**（阈值 0.1 s + 1 ms 循环） |
| 恢复后 `halted` 清除延迟 | **0.005 s** |
| 丢失期间控制器看到的 joint 速度 | 0（`rm_hw` 把 halted 电机 vel/effort 置 0） |
| 丢失期间 odom vx | ≈0（odom 冻结，位移只走了 0.0223 m） |
| 丢失期间 PID 原始输出峰值 / 末态 i_error | **7.095 N·m** / **1.000**（i_term 被 ±0.8 限幅） |
| 恢复后关节速度峰值 | **6.722 rad/s**（目标 2.623，**2.56×**） |
| 恢复到 ±10% 并保持 0.3 s | **0.165 s** |
| 暂停期间 odom 位移 / 模拟电机实际位移 | 0.0223 m / **0.0295 m** |
| 暂停期间电机轮速峰值 / 恢复后峰值 | 2.561 / **6.849 rad/s** |
| 恢复瞬间 `rm_hw` 发出的 0x200 电流 | **13653 raw**（= 5 N·m joint），持续约 **9 ms** |

**机理**：

1. 反馈断 → 0.1 s 后 `halted` → `rm_hw` 上报 joint 速度 0、effort 0，并**停止发送 0x200**；
2. 控制器看到“轮子不动、目标 0.2”，PID 积分继续涨到 i_term 正饱和，原始输出 7.1，
   但 `effort_limit=5` 把它夹到 5 N·m；
3. 反馈恢复 → `halted` 立刻清除 → `rm_hw` 把积压的 5 N·m 发出去 9 ms →
   模拟电机在 9 ms 内从 ~0 冲到 ~130 rad/s 电机转速（≈6.8 rad/s 轮速）；
4. 控制器看到超速 → PID 反向 → 0.165 s 回到目标附近，但峰值已经是目标的 2.56 倍。

**这是本次最重要的实车风险**：如果真实 C620 在无帧时保持最后电流、或反馈丢失时间更长，
现象可能更严重；参数 `i_clamp=0.8` 并不能阻止 P 项在“速度为 0”时输出 6.3 N·m。
建议控制器侧检测 joint feedback 的 `halted`/新鲜度，在失联时把目标清零并 reset PID；
`rm_hw` 侧在 halted 时至少继续发 0 电流帧，而不是整帧不发。

### 4.7 稳态误差与 `i_clamp`

- 0.3 m/s：关节 3.883 vs 3.934（−1.3%）；odom 0.296（−1.3%）。
- 1.0 m/s：关节 12.731 vs 13.115（−2.9%）；odom 0.971（−2.9%）。
- 模拟电机在 0.3 m/s 的负载约 `(3.5e-4×74.98 + 0.004)×19.2032 = 0.58 N·m`
  （关节侧），1.0 m/s 约 **1.72 N·m**。
- `i_clamp=±0.8` 是积分项上限；1.0 m/s 时积分最多只能补 0.8 N·m，剩余 0.9 N·m 必须由
  P 项（p=2.4）用约 0.38 rad/s 误差换，正好对应 −2.9%。
- 0.3 m/s 时积分上限够，但 5 s 相位内还没完全收敛（积分收敛需要十几秒），所以也差 1.3%。
- 这是**电机模型负载 + PID 参数**的结果，不是 CAN/传动链问题（odom 与 joint 同比例）。
  实车负载不同，上机后应用实测负载重新看 `i_clamp`；地面负载大时建议加前馈或提高 i_clamp。

### 4.8 资源与时序

- `rm_hw` CPU **0.23 核**，模拟器 **0.10 核**（`chain_official`，35.7 s）。
- 模拟器 146 708 周期，平均 1000.0 Hz，p99 1.02–1.04 ms，max 3.38–23.4 ms；
  `rm_hw` 最终矩阵 **0 次 cycle warning**。
- `Failed to set threads priority`：每个用例 1 次。容器没有实时权限；实车需要配置
  `SCHED_FIFO`（`ulimit -r`/用户组/cap）才能让 1 kHz 线程真正实时。
- 所有用例 `fatal_errors=0`、`nan_cells=0`。

---

## 5. 问题与建议

### P0 — cmd_vel 看门狗（必须）

**证据**：单帧 0.3 m/s → 8 s 走 2.057 m（§4.5）。
**建议**：控制器回调记录 `last_cmd_time`，`update()` 里超过 0.1–0.2 s 未收到就把
`chassis_velocity_cmd_` 清零（或按可配置减速度停车）；同时修 `keyboard.cpp` 的“按一下只发一帧”。

### P1 — CAN 反馈丢失的积分饱和/恢复窜车

**证据**：halted 0.110 s；恢复峰值 6.722 rad/s（2.56×），PID 原始 7.095 N·m，恢复 0.165 s（§4.6）。
**建议**：

1. 控制器检测反馈新鲜度/`halted`：失联时**立即把目标清零并 reset PID**，不要拿“0 速度”当真实反馈；
2. `rm_hw` 在全部电机 halted 时继续发 **0 电流** 0x200，避免“没帧”导致电调行为不确定；
3. 恢复时对 effort 做斜坡/限幅（如 5→0 N·m 的 slew rate），不要一次性把积压的 5 N·m 打出去；
4. 上实车前确认 C620 在“无 0x200”时的固件行为（保持/归零/保护），据此调整 `rm_hw`。

### P1 — 实车里程计未标定

**证据**：`controllers_real.yaml` 的 `k_effective=0`、`wheel_radius_effective=0`，
运行时回退 `k=0.4, r=0.07625`（§1.5）。
**建议**：按 `sim_test/` 的方法做直线/横移/自转标定（或直接沿用仿真的 0.3974/0.0761 作为初值），
在实车地面用卷尺/角度测出 `k`、`r`；否则 mode=1/世界系控制的方向误差会直接等于航向误差。

### P2 — PID 积分限幅与负载

**证据**：0.3 m/s −1.3%、1.0 m/s −2.9%；1.0 m/s 负载约 1.72 N·m > `i_clamp=0.8`（§4.7）。
**建议**：实车测负载后调整 `i_clamp`（例如 1.5–2.0）或加速度前馈；不要在没测负载前盲目加大 p。

### P2 — 实时优先级与模拟器抖动

**证据**：`Failed to set threads priority`；Python 模拟器 p99 1.02 ms、max 3.38–23.4 ms（§4.8）。
**建议**：

1. 实车/台架给 `rm_hw` 配 `SCHED_FIFO` 和 `mlockall`（`rm_hw` 已尝试设优先级，但需要权限）；
2. 最终 HIL 建议用 C++ 模拟器或真实 CAN 适配器，Python 1 kHz 只适合链路功能验证；
3. 观察 `cycle_time_error_threshold` 警告，长期为 0 才说明时序有余量。

### P2 — 模拟器/CAN 模型边界

- `can0` 是 vcan：没有位速率、仲裁、错误帧、总线负载、收发延迟；
- 电机模型没有车体/地面耦合；
- C620 丢帧行为是假设（20 ms 归零）。

**建议**：本报告只用于证明“链路和换算正确”；实车动力学/极限工况需上台架或实车。

### P3 — 其他

- `/actuator_states` 的数组顺序是 `unordered_map` 顺序（实测 right_front/right_back/left_front/left_back），
  任何订阅者必须按 `name` 映射，不要按下标。
- 退出时 `controller_spawner` 会打一条 “unable to connect to service ... Connection reset by peer”，
  是 `rm_hw` 先被杀导致的收尾噪声，不是运行期故障。
- `/odom`、`/tf` 仍按 1 kHz 发布（与仿真一致）；实车可考虑节流到 50–100 Hz。

---

## 6. 结论

1. **实车链路完整跑通**：正式 `run_real.launch` → `rm_hw` 1 kHz → CAN 0x200/0x201-0x204 →
   SimpleTransmission 19.2032 → `joint_states` → 控制器 PID/odom/tf，全部有数据支撑。
2. **换算完全正确**：joint/actuator 速度比中位数 1.0000、力矩比 1.000、odom-FK 误差约 0.5%；
   四轮符号、CAN ID、传动符号都对。
3. **控制器在实车链路上能稳定闭环**：0.3 m/s 关节 −1.3%、1.0 m/s −2.9%（本次电机模型负载），
   上升时间与加速度限幅一致，无 fatal/NaN/cycle warning。
4. **上实车前必须处理三件事**：① cmd_vel 看门狗；② CAN 反馈丢失时的抗积分饱和/恢复斜坡；
   ③ 实车 `k/r` 标定。否则会出现“按键后一直跑”“反馈恢复瞬间窜车”“odom 方向偏”三类问题。
5. **本次模拟器适合链路级 HIL，不适合替代实车动力学**：vcan + 单电机模型，不含地面反力；
   最终验证仍需台架/实车 CAN。

---

## 7. 复现与文件索引

```bash
T=/home/ros/catkin_ws/src/hero_chassis_controller/test_ai/real_sim_test

# 0) 确认 can0 是 vcan（当前环境已存在；换机时见 README 的创建命令）
ip -d link show can0 | grep -q vcan && echo vcan-ok

# 1) 5 个用例
$T/scripts/run_chain_case.sh chain_static 100
$T/scripts/run_chain_case.sh chain_steps 160
$T/scripts/run_chain_case.sh chain_official 160 official   # 正式 run_real.launch
$T/scripts/run_chain_case.sh chain_timeout 110
$T/scripts/run_chain_case.sh chain_can_loss 140

# 2) 分析 + 完整性核对
python3 $T/scripts/analyze.py
python3 $T/scripts/verify_real.py
```

- 主报告：`test_ai/real_sim_test/REPORT.md`（本文件）
- 说明：`test_ai/real_sim_test/README.md`
- 汇总：`test_ai/real_sim_test/analysis/aggregate.md`
- 每用例：`analysis/<case>/summary.json` + 图
- 原始数据：`data/<case>.csv`（控制器侧）、`data/<case>_emulator.csv`（电机侧 1 kHz）、
  `data/<case>_rosparams.yaml`、`data/<case>_cpu.json`
- 核对：`analysis/verify_real.json`（PASS）

### 附：原始数据索引

| 用例 | 墙钟 | 行数 | 关键图 |
|---|---|---|---|
| chain_static | 10.2 s | 2 001 | `analysis/chain_static/static.png` |
| chain_steps | 32.2 s | 6 401 | `analysis/chain_steps/joints.png`、`steps.png`、`effort.png` |
| chain_official | 32.3 s | 6 401 | 同 chain_steps |
| chain_timeout | 13.2 s | 2 601 | `analysis/chain_timeout/timeout.png` |
| chain_can_loss | 14.2 s | 2 801 | `analysis/chain_can_loss/can_loss.png` |

> 颜色约定：**蓝=实测/odom、黑虚线=指令/目标、红虚线=故障事件、橙=模拟器轮速**。
> 静态图里 odom/关节都是水平零线，不是没数据。
