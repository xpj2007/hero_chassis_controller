# 英雄底盘控制器 hero_chassis_controller 完整仿真测试报告

> **被测对象**：`src/hero_chassis_controller`，git HEAD `49bad32`（分支工作区干净）
> **测试日期**：2026-11-29
> **测试环境**：Docker 容器 `ros1`，ROS Noetic，Gazebo 11.15.1，`rm_robot_hw_sim` + `rm_description_for_task`（realistic roller）
> **约束**：未修改任何 C++/头文件、`config/*.yaml`、`launch/*.launch`。测试脚本、参数副本、原始数据、图表与本报告全部位于 `test_ai/sim_test/`。
> **可复现**：`test_ai/sim_test/README.md`，一键 `scripts/run_all.sh`。
> **数据规模**：11 个用例，457.9 s 仿真时间 / 879.3 s 墙钟，175 411 行同步 CSV，约 143 MB 原始数据。

---

## 0. 结论速览

### 0.1 总体评价

**控制器的核心功能在仿真里是正确的、指标很好**：六向运动学符号全对，单轴稳态速度跟踪误差 ≤0.6%（odom）
/ ≤1.7%（真值），加减速限幅实测 1.506–1.541 m/s²（配置 1.5）和 1.993–2.001 rad/s²（配置 2.0），
方形轨迹 4 条边 1.199–1.201 m（指令 1.2 m）、闭合误差 37.9 mm，静止闩锁后 69 s 真值漂移仅 1.39 mm / 0.101°。
没有出现 NaN、发散或控制器崩溃。

**真正的问题是四类**：

1. **没有 cmd_vel 看门狗**：只发 1 帧 `vx=0.3` 然后沉默 12 s，底盘仍以 0.300 m/s 走了 **3.30 m**，直到显式收到 0 才在 0.207 s 内停下（P0）。
2. **静止闩锁会“冻结 odom + 卸掉力矩”**：默认 0.5 m 落地工况下真值只漂 1.39 mm，但在“贴地出生”工况（0.1466 m）下 50 s 真值漂了 **114.13 mm / +2.22°**，而 odom 始终显示 0（P1）。
3. **单一 `k_effective` 无法覆盖偏航滑移的方向/工况差异**：odom/真值偏航比例在 +wz 时 0.969–0.985、−wz 时 0.991、边走边转（圆）时 **1.027**；4 圈方形后航向误差 **−4.56°**，一圈圆后 **+7.74°**（P1）。
4. **斜向大速度触发执行器饱和后出现 34–36 Hz 极限环**：右前轮目标 49.9 rad/s（URDF 上限 50），
   力矩原始输出峰值 12.81 N·m（限幅 5 N·m，6.3% 采样削顶），左前/右后轮角速度峰峰值 15–17 rad/s 振荡；
   同时轮式 odom 与真值偏差达 **−15% / +34%**（P1，只在极端包络内出现）。

### 0.2 关键指标

| 测试项 | 实测 | 评价 |
|---|---|---|
| 六向阶跃（0.3 m/s / 0.5 rad/s，不含斜向） | 上升 0.155–0.198 s；10–90% 斜率 1.506–2.001；超调 0.5–3.0%；odom 稳态误差 ≤0.33% | 优 |
| 速度扫频 0.1–0.8 m/s / 0.2–1.2 rad/s | odom 误差 −1.11%…+0.02%，线性度贴合理想线 | 优 |
| 加减速限幅 | 1.506–1.541（配置 1.5）；1.993–2.001（配置 2.0） | 符合 |
| PID（p=2.4, i=0.8, i_clamp=0.8） | 稳态误差均值 0.026–0.078 rad/s；每次停车后积分清零（重启时 \|i_error\| 0.011–0.029，稳态 0.077–0.245） | 良好 |
| 静止闩锁（默认 0.5 m 落地） | 0.783 s 进入，持续 69.2 s；真值漂移 1.39 mm / +0.101°；odom 严格冻结 | 优（但见 P1） |
| 方形轨迹（4×1.2 m + 4×90°） | 边长 1.1992/1.1997/1.2012/1.2014 m；角 91.62/90.36/90.60°；闭合误差 37.9 mm（真值）/28.9 mm（odom） | 良好 |
| 圆形轨迹（R=0.6 m，一周） | 拟合半径 0.6275 m；闭合误差 143.3 mm（真值）/51.7 mm（odom）；航向差 7.74° | 良好 |
| mode=1 世界系速度（静态 yaw） | 本体系速度与 tf 期望方向差 2.02–2.38°（来自 odom 航向误差）；世界方向误差 1.96–2.40° | 符合 |
| mode=1 边走边转（8 s） | yaw 旋转 0→222.3° 时世界 +x 速度保持；GT 位移 (2.048, −0.046) m（方向 −1.29°），odom (2.054, 0.016) m（方向 +0.44°） | 优 |
| cmd 超时 | 单帧后 12 s 仍 0.2999 m/s，位移 3.304 m；显式 0 后 0.207 s 停 | **不合格（P0）** |
| 压力/饱和 | 2.0 m/s、3.0 rad/s 可稳定跟踪；斜向饱和时 34–36 Hz 极限环，力矩 ±5 N·m 削顶 | 风险（P1） |
| 数据/实时 | /odom、/tf、model_states 1 kHz；joint_states 200 Hz；TF/odom 位置差正常 <1e-3 m（压力工况 2.1e-3 m）；RTF 0.50–0.55；gzserver 1.15–1.18 核 | 正常 |

### 0.3 问题清单（详见第 4 节）

| 级别 | 问题 | 证据 |
|---|---|---|
| **P0** | 无 cmd_vel 超时看门狗 | `cmd_timeout`：单帧 0.3 m/s → 3.304 m |
| **P1** | 静止闩锁同时冻结 odom 并把力矩置 0，底盘可被接触蠕动带着走而 odom 不可见 | `lowspawn_static`：114.13 mm / +2.22° 对 odom 0 |
| **P1** | 轮式偏航比例工况相关，单一 `k_effective` 无法同时拟合正/反转与边走边转 | odom/GT 0.969–1.027；方形 4.56°、圆 7.74° |
| **P1** | mode=1 在 1 kHz 实时 update 里做 tf 查询；异常时静默回退为“把世界系当本体系” | 代码 `getTargetVelocity`，启动首周期 1 次 WARN |
| **P1** | 执行器饱和（轮速 50 rad/s + 力矩 5 N·m）后出现 34–36 Hz 极限环，odom 严重失真 | `mode0_stress/diag_fast` |
| **P2** | cmd_vel 回调与 update 无锁/无 RealtimeBuffer，存在数据竞争 | `doCmdVelCallback` vs `update` |
| **P2** | /odom 与 /tf 都按 1 kHz 无节流发布，实车上网络/CPU 负担大 | 实测 1000 Hz |
| **P2** | odom/TF 的 z 恒为 0（真值 base_link z≈0.1447 m），协方差全 0 | `broadcastTransform` / `publishOdometry` |
| **P2** | 参数加载无校验（几何为 0 会除零；fc≤0；effort_limit 无符号检查） | `loadParams` 全部 `return true` |
| **P3** | `key` 节点每次按键只发一帧、不回零重发，且 stdin EOF 时忙等（代码审查） | `keyboard.cpp` |

---

## 1. 被测代码逐文件解读

### 1.1 文件与职责

| 文件 | 行数 | 职责 |
|---|---|---|
| `include/hero_chassis_controller/hero_chassis_type.h` | 35 | `ChassisVelocity{vx,vy,wz}`、`WheelVelocity{lf,lb,rf,rb}`、`ChassisPose{x,y,yaw}`、`RestState{latched,timer}` |
| `include/.../hero_chassis_kinematics.h` / `src/...kinematics.cpp` | 21 / 26 | 麦克纳姆轮正/逆运动学；`k` 与 `wheel_radius` 的等效值处理 |
| `include/.../hero_chassis_odometry.h` / `src/...odometry.cpp` | 22 / 27 | 二维位姿积分（yaw 中点法）、yaw 归一化、`resetPose` |
| `include/.../hero_chassis_controller.h` | 158 | 参数结构、四路 PID 封装、控制器类成员 |
| `src/hero_chassis_controller.cpp` | 283 | 参数加载、`init`、1 kHz `update`、cmd 回调、odom/TF 发布、限幅/滤波/静止判断、插件导出 |
| `src/keyboard.cpp` | 67 | 键盘 teleop，向 `/cmd_vel` 发一帧 |
| `CMakeLists.txt` / `package.xml` / `hero_chassis_controller_plugins.xml` | — | 编译 `libhero_chassis_controller.so`，pluginlib 导出 `hero_chassis_controller/HeroChassisController` |

编译产物 `devel/lib/libhero_chassis_controller.so` 的 mtime 晚于全部 `.cpp/.h`，且包含当前源码里的
`pid_rest_rot_enter_threshold`、`odom_rest_exit_threshold`、`low_pass_filter_fc` 字符串，`verify_config.py` 通过。

### 1.2 轮序、坐标系与符号

- `WheelVelocity` 注释明确轮序 `[lf, lb, rf, rb]`；`update()` 里按 `left_front, left_back, right_front, right_back`
  的顺序填结构体，`setCommand` 也按同样顺序写回，四路 PID 与四个关节一一对应。
- 底盘系按 ROS REP-103：`+x` 向前、`+y` 向左、`+z` 向上，`+wz` 逆时针（左转）。
- 实测量纲：`vx=0.3 m/s` 时四轮 `joint_states.velocity≈3.93 rad/s`，与 `0.3/0.0761` 吻合，说明
  `rm_gazebo`/`transmission` 送到控制器的是**轮子侧角速度**，与控制器内部单位一致（不是电机侧）。

### 1.3 运动学

`init()`：

```cpp
wheel_radius_ = (wheel_radius_effective != 0.0) ? wheel_radius_effective : wheel_radius;
k_ = (k_effective != 0.0) ? k_effective : (wheel_base + wheel_track) / 2.0;
```

正运动学（`forwardKinematics`）：

```
vx = ( lf + lb + rf + rb) * r/4
vy = (-lf + lb + rf - rb) * r/4
wz = (-lf - lb + rf + rb) * r/(4k)
```

逆运动学（`inverseKinematics`）：

```
lf = (vx - vy - k*wz)/r
lb = (vx + vy - k*wz)/r
rf = (vx + vy + k*wz)/r
rb = (vx - vy + k*wz)/r
```

两组公式互为逆，符号对应“`+vy` 向左、`+wz` 左转”。四个轮子采用 O 型（X 型）布置的等效力臂
`k=(base+track)/2=0.4`；正式仿真参数用标定值 `k_effective=0.3974`、`wheel_radius_effective=0.0761`。

测试中六向运动方向、斜向组合方向全部正确，说明符号和轮序没有错（错误会立刻表现为“前进变横移”或“转向反”）。

### 1.4 里程计

`HeroChassisOdometry::updatePose` 用 yaw 中点法：

```
yaw_mid = yaw + 0.5*wz*dt
x += (vx*cos(yaw_mid) - vy*sin(yaw_mid))*dt
y += (vx*sin(yaw_mid) + vy*cos(yaw_mid))*dt
yaw += wz*dt;  yaw = atan2(sin(yaw), cos(yaw))   // 只在 |yaw|>π 时归一化
```

输入 `v = forwardKinematics(LPF(wheel_speed))`——**先低通再正解**，再积分。因此：

- 里程计速度天然带一阶低通滞后（fc=10 Hz → τ=15.9 ms）；
- 姿态只由轮速 yaw 分量积分，没有 IMU/视觉修正，滑移会直接进位置和航向；
- `/odom` 的 `twist` 发布的是这个滤波后的轮式速度，不是位姿差分；
- 静止闩锁时**不积分**，直接发布冻结位姿和零 twist（见 1.6）。

### 1.5 `update()` 控制链路（1 kHz）

按代码执行顺序：

```text
1) target  = getTargetVelocity(cmd, mode)
              mode!=0: odom_in_base = tf_buffer.lookupTransform(base_link, odom, Time(0), 0s)
                       target = R(-yaw_tf) * cmd      // cmd 视为 odom 系
              异常：ROS_WARN 后 return cmd          // 回退为“本体系指令”
2) w_meas  = 四个 joint.getVelocity()
3) w_meas  = lowPassFilter(w_meas, fc=10Hz, dt)     // 一阶低通，状态持久
4) v_meas  = forwardKinematics(w_meas)
5) v_applied = limitRate(target, v_applied, 1.5 m/s², 2.0 rad/s², dt)
               // 每轴 approach()，按 dt 线性逼近
6) pid_rest  = staticJudgment(v_applied, w_meas, enter=1.0, exit=1.5, debounce=0.10, rot<0.3)
   odom_rest = staticJudgment(v_applied, w_meas, enter=0.5, exit=1.0, debounce=0.05)
7) if odom_rest.latched:
        publish /odom(frozen_pose, twist=0)
   else:
        odometry.updatePose(v_meas, dt); publish /odom(pose, v_meas)
8) broadcast odom->base_link（冻结时也持续广播同一冻结位姿）
9) if pid_rest.latched:
        首次进入 reset() 四路 PID；四个关节 setCommand(0)；return
10) w_target = inverseKinematics(v_applied)
11) 四路 PID：err = w_target - w_meas → computeCommand → clamp(±effort_limit=5)
12) setCommand(四路 effort)
```

几个设计含义：

- **滤波位置**：`v_meas` 同时用于 PID 反馈、odom 积分和 odom twist 发布；fc=10 Hz 相当于给整个速度环
  加了 15.9 ms 惯性，阶跃上升沿会略缓，但对稳态精度没有影响（实测 10–90% 斜率仍精确等于加速度限幅）。
- **加速度限幅作用在目标上**，不作用在反馈上；因此阶跃指令下轮速目标本身就是斜坡，PID 不会看到大的瞬时误差
  （实测正常工况 PID 原始输出峰值只有 1.0–1.8 N·m，远低于 5 N·m 限幅）。
- **odom 闩锁与 PID 闩锁相互独立**：odom 用 0.5/1.0 rad/s 门限，PID 用 1.0/1.5 rad/s + 0.3 的旋转门限。
  默认落地工况里 PID 在 0.48 s 先闩锁，odom 在 0.783 s 后闩锁；两者之间 odom 仍在积分。
- **PID 闩锁时把力矩直接置 0**，不是“保持零速”的主动刹车；这是后面 P1 的根因。
- **PID 闩锁只 reset 一次**（`pid_rest_just_entered_`），解锁后 `pid_rest_just_entered_=false`，
  下次进入再 reset。实测每次重新起步时 `|i_error|` 都是 0.011–0.029，证明积分确实被清零。

### 1.6 静止判断的精确逻辑

```cpp
target_zero = |v_applied.vx| + |v_applied.vy| + |v_applied.wz| < 1e-6
wheel_sum   = |lf|+|lb|+|rf|+|rb|
wheel_rot   = |-lf-lb+rf+rb|
enter = target_zero && wheel_sum < enter_threshold && (rot_enter<0 || wheel_rot < rot_enter)
exit  = !target_zero || wheel_sum > exit_threshold

if (!latched) { timer = enter ? timer+dt : 0; if (timer>=debounce) latched=true; }
else if (exit) { latched=false; timer=0; }
```

- `target_zero` 用的是**加速度限幅后的** `v_applied`，所以指令回零后要等斜坡真正到 0 才可能进入
  （1.5 m/s² 下 0.3 m/s 需 0.2 s，2 rad/s² 下 0.5 rad/s 需 0.25 s）。
- `wheel_rot = |-lf-lb+rf+rb|` 对纯自转是 `4k·wz/r`，对纯前进和纯横移都恒为 0，所以 0.3 的门限
  实际只限制残余自转（纯横移不会被它拦住）；这是符合设计意图的。
- 退出是即时的：任何非零 `v_applied` 或 `wheel_sum > exit` 都会立刻解锁，没有“保持时间”。
- odom 闩锁的 `exit` 同样要求 `!target_zero`，所以收到新指令的同一个周期就会解锁，不会“卡死”。

### 1.7 PID 与限幅

- 每轮一个 `control_toolbox::Pid`，从 `controller_nh/<wheel>_wheel_pid` 读取 `p/i/d/i_clamp/antiwindup/publish_state`。
- 正式配置：`p=2.4, i=0.8, d=0, i_clamp=±0.8, antiwindup=true`。
- `clampEffort()` 在 `computeCommand()` 之后把输出夹到 `±effort_limit`（5 N·m）。
  注意 `control_toolbox` 的 `PidState.output` 是**夹紧前**的原始输出（实测最大 12.81 N·m），
  所以可以用它检测饱和；`joint_states.effort` 里确实能看到 ±5.000 的削顶样本。
- `i_clamp` 限制的是积分项；`antiwindup` 在输出饱和时抑制积分继续增长。

### 1.8 参数加载与默认值

`ChassisControllerConfig::loadParams()` 从控制器命名空间 `/controller/hero_chassis_controller` 读 20 个标量参数；
另有 4 个 PID 子命名空间（各 7 个键），配置合计 26 个键、50 个叶子键。所有 `param()` 都有默认值，但**没有合法性校验**，且函数恒返回 `true`：

- `wheel_radius=0`、`wheel_radius_effective=0` → IK 除零（得到 inf/nan）；
- `low_pass_filter_fc<=0` → `tau=1/(2πfc)` 除零/负数；
- `effort_limit<0`、`enter>exit` 等没有保护。

正式配置 `config/controllers_sim.yaml` 实际加载值（运行时 `rosparam dump` 逐项核对一致，50 个键零差异）：

| 参数 | 值 | 参数 | 值 |
|---|---|---|---|
| mode | **1**（世界系速度） | wheel_radius | 0.07625 |
| wheel_base / wheel_track | 0.4 / 0.4 | k_effective | 0.3974 |
| wheel_radius_effective | 0.0761 | effort_limit | 5.0 |
| chassis_line_accel_limit | 1.5 m/s² | chassis_angular_accel_limit | 2.0 rad/s² |
| low_pass_filter_fc | 10 Hz | pid_rest enter/exit/debounce | 1.0 / 1.5 / 0.10 |
| pid_rest_rot_enter_threshold | 0.3 | odom_rest enter/exit/debounce | 0.5 / 1.0 / 0.05 |
| 四轮 PID | p=2.4, i=0.8, d=0, i_clamp=±0.8, antiwindup=true | | |

`mode=1` 意味着**正式配置默认工作在“odom 系速度”模式**：`/cmd_vel` 的 `vx/vy` 被当作 odom/世界方向，
控制器用 `tf_buffer.lookupTransform(base_link, odom)` 的 yaw 旋到本体系。纯本体系运动学测试必须
用 `params/mode0.yaml`（只改 `mode`），否则转向后指令方向会跟着变。

### 1.9 与 ros_control / pluginlib 的衔接

- `hero_chassis_controller_plugins.xml` 把 `hero_chassis_controller/HeroChassisController` 注册为
  `controller_interface::ControllerBase`，库 `lib/libhero_chassis_controller.so`。
- `init()` 通过 `EffortJointInterface::getHandle()` 取 `left_front_wheel_joint`、`right_front_wheel_joint`、
  `left_back_wheel_joint`、`right_back_wheel_joint` 四个句柄；任一不存在会抛异常、控制器加载失败。
- 实测 `list_controllers`：`controller/hero_chassis_controller` 与 `controller/joint_state_controller` 均
  `running`，前者认领 4 个 `EffortJointInterface` 资源，与代码一致。
- `/odom` 与 `odom->base_link` 由控制器自己发布；`robot_state_publisher` 只补 `base_link->wheel` 静态/动态关节。

### 1.10 代码审查清单（与后文实测对应）

| # | 发现 | 类型 | 实测对应 |
|---|---|---|---|
| 1 | 无 cmd_vel 看门狗，`chassis_velocity_cmd_` 永远保持最后值 | 功能缺失 | §3.6：3.304 m |
| 2 | cmd 回调写、update 读，无锁/无 `RealtimeBuffer` | 实时安全 | 未直接触发，但代码事实 |
| 3 | mode=1 在 1 kHz 里做 tf 查询；失败回退 `cmd`，语义从“世界系”悄悄变成“本体系” | 实时安全/正确性 | 启动首周期 1 次 WARN；§3.5 |
| 4 | 静止闩锁 = odom 冻结 + 力矩 0，不是主动保持 | 功能设计 | §3.1：lowspawn 114 mm |
| 5 | 单一 `k`/`r` 拟合所有方向与工况 | 标定模型 | §3.2/§3.4：0.969–1.027 |
| 6 | 饱和后无降级策略（不限制轮速目标、不调增益） | 鲁棒性 | §3.7：34–36 Hz 极限环 |
| 7 | `/odom`、`/tf` 1 kHz 无节流；odom 协方差全 0；z 恒 0 | 性能/接口 | §3.8 |
| 8 | 参数无校验、零几何除零 | 健壮性 | 代码事实 |
| 9 | `key` 节点单帧发送、EOF 忙等 | 使用体验 | 代码审查（测试不启动 key） |
| 10 | 里程计只有轮速，无 IMU/滑移模型；静止时靠冻结掩盖漂移 | 模型局限 | §3.1/§3.4 |

---

## 2. 测试方法

### 2.1 约束与“测的就是当前代码/配置”核对

- 运行 `git status --porcelain --untracked-files=no`：**空**（只有未跟踪的 `test_ai/sim_test/` 新目录）。
- 运行时 `rosparam dump` 与 `config/controllers_sim.yaml` **50 个键逐项一致**。
- `.so` mtime 晚于全部源码，且 `strings` 含当前参数名。
- `controller_manager/list_controllers` 显示控制器 `running` 且认领 4 个关节。
- 结果见 `analysis/config_check.json`（`pass: true`）。

### 2.2 测试台

`launch/bringup.launch` 与正式 `launch/run_sim.launch` 等价：同一 URDF（`use_simulation:=true`，
`roller_type:=realistic`，16 roller/轮 × 4 = 64 个连续关节）、同一 `empty.world`、同一 spawn（z=0.5 m），
只是 `gui:=false`、不启动 `key`/`rviz`、参数文件可替换。世界以 `paused:=true` 启动，记录器**先**调 `/gazebo/unpause_physics`，**再**等话题就绪（暂停时话题不发布），
所以记录从 unpause 后约 20–40 ms 开始，落地过程基本完整，只损失最开始的一小段。

> 暂停时 Gazebo 不发布 `/odom`、`/joint_states`、`/model_states`，`controller_manager` 的 service 还会
> 永久阻塞（`probe_paused.sh` 实测）。所以记录器先 unpause 再等话题，`list_controllers` 放在跑完之后。

### 2.3 数据源、频率与时钟

| 信号 | 来源 | 实测频率 | 用途 |
|---|---|---|---|
| `/odom` | 控制器 | **1000.4 Hz** | 位姿/速度主数据 |
| `/tf` (`odom→base_link`) | 控制器 | **1000.4 Hz** | 与 odom 交叉校验 |
| `/gazebo/model_states` (`hero`) | Gazebo | **1000.4 Hz** | 物理真值（模型原点=base_link） |
| `/joint_states` | `joint_state_controller` | **200.1 Hz** | 轮速/轮位 |
| `.../wheel_pid/state` | control_toolbox | 仅 PID 计算时 1 kHz | PID 输出/误差/积分 |
| 记录 CSV | recorder | 200 Hz（墙钟），约 360–400 Hz（仿真时间） | 同步落盘 |

- `model_states.twist` 是世界系，分析时用真值 yaw 旋回本体系再比较。
- 记录器是 Python 高负载订阅，`rospy` 的 `/clock` 回调比消息头时间戳晚约 **23 ms**；所有相位时间用同一
  时钟推进，稳态窗口/斜率不受影响。PID 新鲜度用 `odom_stamp - t_sim` 中位数对齐后再判断。
- **RTF 0.50–0.55，gzserver 1.15–1.18 核**：64 个 roller 接触让 ODE 跑不到实时。控制器/物理都用仿真时间，
  只影响墙钟耗时，不影响结论。

### 2.4 用例矩阵

| 用例 | 参数 | spawn z | 时长 | 目的 |
|---|---|---|---|---|
| `default_static` | 正式配置（mode=1） | 0.5 | 70 s | 落地 + 69 s 静置：启动瞬态、闩锁、漂移 |
| `lowspawn_static` | 正式配置 | **0.1466** | 50 s | 贴地出生：分离“落地激励”与“接触蠕动” |
| `pidzero_static` | PID p=i=d=0 | 0.5 | 50 s | 诊断：把 PID 力矩从接触蠕动里分离 |
| `mode0_steps` | mode=0 副本 | 0.5 | 59 s | 六向阶跃 + 斜向 + 7 次停车/重启 |
| `mode0_sweep` | mode=0 | 0.5 | 68 s | vx/vy/wz 多档扫频 |
| `mode0_square` | mode=0 | 0.5 | 30 s | 开环方形（4×1.2 m + 4×90°） |
| `mode0_circle` | mode=0 | 0.5 | 21 s | 开环整圆（vx=0.3, wz=0.5） |
| `mode1_world` | 正式配置（mode=1） | 0.5 | 41 s | 转 90°/180° 后发 odom 系 vx/vy |
| `mode1_arc` | 正式配置（mode=1） | 0.5 | 19 s | 边走边转：8 s `vx=0.3 + wz=0.5`，验证 yaw 变化时 tf 变换 |
| `cmd_timeout` | 正式配置 | 0.5 | 24 s | 只发 1 帧后沉默 12 s |
| `mode0_stress` | mode=0 | 0.5 | 25 s | 2 m/s 正反切换、3 rad/s、斜向饱和 |

每个用例独立启动/清理，互不污染；原始数据在 `data/<case>.{csv,json}`，参数快照在
`data/<case>_rosparams.yaml`，启动日志在 `logs/<case>_launch.log`。

### 2.5 指标口径

- **稳态窗口**：相位结束后段（跳过前 0.8 s，取到相位结束前 0.1 s）；对 3 s 短相位另给“末尾 0.35 s 终值”（`odom_end`），
  避免把加速斜坡算成跟踪误差。
- **上升时间/斜率**：对阶跃相位取响应绝对值的 10%–90%，斜率用该区间线性拟合。
- **静止漂移**：odom 位姿连续完全不变的第一段（>0.3 s）作为闩锁段，统计段内 GT 的位移/偏航变化。
- **饱和占比**：PID 原始输出 `|output| ≥ 5 N·m` 的新鲜样本占比。
- **odom/GT**：同一相位内 odom 与 GT 同轴分量均值之比；`GT/指令` 反映物理滑移，`odom/GT` 反映运动学标定误差。

---

## 3. 测试结果

### 3.1 启动与静止

#### 默认落地工况（`default_static`）

![default_static 静态漂移](analysis/default_static/static.png)

- 0.5 m 自由落体：约 0.3 s 落地，轮速峰值 13.76 rad/s（空转），落地冲量让真值位姿最终停在约
  (2.0, −8.8) mm / −0.14°（闩锁时刻）。
- **PID 在 0.48 s 内闩锁**（PID state 时间戳 0.002–0.482），**odom 在 0.783 s 闩锁**，
  之后 odom 位姿逐位保持不变、twist 恒 0、TF 持续广播冻结位姿。
- 闩锁后 69.2 s：**真值只漂 1.39 mm / +0.101°**，轮速和均值 0.010 rad/s，PID 不再计算（0 次 state）。
- 1 s 时 odom 与真值差 5.55 mm / −0.149°，这是落地冲量里 odom 没积到的部分；2 s 时 4.91 mm。

**结论**：在这套 spawn 条件下，静止闩锁把“原地漂移”压到了毫米级，远好于上一版参数（旧报告 68.5 mm）。

#### 贴地出生（`lowspawn_static`，诊断）

- 出生高度 0.1466 m（离地约 2 mm），几乎不落地；odom 在 **0.03 s** 就闩锁（轮子没转过），
  PID 只计算 0.098 s 就闩锁。
- 之后 **真值以约 2.3 mm/s 持续蠕动，50 s 累计 114.13 mm / +2.22°**；而 odom 永远显示 0，
  两者在 1 s 时只差 0.38 mm。
- 轮速和均值 0.056 rad/s（≈1.1 mm/s 滚动当量），说明是“滚子接触蠕动 + 轻微滑动”，不是纯滑移。

#### PID 全 0（`pidzero_static`，诊断）

- 落地后因无制动力矩，1 s 时真值已被推出 −67 mm（0.5 s 时 −42 mm）；odom 在 1.279 s 才闩锁，之后真值缓慢回弹，
  闩锁段净变化 40.45 mm / −1.148°。
- PID 计算时段 1.386 s（p=i=d=0 时 PID 仍在算，输出 0），说明闩锁逻辑本身正常，漂移来自接触/回弹。

![静止工况对比](analysis/compare_static_drift.png)

**解读**：默认工况的 1.39 mm 和贴地工况的 114 mm 说明——**静止漂移高度依赖 spawn/接触状态**，
而不是“参数越紧越好”。一种合理解释（推测）是：0.5 m 落地的接触冲量把底盘“坐实”；贴地出生则保留了
滚子接触的慢蠕动。无论机理如何，控制器的“冻结 odom + 卸力矩”让这两种情况对外表现一样：odom 不动。
控制器在这两种情况下都选择“odom 冻结 + 力矩 0”，所以对使用者来说现象都是“车在原地慢慢动，odom 不动”。
这是设计层面的 P1，不是参数能根治的。

### 3.2 六向阶跃、加减速限幅与 PID

![六向阶跃响应](analysis/mode0_steps/steps.png)

| 相位 | 指令 | odom 终值 | odom 误差 | GT 终值 | GT 误差 | 上升 10–90% | 斜率 | 超调 | 调节(5%) |
|---|---|---|---|---|---|---|---|---|---|
| vx_pos | +0.300 | +0.300 | −0.07% | +0.301 | +0.23% | 0.155 s | 1.541 | 1.44% | 0.199 s |
| vx_neg | −0.300 | −0.300 | −0.12% | −0.300 | +0.14% | 0.155 s | 1.531 | 3.03% | 0.204 s |
| vy_pos | +0.300 | +0.299 | −0.31% | +0.296 | −1.43% | 0.158 s | 1.506 | 0.53% | 0.200 s |
| vy_neg | −0.300 | −0.299 | −0.30% | −0.296 | −1.17% | 0.159 s | 1.508 | 0.75% | 0.205 s |
| wz_pos | +0.500 | +0.498 | −0.33% | +0.514 | +2.80% | 0.198 s | 1.993 | 1.84% | 0.241 s |
| wz_neg | −0.500 | −0.499 | −0.21% | −0.499 | −0.19% | 0.195 s | 2.001 | 2.83% | 0.239 s |
| diag | (0.3,0.2,0.3) | (0.300,0.198,0.297) | +0.16/−0.77/−0.18% | (0.315,0.184,0.259) | **+5.03/−8.06/−13.51%** | — | — | — | — |

要点：

- **理论上升时间**：`0.3/1.5=0.2 s` 的 10–90% 应为 0.16 s，实测 0.155–0.159 s；`0.5/2=0.25 s` 的
  10–90% 应为 0.20 s，实测 0.195–0.198 s。**加速度限幅被精确执行**（斜率 1.506–1.541、1.993–2.001）。
- **超调 0.5–3.0%**，调节时间 0.20–0.24 s，没有振荡。
- **odom 稳态误差 ≤0.33%**，且四个方向正负对称；GT 的前进误差 +0.14…+0.23%、横移 −1.17…−1.43%，
  是物理滑移（横移效率约 98.6%），不是控制误差。
- **轴间耦合很小**：纯 vx 时 |vy|≤0.0019 m/s、|wz|≤0.0028 rad/s；纯 vy 时 |vx|≤0.0026 m/s；
  纯 wz 时 |vx|≤0.0038 m/s、|vy|≤0.0040 m/s，均 <1.5% 指令。
- **斜向组合是唯一明显偏差**：odom 仍准确（≤0.8%），但 GT 的 vx +5.0%、vy −8.1%、wz −13.5%。
  说明在 0.3/0.2/0.3 这种中等斜向指令下，四个轮子的辊子滑移已经让“轮速→底盘速度”的映射失真；
  odom 无法感知，属于轮式里程计的固有局限。

**PID 复位验证**：每次停车后再起步，`|i_error|` 起始均值 0.011–0.029，而相位末稳态 0.077–0.245，
证明 `pid_rest_just_entered_` 的 reset 确实清掉了积分，没有跨停车段的积分残留。

**静止闩锁重复性**：`mode0_steps` 的 7 次停车全部在约 1.7–2.7 s 的“停车+静置”相位内进入冻结，
共检测到 8 段冻结（含启动段）；最终停车后 odom 位姿完全不变、轮速和 0.011 rad/s。
每次停车段的 GT 位移 0.16–7.74 mm（主要是运动后的底盘回弹/蠕动），最大 7.74 mm。

### 3.3 速度扫频

![速度扫频](analysis/mode0_sweep/sweep.png)

| 轴 | 指令范围 | odom 误差范围 | GT 误差范围 |
|---|---|---|---|
| vx | 0.1 / 0.2 / 0.3 / 0.5 / 0.8 m/s | −0.62% … +0.02% | −0.36% … +0.38% |
| vy | 0.1 / 0.2 / 0.3 / 0.5 m/s | −0.52% … −0.01% | −1.71% … −0.91% |
| wz | 0.2 / 0.5 / 0.8 / 1.2 rad/s | −1.11% … −0.06% | +0.25% … **+5.71%** |

- odom 在所有档位都几乎贴合理想线（`compare_tracking.png`），线性度好，没有明显死区/饱和（在本范围内）。
- GT 的前进/横移误差小且稳定；**wz 的 GT 误差随速度降低而增大**（0.2 rad/s 时 +5.7%，1.2 rad/s 时 +0.25%），
  且正转比反转更明显——这是辊子接触滑移的非线性，不是 PID 问题。

![全工况指令-实测](analysis/compare_tracking.png)

### 3.4 轨迹：方形与圆形

#### 方形（mode=0，开环时序）

![方形轨迹](analysis/mode0_square/trajectory.png)

| 指标 | 真值 | odom |
|---|---|---|
| 四条边长度 | 1.2012 / 1.1997 / 1.2014 / 1.1992 m | 1.1988 / 1.1979 / 1.1971 / 1.1987 m |
| 三个内角 | 91.62° / 90.36° / 90.60° | — |
| 闭合误差（回到起点） | **37.9 mm** | **28.9 mm** |
| 总航向（4×90°） | +2.54°（多转 2.54°） | −1.91°（少转 1.91°） |
| 终了 odom−GT 位置/航向 | — | 70.6 mm / **−4.56°** |

指令是 4×(1.2 m + 90°)，实际边长 1.199–1.201 m，说明“加速度限幅斜坡 + 相位内/相位后减速”的距离正好补平。
闭合误差 3.8 cm（相对 4.8 m 路径 0.79%）；航向在 4 圈后差了 4.5°，主要来自每次 90° 的 1–2% 偏航比例误差累积。

#### 圆形（mode=0，vx=0.3, wz=0.5，12.566 s）

![圆形轨迹](analysis/mode0_circle/trajectory.png)

- 真值拟合半径 **0.6275 m**（名义 0.6 m），因为真值平均 `wz=0.4809`（比指令低 3.8%），
  平均速度 0.3043 m/s（高 1.4%）。
- 圆相位结束时真值航向 346.30°（指令应到 356.4°），odom 354.18°；odom 更接近指令，真值少转 10°。
- 闭合误差：真值 143.3 mm、odom 51.7 mm；终了 odom−GT 位置误差 90.1 mm、航向 7.74°。
- **odom 在“边走边转”时的偏航比例是 1.027（高估 2.7%）**，与纯自转时的 0.97 相反——这是 P1 的核心证据。

![偏航比例对比](analysis/compare_yaw_scale.png)

### 3.5 mode=1 世界系速度（正式配置默认模式）

![mode=1 方向](analysis/mode1_world/mode1.png)

| 相位 | 起始 yaw | cmd(odom 系) | 期望本体系速度 | 实测本体系速度 | 本体系方向误差 | GT 世界位移 | GT 世界方向 | 世界方向误差 |
|---|---|---|---|---|---|---|---|---|
| world_vx_at90 | 90.89° | (0.30, 0.00) | (−0.005, −0.300) | (+0.006, −0.298) | 2.02° | (1.017, 0.038) | 2.13° | 2.13° |
| world_vy_at90 | 90.94° | (0.00, 0.30) | (+0.300, −0.005) | (+0.299, +0.006) | 2.03° | (−0.035, 1.036) | 91.96° | 1.96° |
| world_vx_at180 | −179.53° | (0.30, 0.00) | (−0.300, +0.002) | (−0.299, −0.010) | 2.35° | (0.735, 0.030) | 2.31° | 2.31° |
| world_vy_at180 | −179.48° | (0.00, 0.30) | (−0.003, −0.300) | (+0.010, −0.298) | 2.38° | (−0.030, 0.722) | 92.40° | 2.40° |

- 关键点：**cmd 是 odom 系速度，+x 永远指 odom +x，与当前 yaw 无关**。所以 90° 时 `cmd vx=0.3`
  在控制器内部应变成“本体系 −y”，180° 时应变成“本体系 −x”。实测本体系速度 `(−0.299, −0.010)`
  与期望 `(−0.300, +0.002)` 一致，**tf 旋转逻辑正确**。
- GT 世界位移方向误差 1.96–2.40°，与“本体系方向误差”几乎相等——说明误差来自 **odom 航向与真值航向
  的偏差**（约 2°），tf 本身的数学变换没有引入额外误差。
- odom 世界方向误差 ≤0.1°，这是自洽的结果（odom 世界速度 = R(yaw_odom)·R(−yaw_odom)·cmd ≈ cmd），
  **不能**当作“物理方向准确”的证据；物理方向要看 GT。
- 启动时 tf 还未建立会出现 1 次 `"base_link" ... does not exist` WARN，之后不再出现；说明“每周期 tf 查询”
  在仿真里能稳定工作，但实时性风险仍在（见第 4 节）。

#### 3.5.1 边走边转（`mode1_arc`，动态 tf）

![mode=1 arc](analysis/mode1_arc/arc.png)

- 8 s 内同时给 odom 系 `vx=0.3`、`wz=0.5`：期望机器人保持世界 +x 速度、同时原地转圈。
- 相位内真值航向 **222.31°**（按 0.5 rad/s + 2 rad/s² 斜坡理论值 225.61°），odom **224.22°**；
  odom 更接近指令，真值少转 3.3°（约 −1.5%）。
- 世界系速度：`R(yaw)·odom_body` 的 vx 全程保持 0.300 m/s、vy≈0；真值 vx 在航向跨过 90°/180° 时
  有几次 0.25–0.30 的凹陷（辊子滑移），但平均方向只偏 **−1.55°**（逐样本 std 4.32°），
  位移 (2.048, −0.046) m → 方向 −1.29°；odom 位移 (2.054, 0.016) m → 方向 +0.44°。
- 停车后 odom 立即冻结，轮速和 0.101 rad/s。
- 结论：**tf 变换在 yaw 连续变化时同样正确**；残余 1.3–1.6° 的世界方向误差仍来自 odom 航向标定
  （8 s 内 odom 比真值多算 1.91° yaw），不是 tf 旋转公式的问题。

### 3.6 cmd_vel 超时（P0）

![cmd 超时](analysis/cmd_timeout/timeout.png)

- 场景：8 s 静置后只发 **1 帧** `vx=0.3`，随后完全沉默 12 s，再显式发 0。
- 实测：沉默期间 odom 恒定 0.2997 m/s，最后 3 s 平均 0.2999 m/s，**累计位移 3.304 m**；
  直到 20 s 显式收到 0，才在 **0.207 s** 内按 1.5 m/s² 斜坡停下。
- **控制器没有 cmd_vel 看门狗**（代码里也没有超时判断）。`keyboard.cpp` 每次按键只发一帧、
  发完把本地 `cmd` 清零但不重复发送——用户按一下 `w`，底盘会一直以 0.5 m/s 跑到下一次按键/空格。
  这是最危险的运行问题，实车上必须修。

### 3.7 饱和与压力（P1/P2）

![饱和极限环](analysis/mode0_stress/stress.png)

| 相位 | 指令 | odom 终值 | odom 误差 | GT 终值 | GT 误差 | PID 原始峰值 | 5 N·m 削顶 |
|---|---|---|---|---|---|---|---|
| vx_fast_pos | 2.000 | 2.002 | +0.09% | 2.011 | +0.54% | 1.014 | 0% |
| vx_fast_neg | −2.000 | −2.001 | +0.06% | −2.009 | +0.47% | 0.992 | 0% |
| wz_fast | 3.000 | 2.991 | −0.30% | 2.963 | −1.24% | 4.977 | 0% |
| diag_fast | (1.5,1.5,2.0) | (1.513,1.464,1.997) | +0.88/−2.39/−0.15% | (1.784,1.093,2.008) | **+18.9/−27.1/+0.4%** | **12.806** | **6.32%** |

- 2.0 m/s 正/反急切换、3.0 rad/s 自转都能稳定跟踪，停车后轮速和 0.034 rad/s，无 NaN。
- 斜向大速度时右前轮目标 `(1.5+1.5+0.3974×2)/0.0761 = 49.9 rad/s`，正好顶到 URDF `max_velocity=50`；
  实测轮速峰值 **50.50 rad/s**。同时力矩原始输出峰值 **12.81 N·m**，被 `clampEffort` 削到 ±5 N·m
  （6.32% 的新鲜样本 ≥5；`joint_states.effort` 也出现 ±5.000 的削顶）。
- 饱和期间左前/右后轮出现 **34–36 Hz 极限环**：lf 峰峰值 14.9 rad/s（std 2.94），rb 峰峰值 16.8 rad/s
  （std 3.74）；底盘真值 `wz` 也同步振荡 ±0.5 rad/s。此时 odom/GT = 0.848（vx）、1.339（vy），
  轮式里程计严重失真。
- 该工况在正常操作包络之外（斜向 1.5 m/s + 2 rad/s 同时要求右前轮 49.9 rad/s），但它暴露了
  “目标超出可行域时不限幅、不降级”的问题：控制器仍按 IK 目标硬拉，轮子饱和后底盘速度和轮速解耦。

### 3.8 频率、TF/odom 一致性与资源占用

| 用例 | /odom | /joint_states | model_states | /tf | TF−odom 位置差 max | 时间戳差 max |
|---|---|---|---|---|---|---|
| default_static | 1000.4 | 200.1 | 1000.4 | 1000.4 | 7.95e−05 m | 1.0 ms |
| mode0_steps | 1000.4 | 200.1 | 1000.4 | 1000.4 | 3.63e−04 m | 1.0 ms |
| mode0_sweep | 1000.3 | 200.1 | 1000.4 | 1000.3 | 8.04e−04 m | 1.0 ms |
| mode1_arc | 1001.2 | 200.2 | 1001.3 | 1001.2 | 3.08e−04 m | 1.0 ms |
| mode0_stress | 1000.9 | 200.2 | 1000.9 | 1000.9 | 2.13e−03 m | 1.0 ms |

- TF 与 `/odom` 完全同源：位置差主要是“两个消息在不同 update 采样”造成的，高速时 2.13 mm 正好对应
  1 ms × 2.1 m/s；并不是控制器内部不一致。
- `/odom`、`/tf` 都是 **1 kHz 无节流**；对实车/上位机是明显负担（TF 每秒 1000 帧）。
- **z 坐标**：`/odom` 与 TF 的 z 恒为 0，而 Gazebo 真值 `base_link` 落地后 z≈**0.1447 m**。
  二维里程计这样处理很常见，但如果有节点用 `odom→base_link` 的 z 做高度判断会得到错误结果。
- `nav_msgs/Odometry` 的协方差全部为 0（代码没有赋值）。
- RTF 0.50–0.55，gzserver 1.15–1.18 核；CPU 与 mode=0 用例相当，未观察到 tf 查询带来明显额外开销，
  但这不能证明它在实车上满足实时性（见 P1）。

### 3.9 参数一致性与构建核对

`analysis/config_check.json`：

```json
{
  "git": {"clean": true, "untracked": ["?? test_ai/sim_test/"], "head": "49bad32..."},
  "config_vs_runtime_diff": {},
  "config_keys_checked": 50,
  "config_missing_runtime_keys": [],
  "plugin_so": {"newer_than_sources": true, "has_current_param_strings": true},
  "controller_running": true,
  "controller_claimed_joints": ["left_front_wheel_joint","left_back_wheel_joint",
                                "right_front_wheel_joint","right_back_wheel_joint"],
  "pass": true
}
```

- `params/default_copy.yaml` 与正式配置逐项相同；`params/mode0.yaml` 只差 `mode: 1→0`；
  `params/pidzero.yaml` 只差四轮 PID 增益。
- 这说明本报告的结论对应**当前源码 + 当前正式配置**，不是某个改过的副本。

---

## 4. 问题清单与建议

### P0 — 必须修：cmd_vel 看门狗缺失

**现象**：单帧 0.3 m/s 后沉默 12 s，底盘走 3.304 m（§3.6）。
**根因**：`doCmdVelCallback` 只更新 `chassis_velocity_cmd_`；`update()` 永远使用最后值，没有时间戳/超时判断。
**建议**：

```cpp
// 回调里记录 last_cmd_time_；update 开头：
if ((time - last_cmd_time_).toSec() > cmd_timeout_)  // 0.1~0.2 s
    chassis_velocity_cmd_ = ChassisVelocity{};       // 或保持并降速
```

同时修 `keyboard.cpp`：按住键时以 20–50 Hz 连续发布，松键/超时发布 0；或在控制器里做超时。

### P1 — 静止闩锁的“冻结 + 卸力矩”会掩盖真实漂移

**现象**：默认落地 1.39 mm/69 s，但贴地出生 114.13 mm/+2.22°（§3.1）。
**根因**：进入 `pid_rest_` 后 `setCommand(0)` 并 `reset()` PID，底盘没有任何保持力矩；
`odom_rest_` 同时冻结位姿，于是“车在动、odom 不动”。
**建议**：

1. 闩锁时不要直接把力矩置 0：保留一个小增益的速度保持（目标 0）或阻尼 `-kd·ω`，让轮子有制动力；
2. 把 odom 冻结条件做得更严：同时要求轮速和、轮速旋转量、以及（若有）IMU 角速度/加速度都低于门限，
   并加“冻结期间若检测到位置突变则解冻”的异常检测；
3. 明确文档：静止闩锁是“死算冻结”，不是“物理刹车”；实车上若被推/坡道蠕动，odom 不会反映。

### P1 — 单一 `k_effective` 无法覆盖偏航滑移的方向/工况差异

**证据**（odom/GT 偏航比例）：

| 工况 | odom/GT | 说明 |
|---|---|---|
| +wz 0.5（steps） | 0.972 | odom 少算 2.8% |
| −wz 0.5（steps） | 0.991 | 少算 0.9% |
| +wz 0.8（方形 4 次） | 0.983–0.985 | 少算 1.5–1.7% |
| 边走边转（圆） | **1.027** | 多算 2.7% |
| 4 圈方形累积 | 航向差 −4.56° | — |
| 一圈圆累积 | 航向差 +7.74° | — |

**根因**：轮式 yaw 由四个轮子的差速积分，辊子滑移与正/反转、载荷转移、是否同时平移有关；
一个常数 `k` 只能取折中。
**建议**：

1. 若只做本体系速度控制，可把 `k` 往 +wz 方向折中（+wz 下要补 2.8% 需 k≈0.386），但这会牺牲 −wz/圆工况，
   不建议只改 `k`；
2. 若要长期航向精度，加 IMU 做互补滤波/EKF，轮速只做平移增量；
3. 至少把“odom 航向误差 ~1–3%”写进使用说明，mode=1 的世界系控制要按此评估风险。

### P1 — mode=1 在 1 kHz 实时 update 里做 tf 查询，失败静默回退

**代码**：`getTargetVelocity()` 每次 `update` 都 `tf_buffer_.lookupTransform(base_frame, odom_frame, Time(0), 0s)`；
异常时 `ROS_WARN` 并 `return cmd`（把世界系指令当本体系用）。
**影响**：

- 正常仿真只启动首周期失败 1 次（之后本控制器自己广播 TF，查询成功），所以测试里没造成问题；
- 实车上 TF 由其他节点/网络提供，1 kHz 查询会拿锁、可能阻塞；一旦失败，在 yaw=90° 时方向会瞬间错 90°，
  且 `ROS_WARN` 会以 1 kHz 刷屏。
**建议**：

- 直接用自己 odom 的 `yaw` 做旋转（`R(-yaw)`），不需要 tf 查询；或把 TF 查询降到 20–50 Hz 并缓存；
- 失败时保持上一次有效旋转/或把目标置 0，而不是静默回退成本体系；
- 用 `realtime_tools::RealtimeBuffer` 把非实时线程算好的旋转角传给 update。

### P1 — 执行器饱和后的极限环与 odom 失真

**现象**：`diag_fast` 右前轮 49.9 rad/s（上限 50）、力矩削顶 6.3%，lf/rb 出现 34–36 Hz、峰峰值 15–17 rad/s
振荡，底盘 wz 同步 ±0.5 rad/s，odom/GT 0.848/1.339（§3.7）。
**建议**：

1. IK 后对轮速目标做可行域限制（例如按 `max_velocity` 等比缩放四个轮子目标，保持底盘速度方向）；
2. 对底盘速度指令做可达域限制（|v|、|w| 联合约束），超限时降速而不是硬拉；
3. 饱和时降低 PID 增益/加输出滤波，或对 `i_error` 做条件积分，避免饱和-退饱和循环；
4. 若实车会出现这种包络，建议加“轮速跟踪误差过大 → 降速/告警”的保护。

### P2 — 实时安全与接口

- **cmd 数据竞争**：`doCmdVelCallback`（ROS 回调线程）写 `chassis_velocity_cmd_`，`update`（实时线程）读，
  三个 `double` 无锁。建议 `realtime_tools::RealtimeBuffer<ChassisVelocity>` 或 `std::atomic` + 双缓冲。
- **1 kHz 发布**：`/odom` 和 `/tf` 都 1 kHz，建议降到 50–100 Hz（控制环仍 1 kHz）。
- **z/协方差**：odom z=0、协方差全 0；按需填 `pose.covariance`/`twist.covariance`，并在文档说明 z 的约定。
- **参数校验**：`loadParams` 对 `wheel_radius>0`、`fc>0`、`enter<exit`、`effort_limit>0` 做检查并 `return false`，
  避免零几何导致 inf/nan 控制器“看起来在跑”。
- **`key` 节点**：单帧发送 + EOF 忙等（`default: continue` 跳过 `rate.sleep()`）；建议重写为连续发布/超时归零。

### P3 — 其他观察

- `odom_rest` 没有旋转门限，理论上可在残余自转时冻结；实测默认工况冻结时 GT 偏航漂移仅 0.1°/69 s，影响很小。
- `wheel_rot` 对纯横移等于 `4vy/r`，所以 `pid_rest_rot_enter_threshold=0.3` 也会限制残余横移；当前配置下没造成
  “该闩锁不闩锁”的问题。
- `odom→base_link` 的 TF 广播在静止时也 1 kHz 重复同一变换；可节流。
- 代码风格整体符合 ROS C++ 风格，命名清晰，运动学/里程计拆分合理；`-Wall -Werror` 能过。

---

## 5. 结论

1. **核心控制功能正确且质量高**：运动学符号/轮序全对，六向与斜向方向正确；加速度限幅、PID 速度环、
   静止闩锁、TF、mode=1 变换都按设计工作；正常工况稳态误差 <0.6%，方形闭合 3.8 cm，静止漂移毫米级。
2. **最大的运行风险不是“控不住”，而是“没有超时保护”**：单帧指令会让底盘一直跑；这在键盘 teleop 下极易发生。
3. **里程计的短板是偏航滑移**：单一 `k` 在正转/反转/边走边转之间只能折中，4 圈方形累积 4.56°、
   一圈圆 7.74°；mode=1 的世界方向误差也直接等于这个航向误差（约 2°）。
4. **静止闩锁是“显示冻结”而非“物理保持”**：默认 spawn 下表现很好，但换一个接触状态就可能出现
   “odom 不动、车在动”的 100 mm 级漂移；建议保留制动力/加 IMU/加异常检测。
5. **极端包络下会饱和并出现极限环**：斜向 1.5 m/s + 2 rad/s 顶到轮速上限，力矩削顶、34–36 Hz 振荡、
   odom 失真 15–34%；需要目标限幅与饱和降级策略。
6. **mode=1 的动态变换也验证通过**：8 s 边走边转中世界 +x 速度保持，GT 方向误差 −1.55°，
  说明 tf 旋转逻辑正确，剩余误差仍是 odom 航向标定问题。
7. **测试本身可复现、可核对**：源码/配置零改动，运行时参数与正式配置 50 键一致，所有原始数据、脚本、
   图表在 `test_ai/sim_test/` 下。

---

## 6. 复现与文件索引

```bash
# 容器内
T=/home/ros/catkin_ws/src/hero_chassis_controller/test_ai/sim_test
$T/scripts/run_all.sh                 # 11 个用例，约 16 min 墙钟
python3 $T/scripts/analyze.py         # 重新生成 analysis/<case>/
python3 $T/scripts/summarize.py       # 生成 analysis/aggregate.md + 对比图
python3 $T/scripts/verify_config.py   # 核对源码/配置/插件
```

- 主报告：`test_ai/sim_test/REPORT.md`（本文件）
- 使用说明：`test_ai/sim_test/README.md`
- 汇总表：`test_ai/sim_test/analysis/aggregate.md`
- 每个用例的指标：`test_ai/sim_test/analysis/<case>/summary.json`
- 原始数据：`test_ai/sim_test/data/<case>.csv`、`data/<case>.json`、`data/<case>_rosparams.yaml`
- 配置核对：`test_ai/sim_test/analysis/config_check.json`

### 附：原始数据索引

| 用例 | 行数 | 仿真时长 | 关键图 |
|---|---|---|---|
| default_static | 27 083 | 70.1 s | `analysis/default_static/static.png` |
| lowspawn_static | 18 259 | 50.1 s | `analysis/lowspawn_static/static.png` |
| pidzero_static | 18 829 | 50.1 s | `analysis/pidzero_static/static.png` |
| mode0_steps | 22 471 | 59.1 s | `analysis/mode0_steps/steps.png` |
| mode0_sweep | 26 932 | 68.1 s | `analysis/mode0_sweep/sweep.png` |
| mode0_square | 11 708 | 30.0 s | `analysis/mode0_square/trajectory.png` |
| mode0_circle | 8 166 | 20.7 s | `analysis/mode0_circle/trajectory.png` |
| mode1_world | 15 862 | 41.4 s | `analysis/mode1_world/mode1.png` |
| mode1_arc | 7 221 | 19.1 s | `analysis/mode1_arc/arc.png` |
| cmd_timeout | 9 193 | 24.1 s | `analysis/cmd_timeout/timeout.png` |
| mode0_stress | 9 687 | 25.1 s | `analysis/mode0_stress/stress.png` |

> 说明：所有图由 `analyze.py` / `summarize.py` 从 CSV 直接生成；颜色约定为 **蓝=odom、橙=Gazebo 真值、黑虚线=指令**。
> 静态图里 odom 是一条水平直线（冻结），不是没数据。
