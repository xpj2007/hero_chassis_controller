# rm_hw 源码逐文件详解（零基础版）

> 目标：读完这份文档，你能**自己从零把这个包复现出来**，并且知道每一行为什么这么写。
>
> 阅读方式：不要跳。文档按「**先看程序怎么启动 → 再看数据怎么流动 → 最后看数据怎么变成对象**」的顺序排的，
> 每一章结尾都有「本章小结」和「你应该能回答的问题」，答不上来就回头再看一遍。

## 30 秒看懂：这个包到底在干嘛

```mermaid
flowchart LR
    A["控制器<br/>算出关节力矩 0.5 N·m"] -->|"ros_control 接口"| B["rm_hw<br/>翻译官"]
    B -->|"8 字节 CAN 帧"| C["电机<br/>真的转起来"]
    C -->|"反馈帧：计数 rpm 电流"| B
    B -->|"物理量：rad rad/s N·m"| A
```

**五句话总结**：

1. `rm_hw` 是**硬件驱动**，不控制机器人怎么动，只负责**翻译**（CAN 字节 ⇄ 物理量）。
2. 它每 **1 毫秒**重复三件事：`read()` 读硬件 → 控制器算指令 → `write()` 写硬件。
3. 中间有两条换算带：**执行器 → 关节**（读）和**关节 → 执行器**（写），由 transmission 完成。
4. 配置分两层：**YAML**（系数 + 哪个电机接哪路 CAN）和 **URDF**（关节与减速比）。
5. 全包 3000 多行，**真正的核心只有 3 个文件**：[can_bus.cpp](#第-8-章-can_bush--can_buscpp--逐字节读懂电机)（协议）、
   [hardware_interface.cpp](#第-11-章-hardware_interfacecpp--init--read--write-三件套)（对接 ros_control）、
   [control_loop.cpp](#第-5-章-control_looph--control_loopcpp--1khz-的心跳)（节奏）。

---

## 怎么用这份文档

**前提**：你装的是 **ROS Noetic**（Ubuntu 20.04），机器上已经能跑 `catkin_make`。
本包在 Melodic 上也能编，但本文以 Noetic 的行为为准。

**三种读法，按你的时间选**：

| 时间 | 读法 | 章节 |
| --- | --- | --- |
| 只有 30 分钟 | 先建立心智模型 | 第 0 章 → 第 16 章（全景串联） |
| 有半天 | 搞懂"数据怎么走" | 第 0、4、5、6、8、11 章 |
| 要动手复现 | 全部读 + 跟第 17 章走 | 全部 |

**每章的固定结构**：

```text
🎯 这个文件解决什么问题
📜 代码（带注释的摘录）
🔍 逐段讲解（为什么这么写）
⚠️ 坑和注意点
📝 本章小结 + 自测题
```

**符号约定**：

| 符号 | 含义 |
| --- | --- |
| `⭐` | 重点，读不懂要回头 |
| `⚠️` | 坑 / 隐患 |
| `🐛` | 明确的 bug（[第 18 章](#第-18-章-源码里的小坑与小-bug) 集中列出） |
| `→` | "导致" / "变成" |
| `🔗` | 该知识点的官方文档外链（点开就能查） |
| 📎 / ⬅️ / ➡️ | 每章末尾的导航（回目录 / 上一章 / 下一章） |

**关于图**：全文有 22 张 [Mermaid](https://mermaid.js.org/) 图，覆盖"结构、时序、数据流"三类。
在 **VS Code**（装 `Markdown Preview Mermaid Support`）、GitHub、GitLab、Typora、Obsidian 里会渲染成图形；
不支持的阅读器里会显示成流程图源码，仍然可读。全部图的清单见 [图表索引](#图表索引全部-mermaid-图)。

**关于跳转**：

- 文档内部：点目录、点每章末尾的 📎/⬅️/➡️、点正文里的"第 N 章"都能跳；
- 文档外部：每个概念标题下的 `🔗` 行、以及 [附录 A](#附录-a-外部链接速查知识点跳转) 汇总了全部官方文档链接；
- 想复习 C++ 语法：直接看 [附录 B 语法卡片](#附录-b-c-语法卡片本包出现的全部语法点)。

> **提示 1**：各章开头信息卡里的路径都**相对于 `src/rm_hw/`**（例如 `include/rm_hw/...`、`src/hardware_interface/...`）。
>
> **提示 2**：本文引用的行号以本仓库当前版本为准。如果你改过源码，行号会偏移——按函数名找即可。

---

## 目录

> 按「**先建立直觉 → 再看构建与启动 → 再啃通信层 → 最后接接口**」的顺序组织。
> 每章标题后的灰字是"这章讲什么"，难度和前置知识见每章开头的卡片。

**Ⅰ · 建立直觉（不写代码，先把地图记住）**

- [第 0 章 先把脑子里的地图搭起来](#第-0-章-先把脑子里的地图搭起来) · 三层架构、四条数据流、8 个概念

**Ⅱ · 构建与启动（代码从哪来、从哪跑起来）**

- [第 1 章 package.xml](#第-1-章-packagexml--这个包依赖谁) · 依赖清单与插件声明
- [第 2 章 CMakeLists.txt](#第-2-章-cmakeliststxt--这个包怎么编译) · 为什么编出两个产物
- [第 3 章 rm_hw_loader_plugins.xml](#第-3-章-rm_hw_loader_pluginsxml--让-ros-认识你的插件) · 插件三件套
- [第 4 章 src/rm_hw.cpp](#第-4-章-srcrm_hwcpp--程序的入口) · 入口与节点名
- [第 5 章 control_loop](#第-5-章-control_looph--control_loopcpp--1khz-的心跳) · 1kHz 心跳与线程安全

**Ⅲ · 通信层（字节 ⇄ 物理量）**

- [第 6 章 types.h](#第-6-章-typesh--全包的数据字典) · 5 个核心结构体
- [第 7 章 socketcan](#第-7-章-socketcanh--socketcancpp--和-linux-内核说-can-话) · Linux 收发 CAN 帧
- [第 8 章 can_bus](#第-8-章-can_bush--can_buscpp--逐字节读懂电机) · **逐字节协议解析（全包最难）**

**Ⅳ · 接口层（接进 ros_control）**

- [第 9 章 hardware_interface.h](#第-9-章-hardware_interfaceh--全包的地图) · 类的成员地图
- [第 10 章 parse.cpp](#第-10-章-parsecpp--把-yaml-变成对象) · YAML → 对象 → 句柄
- [第 11 章 hardware_interface.cpp](#第-11-章-hardware_interfacecpp--init--read--write-三件套) · init / read / write
- [第 12 章 gpio_manager](#第-12-章-gpio_managerh--cpp--用文件操作控制引脚) · sysfs 控引脚

**Ⅴ · 扩展与配置（让包适配你的机器人）**

- [第 13 章 transmission](#第-13-章-transmission--多个电机驱动同一个关节) · 自定义传动插件
- [第 14 章 config/*.yaml](#第-14-章-configyaml--参数从哪来) · 参数从哪来
- [第 15 章 launch 与 test](#第-15-章-launch-与-test--怎么把这一切跑起来) · 怎么跑起来

**Ⅵ · 串起来（把前面全部连成一条线）**

- [第 16 章 全景串联](#第-16-章-全景串联把-1-毫秒走一遍) · 把 1 毫秒走一遍 ⭐
- [第 17 章 如何自己复现](#第-17-章-如何自己复现7-步走) · 7 步走
- [第 18 章 源码里的小坑与小 bug](#第-18-章-源码里的小坑与小-bug) · 30 个坑
- [第 19 章 术语速查表](#第-19-章-术语速查表) · 查词

**附录**

- [附录 A 外部链接速查](#附录-a-外部链接速查知识点跳转) · 全部官方文档链接
- [附录 B C++ 语法卡片](#附录-b-c-语法卡片本包出现的全部语法点) · 30 张语法卡
- [附录 C 最短路径](#附录-c-读这份文档的最短路径) · 1 小时读完的顺序

---

## 图表索引（全部 Mermaid 图）

> 全文共 22 张图。这些图在 **VS Code（装 Markdown Preview Mermaid Support 扩展）/ GitLab / GitHub / Typora / Obsidian** 里会渲染成图形。
> 如果某个阅读器不渲染，代码块里仍是可读的流程图源码。

| # | 图 | 讲什么 | 位置 |
| --- | --- | --- | --- |
| 0 | `flowchart` | **30 秒看懂**：控制器 ↔ rm_hw ↔ 电机 | [开头](#30-秒看懂这个包到底在干嘛) |
| 1 | `flowchart` | rm_hw 在机器人软件栈里的位置 | [0.1](#01-一句话说清-rm_hw-是什么) |
| 2 | `flowchart` + `flowchart` | 三层结构 + 三行心跳（0.2 里有两张） | [0.2](#02-ros-控制框架的三层结构) |
| 3 | `flowchart` | 数据高速公路 A/B/C/D | [0.3](#03-四条数据高速公路) |
| 4 | `classDiagram` | Interface 与 Handle 的关系 | [0.4](#04-必须先懂的-8-个概念) |
| 5 | `flowchart` | 编译产物：可执行文件 + 插件库 | [2.2](#22-为什么产出两个目标) |
| 6 | `sequenceDiagram` | pluginlib 加载插件的完整时序 | [3.2](#32-pluginlib-加载的完整链路) |
| 7 | `flowchart` | 程序启动的整体结构 | [4.3](#43-整体结构图) |
| 8 | `sequenceDiagram` | 四条线程的启动与配合 | [5.5](#55-完整时序图) |
| 9 | `classDiagram` | ActCoeff / ActData / ImuData / TofData / CanDataPtr | [6.1](#61-这个文件为什么重要) |
| 10 | `flowchart` | CAN 收帧的完整链路 | [7.8](#78-完整时序从电机发帧到你读到数据) |
| 11 | `flowchart` | 8 字节如何变成物理量（读 + 写） | [8.10](#810-本章完整数据流图) |
| 12 | `flowchart` | RmRobotHW 的成员分组关系 | [9.3](#93-全类关系图) |
| 13 | `flowchart` | 句柄指向 ActData（为什么是零拷贝） | [10.4](#104-parseactdata读电机配置并建句柄) |
| 14 | `flowchart` | init / read / write 三件套调用关系 | [11.6](#116-三件套的完整调用关系图) |
| 15 | `flowchart` | GPIO 数据流 | [12.6](#126-完整流程) |
| 16 | `flowchart` | 一条 transmission 的归属链 | [13.1](#131-为什么需要它) |
| 17 | `flowchart` | 参数从 YAML 到代码 | [14.1](#141-两个-yaml-的分工) |
| 18 | `flowchart` | launch 里各部分怎么配合 | [15.1](#151-正式-launchrm_hwlaunch) |
| 19 | `sequenceDiagram` | **1 毫秒的完整时间轴**（最推荐） | [16.3](#163-一个周期的完整时间轴t--1ms) |
| 20 | `flowchart` | 全景数据流（一张图看懂全部） | [16.5](#165-如果你只记一张图) |

**知识点链接约定**：正文里形如 [joint_limits_interface](https://github.com/ros-controls/ros_control/wiki/joint_limits_interface)
的外部链接指向官方文档；形如 [第 8 章](#第-8-章-can_bush--can_buscpp--逐字节读懂电机) 的链接是文档内部的跳转。

---

## 第 0 章 先把脑子里的地图搭起来

```text
📄 涉及文件  —（本章不涉及具体源码文件）
🎚️ 难度  ★☆☆☆☆      🧩 前置  无
🎯 读完你能  脑子里有一张三层架构图 + 四条数据流，知道这个包的价值集中在哪
```

### 0.1 一句话说清 rm_hw 是什么

`rm_hw` 是一个 **ROS 硬件驱动节点（hardware driver）**。

它做的事情，用大白话说：

```mermaid
flowchart LR
    subgraph TOP["上层控制器 Controllers"]
        C["PID / 底盘解算 / 云台跟踪<br/>只关心：关节角度 rad、力矩 N·m"]
    end
    subgraph MID["rm_hw（本包）= 翻译官"]
        T["CAN 字节 ⇄ 物理量"]
    end
    subgraph BOT["物理硬件"]
        M["RoboMaster 3508 / 6020 / 2006<br/>只认得：编码器计数、电流值"]
    end
    C -- "ros_control 标准接口" --> T
    T -- "CAN 总线，一串 8 字节" --> M
    M -- "反馈帧 0x201 ~ 0x208" --> T
    T -- "关节状态 /joint_states" --> C
```

它不负责"机器人怎么动"（那是控制器的事），它只负责**翻译**：

- **上行翻译**：CAN 帧里的 `q_raw=3214` → `pos=2.47 rad`，塞进 ROS 的关节状态里；
- **下行翻译**：控制器说"关节要 1.2 N·m 力矩" → 算成电流值 → 打包成 8 字节 CAN 帧发出去。

同时它还顺带管了几种"非电机"设备：IMU（陀螺仪）、TOF 雷达、GPIO 灯。

> **关键认知**：这个包的价值 90% 在 `can_bus.cpp`（协议解析）和 `hardware_interface.cpp`（和 ros_control 对接）。
> 其他文件都是给这两件事做铺垫的。

### 0.2 ROS 控制框架的三层结构

初学者最大的困惑是"这些接口、句柄、传输到底谁管谁"。先看这张图，**从上往下**读：

```mermaid
flowchart TB
    subgraph L3["第 3 层 · 控制器 Controllers"]
        direction LR
        C1["joint_state_controller<br/>把状态发成 /joint_states"]
        C2["底盘 / 云台控制器<br/>做运动学解算"]
        C3["JointEffortController<br/>PID 算力矩"]
    end
    subgraph L2["第 2 层 · RmRobotHW（本包）"]
        direction LR
        H1["read 读硬件"]
        H2["transmission<br/>关节 ⇄ 电机换算"]
        H3["write 写硬件"]
    end
    subgraph L1["第 1 层 · 物理硬件"]
        direction LR
        P1["CAN 电机"]
        P2["IMU / TOF / GPIO"]
    end
    L1 -->|"原始字节：计数 / rpm / 电流"| L2
    L2 -->|"物理量：rad / rad·s⁻¹ / N·m"| L3
    L3 -->|"指令：关节力矩 N·m"| L2
    L2 -->|"CAN 帧：8 字节"| L1
```

```mermaid
flowchart LR
    R["① read<br/>读硬件 → 关节状态"] --> C["② controller_manager<br/>跑所有控制器"]
    C --> W["③ write<br/>关节指令 → CAN 帧"]
    W -.->|"每 1 ms 重复一次"| R
```

而"心跳"是这样打的（`control_loop.cpp` 里就是这三行）：

```text
每 1 ms 循环一次：
   ① hardware_interface_->read(time, period);      // 读硬件 → 填好 pos/vel/effort → 换算成关节状态
   ② controller_manager_->update(time, period);   // 跑所有控制器 → 控制器算出新的力矩指令
   ③ hardware_interface_->write(time, period);    // 关节指令 → 换算成电机指令 → 发 CAN
```

**这三个函数的顺序不能乱**：先读后算再写。这就是整个软件的核心节奏。

### 0.3 四条数据高速公路

```mermaid
flowchart TB
    subgraph A["高速 A · 状态上行 读"]
        direction LR
        A1["CAN 反馈帧"] --> A2["CanBus::read 解码"] --> A3["ActData 物理量"] --> A4["propagate 执行器到关节"] --> A5["控制器读到关节状态"]
    end
    subgraph B["高速 B · 指令下行 写"]
        direction LR
        B1["控制器写关节指令"] --> B2["joint_limits 限幅"] --> B3["propagate 关节到执行器"] --> B4["CanBus::write 打包"] --> B5["CAN 控制帧"]
    end
    subgraph C["高速 C · 参数配置 启动一次"]
        direction LR
        C1["YAML"] --> C2["参数服务器"] --> C3["parse 系列函数"] --> C4["ActCoeff / ActData / 句柄"]
    end
    subgraph D["高速 D · URDF 启动一次"]
        direction LR
        D1["URDF 的 transmission 标签"] --> D2["TransmissionInterfaceLoader"] --> D3["SimpleTransmission 等"] --> D4["两个换算器指针"]
    end
```

#### 高速公路 A：状态上行（读）

```text
Linux 内核 CAN 驱动
   │  (硬件中断，电机 1kHz 主动上报)
   ▼
socketcan.cpp 的接收线程           ← 独立线程，收到就塞进 read_buffer_ 这个"流水筐"
   │  frameCallback()
   ▼
can_bus.cpp 的 read()             ← 在 1kHz 主循环里被调用：从筐里取帧，逐字节解包
   │  解码 q_raw/qd_raw/cur，乘以系数
   ▼
ActData{pos, vel, effort}          ← 单位已经变成 rad、rad/s、N·m 了
   │  act_to_jnt_state_->propagate()  （走 transmission）
   ▼
JointHandle 的状态数组              ← 控制器从 JointStateInterface 读到的就是它
   │
   ▼
控制器（joint_state_controller 会把它发成 /joint_states 话题）
```

#### 高速公路 B：指令下行（写）

```text
控制器算出 joint 力矩指令
   │  JointHandle::setCommand()
   ▼
joint_limits 限幅                  ← 超过最大力矩会被砍到边界
   │  jnt_to_act_effort_->propagate()
   ▼
ActData{exe_effort}                ← 换算成"电机该出多少电流"
   │  can_bus.cpp 的 write()：multiply effort2act，取整，打包成 8 字节
   ▼
socket_can_.write(&frame)          → write(sock_fd_, ...) → 内核 → CAN 总线 → 电机
```

#### 高速公路 C：参数配置（启动一次）

```text
YAML 文件（actuator_coefficient.yaml + xxx.yaml）
   │  rosparam load 到参数服务器
   ▼
parse.cpp 里的 parseActCoeffs / parseActData / parseImuData / parseTofData / parseGpioData
   │  XmlRpcValue → C++ 结构体
   ▼
ActCoeff / ActData / ImuData 对象，注册成 handle
```

#### 高速公路 D：URDF（启动一次）

```text
URDF/xacro 里的 <transmission> 标签
   │  /robot_description 参数
   ▼
transmission_interface::TransmissionInterfaceLoader
   │  按 <type> 里的名字去 pluginlib 找对应的 loader 插件
   ▼
SimpleTransmission（ros_control 自带）或 MultiActuatorTransmission（本包新写的）
   │  建立 "关节名 ↔ 执行器名" 的换算关系
   ▼
act_to_jnt_state_ / jnt_to_act_effort_ 两个换算器
```

> 这四条流你要能背下来。后面每一章，你都能把它归到 A/B/C/D 里的一条上。

### 0.4 必须先懂的 8 个概念

#### ① RobotHW / robot_hardware::RobotHW

> 🔗 [ros_control 官方 wiki](https://wiki.ros.org/ros_control) ｜ [hardware_interface](https://wiki.ros.org/hardware_interface)

`hardware_interface::RobotHW` 是 ros_control 定义的抽象基类，它只有两个"必须你自己实现"的钩子：

```cpp
virtual void read(const ros::Time& time, const ros::Duration& period) = 0;
virtual void write(const ros::Time& time, const ros::Duration& period) = 0;
```

你在里面写"怎么跟真实硬件通信"。写完之后，控制器**完全不用改**——这就是 ros_control 的意义：
换个机器人，只换 RobotHW，控制器复用。

#### ② Interface（接口）+ Handle（句柄）

> 🔗 [hardware_interface](https://wiki.ros.org/hardware_interface) ｜ 代码：`rm_common/hardware_interface/gpio_interface.h`（最简 Handle 示例）

```mermaid
classDiagram
    class Interface {
        <<业务窗口>>
        +registerHandle 句柄
        +getHandle 名字
    }
    class Handle {
        <<存折：名字 + 指针>>
        +name_ 字符串
        +pos_ 指向 double
        +vel_ 指向 double
        +effort_ 指向 double
    }
    class ActuatorStateInterface
    class JointStateInterface
    class EffortJointInterface
    class GpioStateInterface

    Interface <|-- ActuatorStateInterface
    Interface <|-- JointStateInterface
    Interface <|-- EffortJointInterface
    Interface <|-- GpioStateInterface
    Interface o-- Handle : 管理一堆
    Handle ..> ActData : 指针指向
```

这是 ROS 里最容易被绕晕的一对概念。用**银行**打比方：

- **Interface 是一个"业务窗口"**：比如"余额查询窗口"（JointStateInterface）、"转账窗口"（EffortJointInterface）。
  它本身不存数据，它存的是**一堆句柄**。
- **Handle 是一张"存折"**：它记录着"户名（名字）"和"钱存在哪个保险柜里（指向数据成员的指针）"。

关键点：**Handle 里存的是指针，不是值**。所以硬件层改了 `ActData.pos`，控制器那边立刻就能看到新值，
不需要任何拷贝。这个设计叫"零拷贝共享内存"。

本包用到的 Interface 一览（都在 `hardware_interface.h` 里声明）：

| 成员变量 | 类型 | 作用 |
| --- | --- | --- |
| `act_state_interface_` | `hardware_interface::ActuatorStateInterface` | 暴露**执行器**（电机）自己的 pos/vel/effort |
| `act_extra_interface_` | `rm_control::ActuatorExtraInterface` | 暴露 `halted` `need_calibration` 等额外状态 |
| `effort_act_interface_` | `hardware_interface::EffortActuatorInterface` | 让控制器直接给**电机**发力矩指令 |
| `robot_state_interface_` | `rm_control::RobotStateInterface` | 暴露整车状态 |
| `imu_sensor_interface_` | `hardware_interface::ImuSensorInterface` | 暴露 IMU |
| `rm_imu_sensor_interface_` | `rm_control::RmImuSensorInterface` | 带时间戳的 IMU |
| `gpio_state_interface_` | `rm_control::GpioStateInterface` | 读 GPIO |
| `gpio_command_interface_` | `rm_control::GpioCommandInterface` | 写 GPIO |
| `tof_radar_interface_` | `rm_control::TofRadarInterface` | 暴露 TOF 测距 |

`registerInterface(&xxx_interface_)` 就是把"窗口"挂到 ros_control 的大厅里，让控制器能找到。

#### ③ Actuator（执行器） vs Joint（关节）

> 🔗 [transmission_interface](https://wiki.ros.org/transmission_interface)

这两个词在本包里出现频率极高，务必分清：

- **Actuator = 电机本体**。它的角度单位是"编码器计数"，有减速箱。
- **Joint = 机器人关节**。它的角度单位是"弧度"，是你在 URDF 里定义的那个东西。

一个 3508 电机 + 19:1 减速箱，电机转 19 圈，关节转 1 圈。**这个换算就是 transmission 的职责**。

> 为什么本包不直接用 joint，还要专门搞 actuator 那一层？
> 因为机械上可能"两个电机推一个关节"（本包的 MultiActuatorTransmission 就是干这个），
> 也可能"一个电机带动两个对称关节"。只有分层才能表达这些结构。

#### ④ transmission（传动）

> 🔗 [transmission_interface](https://wiki.ros.org/transmission_interface) ｜ 本包扩展：[第 13 章](#第-13-章-transmission--多个电机驱动同一个关节)

`transmission_interface` 是 ros_control 的一个子包，职责就一句话：**在 actuator 空间和 joint 空间之间做数学换算**。

它从 URDF 的 `<transmission>` 标签读配置：

```xml
<transmission name="mit_joint_trans">
    <type>transmission_interface/SimpleTransmission</type>   <!-- 用哪个换算器 -->
    <actuator name="mit_joint_motor">
        <mechanicalReduction>1.0</mechanicalReduction>       <!-- 减速比 -->
    </actuator>
    <joint name="mit_joint">
        <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
        <offset>-0.004</offset>                              <!-- 零点偏移 -->
    </joint>
</transmission>
```

`<type>` 里写的字符串，会被 pluginlib 拿去查表，找到对应的"加载器"创建对象。
本包自己注册了一个新类型 `transmission_interface/MultiActuatorTransmission`（第 3 章、第 13 章）。

#### ⑤ CAN 总线与 RoboMaster 电机协议

> 🔗 [CAN 总线（维基百科）](https://en.wikipedia.org/wiki/CAN_bus) ｜ [Linux SocketCAN 文档](https://www.kernel.org/doc/html/latest/networking/can.html)

CAN 是汽车上用的总线，特点：**两根线（CAN_H / CAN_L）、差分信号、抗干扰、多设备并联**。
一帧标准 CAN 数据长这样：

```text
┌────────────┬─────────┬─────────────────────────┐
│  can_id    │ can_dlc │  data[0..7]（8 个字节）   │
│  (11 位ID) │ (长度)   │                          │
└────────────┴─────────┴─────────────────────────┘
```

RoboMaster 大疆电机的协议（本包只处理这两种）非常固定：

| 方向 | CAN ID | 内容 |
| --- | --- | --- |
| 电机 → 主控（反馈） | `0x201` ~ `0x20B` | 8 字节：机械角度(2B) + 转速(2B) + 实际电流(2B) + 温度(1B) + 保留(1B) |
| 主控 → 电机（控制） | `0x200` | 控制 ID 为 0x201~0x204 的 4 个电机，每个 2 字节（大端 int16 电流值） |
| 主控 → 电机（控制） | `0x1FF` | 控制 ID 为 0x205~0x208 的 4 个电机 |

一个 3508 电机的编码器是 **0~8191** 一圈（13 位），转速单位 rpm，电流值范围约 -16384~16384。

#### ⑥ pluginlib（插件机制）

> 🔗 [pluginlib](https://wiki.ros.org/pluginlib)

C++ 程序编译好之后是**死的**，不能运行时加功能。pluginlib 解决了这个：
你在一个 `.so` 里用宏 `PLUGINLIB_EXPORT_CLASS(子类, 基类)` 注册，再写一个 xml 描述文件，
别的程序就能"按名字字符串"在运行时 new 出你的对象。

本包用它注册了 `MultiActuatorTransmissionLoader`（第 3、13 章）。

#### ⑦ realtime（实时性）

> 🔗 [realtime_tools](https://wiki.ros.org/realtime_tools)

电机控制要求 1kHz 稳定循环，抖一下就可能炸机。所以：

- **不能在主循环里做阻塞操作**（比如直接 read 一个 socket）。所以 socketcan 用了**独立线程 + 缓冲区**。
- 发布 ROS 话题要用 `realtime_tools::RealtimePublisher`，它用 `trylock()` 避免锁住整个循环。
- 线程优先级用 `SCHED_FIFO`（实时调度策略）。

这些细节在代码里到处都是，后面会一个个指出。

#### ⑧ 单位

> 🔗 [REP-103 标准单位与坐标约定](https://www.ros.org/reps/rep-0103.html) ｜ [REP-145 关节约定](https://www.ros.org/reps/rep-0145.html)

初学最容易错的地方。**本包内部统一用国际单位制**：

| 量 | 单位 | 说明 |
| --- | --- | --- |
| pos | rad | 关节角度；执行器侧被系数换算过 |
| vel | rad/s |  |
| effort | N·m | 电机侧是"力矩"，3508 实际上给的是"电流"等效值 |
| temp | 摄氏度 |  |
| frequency | Hz | 电机上报频率，正常 1000 |

---

### 0.5 阅读顺序（本章路线图）

我刻意打乱了"文件夹顺序"，改成**依赖顺序**——目标是每读一个新文件，它用到的所有东西你都见过。

```text
第 1~3 章  构建文件        ← 先知道"有哪些零件、怎么拼起来"
第 4 章    rm_hw.cpp       ← 程序从哪开始（最外层）
第 5 章    control_loop    ← 主循环（谁调用 read/write）
第 6 章    types.h         ← 数据长什么样（最先需要的数据结构）
第 7 章    socketcan       ← 最底层：怎么收发字节
第 8 章    can_bus         ← 中层：字节怎么变成物理量（全包最硬的骨头）
第 9 章    hardware_interface.h ← 回到上层：这个类有哪些成员（地图）
第 10 章   parse.cpp       ← 怎么把 YAML 填进那些结构体
第 11 章   hardware_interface.cpp ← init/read/write 三件套
第 12 章   gpio_manager    ← 一个独立的小模块
第 13 章   transmission    ← 另一个独立的小模块
第 14~15 章 配置与启动     ← 从"代码"跳到"运行"
第 16 章   全景串联        ← 把前面全部串成一个时间轴
第 17 章   复现指南        ← 你自己动手
第 18 章   坑与 bug        ← 别盲目相信源码
```

> 建议：**每读完一章，回到 0.2 的那张三层图**，把刚读的部分标上去。
> 到第 16 章时，这张图应该已经在你脑子里了。

📎 [目录](#目录) ｜ ➡️ [下一章：第 1 章 package.xml —— 这个包"依赖谁"](#第-1-章-packagexml--这个包依赖谁)

---

## 第 1 章 package.xml —— 这个包"依赖谁"

```text
📄 涉及文件  package.xml（30 行）
🎚️ 难度  ★☆☆☆☆      🧩 前置  无
🎯 读完你能  说清 <depend> 和 <export> 各自的作用
```

### 1.1 它是干嘛的

`package.xml` 是 ROS 的**包的身份证 + 依赖清单**。`catkin_make` / `rosdep` / `rospack` 都靠它工作。

```xml
<?xml version="1.0"?>
<package format="2">
    <name>rm_hw</name>
    <version>0.1.20</version>
    <description>ROS control warped interface for RoboMaster motor and some robot hardware</description>
    <maintainer email="liaoqiayuan@gmail.com">Qiayuan Liao</maintainer>

    <license>BSD</license>
    <author email="liaoqiayuan@gmail.com">Qiayuan Liao</author>

    <!-- buildtool_depend: dependencies of the build process -->
    <buildtool_depend>catkin</buildtool_depend>
    <!-- build_depend: dependencies only used in source files -->
    <!-- depend: build, export, and execution dependency -->
    <depend>roscpp</depend>

    <depend>rm_common</depend>
    <depend>rm_msgs</depend>
    <depend>hardware_interface</depend>
    <depend>controller_interface</depend>
    <depend>transmission_interface</depend>
    <depend>joint_limits_interface</depend>
    <depend>controller_manager</depend>
    <depend>urdf</depend>
    <depend>realtime_tools</depend>

    <export>
        <transmission_interface plugin="${prefix}/rm_hw_loader_plugins.xml"/>
    </export>
</package>
```

### 1.2 三个依赖标签的区别

| 标签 | 什么时候用 | 本包的例子 |
| --- | --- | --- |
| `<buildtool_depend>` | **构建工具**本身，编译期要用的程序 | `catkin`（没有它 `catkin_make` 不认这个包） |
| `<build_depend>` | 只有**编译 C++ 代码**时需要（头文件） | （本包没单独用） |
| `<exec_depend>` | 只有**运行时**需要 | （本包没单独用） |
| `<depend>` | 上面三个的**合并写法**，最常用 | `roscpp`、`rm_common`、`urdf`…… |

**注意**：`roscpp` 是 ROS 的 C++ 客户端库；`rm_common` 是本项目自己的工具库（里面有 `LowPassFilter`、
`ImuComplementaryFilter`、各种 Handle 定义，第 6、11 章会大量用到）；`urdf` 用来解析机器人模型。

> **为什么 `find_package` 能成功？** 因为 `package.xml` 里声明了依赖，`catkin` 才会去把对应包的 CMake 配置找出来。

### 1.3 `<export>` 段：声明插件

```xml
<export>
    <transmission_interface plugin="${prefix}/rm_hw_loader_plugins.xml"/>
</export>
```

这行的意思是：**"我（rm_hw）给 `transmission_interface` 这个包贡献了一个插件描述文件，路径是
`<本包目录>/rm_hw_loader_plugins.xml`"**。

`${prefix}` 是 catkin 的变量，指向包的安装目录。ROS 在运行时会把所有包 `<export>` 里的这类声明收集起来，
所以当你 URDF 里写 `transmission_interface/MultiActuatorTransmission` 时，pluginlib 才知道"哦，去 rm_hw 这个包里找"。

这就是**插件机制的第一半**（第二半在第 3 章）。

### 1.4 语法点

**`<package format="2">`**
包格式版本。`format="1"` 是老格式（`<run_depend>`），`format="2"` 支持 `<depend>` 合并写法。
ROS Noetic 推荐 format 2。

**XML 里的 `${prefix}`**
不是 XML 语法，是 catkin **在生成环境时**做的变量替换。类似的还有 `${find:包名}`（在 launch 文件里用）。

**`<?xml version="1.0"?>`**
XML 声明，告诉解析器"这是 XML 1.0，用默认 UTF-8 编码"。严格来说可以省略，但写上更规范。

#### 📝 本章小结（第 1 章）

- `package.xml` 声明依赖 + 声明插件。
- `<depend>` 一次等于 build + exec + export 三件事。
- 没有 `<export>`，你的 transmission 插件在运行时**永远加载不到**（这是个非常隐蔽的坑）。

#### 🧠 自测题（第 1 章）

1. 如果我把 `<depend>urdf</depend>` 删掉，会在编译期还是运行期出错？为什么？
2. `<export>` 里的 `${prefix}` 如果写成绝对路径 `/home/ros/catkin_ws/src/rm_hw`，能工作吗？有什么坏处？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 0 章 先把脑子里的地图搭起来](#第-0-章-先把脑子里的地图搭起来) ｜ ➡️ [下一章：第 2 章 CMakeLists.txt —— 这个包"怎么编译"](#第-2-章-cmakeliststxt--这个包怎么编译)

---

## 第 2 章 CMakeLists.txt —— 这个包"怎么编译"

```text
📄 涉及文件  CMakeLists.txt（130 行）
🎚️ 难度  ★★☆☆☆      🧩 前置  第 1 章
🎯 读完你能  看懂为什么编出「一个可执行文件 + 一个插件库」
```

### 2.1 先看骨架（去掉注释）

```cmake
cmake_minimum_required(VERSION 3.10)
project(rm_hw)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-Wall -Werror -Wno-inconsistent-missing-override)

find_package(catkin REQUIRED
        COMPONENTS
        roscpp rm_common rm_msgs hardware_interface controller_interface
        transmission_interface joint_limits_interface controller_manager
        urdf realtime_tools
        )

catkin_package(
        INCLUDE_DIRS include
        LIBRARIES ${PROJECT_NAME}_loader_plugins
        CATKIN_DEPENDS roscpp rm_common rm_msgs ...
        DEPENDS
        )

include_directories(
        include
        ${catkin_INCLUDE_DIRS}
        )

add_library(${PROJECT_NAME}_loader_plugins
        src/transmission/multi_actuator_transmission_loader.cpp
        )

add_executable(${PROJECT_NAME}
        src/${PROJECT_NAME}.cpp
        src/hardware_interface/hardware_interface.cpp
        src/hardware_interface/parse.cpp
        src/hardware_interface/socketcan.cpp
        src/hardware_interface/can_bus.cpp
        src/hardware_interface/gpio_manager.cpp
        src/control_loop.cpp
        )

target_link_libraries(${PROJECT_NAME}_loader_plugins ${catkin_LIBRARIES})
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_loader_plugins ...)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION} FILES_MATCHING PATTERN "*.h")
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES rm_hw_loader_plugins.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
```

### 2.2 为什么产出两个目标？

```mermaid
flowchart TB
    subgraph SRC1["可执行文件的源码"]
        direction LR
        A1["rm_hw.cpp"]
        A2["hardware_interface.cpp"]
        A3["parse.cpp"]
        A4["socketcan.cpp"]
        A5["can_bus.cpp"]
        A6["gpio_manager.cpp"]
        A7["control_loop.cpp"]
    end
    SRC1 --> B["add_executable 编译链接"]
    B --> C["devel/lib/rm_hw/rm_hw<br/>可执行文件，rosrun 启动"]

    subgraph SRC2["插件库的源码"]
        D1["multi_actuator_transmission_loader.cpp"]
    end
    SRC2 --> E["add_library 编译链接"]
    E --> F["devel/lib/librm_hw_loader_plugins.so<br/>运行时被 dlopen 加载"]
```

这是本文件**最关键的设计点**，也是很多初学者看不明白的地方：

| 目标 | 类型 | 内容 | 为什么要单独拆 |
| --- | --- | --- | --- |
| `rm_hw` | **可执行文件** | main 入口 + 硬件接口 + CAN + 控制循环 | 这是 `rosrun rm_hw rm_hw` 跑的那个东西 |
| `rm_hw_loader_plugins` | **动态库 (.so)** | 只有 `multi_actuator_transmission_loader.cpp` | 它是**被 pluginlib 在运行时 dlopen 加载**的，必须独立成库 |

为什么插件必须独立成一个 `.so`？因为 pluginlib 的工作方式是：
**在运行时**用 `dlopen(librm_hw_loader_plugins.so)` 把库加载进内存，再用 `dlsym` 找那个注册过的工厂函数。
如果插件代码被静态链接进可执行文件，`dlopen` 就找不到它了。

而 `rm_hw_loader_plugins.xml` 里第一行 `<library path="lib/librm_hw_loader_plugins">` 就是这个 `.so` 的文件名。

### 2.3 逐条命令讲解

> 🔗 [catkin CMakeLists.txt 说明](https://wiki.ros.org/catkin/CMakeLists.txt) ｜ [CMake add_definitions](https://cmake.org/cmake/help/latest/command/add_definitions.html)

#### `cmake_minimum_required(VERSION 3.10)`
声明"我这个 CMakeLists 至少需要 3.10 版的 CMake"。Ubuntu 20.04 自带 3.16，没问题。

#### `set(CMAKE_CXX_STANDARD 14)` + `CMAKE_CXX_STANDARD_REQUIRED ON`
强制使用 **C++14** 标准，且"不允许编译器偷偷降级"。为什么强调这个？因为代码里用了
`std::make_unique`（C++14 才有）——用 C++11 编会失败。

> 注意：代码里还用了**指定初始化器** `ActData{ .name = ..., .type = ... }`，严格来说这是 C++20 的特性。
> GCC 从很早就把它当成**扩展**支持了，所以 C++14 下也能编过（但会有 warning，被 `-Werror` 挡住的话要加
> `-Wno-...`）。想彻底干净，应该升到 C++20。

#### `add_definitions(-Wall -Werror -Wno-inconsistent-missing-override)`
- `-Wall`：打开大部分警告。
- `-Werror`：**把警告当错误**，警告一个都不许有。（工程纪律，好处是代码干净，坏处是换个编译器版本就编不过）
- `-Wno-inconsistent-missing-override`：关掉"有的函数写了 override 有的没写"这类警告。

#### `find_package(catkin REQUIRED COMPONENTS ...)`
让 catkin 去把每个依赖包的 CMake 配置（`xxxConfig.cmake`）找出来，找到之后会提供三个变量：

| 变量 | 内容 |
| --- | --- |
| `${catkin_INCLUDE_DIRS}` | 所有依赖包的 `include` 目录 |
| `${catkin_LIBRARIES}` | 所有要链接的库 |
| `${catkin_PACKAGE_TARGETS}` | 现代写法用的 target 名字 |

后面 `include_directories()` 和 `target_link_libraries()` 就是在用前两个。

#### `catkin_package(...)`
生成 `rm_hwConfig.cmake` 等文件，**给别人用**。三个参数：
- `INCLUDE_DIRS include`：别人 `#include "rm_hw/xxx.h"` 时需要的头文件目录。
- `LIBRARIES ${PROJECT_NAME}_loader_plugins`：别人链接时要加的库。
- `CATKIN_DEPENDS ...`：别人用你时，也得连带依赖这些包。

#### `include_directories(include ${catkin_INCLUDE_DIRS})`
编译时 `-I` 参数。注意 `include` 目录下有 `rm_hw/` 这层子目录，所以代码里写
`#include "rm_hw/hardware_interface/can_bus.h"` 而不是 `#include "can_bus.h"`——**这层同名前缀是必须的**，
否则不同包里如果有同名头文件就会打架。

#### `add_library` / `add_executable`
列出源文件。注意 `rm_hw` 这个可执行文件把 6 个 `.cpp` 都包进来了——**它们是被"合并"成一个程序的**，
所以它们在同一个进程里，共享全局变量、能互相调用。

#### `target_link_libraries(... ${catkin_LIBRARIES})`
链接 ROS 的一堆库（roscpp、tf2、urdf……）。

#### `install(...)`
`catkin_make install` 时把产物拷到 `install/` 目录。三个 install 分别负责：
可执行文件 + 库、头文件、配置/launch/插件描述文件。

> 日常用 `devel` 空间时（`catkin_make` 默认走 devel），install 段其实不生效。
> 但它不能删——打包发布（`catkin_make install` / bloom）时依赖它。

### 2.4 语法点

**`${PROJECT_NAME}`**
CMake 变量替换语法。`project(rm_hw)` 之后，`${PROJECT_NAME}` 就等于 `rm_hw`。
所以 `add_executable(${PROJECT_NAME} ...)` 等价于 `add_executable(rm_hw ...)`，
`src/${PROJECT_NAME}.cpp` 就是 `src/rm_hw.cpp`。

**`FILES_MATCHING PATTERN "*.h"`**
只安装匹配这个通配符的文件。注意：本包的 `.h` 都放在 `include/rm_hw/include/rm_hw/...` 下，
而 `install(DIRECTORY include/${PROJECT_NAME}/ ...)` 会把 `include/rm_hw/` **目录本身**装过去，
保留子目录结构，所以最终是 `install/include/rm_hw/hardware_interface/can_bus.h`。

#### 📝 本章小结（第 2 章）

- 一个包编译出**一个可执行文件 + 一个插件库**。
- 插件必须独立成 `.so`，因为 pluginlib 靠 `dlopen` 在运行时加载。
- `include_directories` 让 `#include "rm_hw/xxx.h"` 能找到。

#### 🧠 自测题（第 2 章）

1. 试着把 `multi_actuator_transmission_loader.cpp` 加进 `add_executable` 的列表里，会发生什么？
   （提示：符号重复定义 / 插件加载失败）
2. 如果不写 `catkin_package(INCLUDE_DIRS include)`，别的包 `#include "rm_hw/xxx.h"` 会失败吗？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 1 章 package.xml —— 这个包"依赖谁"](#第-1-章-packagexml--这个包依赖谁) ｜ ➡️ [下一章：第 3 章 rm_hw_loader_plugins.xml —— 让 ROS 认识你的插件](#第-3-章-rm_hw_loader_pluginsxml--让-ros-认识你的插件)

---

## 第 3 章 rm_hw_loader_plugins.xml —— 让 ROS 认识你的插件

```text
📄 涉及文件  rm_hw_loader_plugins.xml（11 行）
🎚️ 难度  ★★☆☆☆      🧩 前置  第 2 章
🎯 读完你能  把插件三件套（export / xml / 宏）一一对上
```

```xml
<library path="lib/librm_hw_loader_plugins">
    <!-- Transmission types -->
    <class name="transmission_interface/MultiActuatorTransmission"
           type="transmission_interface::MultiActuatorTransmissionLoader"
           base_class_type="transmission_interface::TransmissionLoader">
        <description>
            Load from a URDF description the configuration of a joint using multiple actuator transmission.
        </description>
    </class>

</library>
```

### 3.1 三个属性的含义

| 属性 | 值 | 含义 |
| --- | --- | --- |
| `path` | `lib/librm_hw_loader_plugins` | `.so` 的路径（相对 ROS 的 lib 目录）。注意**不带 `.so` 后缀** |
| `class name` | `transmission_interface/MultiActuatorTransmission` | **给外人看的字符串名字**。URDF 里 `<type>` 写的就是这个 |
| `type` | `transmission_interface::MultiActuatorTransmissionLoader` | **真正的 C++ 类名**。pluginlib 用它在库里找符号 |
| `base_class_type` | `transmission_interface::TransmissionLoader` | 基类名，用于类型安全检查 |

**记住这个"双名制"**：`name`（字符串，URDF 用）/ `type`（C++ 类，代码用）。
初学者常把这两个搞混，结果 URDF 里写了 C++ 类名，pluginlib 就报 "Failed to load plugin"。

### 3.2 pluginlib 加载的完整链路

> 🔗 [pluginlib](https://wiki.ros.org/pluginlib)

```mermaid
sequenceDiagram
    autonumber
    participant U as URDF 的 type 字段
    participant TI as TransmissionInterfaceLoader
    participant PL as pluginlib
    participant PK as rm_hw 包的 package.xml
    participant SO as librm_hw_loader_plugins.so
    participant LD as MultiActuatorTransmissionLoader

    U->>TI: "transmission_interface/MultiActuatorTransmission"
    TI->>PL: createInstance 插件名
    PL->>PK: 读 export 段里的描述文件路径
    PK-->>PL: rm_hw_loader_plugins.xml
    PL->>PL: 在 xml 里找 name 相同的 class
    PL->>SO: dlopen 打开动态库
    SO-->>PL: 库加载成功
    PL->>SO: dlsym 找 PLUGINLIB_EXPORT_CLASS 注册的工厂
    SO-->>PL: 工厂函数指针
    PL->>LD: new MultiActuatorTransmissionLoader
    TI->>LD: load transmission_info
    LD-->>TI: Transmission 智能指针
```

对应关系（第 1 章的 `<export>` 提供"去哪找文件"，本章的文件提供"文件里有什么类"）：

```xml
<!-- package.xml -->
<export><transmission_interface plugin="${prefix}/rm_hw_loader_plugins.xml"/></export>
                                    └──────────────┬──────────────┘
                                                   ▼
                                    <!-- rm_hw_loader_plugins.xml -->
                                    <library path="lib/librm_hw_loader_plugins">
                                        <class name="..." type="..."/>
                                    </library>
                                                   ▲
                                                   │
                                    <!-- multi_actuator_transmission_loader.cpp -->
                                    PLUGINLIB_EXPORT_CLASS(MultiActuatorTransmissionLoader, TransmissionLoader)
```

**三处必须一致**，缺一不可。这是初学者最容易卡住的地方，后面第 13 章还会再对一遍。

### 3.3 语法点

**`<library path="lib/libxxx">` 为什么不带 `.so`？**
因为 pluginlib 在不同平台上后缀可能不同（Linux `.so` / macOS `.dylib`），它自己拼后缀。

**为什么 `name` 里带斜杠？**
ROS 的惯例是"`包名/类名`"，这样不同包可以有同名类而不冲突。

#### 📝 本章小结（第 3 章）

- 插件三件套：`package.xml` 的 `<export>` + 本 XML 的 `<class>` + 代码里的 `PLUGINLIB_EXPORT_CLASS`。
- `name` 是给 URDF 用的字符串，`type` 是给 C++ 用的类名。

#### 🧠 自测题（第 3 章）

1. 我想新加一个 `MultiJointTransmission`，需要改哪些文件的哪些行？
2. 如果我把 `name` 写成 `MultiActuatorTransmission`（去掉 `transmission_interface/`），URDF 里怎么写才能加载成功？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 2 章 CMakeLists.txt —— 这个包"怎么编译"](#第-2-章-cmakeliststxt--这个包怎么编译) ｜ ➡️ [下一章：第 4 章 src/rm_hw.cpp —— 程序的入口](#第-4-章-srcrm_hwcpp--程序的入口)

---

## 第 4 章 src/rm_hw.cpp —— 程序的入口

```text
📄 涉及文件  src/rm_hw.cpp（73 行）
🎚️ 难度  ★★☆☆☆      🧩 前置  第 0、3 章
🎯 读完你能  说清节点名为什么决定了 YAML 第一行该写什么
```

从这一章开始进入"运行时"。先看最外层：程序是怎么起来的。

### 4.1 完整代码（已加注释）

> 🔗 [roscpp 概览](https://wiki.ros.org/roscpp/Overview) ｜ [AsyncSpinner 与回调](https://wiki.ros.org/roscpp/Overview/Callbacks%20and%20Spinning)

```cpp
#include "rm_hw/control_loop.h"        // 注意只 include 了一个头文件

int main(int argc, char** argv)
{
  ros::init(argc, argv, "rm_hw");      // ① 初始化 ROS，节点名叫 "rm_hw"
  ros::NodeHandle nh;                  // ② 全局命名空间句柄

  // ③ 用 2 个线程做 ROS 回调（service / topic / param 等），
  //    避免"加载控制器"这种耗时回调把 1kHz 控制循环卡住
  ros::AsyncSpinner spinner(2);
  spinner.start();

  try
  {
    // ④ 创建硬件接口对象（注意：此时还没初始化，只是 new 出来）
    std::shared_ptr<rm_hw::RmRobotHW> rm_hw_hw_interface = std::make_shared<rm_hw::RmRobotHW>();

    // ⑤ 启动控制循环（构造函数里会 init 硬件 + 起线程）
    rm_hw::RmRobotHWLoop control_loop(nh, rm_hw_hw_interface);

    // ⑥ 主线程在这里阻塞，直到 Ctrl+C 或 rosnode kill
    ros::waitForShutdown();
  }
  catch (const ros::Exception& e)       // ⑦ 只捕获 ros::Exception
  {
    ROS_FATAL_STREAM("Error in the hardware interface:\n"
                     << "\t" << e.what());
    return 1;
  }

  return 0;
}
```

### 4.2 逐行讲解

#### ① `ros::init(argc, argv, "rm_hw")`

三个参数：
- `argc/argv`：命令行参数，ROS 会从里面解析 `__name:=xxx` `__ns:=xxx` `_param:=value` 这类特殊参数。
- `"rm_hw"`：**节点名**。这个名字极其重要，因为：

```text
节点名 "rm_hw"  →  私有命名空间 = /rm_hw/
                →  所以 yaml 里的 rm_hw: loop_frequency 正好落在 /rm_hw/loop_frequency
                →  所以 ros::NodeHandle nh_p("~") 能读到它
```

**这就是为什么 `hw_config_template.yaml` 第一行必须是 `rm_hw:`**——它是节点私有参数的名字空间。
如果你把节点名改成 `my_hw`，那 yaml 的第一行就得改成 `my_hw:`，否则所有参数都读不到。

> 补充：launch 里 `<node name="rm_hw" .../>` 中的 name 会**覆盖** `ros::init` 里的名字。
> 所以真正决定命名空间的是 launch 里的 name。

#### ② `ros::NodeHandle nh`

NodeHandle 是"操作参数服务器 / 话题 / 服务的遥控器"。不带参数的构造 = 全局命名空间（`/`）。
它待会儿会被传给 `RmRobotHWLoop`，用来读 `/robot_description`、发布 `/actuator_states`。

#### ③ `ros::AsyncSpinner spinner(2)`

ROS 有两种消息处理方式：

| 方式 | 说明 | 问题 |
| --- | --- | --- |
| `ros::spin()` | 当前线程一直转，处理回调 | 主线程被占死，没法干别的 |
| `ros::AsyncSpinner(N)` | 起 N 个线程专门处理回调 | 需要自己管线程安全 |

这里为什么必须要 AsyncSpinner？
因为**控制循环跑在一个独立线程里（1kHz）**，而 ROS 的回调（比如 controller_manager 加载控制器、
服务请求）也需要线程。如果只有 `ros::spin()`，回调和控制循环会互相阻塞。

注释里写得很清楚：

> *We run the ROS loop in a separate thread as external calls, such as service callbacks loading
> controllers, can block the (main) control loop*

翻译：**"加载控制器"这种外部服务调用会阻塞控制循环，所以 ROS 消息处理必须放到别的线程"。**

#### ④ `std::make_shared<rm_hw::RmRobotHW>()`

创建一个"智能指针管理的 RmRobotHW 对象"。此时构造函数是 `RmRobotHW() = default`（空实现），
所以**还没有做任何初始化**——真正的初始化在下一步的 `RmRobotHWLoop` 构造函数里。

**为什么要用 `shared_ptr` 而不是普通对象？**
因为要同时被 `main` 和 `RmRobotHWLoop` 持有。用 `shared_ptr` 谁都不用管"谁来 delete"，
最后一个持有者销毁时自动释放。

#### ⑤ `rm_hw::RmRobotHWLoop control_loop(nh, rm_hw_hw_interface);`

这一行干了**非常多的活**（下一章细讲），简要说：

1. 从参数服务器读 `loop_frequency` / `cycle_time_error_threshold` / `thread_priority`；
2. 调 `hardware_interface->setCanBusThreadPriority()` 和 `init()`（**这里才真正打开 CAN、注册接口**）；
3. 创建 `controller_manager::ControllerManager`；
4. **起一个独立线程**跑 1kHz 循环；
5. 给那个线程设置实时优先级。

注意它是个**局部对象**：`main` 函数里的栈变量。因为 `ros::waitForShutdown()` 会一直阻塞，
所以 `control_loop` 的生命周期一直延续到程序结束——析构函数里会 `join` 线程。

#### ⑥ `ros::waitForShutdown()`

阻塞，直到收到 Ctrl+C（SIGINT）或 `rosnode kill`。
内部其实就是 `ros::WallDuration(0.1).sleep()` 死循环检查 `ros::ok()`。

#### ⑦ `catch (const ros::Exception& e)` —— 这里有坑！

`RmRobotHWLoop` 的构造函数在参数缺失时会 `throw std::runtime_error(...)`（见下一章）。
而 `ros::Exception` 的继承关系是：

```cpp
class Exception : public std::runtime_error { ... };   // ros 里的定义
```

也就是说 **`ros::Exception` 是 `std::runtime_error` 的子类**。
`catch (ros::Exception&)` **能捕获子类，但捕获不了父类**。所以：

```cpp
throw std::runtime_error(...);   // ← 抛的是父类
catch (const ros::Exception& e)  // ← 只接子类，接不住！
```

结果是：异常穿透 `main`，触发 `std::terminate()`，程序以 **abort** 结束（还会打印
`terminate called after throwing an instance of 'std::runtime_error'`），而不是优雅地 `return 1`。

> **如果你想复现并改进**：把 catch 改成 `catch (const std::exception& e)`，
> 就能同时接住 `std::runtime_error` 和 `ros::Exception`（因为它是 `std::exception` 的孙子类）。
> 这是"读源码要敢怀疑"的第一个例子，第 18 章还会列更多。

### 4.3 整体结构图

```mermaid
flowchart TB
    M["main 开始"] --> I["ros::init 节点名 rm_hw<br/>决定了私有参数命名空间 /rm_hw"]
    I --> S["AsyncSpinner 2 线程<br/>后台处理 ROS 回调"]
    S --> H["make_shared RmRobotHW<br/>此时还是空对象"]
    H --> L["构造 RmRobotHWLoop"]
    L --> L1["读 3 个参数：<br/>loop_frequency / cycle_time_error_threshold / thread_priority"]
    L1 --> L2["hw->init 打开 CAN、注册接口<br/>（返回值被忽略，是个 bug）"]
    L2 --> L3["new ControllerManager"]
    L3 --> L4["std::thread 启动 1kHz 循环<br/>并设置 SCHED_FIFO"]
    L4 --> W["ros::waitForShutdown 阻塞"]
    W --> X["Ctrl+C → 析构 → 停止线程"]
```

### 4.4 语法点

**`int main(int argc, char** argv)`**
`char** argv` 就是 `char* argv[]`，即"字符串数组"。`argv[0]` 是程序名。

**`std::make_shared<T>(args...)`**
等价于 `std::shared_ptr<T>(new T(args...))`，但**只分配一次内存**（对象和控制块合在一起），效率更高。
C++14 起还有 `std::make_unique`。

**`ROS_FATAL_STREAM("..." << ...)`**
ROS 日志宏家族：

| 宏 | 级别 | 写法 |
| --- | --- | --- |
| `ROS_DEBUG` / `ROS_DEBUG_STREAM` | 调试 | `..._STREAM` 支持 `<<` 拼接 |
| `ROS_INFO` / `ROS_INFO_STREAM` | 信息 |  |
| `ROS_WARN` / `ROS_WARN_THROTTLE(秒, ...)` | 警告 | `_THROTTLE` 限频打印 |
| `ROS_ERROR` / `ROS_ERROR_STREAM_ONCE` | 错误 | `_ONCE` 只打一次 |
| `ROS_FATAL` | 致命 |  |

带 `_STREAM` 的版本内部用 `std::stringstream`，所以能写 `<<`；不带的用 printf 风格 `%d`。

**`e.what()`**
`std::exception` 的标准方法，返回错误描述字符串。`catch` 到的异常对象**永远用 `const&` 接**，
因为 `&` 避免拷贝（异常对象可能很大），`const` 避免误改。

#### 📝 本章小结（第 4 章）

- `main` 只做四件事：初始化 ROS、起 spinner、构造 `RmRobotHWLoop`、阻塞等待。
- 节点名 → 私有参数命名空间 → YAML 第一行的 key。
- `AsyncSpinner` 是为了让控制循环不被 ROS 回调阻塞。

#### 🧠 自测题（第 4 章）

1. 如果去掉 `spinner.start()`，程序还能收到 service 请求吗？控制循环还会跑吗？
2. `ros::init(argc, argv, "foo")` 但 launch 里写 `<node name="rm_hw">`，最终私有命名空间是什么？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 3 章 rm_hw_loader_plugins.xml —— 让 ROS 认识你的插件](#第-3-章-rm_hw_loader_pluginsxml--让-ros-认识你的插件) ｜ ➡️ [下一章：第 5 章 control_loop.h / control_loop.cpp —— 1kHz 的心跳](#第-5-章-control_looph--control_loopcpp--1khz-的心跳)

---

## 第 5 章 control_loop.h / control_loop.cpp —— 1kHz 的心跳

```text
📄 涉及文件  include/rm_hw/control_loop.h（102 行）+ src/control_loop.cpp（125 行）
🎚️ 难度  ★★★☆☆      🧩 前置  第 4 章
🎯 读完你能  自己写一个 1kHz 固定周期循环，并安全地停线程
```

这是整个程序的"心脏"。读完这一章，你就知道 `read → controller → write` 这个节奏是怎么被驱动的。

### 5.1 头文件：类里有什么

```cpp
#pragma once

#include "rm_hw/hardware_interface/hardware_interface.h"
#include <chrono>
#include <thread>
#include <ros/ros.h>
#include <controller_manager/controller_manager.h>

namespace rm_hw
{
using namespace std::chrono;        // 让 duration / duration_cast 不用写 std::chrono::
using clock = high_resolution_clock; // 给类型起别名，后面写 clock::time_point 就行

class RmRobotHWLoop
{
public:
  RmRobotHWLoop(ros::NodeHandle& nh, std::shared_ptr<RmRobotHW> hardware_interface);
  ~RmRobotHWLoop();

  void update();          // 一次循环的全部工作

private:
  ros::NodeHandle nh_;                                    // ROS 句柄副本

  // Settings
  double cycle_time_error_threshold_{};                   // 允许的周期误差（秒）

  // Timing
  std::thread loop_thread_;                               // 控制循环线程
  std::atomic_bool loop_running_;                         // 线程运行标志（原子，防数据竞争）
  double loop_hz_{};                                      // 循环频率 Hz
  ros::Duration elapsed_time_;                            // 上一次循环耗时
  clock::time_point last_time_;                           // 上一次循环的时间点

  std::shared_ptr<controller_manager::ControllerManager> controller_manager_;
  std::shared_ptr<RmRobotHW> hardware_interface_;
};
}  // namespace rm_hw
```

#### 逐项解释

**`using namespace std::chrono;` 放在头文件里**
一般**不推荐**在头文件里写 `using namespace`（会污染所有 include 它的文件），
但这里是本项目内部的私有头，作者图方便就写了。你自己写库时应该避免。

**`using clock = high_resolution_clock;`**
类型别名（C++11 的 `using` 比 `typedef` 更好读）。`high_resolution_clock` 通常是纳秒级精度的时钟。

**`std::atomic_bool loop_running_;`**
普通 `bool` 在两个线程里同时读写是**未定义行为**（编译器可能把它优化进寄存器，另一个线程改了你也看不到）。
`std::atomic_bool` 保证：读和写都是不可分割的原子操作，且编译器不会乱序优化。

**成员变量后面的 `{}`，比如 `double loop_hz_{};`**
叫**默认成员初始化器**。意思是"如果构造函数没给我赋值，我的初始值就是 `{}`（对 double 来说是 0.0）"。
好处：**绝对不会出现"未初始化的垃圾值"**。C++ 里声明 `double x;` 并不保证是 0，可能是内存里的随机数。

**`std::atomic_bool loop_running_;` 为什么没写 `{}`？**
`std::atomic_bool` 的默认构造函数在 C++20 之前**不初始化**（C++20 起才初始化为 false）。
所以严格来说这里有个隐患，不过构造函数里马上赋值了 `loop_running_ = true;`，所以没问题。

**`ros::Duration elapsed_time_;`** vs **`clock::time_point last_time_;`**
两种时间表示：
- `ros::Duration` 是 ROS 的"时长"类型，**能直接传给硬件接口**（因为接口签名要求 `const ros::Duration&`）。
- `clock::time_point` 是 C++ 标准库的"时间点"，**适合做精确的差值计算**。

所以循环里两者都用：算差值用 `clock`，传参用 `ros::Duration`。

### 5.2 构造函数：整个程序的"启动脚本"

> 🔗 [controller_manager](https://wiki.ros.org/controller_manager) ｜ [ros::NodeHandle 私有命名空间](https://wiki.ros.org/roscpp/Overview/NodeHandles)

```cpp
RmRobotHWLoop::RmRobotHWLoop(ros::NodeHandle& nh, std::shared_ptr<RmRobotHW> hardware_interface)
  : nh_(nh), hardware_interface_(std::move(hardware_interface))
{
  // ① 读三个必填参数
  int error = 0, thread_priority;
  ros::NodeHandle nh_p("~");                          // "~" = 私有命名空间 /rm_hw/
  error += !nh_p.getParam("loop_frequency", loop_hz_);
  error += !nh_p.getParam("cycle_time_error_threshold", cycle_time_error_threshold_);
  error += !nh_p.getParam("thread_priority", thread_priority);
  if (error > 0)
  {
    char error_message[] = "could not retrieve one of the required parameters\n\trm_hw/loop_hz or "
                           "rm_hw/cycle_time_error_threshold or "
                           "rm_hw/thread_priority";
    ROS_ERROR_STREAM(error_message);
    throw std::runtime_error(error_message);
  }

  // ② 初始化硬件接口（这是真正干活的地方）
  hardware_interface_->setCanBusThreadPriority(thread_priority);
  hardware_interface_->init(nh, nh_p);

  // ③ 创建控制器管理器
  controller_manager_.reset(new controller_manager::ControllerManager(hardware_interface_.get(), nh_));

  // ④ 记下起始时间
  last_time_ = clock::now();

  // ⑤ 起控制线程
  loop_running_ = true;
  loop_thread_ = std::thread([&]() {
    while (loop_running_)
    {
      if (loop_running_)
        update();
    }
  });

  // ⑥ 给线程设置实时优先级
  sched_param sched{ .sched_priority = thread_priority };
  if (pthread_setschedparam(loop_thread_.native_handle(), SCHED_FIFO, &sched) != 0)
    ROS_WARN("Failed to set threads priority (one possible reason could be that the user and the group permissions "
             "are not set properly.).\n");
}
```

#### ① 参数读取的"小技巧"

```cpp
error += !nh_p.getParam("loop_frequency", loop_hz_);
```

`getParam` 返回 `bool`（读到 true / 没读到 false）。前面加 `!` 就成了 "没读到 = 1"，
累加到 `error` 上。**三个参数一个都没读到就是 error=3，读到两个就是 1，都读到就是 0**。
最后只判断 `error > 0`，就一次性检查了全部参数——不用写三个 if。

**这是老 C++ 程序员的惯用手法**，初看有点绕，看懂就很简单。

> 顺带指出：报错信息里写的是 `rm_hw/loop_hz`，但实际参数名是 **`loop_frequency`**——
> 这是作者的笔误（注释和报错文案都写成了 loop_hz）。
> **以 `getParam` 的第一个参数为准**，报错文案只是给人看的。

**参数名从哪来？**

```yaml
rm_hw:
  loop_frequency: 1000
  cycle_time_error_threshold: 0.001
```

`nh_p` 是私有命名空间 `/rm_hw`，所以 `getParam("loop_frequency")` 实际读的是 `/rm_hw/loop_frequency`。
YAML 里 `rm_hw:` 这一层刚好对上。

> **`thread_priority` 这个参数在仓库的 config 里没写！**
> `hw_config_template.yaml` / `test_motor.yaml` 都没有 `thread_priority`。
> 也就是说跑真实配置时会走到 `error > 0` 分支，直接抛异常退出。
> 你要么在自己的 yaml 里补上 `thread_priority: 10`，要么接受它起不来。
> （test 用的 launch 里 `clear_params="true"` 也会清掉一些参数，注意排查）

#### ② `init` 的返回值被忽略了！

```cpp
hardware_interface_->init(nh, nh_p);     // init 返回 bool，这里没接
```

`RmRobotHW::init()` 返回 `bool`，失败时返回 `false`。但这里**没有检查**。
后果：如果 CAN 打不开、URDF 解析失败，程序不会退出，而是带着一个半初始化的对象继续跑，
后面读数据全是 0，表现成"机器人不动"。

**这是第二个值得怀疑的点**。正确写法：

```cpp
if (!hardware_interface_->init(nh, nh_p))
  throw std::runtime_error("hardware interface init failed");
```

#### ③ `controller_manager_.reset(new ...)`

`shared_ptr::reset(ptr)` = "把我指向的对象换成 ptr，旧的引用计数减一"。
这里完全可以用 `std::make_shared`，写得新一点：

```cpp
controller_manager_ = std::make_shared<controller_manager::ControllerManager>(hardware_interface_.get(), nh_);
```

`hardware_interface_.get()` 从 `shared_ptr` 取出**裸指针**——因为 ControllerManager 的构造函数
只接受 `RobotHW*`，不需要它的所有权（它不会 delete 这个指针）。

#### ⑤ 线程与 lambda

```cpp
loop_thread_ = std::thread([&]() {
  while (loop_running_)
  {
    if (loop_running_)
      update();
  }
});
```

**lambda 语法拆解**：

```text
[&]  ()        { ... }
 │   │          └── 函数体
 │   └── 参数列表（空）
 └── 捕获列表：& 表示"按引用捕获所有用到的外部变量"
```

这里捕获的是 `this`（隐式）和 `loop_running_`。因为 `update()` 是成员函数，lambda 里得能用 `this->update()`。

> **危险点**：`[&]` 按引用捕获。如果 `RmRobotHWLoop` 对象比线程先死，线程里访问 `this` 就是**野指针**。
> 本程序里 `control_loop` 一直活到程序结束（`waitForShutdown` 阻塞着），所以安全。
> 但你自己写的时候，**一定要在析构里先停线程**——作者的析构函数正是这么做的（见 5.4）。

**`while (loop_running_) { if (loop_running_) update(); }`**
这里有个重复判断（外层 while 判断了，里面又判断一次）。冗余但无害。
更规范的写法是 `while (loop_running_) update();`。

#### ⑥ `sched_param sched{ .sched_priority = thread_priority };`

又是**指定初始化器**。等价于：

```cpp
sched_param sched;
sched.sched_priority = thread_priority;
```

但更简洁，且不会漏初始化其他字段。

**`pthread_setschedparam(thread, SCHED_FIFO, &param)`**
把线程的调度策略改成 `SCHED_FIFO`（先进先出的实时策略）：
**这个线程一旦就绪就会抢占所有普通线程，直到它自己让出 CPU**。

- 为什么需要？1kHz 循环，周期 1ms。普通线程可能被别的进程打断几十 ms，机器人就会抖。
- 为什么可能失败？`SCHED_FIFO` 需要 `CAP_SYS_NICE` 权限（通常要 root，或配置 `limits.conf`）。
  失败时只是 `ROS_WARN`，程序照常跑（用普通调度）。

**`loop_thread_.native_handle()`**
把 `std::thread` 转成底层平台的线程句柄（Linux 上是 `pthread_t`）。

### 5.3 update()：一次循环的全部工作

```cpp
void RmRobotHWLoop::update()
{
  // ① 算时间
  const auto current_time = clock::now();
  const duration<double> desired_duration(1.0 / loop_hz_);              // 期望周期：1/1000 = 1ms
  duration<double> time_span = duration_cast<duration<double>>(current_time - last_time_);
  elapsed_time_ = ros::Duration(time_span.count());                      // 实际周期（秒）
  last_time_ = current_time;

  // ② 检查周期超时
  const double cycle_time_error = (elapsed_time_ - ros::Duration(desired_duration.count())).toSec();
  if (cycle_time_error > cycle_time_error_threshold_)
    ROS_WARN_STREAM("Cycle time exceeded error threshold by: " << cycle_time_error - cycle_time_error_threshold_
                                                               << "s, "
                                                               << "cycle time: " << elapsed_time_ << "s, "
                                                               << "threshold: " << cycle_time_error_threshold_ << "s");
  // ③ 输入：读硬件
  hardware_interface_->read(ros::Time::now(), elapsed_time_);

  // ④ 控制：跑所有控制器
  controller_manager_->update(ros::Time::now(), elapsed_time_);

  // ⑤ 输出：写硬件
  hardware_interface_->write(ros::Time::now(), elapsed_time_);

  // ⑥ 睡眠到下一个周期
  const auto sleep_till = current_time + duration_cast<clock::duration>(desired_duration);
  std::this_thread::sleep_until(sleep_till);
}
```

#### ① 时间计算进阶

```cpp
duration<double> desired_duration(1.0 / loop_hz_);    // 构造一个"1 毫秒"的时长
```

`std::chrono::duration<Rep>` 的第一个模板参数是"用什么类型存数值"。这里用 `double`（浮点秒），
所以 `desired_duration.count()` 就是 `0.001`。

```cpp
duration<double> time_span = duration_cast<duration<double>>(current_time - last_time_);
```

`current_time - last_time_` 得到的是 `clock::duration`（纳秒整数）。
`duration_cast<duration<double>>` 把它**转换成"浮点秒"**。注意这是**类型转换**，不做数值缩放之外的魔法。

```cpp
elapsed_time_ = ros::Duration(time_span.count());
```

ROS 的 `ros::Duration` 构造函数接受 `double seconds`。这行把 `0.001` 转成 ROS 的时长对象，
好传给 `read/write`（它们的签名是 `const ros::Duration&`）。

**为什么要两套时间类型？** 因为设计者想用标准库做高精度计时，但 ros_control 的接口签名固定用 `ros::Duration`。

#### ② 周期检查

```cpp
const double cycle_time_error = (elapsed_time_ - ros::Duration(desired_duration.count())).toSec();
```

`elapsed_time_ - desired` = "实际周期 - 期望周期" = 超时量。比如实际跑了 3ms，期望 1ms，就是 0.002。
超过阈值（0.001）就报警。

`.toSec()` 把 `ros::Duration` 转成秒（double）。

**注意**：这里只是**报警**，不做任何补偿。控制频率掉下去了就是掉下去了。

#### ③④⑤ 核心三行

```cpp
hardware_interface_->read(ros::Time::now(), elapsed_time_);    // 读硬件 → 更新关节状态
controller_manager_->update(ros::Time::now(), elapsed_time_);  // 跑所有控制器 → 更新指令
hardware_interface_->write(ros::Time::now(), elapsed_time_);   // 写指令 → 发 CAN
```

- `ros::Time::now()` 是**当前墙钟时间**（ROS 时间，可能来自 `/clock`）。
- `elapsed_time_` 是**这一拍的时长**，控制器用它做积分（PID 的 dt）。

`controller_manager_->update()` 内部做的事：遍历所有已加载且已启动的控制器，调用它们的 `update(time, period)`。
控制器在 `update` 里通过句柄读关节状态、写关节指令。

#### ⑥ 睡到下一个周期

```cpp
const auto sleep_till = current_time + duration_cast<clock::duration>(desired_duration);
std::this_thread::sleep_until(sleep_till);
```

这是**固定周期**（fixed-rate）写法：目标唤醒时刻 = **本次开始时刻 + 1ms**。

假设本次循环从 t=0 开始，干了 0.3ms，那就睡到 t=1.0ms。
如果干活花了 1.5ms（超时），`sleep_until` 立刻返回（因为目标时刻已过），下一拍马上开始。
**这样误差不会累积**——这一点比 `sleep_for(1ms)` 好（后者会累积误差，实际频率慢慢掉到 900Hz）。

### 5.4 析构函数：安全地停线程

```cpp
RmRobotHWLoop::~RmRobotHWLoop()
{
  loop_running_ = false;                  // ① 通知线程退出
  if (loop_thread_.joinable())
    loop_thread_.join();                  // ② 等线程真正结束
}
```

**这是 C++ 多线程最重要的纪律**：

1. `std::thread` 对象如果在"还能 join"的状态下被销毁，标准库会调用 `std::terminate()` 直接崩溃。
   所以**必须**在析构里 `join()` 或 `detach()`。
2. 先设标志再 join，顺序不能反。如果先 join，线程还在 `while (loop_running_)` 里死循环，永远等不到头。

**`joinable()`**：判断线程是否"可等待"（还没 join 也还没 detach）。

### 5.5 完整时序图

```mermaid
sequenceDiagram
    autonumber
    participant M as 主线程 main
    participant S as ROS 回调线程 x2
    participant L as 控制循环线程
    participant R as CAN 接收线程 x每路1个

    M->>S: AsyncSpinner 启动
    M->>M: new RmRobotHW
    M->>L: 构造 RmRobotHWLoop
    L->>L: 读参数
    L->>R: init → 打开 CAN → pthread_create
    Note over R: 进入 select 循环等帧
    L->>L: new ControllerManager
    L->>L: 启动 1kHz 线程并设 SCHED_FIFO
    M->>M: waitForShutdown 阻塞
    loop 每 1 ms
        L->>L: read → update → write
    end
    R-->>L: 收到帧 → 加锁 push 进 read_buffer_
    S->>S: 处理 service / 加载控制器，不阻塞控制线程
```

### 5.6 语法点速查

| 语法 | 含义 |
| --- | --- |
| `: nh_(nh), hw_(std::move(hw))` | **成员初始化列表**，在函数体之前初始化成员 |
| `std::move(x)` | 把 x 转成右值引用，**转移**资源而不是拷贝（对 shared_ptr 就是移动指针） |
| `error += !getParam(...)` | bool 取反当 int 用 |
| `[&]() { ... }` | lambda，按引用捕获 |
| `.native_handle()` | 拿到底层线程句柄 |
| `duration_cast<T>(d)` | 时间单位转换 |
| `.count()` | 取出 duration 的数值 |
| `sleep_until(tp)` | 睡到某个**时间点**（区别于 sleep_for 睡多久） |
| `joinable()` / `join()` | 线程能否/如何合并 |
| `std::atomic_bool` | 线程安全的布尔量 |

#### 📝 本章小结（第 5 章）

| 线程 | 数量 | 干什么 | 谁创建 |
| --- | --- | --- | --- |
| ROS 回调线程 | 2 | 处理 service / 参数 / 控制器加载 | `AsyncSpinner(2)` |
| 控制循环线程 | 1 | 1kHz 跑 read/ctrl/write | `std::thread` |
| CAN 接收线程 | **每路 CAN 一个** | 收帧、塞进缓冲区 | `SocketCAN::startReceiverThread()` |

**三条线程 + 缓冲区 + 互斥锁**，这就是本包全部并发的来源。后面第 7、8 章会讲第三条线程怎么通信。

#### 🧠 自测题（第 5 章）

1. `loop_hz_ = 1000` 时，`desired_duration.count()` 是多少？
2. 如果一次 `update()` 花了 0.5ms，`sleep_until` 让线程睡多久？如果花了 1.5ms 呢？
3. 为什么不能把 `loop_running_` 改成普通 `bool`？
4. 如果析构函数里写 `detach()` 而不是 `join()`，会有什么风险？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 4 章 src/rm_hw.cpp —— 程序的入口](#第-4-章-srcrm_hwcpp--程序的入口) ｜ ➡️ [下一章：第 6 章 types.h —— 全包的"数据字典"](#第-6-章-typesh--全包的数据字典)

---

## 第 6 章 types.h —— 全包的"数据字典"

```text
📄 涉及文件  include/rm_hw/hardware_interface/types.h（100 行）
🎚️ 难度  ★★☆☆☆      🧩 前置  第 0 章
🎯 读完你能  背下 5 个结构体的关键字段，知道每个字段谁写谁读
```

### 6.1 这个文件为什么重要

整个包的核心数据全在这 4 个结构体里。**先认识它们，后面所有代码都只是"填这些结构体"和"读这些结构体"**。

```mermaid
classDiagram
    class ActCoeff {
        <<每种型号一份>>
        +act2pos 计数到弧度
        +act2vel rpm到rad每秒
        +act2effort 电流到N·m
        +effort2act 反向
        +max_out 限幅上限
    }
    class ActData {
        <<每个电机一份>>
        +name type stamp seq
        +q_raw qd_raw temp q_circle
        +pos vel effort
        +cmd_effort exe_effort
        +lp_filter 低通滤波
    }
    class ImuData {
        <<每个 IMU 一份>>
        +ori 四元数
        +angular_vel linear_acc
        +协方差矩阵 3x3
        +imu_filter 互补滤波
    }
    class TofData {
        <<每个 TOF 一份>>
        +distance
        +strength
    }
    class CanDataPtr {
        <<指针包，交给 CanBus>>
        +type2act_coeffs_
        +id2act_data_
        +id2imu_data_
        +id2tof_data_
    }
    CanDataPtr ..> ActCoeff : 指向
    CanDataPtr ..> ActData : 指向
    CanDataPtr ..> ImuData : 指向
    CanDataPtr ..> TofData : 指向
    ActData ..> ActCoeff : 按 type 查系数
```

### 6.2 完整代码（已加注释）

```cpp
#pragma once

#include <string>
#include <rm_common/filters/lp_filter.h>       // LowPassFilter
#include <rm_common/filters/imu_filter_base.h> // ImuFilterBase
#include <unordered_map>

namespace rm_hw
{
// ============ ① 系数：每种电机型号一份，从 YAML 读 ============
struct ActCoeff
{
  double act2pos, act2vel, act2effort, pos2act, vel2act, effort2act, max_out, act2pos_offset, act2vel_offset,
      act2effort_offset, kp2act, kd2act;  // for MIT Cheetah motor
};

// ============ ② 执行器状态：每个电机一份 ============
struct ActData
{
  std::string name;      // 名字，例如 "right_front_wheel_motor"
  std::string type;      // 型号，例如 "rm_3508"
  ros::Time stamp;       // 最近一次收到反馈的时间
  uint64_t seq;          // 收到过多少帧（用于判断"是不是第一帧"）
  bool halted = false, need_calibration = false, calibrated = false, calibration_reading = false;
  uint16_t q_raw;        // 原始编码器值 0~8191
  int16_t qd_raw;        // 原始转速 rpm
  uint8_t temp;          // 温度（摄氏度）
  int64_t q_circle;      // 转了几圈（多圈累计）
  uint16_t q_last;       // 上一帧的 q_raw（用于判断跨圈）
  double frequency;      // 反馈频率 Hz
  double pos, vel, effort;                        // 换算后的物理量（rad, rad/s, N·m）
  double cmd_pos, cmd_vel, cmd_effort, exe_effort; // 指令相关
  double offset;                                  // 零点偏移（标定用）
  // For multiple cycle under absolute encoder (RoboMaster motor)
  LowPassFilter* lp_filter;                       // 低通滤波器（滤速度）
};

// ============ ③ IMU：每个 IMU 一份 ============
struct ImuData
{
  ros::Time time_stamp;
  std::string imu_name;
  double ori[4];                     // 四元数 (w,x,y,z)
  double angular_vel[3], linear_acc[3];   // 角速度、线加速度
  double angular_vel_offset[3];      // 角速度零偏
  double ori_cov[9], angular_vel_cov[9], linear_acc_cov[9];  // 3x3 协方差矩阵
  double temperature, angular_vel_coeff, accel_coeff, temp_coeff, temp_offset;
  bool accel_updated, gyro_updated, camera_trigger;
  bool enabled_trigger;
  rm_common::ImuFilterBase* imu_filter;   // 滤波器（互补滤波）
};

// ============ ④ TOF 雷达 ============
struct TofData
{
  double strength;   // 信号强度
  double distance;   // 距离
};

// ============ ⑤ 指针包：把 map 的地址交给 CanBus ============
struct CanDataPtr
{
  std::unordered_map<std::string, ActCoeff>* type2act_coeffs_;
  std::unordered_map<int, ActData>* id2act_data_;
  std::unordered_map<int, ImuData>* id2imu_data_;
  std::unordered_map<int, TofData>* id2tof_data_;
};
}  // namespace rm_hw
```

### 6.3 ActCoeff：系数怎么来的

这是"**从电机原始值 → 物理量**"和"**从物理量 → 电机原始值**"的换算表。以 `actuator_coefficient.yaml` 里的
3508 为例：

```yaml
rm_3508:                       # 型号名，ActData::type 里存的就是这个字符串
  act2pos: 0.0007669903        # 2π/8192，一个编码器计数对应多少弧度
  act2vel: 0.1047197551        # 2π/60，1 rpm 对应多少 rad/s
  act2effort: 1.90702994e-5    # 一个电流单位对应多少 N·m
  effort2act: 52437.561519     # 1/act2effort，反向换算
  max_out: 16384               # 输出上限（电流值的最大绝对值）
```

#### 命名规则：`a2b` = "把 a 换算成 b"

| 字段 | 公式 | 用在哪 |
| --- | --- | --- |
| `act2pos` | 弧度 *per* 计数 = 2π/8192 | **读**：`pos = q_raw * act2pos` |
| `act2vel` | rad/s *per* rpm = 2π/60 | **读**：`vel = qd_raw * act2vel` |
| `act2effort` | N·m *per* 电流单位 | **读**：`effort = cur * act2effort` |
| `pos2act` | 计数 *per* 弧度 = 1/act2pos | **写**（只有 cheetah 用） |
| `vel2act` | rpm *per* rad/s | **写**（只有 cheetah 用） |
| `effort2act` | 电流单位 *per* N·m = 1/act2effort | **写**：`cmd = exe_effort * effort2act` |
| `max_out` | 电流值上限 | **写**：限幅用 |
| `act2pos_offset` 等 | 零偏（原始值域的中点） | 只有 cheetah（MIT 电机）用 |

> **为什么 3508 的 act2effort 是 `20/16384*0.0156223893`？**
> 因为大疆官方协议里，"电流值 16384"对应"实际电流 20A"，而 3508 的**转矩常数**约 0.0156223893 N·m/A。
> 所以：`1 单位 = 20/16384 A = 20/16384 * 0.0156223893 N·m ≈ 1.907e-5 N·m`。
> 这个系数是**经验标定**出来的，不是理论值——不同批次电机有差异，这也是入门者最容易调不准的地方。

#### 2006 电机的 `act2pos` 为什么多了个 `1/36`？

```yaml
rm_2006:
  act2pos: 2.13078897e-5  # 2PI/8192*(1/36)
```

因为 2006 电机**自带 36:1 减速箱**。编码器装在**电机轴**上，转 36 圈关节才转 1 圈。
所以：`1 计数 = 2π/8192 / 36 rad`。这其实是"把减速比预先算进系数"的做法，
这样 transmission 里就可以写 `mechanicalReduction = 1`（简化配置，但降低了通用性）。

#### cheetah（MIT 电机）的系数为什么这么多

```yaml
cheetah:
  act2pos: 3.81475547e-4  # 25/65535
  act2pos_offset: -12.5   # 原始值域的中点
```

因为 MIT Cheetah 电机的协议是**定点数编码**：位置是 16 位无符号（0~65535），映射到 -12.5~12.5 rad；
速度 12 位映射到 -65~65 rad/s；力矩 12 位映射到 -18~18 N·m。
所以读到 `q_raw` 后要先**减去中点**（offset）再乘系数。

注意：代码里 `pos = act2pos * q_raw + act2pos_offset + q_circle*8π + offset`。
这里的 `act2pos_offset` 是**加法偏置**（-12.5），而 3508 的 `offset` 是**标定偏移**——两个不同的东西，容易混。

### 6.4 ActData：每个电机一份的"状态卡"

这个结构体是**全包被读写最频繁**的，值得逐字段吃透。

#### 分三组看

**第 1 组：身份信息（配置时写一次）**

```cpp
std::string name;   // "right_front_wheel_motor"，来自 YAML 的 key
std::string type;   // "rm_3508"，来自 YAML 的 type 字段
LowPassFilter* lp_filter;  // 滤波器对象，parse 时 new 出来
```

**第 2 组：原始数据（CAN 读出来直接塞）**

```cpp
uint16_t q_raw;      // 0~8191 的机械角度
int16_t  qd_raw;     // 转速 rpm，有符号
uint8_t  temp;       // 温度
uint16_t q_last;     // 上一帧的 q_raw（跨圈检测用）
int64_t  q_circle;   // 跨了几圈，可以为负
uint64_t seq;        // 帧计数
ros::Time stamp;     // 这帧的时间戳
double   frequency;  // 反馈频率
```

**第 3 组：物理量（换算后）**

```cpp
double pos, vel, effort;                    // 当前状态（读方向）
double cmd_pos, cmd_vel, cmd_effort;        // 指令（写方向，控制器给的）
double exe_effort;                          // 实际执行的力矩（会被限幅）
double offset;                              // 零点标定偏移
```

#### 为什么要有 `cmd_effort` 和 `exe_effort` 两个？

这是本包一个**很重要但很容易忽略的设计**（`hardware_interface.cpp` 的 `write()` 里）：

```text
控制器发指令  →  exe_effort（先传给 transmission）
                     ↓
              记录一份：cmd_effort = exe_effort      ← "原始愿望"
                     ↓
              joint_limits 限幅（可能会改成更小的值）
                     ↓
              再跑一次 transmission → exe_effort（可能被砍）  ← "实际执行"
```

于是你可以同时看到：
- `cmd_effort`：控制器**想要**多大
- `exe_effort`：经过安全限幅后**实际**发出去多大

这俩都会被发布到 `/actuator_states` 话题，调试时非常有用（"我指令给 5，怎么只出 3？" → 被限幅了）。

#### `q_circle` 与"多圈"

RoboMaster 电机是**绝对式编码器**，但它只报"圆周内的位置"（0~8191），**不报第几圈**。
如果关节需要转超过 1 圈（比如云台的 yaw 有时要），就必须**自己数圈**：

```text
这一帧 q_raw = 8100
下一帧 q_raw = 100      →  差值 = -8000，绝对值 > 4096 → 判定为"正向跨过零点" → q_circle++
```

阈值为什么是 4096（半圈）？因为电机 1kHz 上报，1ms 内不可能真的转过半圈（除非 30000rpm）。
所以任何超过半圈的"跳变"只可能是**跨零点**。

**代码里的实现**（`can_bus.cpp`）：

```cpp
if (act_data.seq != 0)  // 不是第一帧
{
  if (act_data.q_raw - act_data.q_last > 4096)
    act_data.q_circle--;
  else if (act_data.q_raw - act_data.q_last < -4096)
    act_data.q_circle++;
}
```

> ⚠️ 注意 `q_raw` 和 `q_last` 都是 `uint16_t`，但相减时 C++ 会**自动提升为 int**，所以能得到负数。
> 如果用 `uint16_t` 存差值就会溢出成 6 万多，逻辑就错了。这是个 C++ 整数提升的经典细节。

#### `LowPassFilter* lp_filter` 为什么是指针？

三个原因：
1. `LowPassFilter` 的构造函数需要 `ros::NodeHandle&`（要读 `lp_cutoff_frequency` 参数），
   没法在 `ActData{}` 的聚合初始化里就地构造。
2. 需要在 `parseActData` 里 `new` 出来（每个电机一个，参数不同）。
3. 结构体要保持"可聚合初始化"（所有成员是平凡的）。

**代价**：指针没有所有者管理，`ActData` 析构时不会 delete 它 → **内存泄漏**。
但程序生命周期只有一个，进程退出时内核会回收，所以实际影响为 0。
（工程上更规范的做法是 `std::unique_ptr<LowPassFilter>`，但那样 `ActData` 就不能用 `{...}` 聚合初始化了。）

#### `uint16_t` / `int16_t` / `uint8_t` / `int64_t` 是什么

`<cstdint>` 里的**定长整数类型**。数字表示位宽，`u` 开头表示无符号：

| 类型 | 位宽 | 范围 |
| --- | --- | --- |
| `uint8_t` | 8 | 0 ~ 255 |
| `int16_t` | 16 | -32768 ~ 32767 |
| `uint16_t` | 16 | 0 ~ 65535 |
| `int64_t` | 64 | 约 ±9.2e18 |
| `uint64_t` | 64 | 0 ~ 1.8e19 |

**为什么不用 `int`？** 因为 `int` 的位宽**不保证**（可能是 16/32/64 位）。
和硬件协议打交道时，**必须**用定长类型，否则换个平台就崩。

### 6.5 ImuData：协方差为什么是 9 个元素的数组

```cpp
double ori_cov[9], angular_vel_cov[9], linear_acc_cov[9];
```

`3x3` 矩阵用**一维数组拍平**存（行优先）：

```text
矩阵         数组下标
[a b c]      [0]=a [1]=b [2]=c
[d e f]      [3]=d [4]=e [5]=f
[g h i]      [6]=g [7]=h [8]=i
```

代码里只填对角线：

```cpp
.ori_cov = { cov[0], 0., 0.,
             0., cov[1], 0.,
             0., 0., cov[2] }
```

因为传感器三个轴**互不相关**，协方差矩阵是对角阵。

> 这也是 `sensor_msgs/Imu` 消息的格式（它的 `covariance` 字段就是 `float64[9]`），
> 所以可以直接塞给 ROS 的 IMU 接口。

#### `bool accel_updated, gyro_updated` 干什么用

IMU 的**陀螺仪和加速度计是分别上报的**（两帧，不同 CAN ID）：
- `0x300`：陀螺仪 + 温度
- `0x301`：加速度计 + 触发信号

`read()` 开头先把两个标志清零，读到哪一帧就把对应标志置 true，最后用这两个标志判断"这一拍数据是否完整"。

### 6.6 CanDataPtr：为什么是"指针的指针"

```cpp
struct CanDataPtr
{
  std::unordered_map<std::string, ActCoeff>* type2act_coeffs_;
  std::unordered_map<int, ActData>* id2act_data_;
  std::unordered_map<int, ImuData>* id2imu_data_;
  std::unordered_map<int, TofData>* id2tof_data_;
};
```

#### 为什么要传指针而不是直接传 map？

因为数据的所有者是 `RmRobotHW`（它持有 `bus_id2act_data_` 这些 map），
而 `CanBus` 只是**借用**来读写。如果 `CanBus` 里存 map 的副本，它改的就不是 `RmRobotHW` 的那份了，
修改永远回不去。

#### 为什么"按 bus 分开"？

```cpp
// RmRobotHW 里：
std::unordered_map<std::string, std::unordered_map<int, ActData>> bus_id2act_data_;
//                  bus 名字            id → 数据
```

因为**每路 CAN 是独立的物理总线**，电机 ID 只在同一路总线上唯一。
`can0` 上有 0x201，`can1` 上也可以有 0x201，它们是两个不同的电机。所以必须两层 map。

#### `unordered_map` vs `map`

| 容器 | 底层 | 查找 | 有序？ |
| --- | --- | --- | --- |
| `std::map` | 红黑树 | O(log n) | 有序（按 key 排） |
| `std::unordered_map` | 哈希表 | 平均 O(1) | 无序 |

代码里满屏 `unordered_map`，是因为每秒要查 1000 次 × 电机数，O(1) 更快。
**但它的顺序随机**——所以 `publishActuatorState` 里发出来的电机顺序是不确定的，
调试时看到顺序变了不要慌。

#### 一个必须知道的性质：**引用/指针稳定性**

```cpp
std::unordered_map<int, ActData> m;
ActData& a = m[0x201];       // 拿到引用
m[0x202] = ActData{...};     // 插入新元素，可能触发 rehash
// a 依然有效！                 ← 因为 rehash 只重建"桶数组"，不搬动"结点"
```

`unordered_map` 是**结点式容器**（node-based），插入新元素不会让已有元素的地址失效
（只有 `erase` 才会）。**这正是 `CanDataPtr` 敢存 `&map` 的前提**——
`init()` 里先把所有电机的 `ActData` 插好，再把 map 的地址交给 `CanBus`。

如果换成 `std::vector<ActData>`，一扩容所有指针就全废了——这就是选 `map` 而不是 `vector` 的深层原因。

### 6.7 语法点

**`struct` vs `class`**
唯一区别：`struct` 的成员**默认 public**，`class` 默认 private。
本包用 `struct` 表示"纯数据"，用 `class` 表示"有行为的对象"，这是 C++ 的通行惯例。

**`#pragma once`**
保证头文件只被 include 一次。等价于传统的 `#ifndef XXX_H / #define XXX_H / #endif`，但更简洁。
（严格说是编译器扩展，但 GCC/Clang/MSVC 全都支持。）

**`bool halted = false, ...`**
C++11 的**类内成员初始值**。如果聚合初始化时没指定这个成员，就用这里的默认值。

**`double ori[4];` 在结构体里**
C 风格数组。它不能直接用 `=` 赋值（除了初始化列表）。所以代码里用 `{}` 清零：

```cpp
.ori = {},                                    // 全 0
.angular_vel_offset = { a, b, c }             // 逐个赋值
```

**`namespace rm_hw { ... }`**
命名空间，防止符号冲突。文件末尾的注释 `}  // namespace rm_hw` 是团队规范（看起来舒服，也方便折叠）。

**`*` 在类型后面：`std::unordered_map<...>*`**
"指向该类型的指针"。`CanDataPtr` 里 4 个成员都是指针。

#### 📝 本章小结（第 6 章）

| 结构体 | 数量 | 生命周期 | 谁写 | 谁读 |
| --- | --- | --- | --- | --- |
| `ActCoeff` | 每个型号 1 个 | 启动时 | `parseActCoeffs` | `can_bus.cpp` |
| `ActData` | 每个电机 1 个 | 运行中持续更新 | `parseActData` + `CanBus::read/write` | 接口句柄、`publishActuatorState` |
| `ImuData` | 每个 IMU 1 个 | 运行中持续更新 | `parseImuData` + `CanBus::read` | IMU 接口、滤波器 |
| `TofData` | 每个 TOF 1 个 | 运行中 | `CanBus::read` | TOF 接口 |
| `CanDataPtr` | 每路 CAN 1 个 | 运行中 | `init` | `CanBus` 全部方法 |

#### 🧠 自测题（第 6 章）

1. `q_raw` 为什么是 `uint16_t` 而不是 `int16_t`？
2. 如果两个电机接在 `can0` 和 `can1` 上，但 ID 都是 `0x201`，`bus_id2act_data_` 会冲突吗？
3. `cmd_effort` 和 `exe_effort` 在什么情况下会不一样？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 5 章 control_loop.h / control_loop.cpp —— 1kHz 的心跳](#第-5-章-control_looph--control_loopcpp--1khz-的心跳) ｜ ➡️ [下一章：第 7 章 socketcan.h / socketcan.cpp —— 和 Linux 内核说 CAN 话](#第-7-章-socketcanh--socketcancpp--和-linux-内核说-can-话)

---

## 第 7 章 socketcan.h / socketcan.cpp —— 和 Linux 内核说 CAN 话

```text
📄 涉及文件  include/rm_hw/hardware_interface/socketcan.h（102 行）+ src/hardware_interface/socketcan.cpp（179 行）
🎚️ 难度  ★★★★☆      🧩 前置  第 5 章
🎯 读完你能  用 SocketCAN 独立收发 CAN 帧（不依赖 ROS 也能跑）
```

这是**整个包最底层**的模块：把"CAN 帧"发出去 / 收进来。
理解它不需要懂电机，只需要懂 **Linux socket 编程**。

### 7.1 先理解 Linux 的 CAN 抽象

> 🔗 [SocketCAN 官方文档](https://www.kernel.org/doc/html/latest/networking/can.html) ｜ [can(7) 手册](https://man7.org/linux/man-pages/man7/can.7.html)

在 Linux 里，CAN 总线被抽象成一个**网络接口**（就像 eth0、wlan0 一样），叫 `can0`、`can1`。
所以操作 CAN 的方式**和操作网卡一模一样**：

```text
网卡编程：  socket(PF_INET, SOCK_DGRAM, 0)  →  bind 到 192.168.1.1:8080  →  read/write
CAN 编程：  socket(PF_CAN, SOCK_RAW, CAN_RAW) →  bind 到 can0          →  read/write
```

**一模一样的四步**：建 socket → 找接口索引 → bind → 收发。

#### 前提：内核里要有 can 设备

```bash
# 加载驱动（USB-CAN 分析仪 / 树莓派 SPI-CAN / 工控机自带）
sudo modprobe gs_usb          # 具体模块名看你的硬件
# 配置波特率（RoboMaster 电机是 1Mbps）
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
# 检查
ip -details link show can0
candump can0                  # 能看到帧就说明通了
```

**代码里不负责这些**——程序假设 `can0` 已经 `up` 了。如果没 up，`open()` 会失败并重试。

### 7.2 头文件

```cpp
#pragma once

#include <linux/can.h>      // can_frame 结构体 + CAN_RAW / CAN_MTU 等宏
#include <net/if.h>         // ifreq 结构体 + IFNAMSIZ 宏（接口名最大长度）
// Multi-threading
#include <pthread.h>        // pthread_t / pthread_create
#include <boost/function.hpp>   // boost::function（C++11 前的通用函数对象）

namespace can       // ← 注意：这是 can 命名空间，不是 rm_hw！
{
class SocketCAN
{
private:
  ifreq interface_request_{};       // 保存接口名和接口索引
  sockaddr_can address_{};          // bind 用的地址结构
  pthread_t receiver_thread_id_{};  // 接收线程的 ID

public:
  int sock_fd_ = -1;                    // socket 文件描述符（-1 = 没打开）
  bool terminate_receiver_thread_ = false;  // 请求接收线程退出
  bool receiver_thread_running_ = false;    // 接收线程是否在跑

  SocketCAN() = default;            // 默认构造函数（什么都不做）
  ~SocketCAN();                     // 析构：自动 close

  bool open(const std::string& interface,
            boost::function<void(const can_frame& frame)> handler,
            int thread_priority);

  void close();
  bool isOpen() const;
  void write(can_frame* frame) const;
  bool startReceiverThread(int thread_priority);

  boost::function<void(const can_frame& frame)> reception_handler;  // 收到帧时调谁
};
}  // namespace can
```

#### 头文件里几个要点

**① `namespace can` 不是 `namespace rm_hw`**

这是从另一个开源库（`ros_canopen` 的 `socketcan_interface`）借来的代码，保持了原来的命名空间。
所以用的时候要写 `can::SocketCAN`，而 `CanBus` 里成员声明是 `can::SocketCAN socket_can_;`。

**② `int sock_fd_ = -1;` 为什么是 public？**

因为接收线程函数 `socketcan_receiver_thread` 是个**普通 C 函数**（不是成员函数），
它拿到 `SocketCAN*` 之后要直接访问 `sock_fd_`、`terminate_receiver_thread_` 等成员。
声明成 public 就不用加 `friend` 了——**这是图方便，不是好设计**。

**③ `= -1` 的含义**

Linux 里所有"打开的东西"（文件、socket、管道）都是一个小整数，叫**文件描述符（fd）**。
- `fd >= 0`：有效
- `fd == -1`：无效/失败

所以 `isOpen()` 就一句 `return sock_fd_ != -1;`。

**④ `boost::function<void(const can_frame&)>`**

"能存放任意可调用对象（函数指针、lambda、bind 表达式）的容器"，签名是"接受一个 `const can_frame&`，无返回值"。
C++11 之后可以用 `std::function` 完全替代。用 boost 是历史遗留。

**为什么需要它？** 因为 `SocketCAN` 不应该知道"收到帧之后要干什么"。它只负责收，
真正处理帧的是 `CanBus::frameCallback`。把函数**作为参数传进来**，这叫**回调（callback）**，
是实现"解耦"的标准手法。

**⑤ `ifreq interface_request_{};` 末尾的 `{}`**

**值初始化**，把所有字段清零。对 `ifreq` 这种 C 结构体特别重要——它里面有个 union，
不初始化就可能带垃圾值。

**⑥ `explicit`（这里其实没写，但你应该知道）**

单参数构造函数默认允许**隐式转换**，比如 `LowPassFilter f = 150;` 会编译通过（很危险）。
加 `explicit` 就禁止了。`rm_common` 里的 `LowPassFilter` 就加了。

**⑦ `const` 成员函数：`void write(can_frame* frame) const;`**

`const` 在函数后面表示"这个函数**不修改对象自己的成员变量**"。
但注意它**能修改指针指向的内容**——所以 `write` 里可以改 `frame` 指向的数据，但不能改 `sock_fd_`。

### 7.3 open()：建立连接

> 🔗 [socket(2)](https://man7.org/linux/man-pages/man2/socket.2.html) ｜ [ioctl(2) / SIOCGIFINDEX](https://man7.org/linux/man-pages/man2/ioctl.2.html) ｜ [bind(2)](https://man7.org/linux/man-pages/man2/bind.2.html)

```cpp
bool SocketCAN::open(const std::string& interface,
                     boost::function<void(const can_frame& frame)> handler,
                     int thread_priority)
{
  reception_handler = std::move(handler);      // ① 保存回调

  // ② 建 socket
  sock_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (sock_fd_ == -1)
  {
    ROS_ERROR("Error: Unable to create a CAN socket");
    return false;
  }

  // ③ 拷贝接口名（"can0"）到 ifreq
  char name[16] = {};  // avoid stringop-truncation
  strncpy(name, interface.c_str(), interface.size());
  strncpy(interface_request_.ifr_name, name, IFNAMSIZ);

  // ④ 用 ioctl 查接口索引
  if (ioctl(sock_fd_, SIOCGIFINDEX, &interface_request_) == -1)
  {
    ROS_ERROR("Unable to select CAN interface %s: I/O control error", name);
    close();
    return false;
  }

  // ⑤ bind
  address_.can_family = AF_CAN;
  address_.can_ifindex = interface_request_.ifr_ifindex;
  int rc = bind(sock_fd_, reinterpret_cast<struct sockaddr*>(&address_), sizeof(address_));
  if (rc == -1)
  {
    ROS_ERROR("Failed to bind socket to %s network interface", name);
    close();
    return false;
  }

  // ⑥ 起接收线程
  return startReceiverThread(thread_priority);
}
```

#### ② `socket(PF_CAN, SOCK_RAW, CAN_RAW)` 三个参数

| 参数 | 值 | 含义 |
| --- | --- | --- |
| domain | `PF_CAN` | 协议族 = CAN（`PF_` = protocol family） |
| type | `SOCK_RAW` | 原始套接字，你直接拿到 `can_frame` 结构体 |
| protocol | `CAN_RAW` | 原始 CAN 协议（相对于 CAN_BCM 等高级协议） |

返回一个 fd。**失败返回 -1**，这是所有 Unix 系统调用的统一约定。

#### ③ 为什么搞一个 `char name[16]` 中转？

```cpp
char name[16] = {};  // avoid stringop-truncation
strncpy(name, interface.c_str(), interface.size());
strncpy(interface_request_.ifr_name, name, IFNAMSIZ);
```

`ifr_name` 的类型是 `char ifr_name[IFNAMSIZ];`，`IFNAMSIZ = 16`。
如果直接 `strncpy(ifr_name, interface.c_str(), IFNAMSIZ)`，而字符串正好 16 字节，
`strncpy` 不会补 `'\0'`，编译器的 `-Wstringop-truncation` 会报警（然后被 `-Werror` 变成错误）。

作者用了一个 16 字节的临时数组先清零，再考贝，绕过了这个警告。**属于"哄编译器"的写法**。

> 真正严谨的写法是：
> ```cpp
> if (interface.size() >= IFNAMSIZ) { ROS_ERROR("interface name too long"); return false; }
> std::strncpy(interface_request_.ifr_name, interface.c_str(), IFNAMSIZ - 1);
> ```
> 顺便堵住缓冲区溢出的风险。

#### ④ `ioctl(fd, SIOCGIFINDEX, &ifreq)`

`ioctl` 是"设备控制"万能系统调用。`SIOCGIFINDEX` 的意思是
**"请把名字为 `ifr_name` 的接口的索引号填到 `ifr_ifindex` 里"**。

为什么需要索引？因为 `bind()` 需要一个数字索引，不是名字。

#### ⑤ `bind()` 和 `reinterpret_cast`

```cpp
address_.can_family = AF_CAN;
address_.can_ifindex = interface_request_.ifr_ifindex;
int rc = bind(sock_fd_, reinterpret_cast<struct sockaddr*>(&address_), sizeof(address_));
```

- `can_family`：address family，固定 `AF_CAN`
- `can_ifindex`：接口索引
- `reinterpret_cast<struct sockaddr*>`：`bind` 是老 API，参数类型是通用的 `sockaddr*`。
  各种协议族的地址结构（`sockaddr_in`、`sockaddr_can`……）都是"伪继承"自它。
  `reinterpret_cast` 就是**强行把一种指针当另一种用**（不做任何转换，只改类型标签）。

> 这是 C++ 里**最危险**的转换之一。四种 cast 的定位：
> - `static_cast`：编译期能确定的合理转换（int↔double，基类↔派生类指针）→ **日常用这个**
> - `dynamic_cast`：运行期检查的类型转换（多态类型）→ 安全和性能权衡时用
> - `const_cast`：去掉 const 属性 → 极少用，通常是设计有问题
> - `reinterpret_cast`：二进制重新解释 → **只在跟 C API 打交道时用**

### 7.4 close()：关连接

```cpp
void SocketCAN::close()
{
  terminate_receiver_thread_ = true;      // ① 请求线程退出
  while (receiver_thread_running_)        // ② 忙等线程真的退出
    ;

  if (!isOpen())
    return;
  ::close(sock_fd_);                      // ③ 关 fd
  sock_fd_ = -1;
}
```

#### ② 这个 `while` 有个坑

```cpp
while (receiver_thread_running_) ;
```

这是**忙等（busy-wait）**：CPU 100% 空转，直到标志变 false。
如果接收线程因为某种原因卡住（比如在 `read` 里阻塞），这里就**死循环到天荒地老**。

更好的做法是 `pthread_join(receiver_thread_id_, nullptr)`。

不过实际能工作：接收线程的 `select()` 有 1 秒超时（见 7.6），最多等 1 秒就会检查标志退出。

#### ③ `::close` 前面的 `::`

```cpp
::close(sock_fd_);
```

`::` 表示**全局命名空间**。因为 `SocketCAN` 自己也有个成员函数叫 `close`，
如果只写 `close(sock_fd_)`，编译器会以为是递归调用成员函数。加 `::` 强制用全局的 `close`。

**这也是为什么成员函数叫 `close()` 而系统调用也叫 `close()`** —— 名字冲突，必须用 `::` 区分。

### 7.5 write()：发送帧

```cpp
void SocketCAN::write(can_frame* frame) const
{
  if (!isOpen())
  {
    ROS_ERROR_THROTTLE(5., "Unable to write: Socket %s not open", interface_request_.ifr_name);
    return;
  }
  if (::write(sock_fd_, frame, sizeof(can_frame)) == -1)
    ROS_DEBUG_THROTTLE(5., "Unable to write: The %s tx buffer may be full", interface_request_.ifr_name);
}
```

**关键点**：`sizeof(can_frame)` 是 16 字节（`CAN_MTU`），不是 8。
因为 `can_frame` 包含 `can_id`(4B) + `can_dlc`(1B) + `pad`(3B) + `data[8]` = 16 字节。
内核要看到完整的结构体才知道 ID 和长度。

**为什么用 `ROS_DEBUG_THROTTLE` 而不是 ERROR？**
因为写失败通常是"发送缓冲区满了"——在 1kHz、多电机的场合这很常见，不算严重错误。
用 DEBUG 级别 + 限频 5 秒，避免日志刷屏把系统拖垮。

### 7.6 接收线程：本文件的核心

> 🔗 [select(2) 手册（注意 timeout 是"传入传出"参数）](https://man7.org/linux/man-pages/man2/select.2.html)

```cpp
static void* socketcan_receiver_thread(void* argv)
{
  auto* sock = (SocketCAN*)argv;          // ① 恢复对象指针

  fd_set descriptors;                     // ② select 用的 fd 集合
  int maxfd = sock->sock_fd_;             // ③ 集合里最大的 fd
  struct timeval timeout { };             // ④ 超时时间
  can_frame rx_frame{};                   // ⑤ 收帧缓冲

  sock->receiver_thread_running_ = true;
  while (!sock->terminate_receiver_thread_)
  {
    timeout.tv_sec = 1.;                  // ⑥ 每次循环都要重设
    FD_ZERO(&descriptors);
    FD_SET(sock->sock_fd_, &descriptors);
    if (select(maxfd + 1, &descriptors, nullptr, nullptr, &timeout))
    {
      size_t len = read(sock->sock_fd_, &rx_frame, CAN_MTU);
      if (len < 0)
        continue;
      if (sock->reception_handler != nullptr)
        sock->reception_handler(rx_frame);   // ⑦ 回调出去
    }
  }
  sock->receiver_thread_running_ = false;
  return nullptr;
}
```

#### ① `(SocketCAN*)argv` 是什么操作

`pthread_create` 的线程函数签名**固定**是 `void*(*)(void*)`——只能传一个 `void*`。
所以启动时把 `this` 强转成 `void*` 传进来，这里再转回去。

```cpp
pthread_create(&receiver_thread_id_, nullptr, &socketcan_receiver_thread, this);
//                                                                        └── 就是它
```

**这是 C 语言没有模板/闭包时唯一能传"上下文"的办法**。C++ 的 `std::thread` 可以直接写
`std::thread([this]{...})`，就不用这么绕了。

#### ②③④⑤ `select` 是什么

`select` 是**多路复用 IO**：一次等待多个 fd，其中任何一个有数据就返回。

```cpp
select(maxfd+1, &readfds, &writefds, &exceptfds, &timeout);
```

| 参数 | 含义 |
| --- | --- |
| `maxfd + 1` | 要检查的 fd 范围（0 到 maxfd），所以传 maxfd+1 |
| `&readfds` | 关心"可读"的 fd 集合（**传入传出参数**） |
| `nullptr` | 不关心可写 |
| `nullptr` | 不关心异常 |
| `&timeout` | 最多等多久 |

**返回值**：
- `> 0`：有几个 fd 就绪
- `0`：超时
- `-1`：出错

**为什么不用阻塞的 `read()`？**
因为阻塞 `read` 时，线程没法响应"退出"请求。用 `select` 带 1 秒超时，
就能在"没数据"的间隙检查一次 `terminate_receiver_thread_`，实现**优雅退出**。

**`FD_ZERO` / `FD_SET`**：宏，清空/添加集合元素。`fd_set` 本质是一个位图。

**⑥ 为什么 `timeout` 每次循环都要重设？**
因为 `select` 会**修改** `timeout`（把剩余时间写回去）。第一次调用后它就变成 0 了，
不重设的话第二次 `select` 会**立即返回**——变成忙等，CPU 100%。

> **这是 `select` 的经典坑**，无数人踩过。记住：`timeval` 是传入传出参数。

#### ⑦ 回调链

```cpp
sock->reception_handler(rx_frame);
     ↓
CanBus::frameCallback(frame)       （在第 8 章，由 boost::bind 绑定）
     ↓
read_buffer_.push_back(...)        （加锁）
```

**注意**：这个回调在**接收线程**里执行，不在控制线程里！所以 `read_buffer_` 必须加锁。

#### 一个隐藏问题：`read()` 和 `len < 0`

```cpp
size_t len = read(sock->sock_fd_, &rx_frame, CAN_MTU);
if (len < 0)
  continue;
```

`read()` 返回 `ssize_t`（有符号），失败返回 -1。**但这里赋给了 `size_t`（无符号）**！
于是 `-1` 会变成 `18446744073709551615`，`len < 0` **永远为假**。

这是个**真实的类型 bug**。好在后面还有 `if (sock->reception_handler != nullptr)` 兜底，
不会真正出错。但值得你知道：**把 `ssize_t` 赋给 `size_t` 是 C++ 里最常见的 bug 之一**。

### 7.7 startReceiverThread()：起线程 + 设优先级

```cpp
bool SocketCAN::startReceiverThread(int thread_priority)
{
  terminate_receiver_thread_ = false;
  int rc = pthread_create(&receiver_thread_id_, nullptr, &socketcan_receiver_thread, this);
  if (rc != 0)
  {
    ROS_ERROR("Unable to start receiver thread");
    return false;
  }
  ROS_INFO("Successfully started receiver thread with ID %lu", receiver_thread_id_);

  sched_param sched{ .sched_priority = thread_priority };
  pthread_setschedparam(receiver_thread_id_, SCHED_FIFO, &sched);
  return true;
}
```

**`pthread_create(thread, attr, start_routine, arg)`**
- 第 1 个：输出参数，线程 ID 写到这里
- 第 2 个：线程属性，`nullptr` = 默认
- 第 3 个：线程函数
- 第 4 个：传给线程函数的 `void*`

返回 0 表示成功（**注意：不是 -1**，pthread 系列函数用 errno 风格）。

**为什么给接收线程也设 `SCHED_FIFO`？**
因为如果接收线程被抢占，CAN 硬件 FIFO 溢出就会**丢帧**。电机数据丢帧会导致多圈计数错误、速度跳变。

### 7.8 完整时序：从电机发帧到你读到数据

```mermaid
flowchart TB
    A["电机 1kHz 主动广播"] --> B["Linux 内核 CAN 驱动<br/>socket 接收队列"]
    B --> C["接收线程 select 带 1 秒超时"]
    C -->|"read 拿到 can_frame"| D["回调 CanBus::frameCallback"]
    D -->|"lock_guard 加锁"| E["read_buffer_.push_back<br/>帧 + ros::Time::now"]
    E -->|"read 每 1ms 取走并清空"| F["逐帧解码：拆字节 × 系数"]
    F --> G["ActData 更新完毕"]
    G --> H["propagate 执行器 → 关节"]
    H --> I["控制器"]
```

**注意两把锁**：接收线程 push 时加锁，主循环遍历+清空时加锁。这就是**生产者-消费者模式**。
生产者快（CAN 中断驱动），消费者慢（1kHz 固定），中间用 `vector` 当**弹性的缓冲区**。

### 7.9 语法点速查

| 语法 | 含义 |
| --- | --- |
| `= -1` / `= {}` | 类内成员默认值 |
| `= default` | 让编译器生成默认实现（构造函数/析构/拷贝……） |
| `void f() const` | 常量成员函数，不修改自身成员 |
| `std::move(handler)` | 移动语义，转移资源 |
| `static_cast<T>(x)` | 编译期合理转换 |
| `reinterpret_cast<T>(x)` | 二进制重新解释（危险） |
| `::close` | 全局命名空间的 close |
| `(SocketCAN*)argv` | C 风格强制转换 |
| `nullptr` | 空指针，比 `NULL` 安全（有类型） |
| `size_t` vs `ssize_t` | 无符号 vs 有符号的"大小"类型 |
| `ROS_*_THROTTLE(秒, ...)` | 限频日志 |

#### 📝 本章小结（第 7 章）

- Linux 把 CAN 当成网络接口，操作方式和 socket 一样：`socket → ioctl → bind → read/write`。
- **独立接收线程 + `select` 超时** = 不阻塞、可优雅退出。
- 回调（`boost::function`）把"收帧"和"处理帧"解耦。
- 收帧线程和控制线程通过 `read_buffer_` + 互斥锁通信。

#### 🧠 自测题（第 7 章）

1. 把 `select` 的 `timeout` 改成 `0`，会发生什么？（提示：忙等 / CPU 100%）
2. 为什么不直接在控制循环里 `read(sock_fd_)`？会有什么后果？
3. `sizeof(can_frame)` 是多少？为什么不是 8？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 6 章 types.h —— 全包的"数据字典"](#第-6-章-typesh--全包的数据字典) ｜ ➡️ [下一章：第 8 章 can_bus.h / can_bus.cpp —— 逐字节读懂电机](#第-8-章-can_bush--can_buscpp--逐字节读懂电机)

---

## 第 8 章 can_bus.h / can_bus.cpp —— 逐字节读懂电机

```text
📄 涉及文件  include/rm_hw/hardware_interface/can_bus.h（97 行）+ src/hardware_interface/can_bus.cpp（277 行）
🎚️ 难度  ★★★★★      🧩 前置  第 6、7 章
🎯 读完你能  能手算 q_raw → pos，也能把力矩打包成 8 字节
```

> **这是全包最重要的一章，也是最难的一章。**
> 建议准备纸笔，把每个字节的位置画下来。看懂这一章，整个 rm_hw 就没有黑箱了。

### 8.1 CanBus 的职责

> 🔗 [CAN 帧结构 can_frame](https://www.kernel.org/doc/html/latest/networking/can.html) ｜ [RoboMaster 电机协议（大疆官方论坛）](https://bbs.robomaster.com/)

`SocketCAN` 只管"收发字节"，它不知道字节是什么含义。
`CanBus` 就是**翻译层**：

| 方向 | 输入 | 输出 |
| --- | --- | --- |
| **读** | `can_frame{ id=0x201, data=8字节 }` | `ActData{ pos=2.47, vel=-3.1, effort=0.02, temp=41 }` |
| **写** | `ActData{ exe_effort=1.2 }` | `can_frame{ id=0x200, data=8字节 }` |

一层 CAN 总线（`can0`）= 一个 `CanBus` 对象。多个 `CanBus` 就管理多路 CAN。

### 8.2 头文件

```cpp
#pragma once

#include "rm_hw/hardware_interface/socketcan.h"
#include "rm_hw/hardware_interface/types.h"

#include <chrono>
#include <mutex>
#include <thread>

namespace rm_hw
{
// 一个"带时间戳的 CAN 帧"
struct CanFrameStamp
{
  can_frame frame;      // 原始帧
  ros::Time stamp;      // 收到的时刻
};

class CanBus
{
public:
  // 构造函数：打开 CAN、注册回调、准备发送帧的头部
  CanBus(const std::string& bus_name, CanDataPtr data_ptr, int thread_priority);

  void read(ros::Time time);      // 从缓冲区取帧 → 解码到 ActData
  void write();                   // 把 ActData 的指令打包 → 发送
  void write(can_frame* frame);   // 直接发一帧（给 IMU 触发用）

  const std::string bus_name_;    // 总线名，比如 "can0"

private:
  void frameCallback(const can_frame& frame);   // 接收线程的回调

  can::SocketCAN socket_can_;                   // 底层 socket
  CanDataPtr data_ptr_;                         // 指向共享数据的指针包
  std::vector<CanFrameStamp> read_buffer_;      // 接收缓冲区（生产者-消费者）
  can_frame rm_frame0_{};  // 广播帧 0x200，装 ID 0x201~0x204 的电机指令
  can_frame rm_frame1_{};  // 广播帧 0x1FF，装 ID 0x205~0x208 的电机指令
  mutable std::mutex mutex_;                    // 保护 read_buffer_ 的互斥锁
};
}  // namespace rm_hw
```

#### 三个设计点

**① `const std::string bus_name_;`** —— `const` 成员，只能在初始化列表里赋值，之后不能改。
用 `const` 是为了防止意外修改，也方便编译器优化。

**② `mutable std::mutex mutex_;`**

`mutable` 的意思是"**即使在 const 成员函数里也允许修改**"。
因为 `read()` 可能被声明成 `const`（理论上读数据不该改对象状态），但它必须锁 `mutex_`（锁是修改）。

> 实际上本包的 `read()`/`write()` 都不是 const，所以这个 `mutable` 是"预防性"的。

**③ `rm_frame0_` / `rm_frame1_` 是成员而不是局部变量**

因为这两个帧是**复用的**：每 1ms 往同一个 `can_frame` 结构体里重新填 8 个字节，然后发出去。
避免每拍都构造新对象（虽然开销很小，但 1kHz × 8 电机也是钱）。

### 8.3 构造函数

```cpp
CanBus::CanBus(const std::string& bus_name, CanDataPtr data_ptr, int thread_priority)
  : bus_name_(bus_name), data_ptr_(data_ptr)
{
  // ① 打开 CAN，失败就每 0.5 秒重试
  while (!socket_can_.open(bus_name, boost::bind(&CanBus::frameCallback, this, _1), thread_priority) && ros::ok())
    ros::Duration(.5).sleep();

  ROS_INFO("Successfully connected to %s.", bus_name.c_str());

  // ② 预填好两个发送帧的 ID 和长度
  rm_frame0_.can_id = 0x200;
  rm_frame0_.can_dlc = 8;
  rm_frame1_.can_id = 0x1FF;
  rm_frame1_.can_dlc = 8;
}
```

#### ① `while (!open(...) && ros::ok()) sleep(0.5)`

这段是**"无限重试直到成功或 ROS 关闭"**的判断：

```text
!open(...)    &&    ros::ok()
   │                  │
   │                  └─ Ctrl+C 了？  是 → 退出循环（程序要关了，不重试了）
   └─ 打开失败了吗？是 → 往下走 sleep 0.5 秒
```

**为什么要重试？** 因为 CAN 设备可能比程序启动晚（USB 插入、驱动加载慢）。
如果直接失败退出，现场调车会非常痛苦（"每次都得先等 can0 up"）。

**为什么加了 `ros::ok()`？** 否则 CAN 一直打不开时，程序会**永远卡在这个循环里**，Ctrl+C 都退不出去。

#### ② `boost::bind(&CanBus::frameCallback, this, _1)`

**把成员函数变成普通函数对象**。拆解：

```text
boost::bind(&CanBus::frameCallback,   this,   _1)
              │                        │      │
              │                        │      └─ 占位符：第一个参数留给调用者填
              │                        └─ 对象指针：调用时自动作为 this
              └─ 成员函数指针
```

结果是一个"接受 1 个参数"的可调用对象，调用 `f(frame)` 等价于 `this->frameCallback(frame)`。

**为什么需要这个？** 因为 `SocketCAN::open` 要求的类型是 `boost::function<void(const can_frame&)>`——
一个"没有 this 的普通函数"。`boost::bind` 就是把 `this` 提前"绑定"进去。

C++11 的等价写法是 lambda：

```cpp
socket_can_.open(bus_name, [this](const can_frame& frame) { frameCallback(frame); }, thread_priority);
```

更短、更直观。作者用 `bind` 是历史习惯。

#### ③ `can_id = 0x200` / `0x1FF`

这两个 ID 是**大疆电机协议规定的"广播控制帧"**：

| 控制帧 ID | 控制的电机反馈 ID |
| --- | --- |
| `0x200` | `0x201`, `0x202`, `0x203`, `0x204` |
| `0x1FF` | `0x205`, `0x206`, `0x207`, `0x208` |

一个帧 8 字节，每个电机 2 字节，正好 4 个电机。这就是"一帧控四机"。

### 8.4 write()：把指令打包成 CAN 帧

```cpp
void CanBus::write()
{
  bool has_write_frame0 = false, has_write_frame1 = false;

  // ① 安全第一：先把数据区清零
  std::fill(std::begin(rm_frame0_.data), std::end(rm_frame0_.data), 0);
  std::fill(std::begin(rm_frame1_.data), std::end(rm_frame1_.data), 0);

  for (auto& item : *data_ptr_.id2act_data_)     // item.first = id, item.second = ActData
  {
    if (item.second.type.find("rm") != std::string::npos)    // ② 是 RoboMaster 电机？
    {
      if (item.second.halted)     // ③ 已停机的电机直接跳过（槽位保持 0）
        continue;

      const ActCoeff& act_coeff = data_ptr_.type2act_coeffs_->find(item.second.type)->second;

      int id = item.first - 0x201;                 // ④ 换算成 0~7 的槽位号

      // ⑤ 力矩 → 电流值，并限幅
      double cmd = minAbs(act_coeff.effort2act * item.second.exe_effort, act_coeff.max_out);

      if (-1 < id && id < 4)                       // ⑥ 前 4 个电机 → 帧 0x200
      {
        rm_frame0_.data[2 * id]     = static_cast<uint8_t>(static_cast<int16_t>(cmd) >> 8u);
        rm_frame0_.data[2 * id + 1] = static_cast<uint8_t>(cmd);
        has_write_frame0 = true;
      }
      else if (3 < id && id < 8)                   // ⑦ 后 4 个电机 → 帧 0x1FF
      {
        rm_frame1_.data[2 * (id - 4)]     = static_cast<uint8_t>(static_cast<int16_t>(cmd) >> 8u);
        rm_frame1_.data[2 * (id - 4) + 1] = static_cast<uint8_t>(cmd);
        has_write_frame1 = true;
      }
    }
    else if (item.second.type.find("cheetah") != std::string::npos)   // ⑧ MIT 电机
    {
      ... // 见 8.6
    }
  }

  // ⑨ 只有确实有电机要控，才发这个帧
  if (has_write_frame0)
    socket_can_.write(&rm_frame0_);
  if (has_write_frame1)
    socket_can_.write(&rm_frame1_);
}
```

#### ① 为什么先清零？

```cpp
std::fill(std::begin(rm_frame0_.data), std::end(rm_frame0_.data), 0);
```

**这是"失能即安全"的设计**。假设 `can0` 上接着 4 个电机（0x201~0x204），
但某一拍 0x203 的 `halted` 变成 true 了（比如断连 0.1 秒）。那么：

- 不清零：0x203 的槽位还留着上一拍的旧电流值 → 电机会**一直保持那个力** → 危险！
- 清零：0x203 槽位是 0 → 电机**收到 0 电流** → 安全。

**这是机器人控制里非常重要的安全习惯**：宁可不出力，也不能出错误的力。

#### ② `type.find("rm") != std::string::npos`

`std::string::find` 返回子串第一次出现的下标，找不到返回 `npos`（一个特殊的大数，通常是 `SIZE_MAX`）。
所以这个判断的意思是"`type` 里包含 `rm` 这个子串"。

`rm_3508`.find("rm") = 0 ≠ npos → 真。
`cheetah`.find("rm") = npos → 假。

**为什么要用"包含"而不是"等于"？**
因为可能是 `rm_3508`、`rm_6020`、`rm_2006`……用前缀匹配一次搞定所有型号。
第 10 章的 `parseActData` 也是用同样的方法判断。

#### ④ `int id = item.first - 0x201;`

```text
item.first    id      分到哪
0x201         0       帧 0x200 的第 0 个槽（data[0..1]）
0x202         1       帧 0x200 的第 1 个槽（data[2..3]）
0x203         2       帧 0x200 的第 2 个槽（data[4..5]）
0x204         3       帧 0x200 的第 3 个槽（data[6..7]）
0x205         4       帧 0x1FF 的第 0 个槽（data[0..1]）
0x206         5       帧 0x1FF 的第 1 个槽（data[2..3]）
0x207         6       帧 0x1FF 的第 2 个槽（data[4..5]）
0x208         7       帧 0x1FF 的第 3 个槽（data[6..7]）
0x209+        8+      两个字都不满足 → 被丢弃（电机不会动！）
```

**注意 0x209 及以上的 ID 会被静默丢弃**。这是协议限制（大疆的广播帧只支持 8 个电机）。
如果你有超过 8 个 RM 电机在同一路 CAN 上，就必须用其他控制帧 ID（0x1FF 以外，或改成单电机帧）。

#### ⑤ `minAbs(x, max_out)`：带符号的限幅

`rm_common/math_utilities.h` 里的模板函数：

```cpp
template <typename T>
T minAbs(T a, T b)
{
  T sign = (a < 0.0) ? -1.0 : 1.0;
  return sign * fmin(fabs(a), b);
}
```

作用：**保留符号，把绝对值限制在 b 以内**。

```text
minAbs( 20000, 16384) = +16384     （超上限，砍到 16384）
minAbs(-20000, 16384) = -16384     （超下限，砍到 -16384）
minAbs(  5000, 16384) =  5000      （没超，不变）
minAbs(-5000, 16384) = -5000
```

**为什么不直接用 `std::clamp`？** `std::clamp` 是 C++17 的，本包用 C++14。
而且 `clamp(x, -max, max)` 也能实现，只是 `minAbs` 更符合"对称限幅"的语义。

#### ⑥⑦ 位运算打包：把 int16 拆成两个字节

这是**全包最容易看晕的地方**，必须彻底搞懂。

```text
cmd = -1000（一个 int16 的电流指令）
```

**第一步**：`static_cast<int16_t>(cmd)` —— 把 `double` 截断成 `int16_t`（直接丢小数部分，不四舍五入）。

**第二步**：`static_cast<int16_t>(cmd) >> 8u` —— 算术右移 8 位，拿到**高字节**。

```text
-1000 的 16 位补码： 1111 1100 0001 1000   (0xFC18)
右移 8 位：          1111 1111 1111 1100   (0xFFFC，仍是负数，符号扩展)
```

**第三步**：`static_cast<uint8_t>(...)` —— 截断低 8 位。

```text
0xFFFC → 取低 8 位 → 0xFC
```

**第四步**：`static_cast<uint8_t>(cmd)` —— 直接取低 8 位。

```text
0xFC18 → 低 8 位 → 0x18
```

所以：

```text
data[0] = 0xFC    (高字节)
data[1] = 0x18    (低字节)
```

组合起来 = `0xFC18` = **大端序（big-endian，高字节在前）**。

#### 为什么是"大端"？

大疆电机的协议规定如此。**CAN 帧不像网络协议有统一规定**，具体字节序由厂商决定。
本包里就出现了**两种字节序**，这是个非常容易看错的地方：

| 设备 | 字节序 | 证据 |
| --- | --- | --- |
| RoboMaster 电机 | **大端**（高字节在前） | `(data[0] << 8) \| data[1]` |
| MIT Cheetah | **大端** | `(data[1] << 8) \| data[2]` |
| IMU | **小端**（低字节在前） | `(data[1] << 8) \| data[0]` |
| TOF | **小端** | `(data[1] << 8) \| data[0]` |

**记忆方法**：看 `<< 8` 作用在哪个下标上——那个下标就是**高字节**。
`data[0] << 8` 说明 `data[0]` 是高字节（大端）；`data[1] << 8` 说明 `data[1]` 是高字节（小端）。

#### ⑨ 为什么用 `has_write_frame0` 标志？

如果 `can0` 上**一个 RM 电机都没有**（比如只接了 IMU），那就没必要发 0x200 帧。
发了也只是让总线上多一帧垃圾数据，白白占用带宽（1Mbps 的 CAN，8 字节帧约 110 微秒，1kHz 下占用 11%）。

### 8.5 read()：解码电机反馈

```cpp
void CanBus::read(ros::Time time)     // 注意：time 参数根本没用！
{
  std::lock_guard<std::mutex> guard(mutex_);     // ① 加锁（RAII）

  // ② 先把 IMU 的更新标志清零
  for (auto& imu : *data_ptr_.id2imu_data_)
  {
    imu.second.gyro_updated = false;
    imu.second.accel_updated = false;
  }

  for (const auto& frame_stamp : read_buffer_)    // ③ 遍历缓冲区
  {
    can_frame frame = frame_stamp.frame;

    // ④ 这个 ID 是已知的电机？
    if (data_ptr_.id2act_data_->find(frame.can_id) != data_ptr_.id2act_data_->end())
    {
      ActData& act_data = data_ptr_.id2act_data_->find(frame.can_id)->second;

      // ⑤ 去重：同一电机两帧间隔小于 0.5ms 就丢掉
      if ((frame_stamp.stamp - act_data.stamp).toSec() < 0.0005)
        continue;

      const ActCoeff& act_coeff = data_ptr_.type2act_coeffs_->find(act_data.type)->second;

      if (act_data.type.find("rm") != std::string::npos)    // ⑥ RM 电机
      {
        // ---- 拆字节 ----
        act_data.q_raw  = (frame.data[0] << 8u) | frame.data[1];
        act_data.qd_raw = (frame.data[2] << 8u) | frame.data[3];
        int16_t cur     = (frame.data[4] << 8u) | frame.data[5];
        act_data.temp   = frame.data[6];

        // ---- 多圈计数 ----
        if (act_data.seq != 0)
        {
          if (act_data.q_raw - act_data.q_last > 4096)
            act_data.q_circle--;
          else if (act_data.q_raw - act_data.q_last < -4096)
            act_data.q_circle++;
        }

        // ---- 反馈频率 ----
        try
        {  // Duration will be out of dual 32-bit range while motor failure
          act_data.frequency = 1. / (frame_stamp.stamp - act_data.stamp).toSec();
        }
        catch (std::runtime_error& ex)
        {
        }

        act_data.stamp  = frame_stamp.stamp;
        act_data.seq++;
        act_data.q_last = act_data.q_raw;

        // ---- 原始值 → 物理量 ----
        act_data.pos    = act_coeff.act2pos * static_cast<double>(act_data.q_raw + 8191 * act_data.q_circle) + act_data.offset;
        act_data.vel    = act_coeff.act2vel * static_cast<double>(act_data.qd_raw);
        act_data.effort = act_coeff.act2effort * static_cast<double>(cur);

        // ---- 低通滤波 ----
        act_data.lp_filter->input(act_data.vel, frame_stamp.stamp);
        act_data.vel = act_data.lp_filter->output();

        continue;      // 处理完就下一帧
      }
    }
    ... // cheetah / imu / tof 分支（8.6、8.7）
  }
  read_buffer_.clear();     // ⑦ 清空缓冲区
}
```

#### ① `std::lock_guard` —— RAII 加锁

```cpp
std::lock_guard<std::mutex> guard(mutex_);
```

这一行做了两件事：
1. **构造时**：调 `mutex_.lock()` 加锁；
2. **析构时**（离开作用域，包括 `return`/抛异常）：自动 `unlock()`。

所以**永远不会忘记解锁**，哪怕中间抛异常。这叫 **RAII**（Resource Acquisition Is Initialization）。

`guard` 这个变量名本身没被用过——它的作用就是"活到函数结束"，从而保证锁的生命周期。

**对比手写**：

```cpp
mutex_.lock();
... // 若这里 return 或抛异常，锁永不释放 → 死锁！
mutex_.unlock();
```

#### ④ `find` + `end` 的标准写法

```cpp
if (data_ptr_.id2act_data_->find(frame.can_id) != data_ptr_.id2act_data_->end())
```

这是 C++ 容器"判断 key 是否存在"的惯用法。
注意**不要用 `map[key]` 来判断存在性**，因为 `operator[]` 在 key 不存在时会**插入一个默认值**！

```cpp
if (map[0x999])            // ← 错误！这会插入 key=0x999，值默认构造
if (map.find(0x999) != map.end())   // ← 正确
```

代码里后面用了 `map.find(...)->second` 而不是 `map[...]`，就是为了避免这个副作用
（虽然此时已确认存在，两种都行，但用 `find` 更明确、也少一次哈希查找）。

#### ⑤ 去重：`< 0.0005` 秒

这个判断的含义：**如果这帧的时间离上次处理的时间不到 0.5 毫秒，就跳过**。

为什么需要？因为 CAN 总线上可能出现**重复帧**（有些 CAN 分析仪/桥接器会重发，或者电机固件 bug）。
如果不去重，`seq` 会虚增、`frequency` 会算错、`q_circle` 可能误判。

**为什么是 0.5ms？** 因为电机是 1kHz 上报，正常间隔 1ms。间隔小于 0.5ms 只可能是重复帧。

> 注意：这个判断在**赋值 `act_data.stamp` 之前**，所以它比较的是"本帧时间"和"上一帧时间"。
> 程序刚启动时 `stamp` 是 `parseActData` 里设的 `ros::Time::now()`。
> 如果第一帧恰好在 `init()` 结束后 **0.5ms 内**就到达，差值小于阈值 → 这一帧被丢掉。
> 实际影响很小（下一秒就有 1000 帧），但你要知道这个判断存在。

#### ⑥ 拆字节对照表（RM 电机反馈帧）

```text
字节    内容               类型      说明
──────────────────────────────────────────────────────────
data[0] 机械角度 高 8 位     uint8    ┐
data[1] 机械角度 低 8 位     uint8    ┘ → q_raw ∈ [0, 8191]，一圈 8192
data[2] 转速 高 8 位         uint8    ┐
data[3] 转速 低 8 位         uint8    ┘ → qd_raw ∈ [-32768, 32767]，单位 rpm
data[4] 实际电流 高 8 位     uint8    ┐
data[5] 实际电流 低 8 位     uint8    ┘ → cur ∈ [-16384, 16384]，有符号
data[6] 温度                 uint8    → 摄氏度（0~125）
data[7] 保留（NULL）         uint8    → 不用
```

**为什么是"实际电流"而不是"实际力矩"？**
因为电机内部只测得到电流。力矩要靠 `act2effort` 系数换算——这个系数是标定出来的
（转矩常数 × 电流比例）。所以**本包里的 effort 严格说是"折算力矩"**。

#### 原始值 → 物理量的三个公式

```cpp
pos    = act2pos    * (q_raw + 8191 * q_circle) + offset;    // 弧度
vel    = act2vel    * qd_raw;                                 // rad/s
effort = act2effort * cur;                                    // N·m
```

**手算一个例子**（3508，act2pos = 0.0007669903，act2vel = 0.1047197551，act2effort = 1.90702994e-5）：

```text
读到 q_raw = 4096, qd_raw = 100, cur = 500, q_circle = 0, offset = 0

pos    = 0.0007669903 * 4096          = 3.14159 rad   （正好半圈 = π）
vel    = 0.1047197551 * 100           = 10.472 rad/s  （100 rpm）
effort = 1.90702994e-5 * 500          = 0.00954 N·m
```

**验证 `act2pos` 对不对**：`2π/8192 = 6.283185307/8192 = 7.6699e-4` ✓
**验证 `act2vel` 对不对**：`2π/60 = 0.10472` ✓（rpm → rad/s）

#### 那个 `8191` 是个小 bug

```cpp
act_data.pos = act_coeff.act2pos * static_cast<double>(act_data.q_raw + 8191 * act_data.q_circle) + act_data.offset;
//                                                                    ↑
//                                                            应该是 8192 才对
```

一圈是 **8192** 个计数（0~8191），所以每多转一圈，位置应该增加 `8192 * act2pos = 2π`。
但代码里乘的是 `8191`，每圈会少 `1.14e-4 * 8191/8192` 弧度 ≈ 差 `7.67e-4 rad`（0.044°）。

**转速快、圈数多时误差会累积**：转 100 圈就差 4.4°，对于需要绝对位置的云台是个问题。

> 我在第 18 章会专门列这个 bug。**你自己复现时应该改成 8192。**

#### `try/catch` 包住除法，为什么？

```cpp
try
{
  act_data.frequency = 1. / (frame_stamp.stamp - act_data.stamp).toSec();
}
catch (std::runtime_error& ex)
{
}
```

两个 `ros::Time` 相减得到 `ros::Duration`，`.toSec()` 在某些情况下会**抛异常**：
- 时间差超过 32 位能表示的范围（约 ±68 年）；
- 时间无效（`ros::Time()` 的默认值没有秒数）。

**注释已经说清楚了**：`Duration will be out of dual 32-bit range while motor failure`
（"电机故障时，两个时间戳的差值会超出 32 位范围"）。

比如电机断连很久后重新上线，`frame_stamp.stamp - act_data.stamp` 可能是几小时，正常；
但如果是**时钟跳变**（`use_sim_time` 切换），差值可能是天文数字，`toSec()` 就抛了。

**`catch` 里是空的** —— 意思是"算不出频率就算了，不影响主要功能"。这叫**防御性编程**。

#### 为什么 `vel` 要过低通滤波？

```cpp
act_data.lp_filter->input(act_data.vel, frame_stamp.stamp);
act_data.vel = act_data.lp_filter->output();
```

因为**速度是差分算出来的**（电机内部用编码器在固定时间内差分），噪声很大。
原始速度信号在 1kHz 下抖动可能有 ±20 rpm。

低通滤波（`LowPassFilter`，截止频率由 YAML 的 `lp_cutoff_frequency` 指定，模板里是 150Hz）
把高频噪声滤掉，给控制器一个平滑的速度反馈。

**注意：位置 `pos` 和力矩 `effort` 没滤波**——因为位置是直接测量（不需要差分），
力矩是电流（电机内部已做过处理）。

> `lp_filter->input(vel, stamp)` 带时间戳的版本会自动计算 `dt`，这是**时变低通滤波**，
> 即使采样周期不稳也能正确工作。不带时间戳的版本（cheetah 分支用的）则用内部固定 `dt`。

#### ⑦ `read_buffer_.clear()`

处理完就清空。**为什么不在 for 循环里 `erase`？**
因为遍历时删除元素会让迭代器失效。而且这个缓冲区设计成"每拍全清"，也不需要部分删除。

**如果帧太多，`read_buffer_` 会爆内存吗？**
不会。因为 1kHz 主循环每秒清 1000 次，电机也只有 1kHz，缓冲区里平均只有 1 帧。

### 8.6 Cheetah（MIT 电机）分支

#### 发送：把 5 个字段塞进 8 字节

```cpp
else if (item.second.type.find("cheetah") != std::string::npos)
{
  can_frame frame{};
  const ActCoeff& act_coeff = data_ptr_.type2act_coeffs_->find(item.second.type)->second;
  frame.can_id = item.first;      // ← 直接用电机 ID 作为 CAN ID（不是广播）
  frame.can_dlc = 8;

  // 物理量 → 定点数
  uint16_t q_des  = static_cast<int>(act_coeff.pos2act  * (item.second.cmd_pos - act_coeff.act2pos_offset));
  uint16_t qd_des = static_cast<int>(act_coeff.vel2act  * (item.second.cmd_vel - act_coeff.act2vel_offset));
  uint16_t kp = 0.;
  uint16_t kd = 0.;
  uint16_t tau    = static_cast<int>(act_coeff.effort2act * (item.second.exe_effort - act_coeff.act2effort_offset));

  // 位打包
  frame.data[0] = q_des >> 8;
  frame.data[1] = q_des & 0xFF;
  frame.data[2] = qd_des >> 4;
  frame.data[3] = ((qd_des & 0xF) << 4) | (kp >> 8);
  frame.data[4] = kp & 0xFF;
  frame.data[5] = kd >> 4;
  frame.data[6] = ((kd & 0xF) << 4) | (tau >> 8);
  frame.data[7] = tau & 0xff;

  socket_can_.write(&frame);
}
```

#### 位打包图解（总共 64 位）

```text
字节:    data[0]     data[1]     data[2]     data[3]     data[4]     data[5]     data[6]     data[7]
      ┌──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┐
      │  q[15:8] │  q[7:0]  │  qd[11:4]│qd[3:0]│kp │  kp[7:0] │  kd[11:4]│kd[3:0]│tau│ tau[7:0]│
      │          │          │          │   [11:8] │          │          │   [11:8] │         │
      └──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┘
        q: 16 位（位置）    qd: 12 位（速度）   kp: 12 位    kd: 12 位   tau: 12 位（力矩）
```

- `q_des`：16 位，占满 data[0]~data[1]
- `qd_des`：12 位，data[2] 放高 8 位，data[3] 的高 4 位放低 4 位
- `kp`：12 位，data[3] 的低 4 位放高 4 位，data[4] 放低 8 位
- `kd`：12 位，data[5] 放高 8 位，data[6] 的高 4 位放低 4 位
- `tau`：12 位，data[6] 的低 4 位放高 4 位，data[7] 放低 8 位

**验证位宽**：16 + 12 + 12 + 12 + 12 = 64 ✓

#### `kp = 0.; kd = 0.;` 为什么恒为 0

```cpp
uint16_t kp = 0.;
uint16_t kd = 0.;
```

因为本包**只把 MIT 电机当成"纯力矩执行器"**用（见 `write()` 上的注释）：

> *TODO(qiayuan) add position vel and effort hardware interface for MIT Cheetah Motor,
> now we using it as an effort joint.*

也就是说：kp/kd 强制为 0，只有 `tau` 有效果。MIT 电机收到 `kp=0, kd=0, tau=τ` 时就是**纯力矩模式**。
如果想用位置控制（电机内部跑 PID），就得把 `kp`/`kd` 从 YAML 读进来——这是本包**没实现**的部分。

#### 读：解析 MIT 电机反馈

```cpp
else if (frame.can_id == static_cast<unsigned int>(0x000))
{
  if (data_ptr_.id2act_data_->find(frame.data[0]) != data_ptr_.id2act_data_->end())
  {
    ActData& act_data = data_ptr_.id2act_data_->find(frame.data[0])->second;
    const ActCoeff& act_coeff = data_ptr_.type2act_coeffs_->find(act_data.type)->second;

    if (act_data.type.find("cheetah") != std::string::npos)
    {
      act_data.q_raw = (frame.data[1] << 8) | frame.data[2];
      uint16_t qd  = (frame.data[3] << 4) | (frame.data[4] >> 4);
      uint16_t cur = ((frame.data[4] & 0xF) << 8) | frame.data[5];

      // ---- 多圈 ----
      if (act_data.seq != 0)
      {
        double pos_new = act_coeff.act2pos * static_cast<double>(act_data.q_raw) + act_coeff.act2pos_offset +
                         static_cast<double>(act_data.q_circle) * 8 * M_PI + act_data.offset;
        if (pos_new - act_data.pos > 4 * M_PI)
          act_data.q_circle--;
        else if (pos_new - act_data.pos < -4 * M_PI)
          act_data.q_circle++;
      }

      // ---- 时间/频率 ----
      try { act_data.frequency = 1. / (frame_stamp.stamp - act_data.stamp).toSec(); }
      catch (std::runtime_error& ex) {}
      act_data.stamp = frame_stamp.stamp;
      act_data.seq++;

      // ---- 原始值 → 物理量 ----
      act_data.pos = act_coeff.act2pos * static_cast<double>(act_data.q_raw) + act_coeff.act2pos_offset +
                     static_cast<double>(act_data.q_circle) * 8 * M_PI + act_data.offset;
      act_data.vel    = act_coeff.act2vel    * static_cast<double>(qd)  + act_coeff.act2vel_offset;
      act_data.effort = act_coeff.act2effort * static_cast<double>(cur) + act_coeff.act2effort_offset;

      act_data.lp_filter->input(act_data.vel);     // ← 这里没传时间戳
      act_data.vel = act_data.lp_filter->output();
      continue;
    }
  }
}
```

**和 RM 分支的三个区别**：

| 区别 | RM | Cheetah |
| --- | --- | --- |
| 帧 ID | 每个电机一个 ID（0x201…） | 统一 `0x000`，真实 ID 在 `data[0]` |
| 字节序 | 大端 | 大端（位置/速度），**但当前代码写的 `data[1]<<8` 也是大端** |
| 零偏 | 无（除了标定 offset） | 有 `act2pos_offset` 等（因为原始值域是 -12.5~12.5 rad 的映射） |
| 多圈阈值 | 4096（计数） | 4π（弧度） |

**多圈为什么用 4π 而不是 4096？**
因为 MIT 电机的 `q_raw` 是 16 位且**只覆盖 -4π~4π**（`act2pos = 25/65535`，65535 计数 = 25 rad）。
所以它的"一整圈"是 `2π`（约 5230 计数），而"跨过有效范围的边界"是 `4π`。

> 注意 `pos_new` 的计算里，`q_circle * 8 * M_PI` 是"每圈 8π 弧度"。
> 这个数字和"原始量程 25 rad"对不上——说明作者这里的多圈逻辑**和实际量程不匹配**，
> 是一个粗糙的近似（毕竟本包把 MIT 电机当纯力矩用，位置精度要求不高）。第 18 章会提到。

### 8.7 IMU 分支

#### 陀螺仪帧（CAN ID = 配置里的 id）

```cpp
else if (data_ptr_.id2imu_data_->find(frame.can_id) != data_ptr_.id2imu_data_->end())
{
  ImuData& imu_data = data_ptr_.id2imu_data_->find(frame.can_id)->second;
  imu_data.gyro_updated = true;

  // 小端！低字节在前
  imu_data.angular_vel[0] = (((int16_t)((frame.data[1]) << 8) | frame.data[0]) * imu_data.angular_vel_coeff) +
                            imu_data.angular_vel_offset[0];
  imu_data.angular_vel[1] = (((int16_t)((frame.data[3]) << 8) | frame.data[2]) * imu_data.angular_vel_coeff) +
                            imu_data.angular_vel_offset[1];
  imu_data.angular_vel[2] = (((int16_t)((frame.data[5]) << 8) | frame.data[4]) * imu_data.angular_vel_coeff) +
                            imu_data.angular_vel_offset[2];
  imu_data.time_stamp = frame_stamp.stamp;

  // 温度：11 位有符号定点数
  int16_t temp = (int16_t)((frame.data[6] << 3) | (frame.data[7] >> 5));
  if (temp > 1023)
    temp -= 2048;
  imu_data.temperature = temp * imu_data.temp_coeff + imu_data.temp_offset;

  continue;
}
```

**字节布局**（小端）：

```text
data[0..1]  gyro_x   (int16, 小端)
data[2..3]  gyro_y
data[4..5]  gyro_z
data[6..7]  温度 (11 位) + 其他标志
```

**温度那两行非常精妙，单独拆解**：

```cpp
int16_t temp = (int16_t)((frame.data[6] << 3) | (frame.data[7] >> 5));
```

`data[6]` 是 8 位，`<< 3` 后占第 3~10 位；`data[7] >> 5` 取 `data[7]` 的高 3 位，占第 0~2 位。
合起来就是 **11 位**的无符号数（范围 0~2047）。

```cpp
if (temp > 1023)
  temp -= 2048;
```

把无符号的 11 位区间 [0, 2047] 映射到**有符号**的 [-1024, 1023]。
（因为是补码表示：大于 1023 的数其实代表负数，减 2048 就得到正确值。）

```text
raw = 0     → temp = 0
raw = 1023  → temp = 1023     （最大正数）
raw = 1024  → temp = -1024    （最小负数）
raw = 2047  → temp = -1
```

然后 `temperature = temp * 0.125 + 23.0`。
例：`raw = 0` → `0 * 0.125 + 23 = 23°C`；`raw = 80` → `10 + 23 = 33°C`。

#### 加速度帧（CAN ID = 配置 id + 1）

```cpp
else if (data_ptr_.id2imu_data_->find(frame.can_id - 1) != data_ptr_.id2imu_data_->end())
{
  ImuData& imu_data = data_ptr_.id2imu_data_->find(frame.can_id - 1)->second;
  imu_data.accel_updated = true;

  imu_data.linear_acc[0] = ((int16_t)((frame.data[1]) << 8) | frame.data[0]) * imu_data.accel_coeff;
  imu_data.linear_acc[1] = ((int16_t)((frame.data[3]) << 8) | frame.data[2]) * imu_data.accel_coeff;
  imu_data.linear_acc[2] = ((int16_t)((frame.data[5]) << 8) | frame.data[4]) * imu_data.accel_coeff;
  imu_data.time_stamp = frame_stamp.stamp;

  // 触发信号
  imu_data.camera_trigger  = frame.data[6] & 1;    // bit0：相机触发
  imu_data.enabled_trigger = frame.data[6] & 2;    // bit1：触发使能

  // 把陀螺仪+加速度一起喂给滤波器 → 算出姿态四元数
  imu_data.imu_filter->update(frame_stamp.stamp, imu_data.linear_acc, imu_data.angular_vel, imu_data.ori,
                              imu_data.linear_acc_cov, imu_data.angular_vel_cov, imu_data.ori_cov,
                              imu_data.temperature, imu_data.camera_trigger && imu_data.enabled_trigger);
  continue;
}
```

#### ID 分配规则（IMU 占 3 个 ID）

```text
配置里 imus.xxx.id = 0x300
   │
   ├─ 0x300：陀螺仪 + 温度          （电机 → 主控）
   ├─ 0x301：加速度 + 触发信号       （电机 → 主控）
   └─ 0x302：触发使能指令            （主控 → 电机）  ← 见 enableImuTrigger
```

**为什么加速度帧的判断写成 `frame.can_id - 1`？**
因为一个 IMU 只有 **1 个配置 ID**（0x300），但要处理两个帧（0x300、0x301）。
用 `id - 1` 就能反查回同一个 `ImuData`。这是很聪明的省配置方法。

**注意判断顺序很重要**：先判 `find(can_id)` 再判 `find(can_id - 1)`。
如果反过来，0x300 的帧会被 0x301 的 `find(0x300)` 误匹配。所以**先精确、后模糊**。

#### `frame.data[6] & 1` 这种写法

`&` 是**按位与**。`& 1` = 取最低位（bit0），`& 2` 取 bit1。

```text
data[6] = 0b00000101
         & 0b00000001  = 0b00000001 → 非 0 → true（bit0 是 1）
         & 0b00000010  = 0b00000000 → 0    → false（bit1 是 0）
```

赋给 `bool` 时，非 0 就转 true，0 就转 false。

#### `camera_trigger && enabled_trigger`

逻辑与：两个条件都满足才触发。**这是安全设计**——相机触发信号可能有噪声，
必须"信号来了" **且** "系统允许触发" 才真正触发相机，避免误触发。

#### 姿态四元数从哪来

`ImuData::ori`（4 个 double）**不是从 CAN 读的**，而是由 `imu_filter->update()` **算出来的**：
用陀螺仪的角速度积分 + 加速度计的重力方向做**互补滤波**，得到姿态。

本包用的滤波器是 `rm_common::ImuComplementaryFilter`（在 `parseImuData` 里 new 出来，
YAML 里 `filter: complementary` 指定）。协方差矩阵也是传入的"信任度"，滤波器会用它做加权。

### 8.8 TOF 雷达分支

```cpp
else if (data_ptr_.id2tof_data_->find(frame.can_id) != data_ptr_.id2tof_data_->end())
{
  TofData& tof_data = data_ptr_.id2tof_data_->find(frame.can_id)->second;
  tof_data.distance = ((int16_t)((frame.data[1]) << 8) | frame.data[0]);   // 小端
  tof_data.strength = ((int16_t)((frame.data[3]) << 8) | frame.data[2]);
  continue;
}
```

TOF（Time of Flight）激光测距，`distance` 单位通常是 **mm**，`strength` 是回波强度。
只用前 4 个字节，`data[4..7]` 忽略。

#### 最后那句"找不到设备"的报错

```cpp
if (frame.can_id != 0x0)
  ROS_ERROR_STREAM_ONCE("Can not find defined device, id: 0x" << std::hex << frame.can_id
                                                              << " on bus: " << bus_name_);
```

**注意它的位置**：在所有 `else if` 链**外面**。所以它的逻辑是：

- 任何一帧，只要没被前面的分支 `continue` 掉，就会走到这里
- 打印错误，然后（隐式）结束这一轮的循环体，进入下一帧

`0x0` 被排除，因为 cheetah 的反馈帧 ID 就是 0x000（已经在前面的分支处理过，
但如果 cheetah 的 `data[0]` 不在配置里，就会掉到这里——排除 0x0 是为了避免刷屏）。

`std::hex` 是**流操纵器**，让后续输出用十六进制。**它会一直有效**，直到被改回来——
所以如果同一行后面还要打印十进制，得加 `std::dec`。这里因为整行都是 hex，没问题。

`ROS_ERROR_STREAM_ONCE`：**整个进程生命周期只打印一次**（不管有多少帧匹配）。

### 8.9 frameCallback()：接收线程的入口

```cpp
void CanBus::frameCallback(const can_frame& frame)
{
  std::lock_guard<std::mutex> guard(mutex_);
  CanFrameStamp can_frame_stamp{ .frame = frame, .stamp = ros::Time::now() };
  read_buffer_.push_back(can_frame_stamp);
}
```

三行，但**每一行都重要**：

1. **加锁**：因为 `read()` 在另一个线程里遍历/清空这个 vector。
2. **打时间戳**：用 `ros::Time::now()`，是"收到帧的时刻"，不是"数据产生的时刻"。
   （CAN 协议本身不带时间戳，我们只能记下收到的时间。）
3. **push_back**：塞进缓冲区，等主循环来取。

`CanFrameStamp{ .frame = frame, .stamp = ... }` 又是指定初始化器。

### 8.10 本章完整数据流图

```mermaid
flowchart LR
    subgraph RD["读方向 read"]
        direction TB
        R1["字节 data 0 到 1 = 0x10 0x00"] --> R2["q_raw = d0 左移 8 位 或 d1 = 4096"] --> R3["pos = act2pos × 4096 = 3.1416 rad"]
    end
    subgraph WR["写方向 write"]
        direction TB
        W1["控制器要 0.5 N·m"] --> W2["÷ 减速比 19 → 0.0263 N·m"] --> W3["× effort2act → 1379.9"] --> W4["int16 = 0x0563"] --> W5["data 0 = 0x05   data 1 = 0x63"]
    end
```

#### 📝 本章小结（第 8 章）

| 主题 | 关键点 |
| --- | --- |
| 控制帧 | 0x200（前 4 个）、0x1FF（后 4 个），每电机 2 字节，**大端**，先限幅再打包 |
| 清零 | 每拍先 `std::fill` 清零，保证 halted 的电机输出 0 电流 |
| 反馈帧 | 0x201~0x208，8 字节：角度/转速/电流/温度，**大端** |
| 多圈 | 相邻帧差值 > 半圈就判定跨零，`q_circle` ±1 |
| 去重 | 帧间隔 < 0.5ms 丢弃 |
| 滤波 | 速度过低通滤波，位置和力矩不滤 |
| MIT 电机 | 每字段不同位宽的数字拼接，kp/kd 恒为 0（纯力矩模式） |
| IMU | 陀螺 0x300、加计 0x301、触发 0x302，**小端** |
| 线程安全 | 接收线程 push 加锁，主循环遍历加锁 |

#### 🧠 自测题（第 8 章）

1. 如果电机反馈 `q_raw` 从 8190 跳到 5，`q_circle` 会变成多少？
2. `cmd = -1000` 打包后 `data[0]`、`data[1]` 分别是多少？
3. 为什么 `write()` 里 `has_write_frame0` 为 false 时不发帧？
4. IMU 的 0x301 帧为什么用 `id - 1` 来查找？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 7 章 socketcan.h / socketcan.cpp —— 和 Linux 内核说 CAN 话](#第-7-章-socketcanh--socketcancpp--和-linux-内核说-can-话) ｜ ➡️ [下一章：第 9 章 hardware_interface.h —— 全包的地图](#第-9-章-hardware_interfaceh--全包的地图)

---

## 第 9 章 hardware_interface.h —— 全包的地图

```text
📄 涉及文件  include/rm_hw/hardware_interface/hardware_interface.h（221 行）
🎚️ 难度  ★★★☆☆      🧩 前置  第 6 章
🎯 读完你能  看懂 30 多个成员的分组逻辑（通信/接口/数据/URDF）
```

这一章不讲算法（算法在第 10、11 章），只讲**类的结构**。
把类成员看懂了，后面两个文件就只是"给这些成员填值 / 使用这些成员"而已。

### 9.1 类声明骨架

```cpp
namespace rm_hw
{
class RmRobotHW : public hardware_interface::RobotHW     // ← 继承 RobotHW
{
public:
  RmRobotHW() = default;

  // ===== 三个核心生命周期函数 =====
  bool init(ros::NodeHandle& root_nh, ros::NodeHandle& robot_hw_nh) override;
  void read(const ros::Time& time, const ros::Duration& period) override;
  void write(const ros::Time& time, const ros::Duration& period) override;

  void setCanBusThreadPriority(int thread_priority);

private:
  // ===== 一堆 parse 函数（第 10 章）=====
  bool parseActCoeffs(XmlRpc::XmlRpcValue& act_coeffs);
  bool parseActData(XmlRpc::XmlRpcValue& act_datas, ros::NodeHandle& robot_hw_nh);
  bool parseImuData(XmlRpc::XmlRpcValue& imu_datas, ros::NodeHandle& robot_hw_nh);
  bool parseTofData(XmlRpc::XmlRpcValue& tof_datas, ros::NodeHandle& robot_hw_nh);
  bool parseGpioData(XmlRpc::XmlRpcValue& gpio_datas, ros::NodeHandle& robot_hw_nh);
  bool loadUrdf(ros::NodeHandle& root_nh);
  bool setupTransmission(ros::NodeHandle& root_nh);
  bool setupJointLimit(ros::NodeHandle& root_nh);
  void publishActuatorState(const ros::Time& time);
  bool enableImuTrigger(rm_msgs::EnableImuTrigger::Request& req, rm_msgs::EnableImuTrigger::Response& res);

  // ...成员变量见下方表格
};
}  // namespace rm_hw
```

#### `override` 关键字

```cpp
bool init(...) override;
```

意思是："**我声明这是在重写基类的虚函数**"。编译器会检查基类是否真有这个虚函数，
签名是否完全一致。如果拼错了参数类型（比如少了个 `&`），**编译就会报错**。

**不加 `override` 的后果**：

```cpp
// 基类声明是 virtual void read(const ros::Time&, const ros::Duration&) = 0;
void read(ros::Time time, ros::Duration period);   // ← 忘了 &，这就是个新函数，不是重写！
```

这样编译器不会报错（因为你只是定义了一个新函数），但 `RobotHW` 的纯虚函数**没被实现**，
类就变成抽象类，`new RmRobotHW()` 会编译失败。加了 `override` 就能立刻定位问题。

**C++11 之后的铁律：重写虚函数一律加 `override`。**

### 9.2 成员变量逐个看

我把 30 多个成员按"职责"分成 6 组，这样好记。

#### 组 1：通信层

```cpp
std::vector<CanBus*> can_buses_{};     // 每路 CAN 一个 CanBus
int thread_priority_;                  // 线程优先级（从参数读）
```

**为什么是 `vector<CanBus*>` 而不是 `vector<CanBus>`？**
因为 `CanBus` 的构造函数会**打开 CAN 并起线程**，没有默认构造函数。
`std::vector` 在 `resize`/扩容时需要"移动或拷贝"元素，而 `CanBus` 里有 `std::mutex`
（不可拷贝不可移动），所以只能存指针。

**`{}` 表示空 vector**，不是 null。

> 顺带：这些 `new` 出来的 `CanBus` 从来没人 `delete`，是内存泄漏。
> 但程序只有一个，退出时内核回收，实际无害。

#### 组 2：所有 Interface（接口）对象

```cpp
// GPIO
rm_control::GpioStateInterface   gpio_state_interface_;
rm_control::GpioCommandInterface gpio_command_interface_;
GpioManager gpio_manager_{};

// 执行器
hardware_interface::ActuatorStateInterface   act_state_interface_;
rm_control::ActuatorExtraInterface           act_extra_interface_;
hardware_interface::EffortActuatorInterface  effort_act_interface_;

// 机器人整体状态
rm_control::RobotStateInterface robot_state_interface_;

// IMU
hardware_interface::ImuSensorInterface imu_sensor_interface_;
rm_control::RmImuSensorInterface       rm_imu_sensor_interface_;

// TOF
rm_control::TofRadarInterface tof_radar_interface_;
```

这些对象本身**不存数据**，它们只存"句柄列表"（名字 → 指针）。
数据存在 `ActData`、`ImuData` 里，句柄指向那些数据。

| Interface | Handle 里存什么 | 谁用 |
| --- | --- | --- |
| `ActuatorStateInterface` | name, pos*, vel*, effort* | 监控类控制器 |
| `ActuatorExtraInterface` | name, halted*, need_cal*, cal*, cal_reading*, pos*, offset* | 标定类控制器 |
| `EffortActuatorInterface` | 在 ActuatorStateHandle 基础上 + cmd* | 直接控电机的控制器 |
| `RobotStateInterface` | name + `tf2_ros::Buffer*` | 让控制器能查 TF 变换 |
| `ImuSensorInterface` | name, frame_id, ori*, ori_cov*, ang_vel*, ..., acc* | `imu_sensor_controller` |
| `RmImuSensorInterface` | 上面的 + time_stamp* | 自定义 |
| `TofRadarInterface` | name, distance*, strength* | TOF 控制器 |
| `GpioStateInterface` | name, type, value* | 读灯/按键 |
| `GpioCommandInterface` | name, type, cmd* | 控灯 |

**注意 `GpioManager gpio_manager_{};`** —— 这个成员是**值**不是指针，因为它有默认构造函数。

#### 组 3：transmission（传动）

```cpp
std::unique_ptr<transmission_interface::TransmissionInterfaceLoader> transmission_loader_{};
transmission_interface::RobotTransmissions robot_transmissions_;
transmission_interface::ActuatorToJointStateInterface* act_to_jnt_state_{};
transmission_interface::JointToActuatorEffortInterface* jnt_to_act_effort_{};
```

**这四个的关系**：

```text
transmission_loader_       ← 负责"创建"transmission 对象（从 URDF 读配置）
       │ load(urdf_string)
       ▼
robot_transmissions_       ← 一个"容器"，装着所有创建好的 transmission
       │ .get<InterfaceType>()
       ▼
act_to_jnt_state_    ← 执行器 → 关节（读方向）
jnt_to_act_effort_   ← 关节 → 执行器（写方向，力矩）
```

`unique_ptr` vs 裸指针：
- `transmission_loader_` 是 `unique_ptr`：`RmRobotHW` **独占**它，自动释放。
- `act_to_jnt_state_` 是裸指针：它**不拥有**对象（对象在 `robot_transmissions_` 里），只是借用。

**这个所有权设计要分清**：谁 new 的谁负责 delete。

#### 组 4：joint limits（关节限幅）

```cpp
joint_limits_interface::EffortJointSaturationInterface  effort_jnt_saturation_interface_;
joint_limits_interface::EffortJointSoftLimitsInterface  effort_jnt_soft_limits_interface_;
std::vector<hardware_interface::JointHandle> effort_joint_handles_{};
```

- **Saturation（硬饱和）**：超过 `max_effort` 就砍到边界。
- **SoftLimits（软限位）**：接近限位时**按比例减小允许的力矩**（像个弹簧），
  越接近极限越推不动，避免硬撞。这比硬限位平滑得多，但需要配 `k_position`/`k_velocity`。

`effort_joint_handles_` 存所有"力控关节"的句柄，用于每拍把指令清零（第 11 章）。

#### 组 5：数据存储（三层 map）

```cpp
std::unordered_map<std::string, ActCoeff> type2act_coeffs_{};                    // 型号 → 系数
std::unordered_map<std::string, std::unordered_map<int, ActData>> bus_id2act_data_{};  // 总线 → (id → 电机)
std::unordered_map<std::string, std::unordered_map<int, ImuData>> bus_id2imu_data_{};
std::unordered_map<std::string, std::unordered_map<int, TofData>> bus_id2tof_data_{};
```

#### 组 6：URDF 与发布

```cpp
std::string urdf_string_;                   // URDF 原文（给 transmission loader 用）
std::shared_ptr<urdf::Model> urdf_model_;   // 解析后的 URDF 对象树（给 joint limits 用）

ros::Time last_publish_time_;
std::shared_ptr<realtime_tools::RealtimePublisher<rm_msgs::ActuatorState>> actuator_state_pub_;
```

**为什么 URDF 要存两份？**

|  | 类型 | 用途 |
| --- | --- | --- |
| `urdf_string_` | 原始 XML 字符串 | `TransmissionInterfaceLoader::load()` 需要字符串（它自己内部用 TinyXML 解析） |
| `urdf_model_` | `urdf::Model` 对象 | `getJointLimits(urdf_joint, ...)` 需要结构化对象 |

`urdf::Model::initString(str)` 就是"解析字符串 → 对象树"。同一份数据两种表示，因为两个下游 API 要求不同。

#### `thread_priority_` 为什么没有 `{}` 初始化

```cpp
int thread_priority_;
```

这确实是个**未初始化成员**。如果 `setCanBusThreadPriority()` 没被调用就用了它，就是垃圾值。
实际流程里它总是先被 `setCanBusThreadPriority()` 赋值（在 `init()` 之前），所以安全。
但这是个**隐患**，你自己写的时候应该写 `int thread_priority_{};`。

### 9.3 全类关系图

```mermaid
flowchart TB
    CAN["CAN 总线 / 物理设备"] <-->|"字节"| CB["CanBus 协议层"]
    CB <-->|"pos vel effort"| M[("bus_id2act_data_<br/>电机数据 map")]
    M -->|"句柄持有指针"| IF["Interface"]
    IF -->|"控制器 getHandle"| CT["控制器"]
    CT -->|"setCommand"| JH["JointHandle 关节层指令"]
    JH -->|"propagate 关节到执行器"| EX["ActData.exe_effort"]
    EX -->|"CanBus::write"| CAN
    EX --> LIM["joint_limits 限幅<br/>改的是关节层，所以要 propagate 两次"]
    URDF["URDF 的 transmission 标签"] --> TL["TransmissionInterfaceLoader"]
    TL --> IF
    TL --> JH
```

**关键理解**：Interface 里的句柄**指向**"存储"里的数据。
所以 `CanBus::read()` 更新 `ActData.pos`，控制器通过句柄**立刻**看到新值。这就是零拷贝。

### 9.4 语法点

**`class X : public Y`** —— 公有继承，表示"X 是一种 Y"。`RmRobotHW` 是一种 `RobotHW`。

**`= default`** —— 让编译器生成默认实现。`RmRobotHW() = default;` 生成的构造函数什么都不做
（成员按类内初始值初始化，没有的就不初始化）。写成 `RmRobotHW() {}` 效果一样。

**`std::unique_ptr<T> x_{};`** —— 独占所有权智能指针，`{}` 表示初始为空（null）。

**`T* x_{};`** —— 裸指针，初始为 `nullptr`（因为 `{}` 对指针是零初始化）。

**`std::shared_ptr<T>`** —— 共享所有权，引用计数归零时自动 delete。

**`XmlRpc::XmlRpcValue&`** —— ROS 参数的类型。它是个"万能变量"，能装 int/double/string/数组/字典。
从 YAML 读出来的东西都是这个类型，需要自己判断和转换。

**为什么 `XmlRpcValue` 参数是 `&`（非 const）？**
因为 `XmlRpcValue::operator[]` 是非 const 的（可能会插入元素），而代码里大量用了 `xxx[key]`。
**这是个设计缺陷**，用 `const&` 会更好，但 ROS 老 API 就这样。

#### 📝 本章小结（第 9 章）

- `RmRobotHW` 继承 `RobotHW`，必须实现 `init/read/write`。
- 成员分 6 组：通信、Interface、transmission、joint_limits、数据、URDF/发布。
- **Interface 不存数据，Handle 里存指针，数据在 map 里**——这是理解全包的关键。

#### 🧠 自测题（第 9 章）

1. `act_to_jnt_state_` 为什么用裸指针而 `transmission_loader_` 用 `unique_ptr`？
2. 如果我把 `can_buses_` 改成 `std::vector<CanBus>`，为什么编译不过？
3. `urdf_string_` 和 `urdf_model_` 各被谁使用？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 8 章 can_bus.h / can_bus.cpp —— 逐字节读懂电机](#第-8-章-can_bush--can_buscpp--逐字节读懂电机) ｜ ➡️ [下一章：第 10 章 parse.cpp —— 把 YAML 变成对象](#第-10-章-parsecpp--把-yaml-变成对象)

---

## 第 10 章 parse.cpp —— 把 YAML 变成对象

```text
📄 涉及文件  src/hardware_interface/parse.cpp（616 行）
🎚️ 难度  ★★★☆☆      🧩 前置  第 6、9 章
🎯 读完你能  把任意 YAML 字段正确映射成结构体并建句柄
```

### 10.1 这个文件在干什么

一句话：**把 YAML 里的文字，变成 C++ 里能用的对象和句柄。**

文件开头作者自己都吐槽了：

```cpp
// Lots of ugly parse xml code...   （一大堆丑陋的参数解析代码……）
```

这是所有硬件驱动的宿命：**配置解析代码永远又长又无聊，但写错一个字段名就整个机器人不动**。

它包含 8 个函数：

| 函数 | 输入 (YAML 段) | 输出 | 行数 |
| --- | --- | --- | --- |
| `parseActCoeffs` | `actuator_coefficient:` | `type2act_coeffs_` | 50~126 |
| `parseActData` | `actuators:` | `bus_id2act_data_` + 3 个接口句柄 | 128~236 |
| `parseImuData` | `imus:` | `bus_id2imu_data_` + 2 个接口句柄 | 238~398 |
| `parseGpioData` | `gpios:` | `gpio_*_values` + 2 个接口句柄 | 400~443 |
| `parseTofData` | `tof_radars:` | `bus_id2tof_data_` + 1 个接口句柄 | 445~492 |
| `loadUrdf` | `/robot_description` | `urdf_string_`, `urdf_model_` | 494~501 |
| `setupTransmission` | URDF + `urdf_string_` | `robot_transmissions_` + 2 个指针 | 503~542 |
| `setupJointLimit` | URDF + rosparam | 2 个 limit 接口 + `effort_joint_handles_` | 544~614 |

### 10.2 先搞懂 XmlRpcValue（不然后面全看不懂）

> 🔗 [Parameter Server](https://wiki.ros.org/Parameter%20Server) ｜ [rosparam](https://wiki.ros.org/rosparam)

ROS 参数服务器只有 5 种类型。C++ 里统一用 `XmlRpc::XmlRpcValue` 表示，
它内部有个 `type` 字段记录"我到底是哪种"：

| YAML 写法 | XmlRpc 类型 | C++ 里怎么取值 |
| --- | --- | --- |
| `key: 123` | `TypeInt` | `static_cast<int>(v)` |
| `key: 1.23` | `TypeDouble` | `static_cast<double>(v)` |
| `key: "abc"` | `TypeString` | `static_cast<std::string>(v)` |
| `key: [1, 2, 3]` | `TypeArray` | `v[i]`，`v.size()` |
| `key: {a: 1, b: 2}` | `TypeStruct` | `v["a"]`，`v.hasMember("a")` |
| `key: true` | `TypeBoolean` | `static_cast<bool>(v)` |

**YAML 的缩进层级 → XmlRpc 的嵌套结构**：

```yaml
rm_hw:                    # TypeStruct（最外层）
  actuators:              # TypeStruct
    wheel_motor:          # TypeStruct（每个电机一段）
      bus: can0           # TypeString
      id: 0x201           # TypeInt
      type: rm_3508       # TypeString
```

对应代码：

```cpp
XmlRpc::XmlRpcValue act_datas;              // = 整个 actuators 段
for (auto it = act_datas.begin(); ...)      // 遍历每个电机（key = 电机名）
{
  it->first                    // "wheel_motor"（key，string）
  it->second                   // 该电机的所有字段（TypeStruct）
  it->second.hasMember("bus")  // 有没有 bus 字段？
  it->second["bus"]            // bus 的值
}
```

#### ⚠️ `[ ]` 的坑

```cpp
XmlRpcValue v;
v["not_exist"]      // ← 会插入一个"无效"节点，不报错！
```

`operator[]` 在 key 不存在时会**插入**一个空节点。所以**判断存在性必须用 `hasMember`，
取值才能用 `[]`**。这是 ROS 参数解析里最常见的 bug 来源。

### 10.3 parseActCoeffs：读系数表

```cpp
bool RmRobotHW::parseActCoeffs(XmlRpc::XmlRpcValue& act_coeffs)
{
  ROS_ASSERT(act_coeffs.getType() == XmlRpc::XmlRpcValue::TypeStruct);   // ① 断言是字典
  try
  {
    for (auto it = act_coeffs.begin(); it != act_coeffs.end(); ++it)     // ② 遍历每个型号
    {
      ActCoeff act_coeff{};                                              // ③ 全部清零

      // ④ 逐个字段检查 + 读取（每个字段 4 行，太啰嗦）
      if (it->second.hasMember("act2pos"))
        act_coeff.act2pos = xmlRpcGetDouble(act_coeffs[it->first], "act2pos", 0.);
      else
        ROS_ERROR_STREAM("Actuator type " << it->first << " has no associated act2pos.");

      // ... act2vel / act2effort / pos2act / vel2act / effort2act / max_out 同理 ...

      // ⑤ MIT 电机专属字段（找不到也不报错，只 DEBUG）
      if (it->second.hasMember("act2pos_offset"))
        act_coeff.act2pos_offset = xmlRpcGetDouble(act_coeffs[it->first], "act2pos_offset", -12.5);
      else
        ROS_DEBUG_STREAM("Actuator type " << it->first << " has no associated act2pos_offset.");
      // ... act2vel_offset / act2effort_offset / kp2act / kd2act ...

      std::string type = it->first;                                      // ⑥ 型号名 = key
      if (type2act_coeffs_.find(type) == type2act_coeffs_.end())
        type2act_coeffs_.insert(std::make_pair(type, act_coeff));        // ⑦ 插入
      else
        ROS_ERROR_STREAM("Repeat actuator coefficient of type: " << type);
    }
  }
  catch (XmlRpc::XmlRpcException& e)                                     // ⑧ 统一兜底
  {
    ROS_FATAL_STREAM("Exception raised by XmlRpc while reading the "
                     << "configuration: " << e.getMessage() << ".\n"
                     << "Please check the configuration, particularly parameter types.");
    return false;
  }
  return true;
}
```

#### ① `ROS_ASSERT` 是断言，不是错误处理

```cpp
ROS_ASSERT(act_coeffs.getType() == XmlRpc::XmlRpcValue::TypeStruct);
```

`ROS_ASSERT` 在**编译时没开 NDEBUG**（默认 Debug 模式）时，条件不成立会**直接 abort 进程**。
在 Release 模式下它被编译掉（什么都不做）。

**用错地方的后果**：如果用户配置写错（`actuator_coefficient: 123`），程序会**直接崩溃**，
而不是打印一句友好的错误。生产代码应该用 if + return false。

#### ③ `ActCoeff act_coeff{};` 的 `{}`

**值初始化**：把所有成员清成 0。
如果只写 `ActCoeff act_coeff;`，那些 `double` 就是**内存垃圾值**。
后面如果某个字段没读（比如 `max_out` 缺失），就会用上垃圾值 → 电机可能疯狂输出。

`{}` 是 C++ 里**最便宜的保险**。**养成习惯：定义变量就加 `{}`。**

#### ④ `xmlRpcGetDouble` 是什么

`rm_common/ros_utilities.h` 里的辅助函数：

```cpp
inline double xmlRpcGetDouble(XmlRpc::XmlRpcValue& value, const std::string& field, double default_value)
{
  if (value.hasMember(field))
  {
    ROS_ASSERT((value[field].getType() == TypeDouble) || (value[field].getType() == TypeInt));
    return xmlRpcGetDouble(value[field]);       // 内部处理 int → double
  }
  else
    return default_value;
}
```

**为什么需要它？** 因为 YAML 里写 `max_out: 16384` 是 **int**，写 `max_out: 16384.0` 是 **double**。
如果直接 `static_cast<double>(v["max_out"])`，遇到 int 会抛异常。
这个函数把两种情况统一了。

**注意默认值的语义**：字段不存在时返回默认值（第二个参数）。
比如 `act2pos_offset` 缺失时返回 `-12.5`——这个默认值是给 MIT 电机用的，
RM 电机根本不用这个字段，所以随便给个数不影响。

#### ⑤ 为什么有的用 `ROS_ERROR` 有的用 `ROS_DEBUG`

| 字段 | 级别 | 原因 |
| --- | --- | --- |
| `act2pos` `act2vel` `act2effort` `effort2act` | `ROS_ERROR` | RM 电机**必需**，缺了没法工作 |
| `pos2act` `vel2act` | `ROS_DEBUG` | 只有 MIT 电机需要（写方向），RM 电机用不到 |
| `act2pos_offset` 等 | `ROS_DEBUG` | 只有 MIT 电机需要 |
| `max_out` | `ROS_ERROR` | 限幅必需，缺了可能烧电机 |

**注意：`ROS_ERROR` 只是打印，不会 `return false`。** 所以缺字段时程序**继续跑**，
只是那个系数是 0 → 读出来的 pos 永远是 0。这种"静默错误"很难查，是本包的一个弱点。

#### ⑦ `insert(std::make_pair(...))` vs `map[key] = value`

```cpp
type2act_coeffs_.insert(std::make_pair(type, act_coeff));   // 已存在则不覆盖，返回 pair<it,bool>
type2act_coeffs_[type] = act_coeff;                          // 已存在则覆盖
```

这里用 `insert` + 预先检查，是为了实现"**重复时报错**"。如果直接用 `[]`，重复的配置会被静默覆盖，
用户永远不会知道配错了两遍。

#### 代码里的一个真实 bug（⑨）

```cpp
if (it->second.hasMember("kp2act"))
  act_coeff.kp2act = xmlRpcGetDouble(act_coeffs[it->first], "kp2act", 8.19);
else
  ROS_DEBUG_STREAM(...);

if (it->second.hasMember("kp2act"))       // ← 又是 kp2act！应该是 "kd2act"
  act_coeff.kp2act = xmlRpcGetDouble(act_coeffs[it->first], "kd2act", 819);   // ← 读到 kp2act 里！
else
  ROS_DEBUG_STREAM(...);
```

**两个错误**：
1. 第二个 `hasMember` 检查的应该是 `"kd2act"`，但写成了 `"kp2act"`。
2. 即使读到了，也赋给了 `act_coeff.kp2act`，`kd2act` 永远是 0。

**后果**：如果配置里有 `kp2act` 但没有 `kd2act`，`kp2act` 会被 `kd2act` 的默认值（819）覆盖！
不过实际上 `kp2act`/`kd2act` 在本包里**根本没被用到**（`write()` 里 kp/kd 硬编码为 0），
所以这个 bug 至今没暴露。

> **教学价值**：这段代码是"复制粘贴导致的笔误"的经典案例。
> 你复现时应该改成：
> ```cpp
> if (it->second.hasMember("kd2act"))
>   act_coeff.kd2act = xmlRpcGetDouble(act_coeffs[it->first], "kd2act", 819);
> ```

### 10.4 parseActData：读电机配置并建句柄

这是**最重要的 parse 函数**，因为电机的句柄都在这里建立。

```cpp
bool RmRobotHW::parseActData(XmlRpc::XmlRpcValue& act_datas, ros::NodeHandle& robot_hw_nh)
{
  ROS_ASSERT(act_datas.getType() == XmlRpc::XmlRpcValue::TypeStruct);
  try
  {
    for (auto it = act_datas.begin(); it != act_datas.end(); ++it)     // ① 遍历每个电机
    {
      // ② 必需字段检查（三个 if-else if 连着写，用 continue 跳过不合格的）
      if (!it->second.hasMember("bus"))
      {
        ROS_ERROR_STREAM("Actuator " << it->first << " has no associated bus.");
        continue;
      }
      else if (!it->second.hasMember("type"))
      {
        ROS_ERROR_STREAM("Actuator " << it->first << " has no associated type.");
        continue;
      }
      else if (!it->second.hasMember("id"))
      {
        ROS_ERROR_STREAM("Actuator " << it->first << " has no associated ID.");
        continue;
      }

      // ③ 可选字段：需不需要标定
      bool need_calibration = false;
      if (!it->second.hasMember("need_calibration"))
        ROS_DEBUG_STREAM("Actuator " << it->first << " set no need calibration by default.");
      else
        need_calibration = it->second["need_calibration"];

      // ④ 取出字段值
      std::string bus  = act_datas[it->first]["bus"];
      std::string type = act_datas[it->first]["type"];
      int id = static_cast<int>(act_datas[it->first]["id"]);

      // ⑤ 检查型号是否在系数表里
      if (type2act_coeffs_.find(type) == type2act_coeffs_.end())
      {
        ROS_ERROR_STREAM("Type " << type << " has no associated coefficient.");
        return false;
      }

      // ⑥ 为这个 bus 建一个空 map（第一次遇到这个 bus 时）
      if (bus_id2act_data_.find(bus) == bus_id2act_data_.end())
        bus_id2act_data_.insert(std::make_pair(bus, std::unordered_map<int, ActData>()));

      // ⑦ 检查同一 bus 上 id 是否重复
      if (!(bus_id2act_data_[bus].find(id) == bus_id2act_data_[bus].end()))
      {
        ROS_ERROR_STREAM("Repeat actuator on bus " << bus << " and ID " << id);
        return false;
      }
      else
      {
        // ⑧ 构造 ActData 并插入
        ros::NodeHandle nh = ros::NodeHandle(robot_hw_nh, "actuators/" + it->first);
        bus_id2act_data_[bus].insert(std::make_pair(id, ActData{
            .name = it->first,
            .type = type,
            .stamp = ros::Time::now(),
            .seq = 0,
            .halted = false,
            .need_calibration = need_calibration,
            .calibrated = false,
            .calibration_reading = false,
            .q_raw = 0,
            .qd_raw = 0,
            .temp = 0,
            .q_circle = 0,
            .q_last = 0,
            .frequency = 0,
            .pos = 0, .vel = 0, .effort = 0,
            .cmd_pos = 0, .cmd_vel = 0, .cmd_effort = 0, .exe_effort = 0,
            .offset = 0,
            .lp_filter = new LowPassFilter(nh) }));
      }

      // ⑨ 建三个句柄并注册
      hardware_interface::ActuatorStateHandle act_state(
          bus_id2act_data_[bus][id].name,
          &bus_id2act_data_[bus][id].pos,
          &bus_id2act_data_[bus][id].vel,
          &bus_id2act_data_[bus][id].effort);
      rm_control::ActuatorExtraHandle act_extra(
          bus_id2act_data_[bus][id].name,
          &bus_id2act_data_[bus][id].halted,
          &bus_id2act_data_[bus][id].need_calibration,
          &bus_id2act_data_[bus][id].calibrated,
          &bus_id2act_data_[bus][id].calibration_reading,
          &bus_id2act_data_[bus][id].pos,
          &bus_id2act_data_[bus][id].offset);
      act_state_interface_.registerHandle(act_state);
      act_extra_interface_.registerHandle(act_extra);

      // ⑩ 力控句柄（只有 rm / cheetah 才有）
      if (type.find("rm") != std::string::npos || type.find("cheetah") != std::string::npos)
      {
        effort_act_interface_.registerHandle(
            hardware_interface::ActuatorHandle(act_state, &bus_id2act_data_[bus][id].exe_effort));
      }
      else
      {
        ROS_ERROR_STREAM("Actuator " << it->first << "'s type neither RoboMaster(rm_xxx) nor Cheetah(cheetah_xxx)");
        return false;
      }
    }
    // ⑪ 全部注册完，才把接口挂到 RobotHW
    registerInterface(&act_state_interface_);
    registerInterface(&act_extra_interface_);
    registerInterface(&effort_act_interface_);
    is_actuator_specified_ = true;
  }
  catch (XmlRpc::XmlRpcException& e) { ... return false; }
  return true;
}
```

#### ② `if ... else if ... continue` 的链式检查

这个写法看起来怪（`else if` 里只跟一个 `continue`），但逻辑是对的：

```text
检查 bus → 没有 → 报错 + continue（跳过这个电机，处理下一个）
         → 有   → 检查 type → ...
```

**注意 `continue` 的含义**：跳过当前电机，**继续处理下一个**（不 return false）。
所以一个电机配错，其他电机还能工作。这是"**尽量容错**"的设计。

但 ⑤ ⑦ 那两个检查是 `return false`（整个 init 失败）——因为它们会导致数据不一致。

**这种"有的 continue 有的 return"的不一致**，是读源码时要注意的地方。

#### ③ `need_calibration = it->second["need_calibration"];`

这里直接把 `XmlRpcValue` 赋给 `bool`。`XmlRpcValue` 有 `operator bool()` 的隐式转换，
YAML 里 `need_calibration: true` 会转成 `true`。

> 注释里提到的排版是 `need calibration: true`（少了下划线），
> 实际代码用的是 `need_calibration`。**以代码为准**，这是个注释笔误。

#### ⑥ 两层 map 的"懒创建"

```cpp
if (bus_id2act_data_.find(bus) == bus_id2act_data_.end())
  bus_id2act_data_.insert(std::make_pair(bus, std::unordered_map<int, ActData>()));
```

第一个电机在 `can0` 上 → 先建 `bus_id2act_data_["can0"] = {}`；
后续 `can0` 上的电机就直接往内层 map 插。这就是"**遇到第一次才创建**"的懒初始化。

#### ⑦ 那个奇怪的 `if (!(a == b))`

```cpp
if (!(bus_id2act_data_[bus].find(id) == bus_id2act_data_[bus].end()))
```

这是 `if (find != end)`（即"存在"）的绕弯写法，等价于：

```cpp
if (bus_id2act_data_[bus].find(id) != bus_id2act_data_[bus].end())
```

作者可能想表达"不是(不存在)"。**读的时候在脑子里简化成 `!= end` 就行。**

#### ⑧ 指定初始化器（Designated Initializers）

```cpp
ActData{
  .name = it->first,
  .type = type,
  ...
  .lp_filter = new LowPassFilter(nh)
}
```

这是**指定初始化器**：用 `.成员名 = 值` 的形式给**聚合类型**（aggregate）的成员赋值。

**好处**：
1. **顺序可以随便写**（但必须和声明顺序一致才算标准 C++20，GCC 扩展宽松些）
2. **没写的成员自动零初始化**
3. **一目了然**，比 `ActData(name, type, stamp, ...)` 这种 17 个参数的构造函数可读 100 倍

**代价**：这是 **C++20** 的特性。本包声明 C++14，靠的是 GCC 的扩展支持。
某些编译器（比如 MSVC 的旧版本）会拒绝。

> **这解释了为什么 `lp_filter` 是裸指针**：如果用 `std::unique_ptr`，`ActData` 就不是"聚合类型"了，
> 指定初始化器就用不了。**为了初始化语法，牺牲了内存安全**——这是一个很典型的工程权衡。

#### ⑨ `&bus_id2act_data_[bus][id].pos` —— 取成员地址

```cpp
hardware_interface::ActuatorStateHandle act_state(
    bus_id2act_data_[bus][id].name,     // 名字（拷贝）
    &bus_id2act_data_[bus][id].pos,     // pos 的地址（指针！）
    &bus_id2act_data_[bus][id].vel,
    &bus_id2act_data_[bus][id].effort);
```

`ActuatorStateHandle` 的构造函数签名大概是：

```cpp
ActuatorStateHandle(const std::string& name, const double* pos, const double* vel, const double* effort);
```

它**只存指针，不存值**。所以：

```mermaid
flowchart LR
    subgraph MEM["内存里的 ActData（unordered_map 的结点）"]
        direction TB
        F1["name = wheel_motor"]
        F2["pos = 3.1416"]
        F3["vel = 10.47"]
        F4["effort = 0.0095"]
    end
    subgraph HDL["ActuatorStateHandle"]
        direction TB
        H1["name 副本"]
        H2["pos 指针"]
        H3["vel 指针"]
        H4["effort 指针"]
    end
    H2 --> F2
    H3 --> F3
    H4 --> F4
    N["CanBus 改 F2 → 控制器立刻看到新值<br/>因为传的是指针不是副本"] -.-> MEM
```

**这就是为什么必须用 `unordered_map` 而不是 `vector`**（第 6 章讲过）：结点地址稳定，
所以指针永远有效。如果换成 vector 并扩容，这些指针全成野指针。

#### ⑩ `hardware_interface::ActuatorHandle(act_state, &exe_effort)`

`ActuatorHandle` 是"执行器 + 指令"的组合句柄：它继承 `ActuatorStateHandle`（有 pos/vel/effort），
再加一个 `cmd*` 指针（这里是 `exe_effort`）。

`EffortActuatorInterface` 就是管理这种句柄的接口。控制器拿到它之后：

```cpp
handle.getEffort();        // 读实际力矩
handle.setCommand(1.5);    // 写指令 → 直接写到 ActData.exe_effort
```

**注意**：本包的 `exe_effort` 既被控制器写（通过 `EffortActuatorInterface` 直接控电机），
又被 transmission 写（通过 `jnt_to_act_effort_`）。**两条路不能同时用**，
否则会互相覆盖（一个电机要么走"关节-传动"路线，要么走"直接控执行器"路线）。

#### ⑪ `registerInterface` 为什么放在循环外面？

```cpp
for (...) { ... }
registerInterface(&act_state_interface_);
registerInterface(&act_extra_interface_);
registerInterface(&effort_act_interface_);
```

因为 `registerInterface` 只是把"接口对象的地址"登记到 `RobotHW` 的接口列表里。
**先所有句柄都注册完，再一次性挂接口**，逻辑更清晰（也避免在遍历过程中修改接口状态）。

> 如果循环中途 `return false`（比如 ⑤ ⑦），`registerInterface` 就不会执行，
> 接口就没挂上 → 整个硬件接口不可用。这个设计是对的（失败了就别暴露半成品）。

### 10.5 parseImuData：最长的参数检查

```cpp
bool rm_hw::RmRobotHW::parseImuData(XmlRpc::XmlRpcValue& imu_datas, ros::NodeHandle& robot_hw_nh)
{
  ROS_ASSERT(imu_datas.getType() == XmlRpc::XmlRpcValue::TypeStruct);
  try
  {
    for (auto it = imu_datas.begin(); it != imu_datas.end(); ++it)
    {
      std::string name = it->first;

      // ① 一长串字段检查（10 个 if-else if）
      if (!it->second.hasMember("frame_id"))                             { ROS_ERROR_STREAM(...); continue; }
      else if (!it->second.hasMember("bus"))                             { ... }
      else if (!it->second.hasMember("id"))                              { ... }
      else if (!it->second.hasMember("orientation_covariance_diagonal")) { ... }
      else if (!it->second.hasMember("angular_velocity_covariance"))     { ... }
      else if (!it->second.hasMember("linear_acceleration_covariance"))  { ... }
      else if (!it->second.hasMember("angular_vel_offset"))              { ... }
      else if (!it->second.hasMember("angular_vel_coeff"))               { ... }
      else if (!it->second.hasMember("accel_coeff"))                     { ... }
      else if (!it->second.hasMember("temp_coeff"))                      { ... }
      else if (!it->second.hasMember("filter"))                          { ... }

      // ② 数组字段的类型和长度校验
      XmlRpc::XmlRpcValue angular_vel_offsets = imu_datas[name]["angular_vel_offset"];
      ROS_ASSERT(angular_vel_offsets.getType() == XmlRpc::XmlRpcValue::TypeArray);
      ROS_ASSERT(angular_vel_offsets.size() == 3);
      for (int i = 0; i < angular_vel_offsets.size(); ++i)
        ROS_ASSERT(angular_vel_offsets[i].getType() == XmlRpc::XmlRpcValue::TypeDouble);
      // ... 对 ori_cov / angular_cov / linear_cov 同样检查 ...

      // ③ 根据字符串决定用哪个滤波器
      std::string filter_type = imu_datas[name]["filter"];
      rm_common::ImuFilterBase* imu_filter;
      if (filter_type.find("complementary") != std::string::npos)
        imu_filter = new rm_common::ImuComplementaryFilter;
      else
      {
        ROS_ERROR_STREAM("Imu " << name << " doesn't has filter type " << filter_type);
        return false;
      }
      imu_filter->init(it->second, name);      // 把这段 YAML 交给滤波器自己解析

      // ④ 取出基本字段
      std::string frame_id = imu_datas[name]["frame_id"], bus = imu_datas[name]["bus"];
      int id = static_cast<int>(imu_datas[name]["id"]);

      // ⑤ 建内层 map、查重复
      if (bus_id2imu_data_.find(bus) == bus_id2imu_data_.end())
        bus_id2imu_data_.insert(std::make_pair(bus, std::unordered_map<int, ImuData>()));
      if (!(bus_id2imu_data_[bus].find(id) == bus_id2imu_data_[bus].end()))
      {
        ROS_ERROR_STREAM("Repeat Imu on bus " << bus << " and ID " << id);
        return false;
      }
      else
        bus_id2imu_data_[bus].insert(std::make_pair(id, ImuData{ ... 一大堆 ... }));

      // ⑥ 建 IMU 句柄（标准 + 带时间戳版）
      hardware_interface::ImuSensorHandle imu_sensor_handle(
          name, frame_id,
          bus_id2imu_data_[bus][id].ori,
          bus_id2imu_data_[bus][id].ori_cov,
          bus_id2imu_data_[bus][id].angular_vel,
          bus_id2imu_data_[bus][id].angular_vel_cov,
          bus_id2imu_data_[bus][id].linear_acc,
          bus_id2imu_data_[bus][id].linear_acc_cov);
      imu_sensor_interface_.registerHandle(imu_sensor_handle);
      rm_imu_sensor_interface_.registerHandle(
          rm_control::RmImuSensorHandle(imu_sensor_handle, &bus_id2imu_data_[bus][id].time_stamp));
    }
    registerInterface(&imu_sensor_interface_);
    registerInterface(&rm_imu_sensor_interface_);
  }
  catch (...) { ... }
  return true;
}
```

#### ① 为什么这么多检查

IMU 的配置参数最多（协方差、系数、滤波器参数），少一个都跑不起来。
但**重复的 `else if` 有 10 层**，这种代码可以重构：

```cpp
const char* required[] = {"frame_id", "bus", "id", "orientation_covariance_diagonal", ...};
for (const char* field : required)
  if (!it->second.hasMember(field)) { ROS_ERROR_STREAM(...); continue; }
```

作者选择了"暴力展开"，可读性还行但很长。**你自己写的时候可以用循环 + 数组**。

#### ③ `new rm_common::ImuComplementaryFilter`

**多态**：`ImuFilterBase` 是抽象基类（有纯虚函数 `getOrientation`），
`ImuComplementaryFilter` 是具体实现。

```cpp
rm_common::ImuFilterBase* imu_filter;                        // 基类指针
imu_filter = new rm_common::ImuComplementaryFilter;          // 指向子类对象
```

后面调用 `imu_filter->update(...)` 时，**通过虚函数表（vtable）动态找到子类的实现**。
这就是"面向接口编程"：以后想加卡尔曼滤波，只要加一个 `else if (filter_type == "kalman")`，
其他代码一行都不用改。

**代价**：又是裸 `new`，没人 delete（内存泄漏，无害）。

#### `imu_filter->init(it->second, name)` 的设计

```cpp
imu_filter->init(this_imu_yaml_node, name);
```

把**整个 IMU 配置段**直接交给滤波器，让它自己去读 `do_bias_estimation`、`gain_acc` 等参数。
这样 `rm_hw` 不需要知道滤波器的具体参数——**关注点分离**。

#### ⑥ 两个 IMU 句柄

```cpp
hardware_interface::ImuSensorHandle imu_sensor_handle(...);   // 标准句柄
imu_sensor_interface_.registerHandle(imu_sensor_handle);       // 注册到标准接口
rm_imu_sensor_interface_.registerHandle(
    rm_control::RmImuSensorHandle(imu_sensor_handle, &time_stamp));  // 再包一层加时间戳
```

`RmImuSensorHandle` 是 `ImuSensorHandle` 的**子类**（见 rm_common），多存一个 `ros::Time*`。
所以同一个 IMU 被注册到两个接口里——一个给 ROS 标准控制器用，一个给本项目自己的控制器用。

### 10.6 parseGpioData / parseTofData

这两个比较短，一起看。

#### GPIO

```cpp
bool RmRobotHW::parseGpioData(XmlRpc::XmlRpcValue& gpio_datas, ros::NodeHandle& robot_hw_nh)
{
  for (auto it = gpio_datas.begin(); it != gpio_datas.end(); ++it)
  {
    if (it->second.hasMember("pin"))
    {
      rm_control::GpioData gpio_data;
      gpio_data.name = it->first;

      // ① 方向：字符串 "in"/"out" → 枚举 INPUT/OUTPUT
      if (std::string(gpio_datas[it->first]["direction"]) == "in")
        gpio_data.type = rm_control::INPUT;
      else if (std::string(gpio_datas[it->first]["direction"]) == "out")
        gpio_data.type = rm_control::OUTPUT;
      else
      {
        ROS_ERROR("Type set error of %s!", it->first.data());
        continue;
      }

      gpio_data.pin = gpio_datas[it->first]["pin"];
      gpio_data.value = new bool(false);           // ② 堆上一个 bool，句柄要指向它
      gpio_manager_.setGpioDirection(gpio_data);   // ③ 立刻设置硬件方向

      gpio_manager_.gpio_state_values.push_back(gpio_data);
      rm_control::GpioStateHandle gpio_state_handle(
          it->first, gpio_data.type, gpio_manager_.gpio_state_values.back().value);
      gpio_state_interface_.registerHandle(gpio_state_handle);

      // ④ 输出方向的，再建一个"命令句柄"
      if (gpio_data.type == rm_control::OUTPUT)
      {
        gpio_manager_.gpio_command_values.push_back(gpio_data);   // ← 注意这里是拷贝
        rm_control::GpioCommandHandle gpio_command_handle(
            it->first, gpio_data.type, gpio_manager_.gpio_command_values.back().value);
        gpio_command_interface_.registerHandle(gpio_command_handle);
      }
    }
    else
      ROS_ERROR("Module %s hasn't set pin ID", it->first.data());
  }
  return true;
}
```

**这段代码有 3 个值得注意的细节**：

1. **`gpio_data.value = new bool(false);`** —— 在堆上分配一个 bool。为什么？
   因为句柄要存 `bool*`，而局部变量 `gpio_data` 会在循环结束后销毁。必须 heap 分配。
   （又是内存泄漏，但只泄漏几个字节。）

2. **`std::string(gpio_datas[...]["direction"])`** —— 显式构造 `std::string`，
   因为 `XmlRpcValue` 到 `std::string` 的转换是显式的。

3. **`gpio_state_values.back().value`** —— 取**刚 push 进去的那个元素**的 `value` 指针。
   **注意**：`gpio_data` 和 `gpio_state_values.back()` 是两个不同的对象（拷贝），
   但它们的 `value` 指针**指向同一个 bool**（浅拷贝）。所以句柄指向的 bool 和数据里的 bool 是同一个。

   ```cpp
   std::vector<rm_control::GpioData> gpio_state_values;   // 值类型 vector
   ```

   ⚠️ **如果 vector 扩容了，`back()` 的地址会变**——但这里取的是 `value`（指针的值，指向堆上的 bool），
   不是 `&back()`（元素本身的地址）。所以安全。

4. **`gpio_command_values` 又是另一个拷贝**，`value` 指针和 state 的**是同一个**（因为 `gpio_data` 没被改）。
   这意味着**读和写用的是同一个 bool**：`writeGpio` 写它，`readGpio` 也写它（对 output 方向不读）。
   逻辑上 OK，但有点混乱。

#### TOF

```cpp
bool rm_hw::RmRobotHW::parseTofData(XmlRpc::XmlRpcValue& tof_datas, ros::NodeHandle& robot_hw_nh)
{
  for (auto it = tof_datas.begin(); it != tof_datas.end(); ++it)
  {
    if (!it->second.hasMember("bus"))  { ROS_ERROR_STREAM(...); continue; }
    else if (!it->second.hasMember("id")) { ... continue; }

    std::string bus = tof_datas[it->first]["bus"];
    int id = static_cast<int>(tof_datas[it->first]["id"]);

    if (bus_id2tof_data_.find(bus) == bus_id2tof_data_.end())
      bus_id2tof_data_.insert(std::make_pair(bus, std::unordered_map<int, TofData>()));
    if (!(bus_id2tof_data_[bus].find(id) == bus_id2tof_data_[bus].end()))
    {
      ROS_ERROR_STREAM("Repeat TF02 on bus " << bus << " and ID " << id);
      return false;
    }
    else
      bus_id2tof_data_[bus].insert(std::make_pair(id, TofData{ .strength = {}, .distance = {} }));

    rm_control::TofRadarHandle tof_radar_handle(
        it->first, &bus_id2tof_data_[bus][id].distance, &bus_id2tof_data_[bus][id].strength);
    tof_radar_interface_.registerHandle(tof_radar_handle);
  }
  registerInterface(&tof_radar_interface_);
  return true;
}
```

**`TofData{ .strength = {}, .distance = {} }`** —— `{}` 赋给 `double` 就是 0.0。
顺序注意：结构体里 `strength` 在前，`distance` 在后，这里**顺序是对的**。

### 10.7 loadUrdf：读机器人模型

```cpp
bool RmRobotHW::loadUrdf(ros::NodeHandle& root_nh)
{
  if (urdf_model_ == nullptr)
    urdf_model_ = std::make_shared<urdf::Model>();
  // get the urdf param on param server
  root_nh.getParam("/robot_description", urdf_string_);
  return !urdf_string_.empty() && urdf_model_->initString(urdf_string_);
}
```

#### 逐行

```cpp
if (urdf_model_ == nullptr)
  urdf_model_ = std::make_shared<urdf::Model>();
```

懒创建：只在还没创建时才创建（`urdf_model_` 在头文件里声明时是 `{}` = nullptr）。

```cpp
root_nh.getParam("/robot_description", urdf_string_);
```

从参数服务器读 `/robot_description`。**这个参数是谁放进去的？** 是 launch 文件里的：

```xml
<param name="robot_description" command="$(find xacro)/xacro ..."/>
```

`root_nh` 是全局句柄，所以 `/robot_description` 是绝对路径（不依赖命名空间）。

```cpp
return !urdf_string_.empty() && urdf_model_->initString(urdf_string_);
```

一行做两件事：
1. `!empty()` —— 读到了没有？（`getParam` 的返回值没检查，用 `empty` 兜底）
2. `initString(str)` —— 解析 XML，失败返回 false。

**`&&` 的短路特性**：如果 `empty()` 为 true（字符串空），右边**根本不会执行**，
所以不会去解析空字符串。这是利用短路避免崩溃的典型写法。

### 10.8 setupTransmission：加载传动

```cpp
bool RmRobotHW::setupTransmission(ros::NodeHandle& root_nh)
{
  if (!is_actuator_specified_)     // ① 没配电机就不用传动
    return true;
  try
  {
    // ② 创建 loader
    transmission_loader_ =
        std::make_unique<transmission_interface::TransmissionInterfaceLoader>(this, &robot_transmissions_);
  }
  catch (const std::invalid_argument& ex)
  {
    ROS_ERROR_STREAM("Failed to create transmission interface loader. " << ex.what());
    return false;
  }
  catch (const pluginlib::LibraryLoadException& ex) { ... }
  catch (...) { ... }                       // ③ 兜底捕获所有异常

  // ④ 执行加载
  if (!transmission_loader_->load(urdf_string_))
    return false;

  // ⑤ 取出两个换算器
  act_to_jnt_state_ = robot_transmissions_.get<transmission_interface::ActuatorToJointStateInterface>();
  jnt_to_act_effort_ = robot_transmissions_.get<transmission_interface::JointToActuatorEffortInterface>();

  // ⑥ 收集所有"力控关节"的句柄
  auto effort_joint_interface = this->get<hardware_interface::EffortJointInterface>();
  std::vector<std::string> names = effort_joint_interface->getNames();
  for (const auto& name : names)
    effort_joint_handles_.push_back(effort_joint_interface->getHandle(name));

  return true;
}
```

#### ② loader 的两个参数

```cpp
TransmissionInterfaceLoader(this, &robot_transmissions_)
                 │              │
                 │              └─ 结果放哪（一个容器）
                 └─ RobotHW 指针：loader 需要往这个 RobotHW 里 registerInterface()
```

**关键**：`TransmissionInterfaceLoader` 不只是"造对象"，它还会**调用 `robot_hw->registerInterface()`**
注册 `ActuatorToJointStateInterface`、`JointToActuatorEffortInterface`、`EffortJointInterface` 等。
所以你在本包里**看不到手动 registerInterface(JointStateInterface)**——是 loader 代劳的。

#### ④ `load(urdf_string_)` 内部做了什么

```text
1. 用 TinyXML 解析 URDF
2. 找到所有 <transmission> 标签
3. 读 <type> → "transmission_interface/SimpleTransmission"
4. pluginlib 按名字找对应的 Loader 类（本包的 MultiActuatorTransmission 就是在这里被用上）
5. loader->load(transmission_info) → 创建 Transmission 对象
6. 在 robot_transmissions_ 里登记
7. 为这个 transmission 建立 interface 和 handle
```

#### ⑤ `robot_transmissions_.get<T>()`

`RobotTransmissions` 内部是个 `boost::multi_index_container`，可以**按类型索引**。
`get<ActuatorToJointStateInterface>()` 返回该类型接口的指针（没有就返回 nullptr）。

**这两行是整个"关节 ↔ 电机"换算的钥匙**：
- `act_to_jnt_state_`：`read()` 里调用 `->propagate()`，把执行器状态换算成关节状态
- `jnt_to_act_effort_`：`write()` 里调用 `->propagate()`，把关节力矩指令换算成执行器力矩指令

#### ⑥ `this->get<EffortJointInterface>()`

`RobotHW::get<T>()` 从"已注册的接口列表"里按类型取接口。
`getNames()` 拿到所有关节名，`getHandle(name)` 拿到句柄。

**为什么要收集这些句柄？**
为了 `read()` 里的这一行：

```cpp
for (auto effort_joint_handle : effort_joint_handles_)
  effort_joint_handle.setCommand(0.);      // 每拍把指令清零
```

见 11.3 的解释。

### 10.9 setupJointLimit：配置关节限幅

```cpp
bool RmRobotHW::setupJointLimit(ros::NodeHandle& root_nh)
{
  if (!is_actuator_specified_)
    return true;

  joint_limits_interface::JointLimits joint_limits;     // 硬限位（位置、速度、力矩）
  joint_limits_interface::SoftJointLimits soft_limits;  // 软限位（弹簧式）

  for (const auto& joint_handle : effort_joint_handles_)
  {
    bool has_joint_limits{}, has_soft_limits{};
    std::string name = joint_handle.getName();

    // ① 从 URDF 找关节
    urdf::JointConstSharedPtr urdf_joint = urdf_model_->getJoint(joint_handle.getName());
    if (urdf_joint == nullptr)
    {
      ROS_ERROR_STREAM("URDF joint not found " << name);
      return false;
    }

    // ② 从 URDF 读硬限位
    if (joint_limits_interface::getJointLimits(urdf_joint, joint_limits))
    {
      has_joint_limits = true;
      ROS_DEBUG_STREAM("Joint " << name << " has URDF position limits.");
    }
    else if (urdf_joint->type != urdf::Joint::CONTINUOUS)
      ROS_DEBUG_STREAM("Joint " << name << " does not have a URDF limit.");

    // ③ 从 URDF 读软限位
    if (joint_limits_interface::getSoftJointLimits(urdf_joint, soft_limits))
    {
      has_soft_limits = true;
      ROS_DEBUG_STREAM("Joint " << name << " has soft joint limits from URDF.");
    }
    else
      ROS_DEBUG_STREAM("Joint " << name << " does not have soft joint limits from URDF.");

    // ④ 从 rosparam 读硬限位（会覆盖/补充 URDF 的）
    if (joint_limits_interface::getJointLimits(joint_handle.getName(), root_nh, joint_limits))
    {
      has_joint_limits = true;
      ROS_DEBUG_STREAM("Joint " << name << " has rosparam position limits.");
    }

    // ⑤ 从 rosparam 读软限位
    if (joint_limits_interface::getSoftJointLimits(joint_handle.getName(), root_nh, soft_limits))
    {
      has_soft_limits = true;
      ROS_DEBUG_STREAM("Joint " << name << " has soft joint limits from ros param.");
    }
    else
      ROS_DEBUG_STREAM("Joint " << name << " does not have soft joint limits from ros param.");

    // ⑥ 微微收缩限位，防浮点误差
    if (joint_limits.has_position_limits)
    {
      joint_limits.min_position += std::numeric_limits<double>::epsilon();
      joint_limits.max_position -= std::numeric_limits<double>::epsilon();
    }

    // ⑦ 优先用软限位，否则用硬限位
    if (has_soft_limits)
    {
      effort_jnt_soft_limits_interface_.registerHandle(
          joint_limits_interface::EffortJointSoftLimitsHandle(joint_handle, joint_limits, soft_limits));
    }
    else if (has_joint_limits)
    {
      effort_jnt_saturation_interface_.registerHandle(
          joint_limits_interface::EffortJointSaturationHandle(joint_handle, joint_limits));
    }
  }
  return true;
}
```

#### ① 为什么 `joint_limits` 定义在循环外？

```cpp
joint_limits_interface::JointLimits joint_limits;     // 只定义一次
for (...)
{
  getJointLimits(urdf_joint, joint_limits);           // 每个关节复用它
}
```

因为这是个**只装基础类型**的小结构体，复用能省一点分配。
**但这是个隐患**：`getJointLimits` 会**修改**传入的结构体，如果某个关节没读到某个字段，
残留的是**上一个关节的值**。

> 更安全的写法是放到循环里：`joint_limits_interface::JointLimits joint_limits;`（每轮重置）。
> 这是"性能 vs 正确性"的取舍，本包选了性能（虽然这点性能根本不重要）。

#### ②④ URDF 和 rosparam 都能配限位

```text
优先级：rosparam 后读 → 覆盖 URDF 的值
```

因为 ④ 是在 ② 之后执行的，且都写进**同一个** `joint_limits` 结构体。

**用 URDF 配**：

```xml
<joint name="joint1" type="revolute">
  <limit lower="-1.57" upper="1.57" effort="30" velocity="50"/>
</joint>
```

**用 rosparam 配**（更灵活，可以不用改 URDF）：

```yaml
joint_limits:
  joint1:
    has_position_limits: true
    min_position: -1.57
    max_position: 1.57
    has_effort_limits: true
    max_effort: 3
```

`test_motor.yaml` 里就有一段**被注释掉的** `joint_limits` 配置（第 27~39 行），可以去看看格式。

#### ⑥ 为什么加 `epsilon`

```cpp
joint_limits.min_position += std::numeric_limits<double>::epsilon();
joint_limits.max_position -= std::numeric_limits<double>::epsilon();
```

`epsilon()` 是 1.0 能表示的"最小可分辨差值"，约 `2.22e-16`。

**原因**：如果关节恰好停在限位处，浮点误差可能让它比 `max_position` 多一点点，
于是限位算法判定"超限" → 触发保护 → 抖动。
把限位**向内收缩一个极小的量**，避开边界上的浮点比较。

**这是数值编程的常见技巧**，值得记住。

#### ⑦ 软限位 vs 硬限位

|  | 硬限位 (Saturation) | 软限位 (SoftLimits) |
| --- | --- | --- |
| 行为 | 超限时直接砍到 `max_effort` | 接近限位时按 `k_position` 比例减小允许力矩 |
| 手感 | 撞墙 | 像捏橡皮筋，越靠近越硬 |
| 需要配置 | `has_effort_limits` `max_effort` | 还要 `k_position` `k_velocity` `soft_lower_limit` `soft_upper_limit` |
| 适用 | 简单场景 | 精密控制、怕冲击的场景 |

`soft_limits` 的公式大致是：

```text
允许力矩 = k_position * (soft_upper - pos) - k_velocity * vel
```

当 pos 接近 `soft_upper` 时，允许力矩趋近 0，实现平滑制动。

### 10.10 本章小结

| 函数 | 关键点 |
| --- | --- |
| `parseActCoeffs` | 每个字段 `hasMember` 检查 + `xmlRpcGetDouble`；有 kp2act/kd2act 笔误 |
| `parseActData` | 三层检查（bus/type/id）+ 两层 map + 建 3 个句柄；`exe_effort` 是力控入口 |
| `parseImuData` | 最长的检查链；多态选择滤波器；注册两个 IMU 句柄 |
| `parseGpioData` | `new bool` 给句柄用；in/out 枚举转换 |
| `parseTofData` | 最简单，两个字段 |
| `loadUrdf` | 读 `/robot_description`，两种表示（string + model） |
| `setupTransmission` | loader 会"代你注册接口"；取出两个换算器 |
| `setupJointLimit` | URDF + rosparam 双重来源；epsilon 收缩；软限位优先 |

#### 📝 本章小结（第 10 章）

parse 系列函数的模式完全一致：**`getParam` 拿一段 YAML → 遍历每个条目 → 检查必需字段 → 填结构体 → 建句柄 → 注册接口**。
学会看一个（`parseActData` 最典型），其余五个都是同样的套路。

#### 🧠 自测题（第 10 章）

1. 如果 `actuator_coefficient.yaml` 里某个型号没写 `max_out`，会发生什么？
2. 为什么 `parseActData` 里的 `bus_id2act_data_` 要用两层 map？
3. `setupTransmission` 里的 loader 除了创建对象，还干了什么？
4. 如果 URDF 里没有 `<transmission>` 标签，程序会怎样？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 9 章 hardware_interface.h —— 全包的地图](#第-9-章-hardware_interfaceh--全包的地图) ｜ ➡️ [下一章：第 11 章 hardware_interface.cpp —— init / read / write 三件套](#第-11-章-hardware_interfacecpp--init--read--write-三件套)

---

## 第 11 章 hardware_interface.cpp —— init / read / write 三件套

```text
📄 涉及文件  src/hardware_interface/hardware_interface.cpp（253 行）
🎚️ 难度  ★★★★☆      🧩 前置  第 8、9、10 章
🎯 读完你能  讲清 read/write 的顺序，以及为什么要 propagate 两次
```

三个核心函数 + 两个辅助：
- `init()` —— 启动时跑一次
- `read()` —— 每 1ms 跑一次（读）
- `write()` —— 每 1ms 跑一次（写）
- `publishActuatorState()` —— 100Hz 发布调试信息
- `enableImuTrigger()` —— service 回调

### 11.1 init()：把所有东西装起来

```cpp
bool RmRobotHW::init(ros::NodeHandle& root_nh, ros::NodeHandle& robot_hw_nh)
{
  XmlRpc::XmlRpcValue xml_rpc_value;      // 复用的临时变量

  // ① 系数
  if (!robot_hw_nh.getParam("actuator_coefficient", xml_rpc_value))
    ROS_WARN("No actuator coefficient specified");
  else if (!parseActCoeffs(xml_rpc_value))
    return false;

  // ② 电机
  if (!robot_hw_nh.getParam("actuators", xml_rpc_value))
    ROS_WARN("No actuator specified");
  else if (!parseActData(xml_rpc_value, robot_hw_nh))
    return false;

  // ③ IMU
  if (!robot_hw_nh.getParam("imus", xml_rpc_value))
    ROS_WARN("No imu specified");
  else if (!parseImuData(xml_rpc_value, robot_hw_nh))
    return false;

  // ④ TOF
  if (!robot_hw_nh.getParam("tof_radars", xml_rpc_value))
    ROS_WARN("No tof_radars specified");
  else if (!parseTofData(xml_rpc_value, robot_hw_nh))
    return false;

  // ⑤ GPIO
  if (!robot_hw_nh.getParam("gpios", xml_rpc_value))
    ROS_WARN("No gpio specified");
  else if (!parseGpioData(xml_rpc_value, robot_hw_nh))
    return false;

  // ⑥ CAN 总线（必须在 ②③④ 之后！）
  if (!robot_hw_nh.getParam("bus", xml_rpc_value))
    ROS_WARN("No bus specified");
  else if (xml_rpc_value.getType() == XmlRpc::XmlRpcValue::TypeArray)
  {
    ROS_ASSERT(xml_rpc_value[0].getType() == XmlRpc::XmlRpcValue::TypeString);
    for (int i = 0; i < xml_rpc_value.size(); ++i)
    {
      std::string bus_name = xml_rpc_value[i];
      if (bus_name.find("can") != std::string::npos)
        can_buses_.push_back(new CanBus(bus_name,
                                        CanDataPtr{ .type2act_coeffs_ = &type2act_coeffs_,
                                                    .id2act_data_    = &bus_id2act_data_[bus_name],
                                                    .id2imu_data_    = &bus_id2imu_data_[bus_name],
                                                    .id2tof_data_    = &bus_id2tof_data_[bus_name] },
                                        thread_priority_));
      else
        ROS_ERROR_STREAM("Unknown bus: " << bus_name);
    }
  }

  // ⑦ URDF
  if (!loadUrdf(root_nh))
  {
    ROS_ERROR("Error occurred while setting up urdf");
    return false;
  }
  // ⑧ 传动
  if (!setupTransmission(root_nh))
  {
    ROS_ERROR("Error occurred while setting up transmission");
    return false;
  }
  // ⑨ 关节限幅
  if (!setupJointLimit(root_nh))
  {
    ROS_ERROR("Error occurred while setting up joint limit");
    return false;
  }

  // ⑩ 注册剩下三个接口
  registerInterface(&robot_state_interface_);
  registerInterface(&gpio_state_interface_);
  registerInterface(&gpio_command_interface_);

  // ⑪ 发布器
  actuator_state_pub_.reset(
      new realtime_tools::RealtimePublisher<rm_msgs::ActuatorState>(root_nh, "/actuator_states", 100));

  // ⑫ service
  service_server_ = robot_hw_nh.advertiseService("imu_trigger", &RmRobotHW::enableImuTrigger, this);
  return true;
}
```

#### ①~⑤ 那个"if / else if"模式的精妙之处

```cpp
if (!getParam("actuators", v))          // 参数不存在
  ROS_WARN("No actuator specified");    //   → 只是警告（允许没有电机）
else if (!parseActData(v, nh))          // 参数存在但解析失败
  return false;                         //   → 致命错误（配置写错了）
```

**两层判断的含义**：
- **没配** → 警告，继续（也许这是个只有 IMU 的测试机器人）
- **配了但错** → 失败退出（用户明确想配，配错了必须拦住）

这是"**可选功能**"的标准写法。

#### ⑥ 顺序为什么不能变（最重要的一点）

```text
parseActData  →  填充 bus_id2act_data_["can0"]
                        │
                        ▼
                取地址 &bus_id2act_data_["can0"]
                        │
                        ▼
                 交给 CanBus 保存
                        │
                        ▼
        CanBus 以后通过这个地址读写电机数据
```

如果**先创建 CanBus 再 parse 电机**，会怎样？

```cpp
&bus_id2act_data_["can0"]     // 此时 map 是空的，但 operator[] 会插入一个空 map
                               // 地址是对的（结点稳定）
parseActData 之后              // 往里插元素 —— 地址不变！
```

**其实也能工作**（因为结点地址稳定），但逻辑上很别扭，而且如果没有 `can0` 这个 key，
`operator[]` 会先插一个空的——这依赖了 `unordered_map` 的结点稳定性，太隐晦。
**按"先数据后通信"的顺序写，符合直觉，也更安全。**

#### ⑥ `CanDataPtr{...}` 又是指定初始化器

```cpp
CanDataPtr{ .type2act_coeffs_ = &type2act_coeffs_,
            .id2act_data_    = &bus_id2act_data_[bus_name], ... }
```

这是一个**临时对象**（prvalue），直接作为 `CanBus` 构造函数的参数。
`CanBus` 的构造函数会把它**拷贝**到自己的成员 `data_ptr_` 里（`CanDataPtr` 只有 4 个指针，拷贝很便宜）。

#### ⑥ `bus_name.find("can")` 的检查

```cpp
if (bus_name.find("can") != std::string::npos)
  ... 创建 CanBus ...
else
  ROS_ERROR_STREAM("Unknown bus: " << bus_name);
```

只接受名字里含 `can` 的总线。为什么要这个检查？
因为将来可能加别的总线类型（串口、以太网），用这个检查过滤掉不认识的名字。
（目前其他类型都没实现，所以写别的名字会报错但不创建。）

#### ⑧⑨ 为什么 transmission 要在 joint_limit 之前

```cpp
setupTransmission(root_nh);    // 先建立 transmission
setupJointLimit(root_nh);      // 再用 effort_joint_handles_
```

因为 `setupJointLimit` 要遍历 `effort_joint_handles_`，而那个 vector 是在
`setupTransmission` 的最后才填充的（从 `EffortJointInterface` 取句柄）。

**依赖关系**：

```text
URDF → 解析 <transmission> → 创建 Interface（含 EffortJointInterface）
                                     │
                                     ▼
                            收集 joint 句柄
                                     │
                                     ▼
                            用句柄 + 限位参数 → 建限位句柄
```

#### ⑩ 为什么这三个接口在这里注册，其他的在 parse 里

| 接口 | 在哪注册 | 原因 |
| --- | --- | --- |
| `act_state_interface_` | `parseActData` 里 | 数据依赖（句柄是那里建的） |
| `act_extra_interface_` | `parseActData` 里 | 同上 |
| `effort_act_interface_` | `parseActData` 里 | 同上 |
| `imu_sensor_interface_` | `parseImuData` 里 | 同上 |
| `tof_radar_interface_` | `parseTofData` 里 | 同上 |
| `robot_state_interface_` | `init` 里 | **没有数据依赖**（空接口） |
| `gpio_state/command_interface_` | `init` 里 | 半依赖（句柄在 parse 里建，但接口是空的） |
| `EffortJointInterface` 等 | `TransmissionInterfaceLoader` 里 | 由 loader 代劳 |

#### ⑪ `RealtimePublisher`

```cpp
actuator_state_pub_.reset(
    new realtime_tools::RealtimePublisher<rm_msgs::ActuatorState>(root_nh, "/actuator_states", 100));
```

**为什么不能用普通的 `ros::Publisher`？**

普通 `publish()` 内部会加锁、可能做内存分配、可能阻塞——这些在 1kHz 实时循环里是**致命的**
（一次阻塞可能让循环超时 10ms，机器人就会抖）。

`RealtimePublisher` 的做法是 **"双缓冲 + 非阻塞锁"**：

```text
控制线程                                      发布线程
────────                                      ────────
trylock() 成功？                               lock()
  → 把消息写进 msg_                             → 拷贝 msg_ 出去
  → unlockAndPublish()  ← 只做"通知"，不等    → 真正 publish（可能阻塞，但不在控制线程）
trylock() 失败？（发布线程正忙）
  → 跳过这次发布（丢一帧）← 保证控制线程永不阻塞
```

这就是"**实时优先**"的取舍：宁可丢消息，也不阻塞控制循环。

`100` 是发布队列长度。

#### ⑫ `advertiseService("imu_trigger", &RmRobotHW::enableImuTrigger, this)`

```cpp
service_server_ = robot_hw_nh.advertiseService("imu_trigger", &RmRobotHW::enableImuTrigger, this);
```

- 服务名 `imu_trigger`（相对 `robot_hw_nh` = `/rm_hw/`，所以全名是 `/rm_hw/imu_trigger`）
- 回调是成员函数 `enableImuTrigger`，绑定了 `this`

**为什么传成员函数指针 + this？** 因为 ROS 内部会帮你把它 bind 成普通函数对象。
（如果回调是私有成员函数，得在类声明里用 `friend` 或者像这里一样在类内部调用——这里是内部调用，OK。）

### 11.2 read()：每拍读硬件

```cpp
void RmRobotHW::read(const ros::Time& time, const ros::Duration& period)
{
  // ① 每路 CAN 都读一遍
  for (auto bus : can_buses_)
    bus->read(time);

  // ② 检查每个电机是否"挂了"
  for (auto& id2act_datas : bus_id2act_data_)
    for (auto& act_data : id2act_datas.second)
    {
      try
      {  // Duration will be out of dual 32-bit range while motor failure
        act_data.second.halted = (time - act_data.second.stamp).toSec() > 0.1 || act_data.second.temp > 99;
      }
      catch (std::runtime_error& ex)
      {
      }

      if (act_data.second.halted)
      {
        act_data.second.seq = 0;
        act_data.second.vel = 0;
        act_data.second.effort = 0;
        act_data.second.calibrated = false;  // set the actuator no calibrated
      }
    }

  // ③ 执行器 → 关节
  if (is_actuator_specified_)
    act_to_jnt_state_->propagate();

  // ④ 把所有关节指令清零
  for (auto effort_joint_handle : effort_joint_handles_)
    effort_joint_handle.setCommand(0.);

  // ⑤ GPIO 读
  gpio_manager_.readGpio();
}
```

#### ② `halted` 的判定条件

```cpp
halted = (time - stamp).toSec() > 0.1 || temp > 99;
        └──────┬──────────────┘         └───┬───┘
          超过 100ms 没收到数据              温度超过 99°C
```

**两个安全阈值**：
1. **超过 0.1 秒没收到反馈** → 认为通信断了。为什么是 0.1 秒？因为正常 1kHz 上报，
   0.1 秒等于丢了 100 帧，肯定是出问题了。再多等就危险了（电机还在按最后指令出力）。
2. **温度超过 99°C** → 电机过热保护。大疆电机的内部过温报警线通常就在 100°C 附近（不同型号略有差异），99 是「差一点就报警」的保守值。

**注意 `||`**：任一条件满足就 halted。

#### `halted` 之后做什么

```cpp
if (halted)
{
  seq = 0;            // 重置帧计数（下次收到的第一帧会重新初始化多圈）
  vel = 0;            // 速度清零（避免控制器拿到过期的速度）
  effort = 0;         // 力矩清零
  calibrated = false; // 标定失效（重新上线要重新标定）
}
```

**注意 `pos` 没有清零**——保留最后的位置。这是合理的：位置是绝对量，清零反而会让控制器以为位置突变了。

**`seq = 0` 的深意**：`read()` 里的多圈逻辑是 `if (seq != 0)` 才做跨圈检测。
电机断连再重连时，位置可能已经变了，如果拿"断连前的位置"和"重连后的位置"比较跨圈，会算错。
`seq = 0` 让下一次收到的帧跳过跨圈检测（重新建立基准）。

#### ③ `act_to_jnt_state_->propagate()`

**这一行是整个"读方向"的枢纽**。它内部遍历所有 transmission，对每个做：

```text
执行器位置/速度/力矩  →  关节位置/速度/力矩
```

以 `SimpleTransmission` 为例（减速比 `N`，偏移 `offset`）：

```text
joint_pos = actuator_pos / N + offset
joint_vel = actuator_vel / N
joint_eff = actuator_eff * N
```

**为什么力矩是乘、位置是除？** 因为**能量守恒**：

```text
功率 = 力矩 × 角速度
执行器端:  τ_a × ω_a
关节端:    τ_j × ω_j
ω_j = ω_a / N
功率相等:  τ_a × ω_a = τ_j × (ω_a / N)  →  τ_j = τ_a × N
```

减速比越大，关节越"有劲"但越慢。

#### ④ 为什么每拍要把指令清零？

```cpp
for (auto effort_joint_handle : effort_joint_handles_)
  effort_joint_handle.setCommand(0.);
```

头文件的注释解释了：

> *Set all cmd to zero to avoid crazy soft limit oscillation when not controller loaded
> (all controllers update after read())*

翻译：**"没有控制器在跑的时候，把所有指令清零，避免软限位疯狂振荡"。**

**为什么需要？** 考虑这个场景：

```text
1. 上一拍：某个控制器给 joint1 发了 5 N·m
2. 这一拍：控制器被卸载了（或者还没启动）
3. read() 被调用 → 关节状态更新
4. controller_manager_->update() → 没有控制器，什么都不做
5. write() 被调用 → 用"上一拍的 5 N·m"去驱动电机 → 机器人继续动！
```

如果那个 5 N·m 是软限位算出来的（弹簧力），而位置又恰好在线界上，
就会形成"推过去 → 限位减少力矩 → 弹回来 → 又推"的振荡。

**清零之后**：没有控制器写指令 = 指令保持 0 = 电机不出力 = 安全。

**注意这个"清零在 read 里，不在 write 里"**。因为顺序是 `read → controllers → write`：
- `read` 里清零 → 控制器 `update` 时写入新值 → `write` 时用的是**控制器刚写的值**
- 如果放在 `write` 里清零，就把控制器的成果抹掉了

#### ⑤ `gpio_manager_.readGpio()`

遍历所有 INPUT 方向的 GPIO，读 `/sys/class/gpio/gpioN/value` 文件（第 12 章）。

### 11.3 write()：每拍写硬件

```cpp
void RmRobotHW::write(const ros::Time& time, const ros::Duration& period)
{
  if (is_actuator_specified_)
  {
    // ① 关节 → 执行器（先算一次）
    jnt_to_act_effort_->propagate();

    // ② 保存"原始愿望"
    for (auto& id2act_datas : bus_id2act_data_)
      for (auto& act_data : id2act_datas.second)
        act_data.second.cmd_effort = act_data.second.exe_effort;

    // ③ 限幅
    effort_jnt_saturation_interface_.enforceLimits(period);
    effort_jnt_soft_limits_interface_.enforceLimits(period);

    // ④ 再算一次（这次带限幅后的值）
    jnt_to_act_effort_->propagate();

    // ⑤ 标定中的关节恢复原始指令（绕过限幅）
    for (auto& id2act_datas : bus_id2act_data_)
      for (auto& act_data : id2act_datas.second)
        if (act_data.second.need_calibration && !act_data.second.calibrated)
          act_data.second.exe_effort = act_data.second.cmd_effort;
  }

  // ⑥ 发送
  for (auto& bus : can_buses_)
    bus->write();

  // ⑦ GPIO 写
  gpio_manager_.writeGpio();

  // ⑧ 发布状态
  publishActuatorState(time);
}
```

#### 为什么要算两遍 transmission？（本函数最难懂的地方）

```text
第 1 次 propagate()：
    joint_handle 里的指令（控制器写的）
        ↓  transmission（力矩 = 关节力矩 / 减速比）
    ActData.exe_effort（每个电机的力矩）

第 ② 步：把 exe_effort 存进 cmd_effort（留个底）

第 ③ 步：enforceLimits()  ← 注意！它改的是 joint_handle 里的指令
        ↓
第 2 次 propagate()：
    joint_handle 里被限幅后的指令
        ↓  transmission
    ActData.exe_effort（新的、被限幅的值）
```

**关键**：`joint_limits_interface` 操作的是 **JointHandle**（关节层），
而 `transmission` 的换算是 `关节 → 执行器`。所以必须：

```text
transmission → 限幅（改关节值）→ transmission
```

**如果只算一次会怎样？**

```cpp
jnt_to_act_effort_->propagate();          // 电机拿到未限幅的力矩
effort_jnt_saturation_interface_.enforceLimits(period);   // 但限幅改的是关节值
// 电机里的值没变！
```

→ **限幅失效，电机可能烧毁**。所以必须再 propagate 一次。

#### 第 ⑤ 步：标定为什么要绕过限幅

```cpp
if (act_data.second.need_calibration && !act_data.second.calibrated)
  act_data.second.exe_effort = act_data.second.cmd_effort;
```

**标定（calibration）** 是"让电机撞到机械限位，把当前位置记成零点"的过程。
标定需要**恒定的、比较大的力**去顶住限位。

如果让限幅介入（软限位会在接近限位时减小力矩），那就永远顶不到位 → 标定失败。

所以对"需要标定但还没标定完成"的电机，**直接用它原始指令，不做限幅**。

**`act_data.second` 这层层层嵌套好烦？** 可以简化：

```cpp
for (auto& bus_pair : bus_id2act_data_)
  for (auto& id_pair : bus_pair.second)
  {
    ActData& act = id_pair.second;   // ← 起个短名字
    ...
  }
```

作者用了 `id2act_datas` / `act_data` 这种命名，读起来要绕一下。

#### ⑥ `bus->write()` 里发生了什么

回到第 8 章：遍历所有电机，按类型打包成 CAN 帧发出去。
**这一行是唯一和硬件真正交互的地方**（`read` 那行同理）。

### 11.4 publishActuatorState()：调试的窗口

```cpp
void RmRobotHW::publishActuatorState(const ros::Time& time)
{
  if (!is_actuator_specified_)
    return;

  // ① 限频 100Hz
  if (last_publish_time_ + ros::Duration(1.0 / 100.0) < time)
  {
    // ② 非阻塞尝试加锁
    if (actuator_state_pub_->trylock())
    {
      rm_msgs::ActuatorState actuator_state;      // ③ 临时消息对象
      for (const auto& id2act_datas : bus_id2act_data_)
        for (const auto& act_data : id2act_datas.second)
        {
          // ④ 每个字段都 push_back 一次（并行数组）
          actuator_state.stamp.push_back(act_data.second.stamp);
          actuator_state.name.push_back(act_data.second.name);
          actuator_state.type.push_back(act_data.second.type);
          actuator_state.bus.push_back(id2act_datas.first);
          actuator_state.id.push_back(act_data.first);
          actuator_state.halted.push_back(act_data.second.halted);
          actuator_state.need_calibration.push_back(act_data.second.need_calibration);
          actuator_state.calibrated.push_back(act_data.second.calibrated);
          actuator_state.calibration_reading.push_back(act_data.second.calibration_reading);
          actuator_state.position_raw.push_back(act_data.second.q_raw);
          actuator_state.velocity_raw.push_back(act_data.second.qd_raw);
          actuator_state.temperature.push_back(act_data.second.temp);
          actuator_state.circle.push_back(act_data.second.q_circle);
          actuator_state.last_position_raw.push_back(act_data.second.q_last);
          actuator_state.frequency.push_back(act_data.second.frequency);
          actuator_state.position.push_back(act_data.second.pos);
          actuator_state.velocity.push_back(act_data.second.vel);
          actuator_state.effort.push_back(act_data.second.effort);
          actuator_state.commanded_effort.push_back(act_data.second.cmd_effort);
          actuator_state.executed_effort.push_back(act_data.second.exe_effort);
          actuator_state.offset.push_back(act_data.second.offset);
        }
      actuator_state_pub_->msg_ = actuator_state;      // ⑤ 写进缓冲区
      actuator_state_pub_->unlockAndPublish();         // ⑥ 解锁 + 发布
      last_publish_time_ = time;
    }
  }
}
```

#### ① 限频

```cpp
if (last_publish_time_ + ros::Duration(1.0 / 100.0) < time)
```

`1.0/100.0 = 0.01` 秒 → 100Hz。虽然循环是 1kHz，但不需要每秒发 1000 条消息
（那样会占满网络和 CPU）。100Hz 对调试足够了。

#### ②③ 为什么用一个临时 `actuator_state` 而不是直接写 `msg_`

```cpp
rm_msgs::ActuatorState actuator_state;         // 在栈上构造
... push_back ...                               // 慢慢填（这一步可能耗时）
actuator_state_pub_->msg_ = actuator_state;    // 一次性赋值
actuator_state_pub_->unlockAndPublish();
```

如果直接往 `msg_` 里 push，那 `msg_` 在填充过程中处于"半成品"状态，
万一发布线程此时读走，就发出去了一个字段数量不匹配的消息。

用临时对象**先填好再整体赋值**，保证 `msg_` 始终是完整的。

> `msg_` 是 `RealtimePublisher` 的公开成员（`RealtimePublisher<M>::msg_`），
> 它是个"缓冲区"，发布线程会拷贝它。

#### ④ 并行数组（SoA 风格）

`rm_msgs::ActuatorState` 的定义长这样（简化）：

```text
std::string[] name
double[]     position
double[]     velocity
...
```

**不是** `Actuator[]{name, position, ...}` 这种"结构体数组"，而是**字段数组**。
所以你看到的 `push_back` 有 20 多次，**每次的顺序必须严格一致**（第 i 个 name 对应第 i 个 position）。

⚠️ **这种设计的坑**：如果中间漏了一个 `push_back`，所有后续字段就错位了，
`position[3]` 会变成第 3 个电机的 `velocity`。**调试时数据看起来"全乱"，其实只是漏了一行**。

#### 这个 topic 有什么用

```bash
rostopic echo /actuator_states
```

能看到每个电机的：
- 原始值（`position_raw`, `velocity_raw`, `temperature`）
- 换算值（`position`, `velocity`, `effort`）
- 指令（`commanded_effort`, `executed_effort`）
- 状态（`halted`, `calibrated`, `frequency`）

**这是排查"机器人不动"的第一现场**。
比如看到 `halted: true`，就知道是通信断了或温度过高；
看到 `frequency: 0`，就知道没收到数据。

### 11.5 enableImuTrigger()：发一帧给 IMU

```cpp
bool RmRobotHW::enableImuTrigger(rm_msgs::EnableImuTrigger::Request& req,
                                 rm_msgs::EnableImuTrigger::Response& res)
{
  // ① 遍历所有 bus 上所有 IMU，找名字匹配的
  for (const auto& it_1 : bus_id2imu_data_)
  {
    for (const auto& it_2 : it_1.second)
    {
      if (it_2.second.imu_name == req.imu_name)
      {
        can_frame frame{};
        frame.can_id = (canid_t)(it_2.first + 2);   // ② 触发帧 ID = IMU id + 2
        frame.can_dlc = 1;
        frame.data[0] = req.enable_trigger;          // ③ 0 或 1
        for (auto& bus : can_buses_)
        {
          if (bus->bus_name_ == it_1.first)          // ④ 找对应的 CanBus
          {
            bus->write(&frame);
            res.is_success = true;
            return true;
          }
        }
      }
    }
  }
  res.is_success = false;
  return false;
}
```

#### ② 为什么是 `id + 2`

回顾第 8 章的 ID 分配：

```text
0x300: 陀螺仪（读）
0x301: 加速度 + 触发信号（读）
0x302: 触发使能指令（写）   ← id + 2
```

#### 这里有个**线程安全隐患**（重要！）

```cpp
bus->write(&frame);     // ← 在 service 回调线程里调用！
```

`bus->write(&frame)` 最终调用 `socket_can_.write()`，而 `CanBus::write()`（无参版本）
在**控制循环线程**里每秒调用 1000 次，**两个线程同时在写同一个 socket**。

对 `write()` 系统调用本身，多线程同时调用是**安全的**（内核保证原子性）。
但如果两者恰好同时发生，帧的顺序可能乱——对这个场景（低频的触发指令）没影响。

**更严重的是**：如果以后有人在 `CanBus::write()` 里加了共享状态（比如计数器），
这里就会出问题。**这就是为什么"共享状态要加锁"是个永恒的话题**。

#### `for` 循环里 `return true` 的写法

```cpp
for (...) { for (...) { if (...) { for (...) { if (...) { ...; return true; } } } } }
res.is_success = false;
return false;
```

**如果找到了就立刻返回**；如果所有循环都跑完还没找到，才执行最后的 `return false`。
这是"在嵌套循环里跳出"的常见写法（对三层以上循环，用 goto 或标志变量反而更清楚）。

### 11.6 三件套的完整调用关系图

```mermaid
flowchart TB
    subgraph RD["read 每 1ms"]
        direction LR
        R1["bus->read 解码"] --> R2["判 halted"] --> R3["propagate 执行器 → 关节"] --> R4["关节指令清零"] --> R5["读 GPIO"]
    end
    subgraph UP["控制器"]
        direction LR
        U1["controller_manager->update<br/>读状态、写指令"]
    end
    subgraph WR["write 每 1ms"]
        direction LR
        W1["propagate 第 1 次"] --> W2["存 cmd_effort"] --> W3["enforceLimits"] --> W4["propagate 第 2 次"] --> W5["标定关节绕过限幅"] --> W6["bus->write 发送"] --> W7["写 GPIO + 发布状态"]
    end
    RD --> UP --> WR
    WR -.->|"下一拍"| RD
```

#### 📝 本章小结（第 11 章）

| 函数 | 频率 | 关键点 |
| --- | --- | --- |
| `init` | 1 次 | 顺序：数据 → 通信 → URDF → 传动 → 限位；CAN 必须在电机数据之后 |
| `read` | 1kHz | halted 判定（0.1s / 99°C）；propagate 换算；指令清零 |
| `write` | 1kHz | **两次 propagate**（限幅前后）；标定绕过限幅 |
| `publishActuatorState` | 100Hz | 临时对象填完再赋值；并行数组顺序不能错 |
| `enableImuTrigger` | 按需 | 发 id+2 的帧 |

#### 🧠 自测题（第 11 章）

1. 为什么 `write()` 要调用两次 `jnt_to_act_effort_->propagate()`？只调一次会怎样？
2. `read()` 里把关节指令清零，如果放到 `write()` 里会怎样？
3. `halted` 时为什么把 `seq` 清零而不是保留？
4. `/actuator_states` 里 `commanded_effort` 和 `executed_effort` 什么时候不一样？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 10 章 parse.cpp —— 把 YAML 变成对象](#第-10-章-parsecpp--把-yaml-变成对象) ｜ ➡️ [下一章：第 12 章 gpio_manager.h / .cpp —— 用文件操作控制引脚](#第-12-章-gpio_managerh--cpp--用文件操作控制引脚)

---

## 第 12 章 gpio_manager.h / .cpp —— 用文件操作控制引脚

```text
📄 涉及文件  include/rm_hw/hardware_interface/gpio_manager.h（30 行）+ src/hardware_interface/gpio_manager.cpp（100 行）
🎚️ 难度  ★★☆☆☆      🧩 前置  第 9 章
🎯 读完你能  用 sysfs 读写任意 GPIO 引脚
```

这是一个**独立小模块**，和电机/CAN 完全无关。看懂它只需要一个概念：**Linux 把硬件当文件**。

### 12.1 核心思想：sysfs

> 🔗 [sysfs（维基百科）](https://en.wikipedia.org/wiki/Sysfs) ｜ [open(2) 手册](https://man7.org/linux/man-pages/man2/open.2.html)

Linux 有一句名言：**"一切皆文件"**。GPIO 引脚也不例外：

```text
/sys/class/gpio/
├── export              ← 往这里写引脚号，就能"导出"这个引脚
├── unexport            ← 往这里写引脚号，取消导出
├── gpio245/
│   ├── direction       ← 读/写方向："in" 或 "out"
│   ├── value           ← 读/写电平：0 或 1
│   └── edge            ← 中断触发方式（本包没用）
└── gpio246/...
```

所以控制一个 LED 就是：

```bash
echo 245 > /sys/class/gpio/export        # 导出 245 号引脚
echo out > /sys/class/gpio/gpio245/direction   # 设为输出
echo 1   > /sys/class/gpio/gpio245/value       # 点亮
```

**C++ 里就是 `open()` / `write()` / `close()`**——没有任何"GPIO 库"。

### 12.2 头文件

```cpp
#pragma once

#include <XmlRpcValue.h>
#include <fcntl.h>     // open() 的标志位：O_WRONLY / O_RDONLY / O_CREAT ...
#include <map>
#include <poll.h>      // poll()，本文件没用上
#include <ros/ros.h>
#include <string>
#include <rm_common/hardware_interface/gpio_interface.h>

namespace rm_hw
{
class GpioManager
{
public:
  explicit GpioManager();      // explicit：禁止隐式转换
  ~GpioManager();

  void setGpioDirection(rm_control::GpioData gpioData);   // 设置方向（启动一次）
  void readGpio();                                        // 读所有输入（每拍）
  void writeGpio();                                       // 写所有输出（每拍）

  std::vector<rm_control::GpioData> gpio_state_values;    // 所有 GPIO（含输入）
  std::vector<rm_control::GpioData> gpio_command_values;  // 只有输出
};
}  // namespace rm_hw
```

**注意**：两个 vector 是 **public** 的，因为 `parseGpioData` 要直接 `push_back`。
这是"数据类"的常见做法（简单粗暴，但破坏了封装）。

**`explicit GpioManager();`** —— 无参构造函数加 `explicit` 其实没意义（无参不涉及隐式转换），
可能是抄模板时留下的。

### 12.3 setGpioDirection：设置方向

```cpp
void GpioManager::setGpioDirection(rm_control::GpioData gpioData)
{
  // ① 拼出文件路径
  std::string file = "/sys/class/gpio/gpio" + std::to_string(gpioData.pin) + "/direction";

  int fd;
  fd = open(file.data(), O_WRONLY);      // ② 以只写方式打开
  if (fd == -1)
  {
    ROS_ERROR("[gpio]Unable to open %s", file.data());
  }
  else
  {
    if (gpioData.type == rm_control::OUTPUT)
    {
      if (write(fd, "out", 3) != 3)      // ③ 写 3 个字节（含 '\0'）
        ROS_ERROR("[gpio]Failed to set direction of gpio%d", gpioData.pin);
    }
    else
    {
      if (write(fd, "in", 2) != 2)
        ROS_ERROR("[gpio]Failed to set direction of gpio%d", gpioData.pin);
    }
  }
  close(fd);                             // ④ 关掉
}
```

#### ① `std::to_string(pin)`

把 int 转成 string。C++11 的函数，比 `sprintf(buf, "%d", pin)` 安全得多。

#### ② `open(path, O_WRONLY)`

- `O_WRONLY`：只写模式
- 其他常用：`O_RDONLY`（只读）、`O_RDWR`（读写）、`O_APPEND`（追加）、`O_CREAT`（不存在就创建）
- 返回**文件描述符**（非负整数），失败返回 -1

`file.data()` / `file.c_str()`：都返回 C 风格字符串（`const char*`）。
C++11 起 `data()` 也能保证以 `'\0'` 结尾，所以两个等价。

#### ③ `write(fd, "out", 3)` 为什么是 3

字符串 `"out"` 在内存里是 `'o' 'u' 't' '\0'` —— **4 个字节**。
但这里只写 3 个字节，**故意不写 `'\0'`**。

因为 sysfs 的驱动不想要 `'\0'`（它不是"C 字符串"，是"文本内容"）。
对比读方向：`write(fd, "in", 2)` 也是同理。

> 有些资料说写 `"out\n"` 也行。sysfs 比较宽容，两种都能工作。
> 但写 3 个字节（不带 `\0`）是最稳的。

#### 一个重要的**隐含前提**

代码里**没有做 export**！也就是说，`/sys/class/gpio/gpio245/` 这个目录必须**已经存在**。

谁创建的？可能是：
- 设备树（device tree）在启动时自动 export
- 另一个启动脚本
- 手动 `echo 245 > /sys/class/gpio/export`

如果目录不存在，`open()` 会失败，然后打印 `[gpio]Unable to open ...`。
**这是现场调试 GPIO 时最常见的第一个坑。**

### 12.4 readGpio：读输入

```cpp
void GpioManager::readGpio()
{
  for (auto iter = gpio_state_values.begin(); iter != gpio_state_values.end(); iter++)
  {
    if (iter->type == rm_control::INPUT)      // ① 只读输入方向
    {
      std::string file = "/sys/class/gpio/gpio" + std::to_string(iter->pin) + "/value";
      FILE* fp = fopen(file.c_str(), "r");    // ② 用 C 风格文件 API
      if (fp == NULL)
      {
        ROS_ERROR("[gpio]Unable to read /sys/class/gpio/gpio%d/value", iter->pin);
      }
      else
      {
        char state = fgetc(fp);               // ③ 读一个字符
        bool value = (state == 0x31);         // ④ '1' 的 ASCII 码是 0x31
        *iter->value = value;                 // ⑤ 写回句柄指向的 bool
        fclose(fp);
      }
    }
  }
}
```

#### ② 为什么这里用 `fopen` 而不是 `open`

作者混用了两套 API：
- `open`/`write`/`close`（POSIX 系统调用，返回 **fd**）
- `fopen`/`fgetc`/`fclose`（C 标准库，返回 **FILE\***）

两套都能用。`fopen` 的好处是有缓冲、`fgetc` 方便；坏处是多一层间接。
**风格不统一是不好的**，但功能上没问题。

#### ④ `state == 0x31`

`0x31` 是字符 `'1'` 的 ASCII 码。也可以写成 `state == '1'`，更可读。
如果读到 `'0'`（0x30），`value` 就是 false。

#### ⑤ `*iter->value = value;` 这行是"数据出口"

```text
iter->value 是 bool* （指向堆上的一个 bool）
*iter->value = true/false    ← 修改那个 bool
                │
                ▼
句柄（GpioStateHandle）里存的也是这个 bool* 
                │
                ▼
控制器 getValue() 读到的就是这个 bool
```

**这就是"零拷贝"的又一次体现**：GPIO 读到的值直接写进共享的 bool，
控制器那边立刻可见。

#### ⚠️ 性能问题

`readGpio()` 在 1kHz 循环里被调用，每次都要：
1. 拼字符串（`std::string` 构造 + `to_string`，**堆分配**）
2. `fopen` —— 打开文件（**系统调用**，微秒级）
3. `fgetc`、`fclose` —— 又一个系统调用

**每个输入 GPIO 每毫秒两次系统调用**。对实时控制来说这是相当大的开销
（1ms 的预算里，一次 `open` 可能就要几十微秒）。

**更好的做法**：
- 用 `select()`/`poll()` 监听 `edge` 文件（中断驱动），而不是轮询
- 或者把 fd 缓存起来，只 `pread()` 不改路径
- 或者干脆降低 GPIO 的读取频率（比如每 10ms 读一次）

> 本包没做优化，因为通常只有 2~4 个 GPIO，1kHz 还能扛。
> 但这体现了一个重要认识：**实时循环里任何系统调用都要小心**。

### 12.5 writeGpio：写输出

```cpp
void GpioManager::writeGpio()
{
  char buffer[1] = { '1' };
  for (auto iter : gpio_command_values)         // ① 注意：按值遍历，拷贝！
  {
    std::string file = "/sys/class/gpio/gpio" + std::to_string(iter.pin) + "/value";
    int fd = open(file.c_str(), O_WRONLY);
    if (fd == -1)
    {
      ROS_ERROR("[gpio]Unable to write /sys/class/gpio/gpio%i/value", iter.pin);
    }
    else
    {
      lseek(fd, 0, SEEK_SET);                   // ② 定位到文件开头
      if (*iter.value)                          // ③ 读共享 bool
      {
        buffer[0] = '1';
        int ref = write(fd, buffer, 1);
        if (ref == -1)
          ROS_ERROR("[GPIO]Failed to write to gpio%d.", iter.pin);
      }
      else
      {
        buffer[0] = '0';
        int ref = write(fd, buffer, 1);
        if (ref == -1)
          ROS_ERROR("[GPIO]Failed to write to gpio%d.", iter.pin);
      }
    }
    close(fd);
  }
}
```

#### ① `for (auto iter : ...)` 而不是 `auto&`

按值拷贝每个 `GpioData`。这里其实**应该用 `auto&`**（避免拷贝），但功能上没问题。
`GpioData` 很小（string + enum + int + 指针），开销可忽略。

#### ② `lseek(fd, 0, SEEK_SET)` 其实没用

因为文件是**每次都重新 `open`** 的，偏移量本来就是 0。这行是多余的（可能是防御性代码）。

#### ③ `*iter.value` —— 读控制器写的值

```text
控制器 setCommand(true)
       │
       ▼
修改 bool（gpio_command_values.back().value 指向的那个）
       │
       ▼
writeGpio 读 *iter.value → true → 写 '1' 到文件
```

#### 一个数据流上的小问题

回顾第 10 章的 `parseGpioData`：

```cpp
gpio_data.value = new bool(false);
gpio_manager_.setGpioDirection(gpio_data);
gpio_manager_.gpio_state_values.push_back(gpio_data);      // 拷贝 1

if (gpio_data.type == rm_control::OUTPUT)
{
  gpio_manager_.gpio_command_values.push_back(gpio_data);   // 拷贝 2
  ...
}
```

**两个拷贝的 `value` 指针指向同一个 `bool`**。所以：

- `readGpio` 只处理 INPUT，不碰 OUTPUT 的 bool
- `writeGpio` 只处理 OUTPUT，读那个 bool 并写硬件
- 控制器的 `GpioCommandHandle` 也指向这个 bool，`setCommand` 改的就是它

**逻辑正确**，但如果有人在 `readGpio` 里给 OUTPUT 也读一下，就会互相覆盖。
这个"两个 vector 共享一个 bool"的设计是**隐式约定**，没有文档说明。

### 12.6 完整流程

```mermaid
flowchart LR
    subgraph IN["输入方向 INPUT（读）"]
        direction TB
        G1["GPIO 引脚 245"] -->|"sysfs 文件"| G2["readGpio<br/>fopen + fgetc"] --> G3[("堆上的 bool")] -->|"句柄持有指针"| G4["GpioStateInterface"]
    end
    subgraph OUT["输出方向 OUTPUT（写）"]
        direction TB
        C1["控制器 setCommand true"] -->|"写同一个 bool"| C2["writeGpio<br/>open + write 字符 1"] --> C3["GPIO 引脚 246"]
    end
```

#### 📝 本章小结（第 12 章）

| 操作 | 路径 | API |
| --- | --- | --- |
| 设方向 | `/sys/class/gpio/gpioN/direction` | `open` + `write("out",3)` |
| 读输入 | `/sys/class/gpio/gpioN/value` | `fopen` + `fgetc` |
| 写输出 | `/sys/class/gpio/gpioN/value` | `open` + `write('1',1)` |

**注意所有路径都依赖"引脚已经 export"**，代码不做 export。

#### 🧠 自测题（第 12 章）

1. `/sys/class/gpio/gpio245/` 不存在时报什么错？怎么解决？
2. 为什么 `write(fd, "out", 3)` 而不是 4？
3. `readGpio` 里"零拷贝"是怎么实现的？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 11 章 hardware_interface.cpp —— init / read / write 三件套](#第-11-章-hardware_interfacecpp--init--read--write-三件套) ｜ ➡️ [下一章：第 13 章 transmission —— 多个电机驱动同一个关节](#第-13-章-transmission--多个电机驱动同一个关节)

---

## 第 13 章 transmission —— 多个电机驱动同一个关节

```text
📄 涉及文件  include/rm_hw/transmission/multi_actuator_transmission.h（112 行）<br/>+ ..._transmission_loader.h（23 行）+ src/transmission/multi_actuator_transmission_loader.cpp（91 行）
🎚️ 难度  ★★★★☆      🧩 前置  第 9 章
🎯 读完你能  写一个能被 pluginlib 加载的 transmission 插件
```

这是本包**唯一"自己发明"的插件**。其余代码都在"对接"或"翻译"，只有这里是扩展 ros_control 的能力。

### 13.1 为什么需要它

```mermaid
flowchart LR
    subgraph U["URDF 声明"]
        direction TB
        X1["type = MultiActuatorTransmission"]
        X2["actuator motor_a<br/>reduction = ar 第 0 个"]
        X3["actuator motor_b<br/>reduction = ar 第 1 个"]
        X4["joint my_joint<br/>reduction = jr, offset = jo"]
    end
    subgraph C["C++ 对象"]
        direction TB
        Y1["MultiActuatorTransmissionLoader<br/>只负责读配置"]
        Y2["MultiActuatorTransmission<br/>负责做换算"]
    end
    X1 --> Y1
    X2 --> Y1
    X3 --> Y1
    X4 --> Y1
    Y1 -->|"new，传入 ar jr jo"| Y2
    Y2 -->|"注册进 robot_transmissions_"| Z["TransmissionInterfaceLoader"]
    Z -->|"act_to_jnt_state_"| A1["读：执行器到关节"]
    Z -->|"jnt_to_act_effort_"| A2["写：关节到执行器"]
```

ros_control 自带的 `SimpleTransmission` 只支持 **1 个电机 ↔ 1 个关节**：

```text
电机A ──── 关节1
```

但现实中有这样的机构：

```text
电机A ─┐
       ├──→ 差速器 ──→ 关节1
电机B ─┘
```

（比如：两个电机共同驱动一个转轴、双电机消隙、四轮驱动同一个"虚拟关节"）

这时就需要**自定义 transmission**：多个执行器的数据合成一个关节的。

### 13.2 数学关系：先定清楚

设：
- 执行器 i 的力矩 `τ_i`、转速 `ω_i`、位置 `θ_i`
- 执行器 i 的减速比 `ar[i]`
- 关节的减速比 `jr`、偏移 `jo`
- 执行器个数 `n`

#### 执行器 → 关节（读方向）

**力矩相加**（多个电机共同出力）：

```text
τ_joint = jr * Σ(τ_i * ar[i])
```

**速度相加**（速度叠加，因为都在驱动同一个输出）：

```text
ω_joint = Σ(ω_i / ar[i]) / (2 * jr)
```

**位置只取第 0 个**（假设所有执行器同步）：

```text
θ_joint = (θ_0 / ar[0]) / jr + jo
```

#### 关节 → 执行器（写方向）

**力矩平均分配**（每个电机出 `1/n`）：

```text
τ_i = (τ_joint / jr) / (n * ar[i])
```

> **注意**：这三个公式不是唯一的物理正确答案，而是作者的**具体机构假设**。
> 比如 `ω` 那里的 `2.0` 是硬编码的"假设有 2 个执行器"——`n=4` 时就错了。
> 这是本模块最需要注意的地方（第 18 章会详述）。

### 13.3 MultiActuatorTransmission 类

```cpp
namespace transmission_interface
{
class MultiActuatorTransmission : public Transmission     // ← 继承 ros_control 的 Transmission
{
public:
  MultiActuatorTransmission(const TransmissionInfo& transmission_info,
                            std::vector<double> actuator_reduction,
                            double joint_reduction,
                            double joint_offset = 0.0);

  // ===== 6 个必须重写的虚函数 =====
  void actuatorToJointEffort(const ActuatorData& act_data, JointData& jnt_data) override;
  void actuatorToJointVelocity(const ActuatorData& act_data, JointData& jnt_data) override;
  void actuatorToJointPosition(const ActuatorData& act_data, JointData& jnt_data) override;
  void jointToActuatorEffort(const JointData& jnt_data, ActuatorData& act_data) override;
  void jointToActuatorVelocity(const JointData& jnt_data, ActuatorData& act_data) override{};   // 空实现
  void jointToActuatorPosition(const JointData& jnt_data, ActuatorData& act_data) override{};   // 空实现

  // ===== 个数查询 =====
  std::size_t numActuators() const override { return act_number_; }
  std::size_t numJoints() const override { return 1; }

  // ===== getter =====
  const std::vector<double>& getActuatorReduction() const { return act_reduction_; }
  double getJointReduction() const { return jnt_reduction_; }
  double getJointOffset() const { return jnt_offset_; }

protected:
  std::vector<double> act_reduction_;   // 每个执行器的减速比
  double jnt_reduction_{};              // 关节减速比
  double jnt_offset_{};                 // 关节偏移
  int act_number_ = 0;                  // 执行器个数
};
```

#### 6 个虚函数为什么是这些

`transmission_interface::Transmission` 定义了 6 个纯虚函数，覆盖两个方向 × 三个物理量：

|  | 位置 | 速度 | 力矩 |
| --- | --- | --- | --- |
| **执行器 → 关节** | `actuatorToJointPosition` | `actuatorToJointVelocity` | `actuatorToJointEffort` |
| **关节 → 执行器** | `jointToActuatorPosition` | `jointToActuatorVelocity` | `jointToActuatorEffort` |

本包只实现了 **4 个**，`jointToActuatorVelocity` 和 `jointToActuatorPosition` 是**空的 `{}`**：

```cpp
void jointToActuatorVelocity(const JointData& jnt_data, ActuatorData& act_data) override{};
void jointToActuatorPosition(const JointData& jnt_data, ActuatorData& act_data) override{};
```

**为什么可以空着？** 因为本包只用**力矩控制**（`EffortActuatorInterface`）。
写方向只需要"关节力矩 → 执行器力矩"，不需要把关节位置传回给执行器。

> ⚠️ 但如果哪天你想用**位置控制**（`PositionJointInterface`），这两个函数就是空的，
> 位置指令永远传不到电机。**这是本包的一个能力边界。**

#### `override {}` 连写

```cpp
void foo(...) override{};
```

- `override`：必须重写基类虚函数
- `{}`：空函数体
- `;`：结尾分号（其实函数体后不需要分号，这里多余但合法）

### 13.4 构造函数

```cpp
MultiActuatorTransmission::MultiActuatorTransmission(const TransmissionInfo& transmission_info,
                                                     std::vector<double> actuator_reduction,
                                                     double joint_reduction,
                                                     double joint_offset)
  : act_reduction_(std::move(actuator_reduction)),   // ① 移动（避免拷贝 vector）
    jnt_reduction_(joint_reduction),
    jnt_offset_(joint_offset)
{
  act_number_ = transmission_info.actuators_.size();  // ② 从 URDF 数出来

  // ③ 检查减速比不为 0
  for (int i = 1; i < act_number_; ++i)               // ← 从 1 开始，跳过了第 0 个！
  {
    if (0.0 == act_reduction_[i])
      throw TransmissionInterfaceException("Transmission actuators reduction ratios cannot be zero.");
  }
  if (0.0 == jnt_reduction_)
    throw TransmissionInterfaceException("Transmission joint reduction ratios cannot be zero.");
}
```

#### ① `std::move(actuator_reduction)`

参数是**按值传递**的（`std::vector<double>`，不是引用）。所以进函数时已经拷贝了一份。
`std::move` 把这份拷贝的**内部缓冲区**（堆上的数组）直接转移给 `act_reduction_`，
避免再拷贝一次。

**这是 C++ 的"传值 + 移动"惯用法**：调用者可以 `std::move` 进来省一次拷贝，
也可以直接传（编译器会拷贝），两种都支持。

#### ③ 那个 `for (int i = 1; ...)` 是 bug

**应该是 `i = 0`**。因为第 0 个执行器的减速比也可能为 0（虽然业务上不太可能），
跳过检查是个疏漏。

不过实际上检查 `ar[0] == 0` 也有额外的价值：后面的公式里有 `/ ar[0]`（除法），
如果 ar[0] = 0 就会**除零**（浮点除零得到 inf，不崩溃但结果全错）。

#### `throw TransmissionInterfaceException(...)`

构造失败时抛异常。**注意这会在 `load()` 里被 catch**（见 13.5），失败时返回空指针，
然后 `TransmissionInterfaceLoader::load` 会返回 false，导致整个 `setupTransmission` 失败。

**这是"构造失败就用异常"的写法**。另一种常见做法是用工厂函数返回 `nullptr`。
C++ 的惯例是"构造函数不能失败"（没有返回值），所以要么抛异常，要么用 `init()` 二段式。

### 13.5 四个换算函数（重点：全都是 `inline`）

#### 执行器 → 关节 力矩

```cpp
inline void MultiActuatorTransmission::actuatorToJointEffort(const ActuatorData& act_data, JointData& jnt_data)
{
  const std::vector<double>& ar = act_reduction_;      // 起个短名字
  double ad = (*act_data.effort[0] * ar[0]);           // 第 0 个
  for (int i = 1; i < act_number_; ++i)
  {
    ad = ad + (*act_data.effort[i] * ar[i]);           // 剩下的一直累加
  }
  *jnt_data.effort[0] = jnt_reduction_ * ad;           // 最后乘关节减速比
}
```

**对应公式**：`τ_joint = jr * Σ(τ_i * ar_i)` ✓

**为什么用 `*act_data.effort[0]`？**
`ros_control` 的 `ActuatorData` / `JointData` 里，`position` / `velocity` / `effort`
都是**指针的容器**（每个元素指向硬件层真实的 `double`，不是数值副本）。
所以 `act_data.effort[0]` 是个 `double*`，要 `*` 解引用才拿到值，赋值也要 `*...=`。
具体容器类型（`std::vector<double*>` 还是定长数组）随 ros_control 版本略有差异，
但"元素是指针"这一点是确定的。

> **为什么是"指针数组"？** 因为 ros_control 的设计是"句柄指向硬件数据"，
> 传输层拿到的是指针，直接读写硬件数据，不做拷贝。

#### 执行器 → 关节 速度

```cpp
inline void MultiActuatorTransmission::actuatorToJointVelocity(const ActuatorData& act_data, JointData& jnt_data)
{
  const std::vector<double>& ar = act_reduction_;

  double ad = (*act_data.velocity[0] / ar[0]);
  for (int i = 1; i < act_number_; ++i)
  {
    ad = ad + (*act_data.velocity[i] / ar[i]);
  }
  *jnt_data.velocity[0] = ad / (2.0 * jnt_reduction_);   // ← 那个 2.0 很可疑
}
```

**对应公式**：`ω_joint = Σ(ω_i / ar_i) / (2 * jr)`

**为什么除的是 `ar` 而力矩乘的是 `ar`？** 因为减速箱：电机转得快、力矩小；关节转得慢、力矩大。

**那个 `2.0`**：如果 n=2 且两个电机同向等速，那么 `Σ(ω/ar) = 2ω/ar`，
除以 2 就得到 `ω/ar`——即"每个电机的转速除以减速比"。

但如果 n=4，`Σ = 4ω/ar`，除以 2 得到 `2ω/ar`——**错了一倍**。
如果两个电机**反向**（差速），`Σ = 0`——**关节速度算出 0，但实际不是 0**。

> 所以这个公式是**为特定机构（2 个同向等速电机）硬编码的**。
> 通用做法应该是 `ad / (n * jr)` 或者根据具体机构推导。**这是本模块最大的局限。**

#### 执行器 → 关节 位置

```cpp
inline void MultiActuatorTransmission::actuatorToJointPosition(const ActuatorData& act_data, JointData& jnt_data)
{
  const std::vector<double>& ar = act_reduction_;

  *jnt_data.position[0] = (*act_data.position[0] / ar[0]) / jnt_reduction_ + jnt_offset_;
}
```

**对应公式**：`θ_joint = (θ_0 / ar_0) / jr + jo` ✓

**只用了第 0 个执行器**！其他执行器的位置被忽略。
这在"两个电机刚性连接、位置必然相同"的前提下是合理的。

#### 关节 → 执行器 力矩

```cpp
inline void MultiActuatorTransmission::jointToActuatorEffort(const JointData& jnt_data, ActuatorData& act_data)
{
  const std::vector<double>& ar = act_reduction_;

  for (int i = 0; i < act_number_; ++i)
  {
    *act_data.effort[i] = (*jnt_data.effort[0] / jnt_reduction_) / (act_number_ * ar[i]);
  }
}
```

**对应公式**：`τ_i = (τ_joint / jr) / (n * ar_i)` ✓——**平均分配**。

**为什么"平均"是合理的？** 如果两个电机完全一样、刚性连接，那么各出一半最平衡。
但如果是"主从"结构（一个电机主动，另一个随动），平均分配就不对了。

> 这也是为什么 `getActuatorConfig` 里要检查"第 0 个执行器的 role 必须是 main"
> （见 13.6）——说明作者心里有"主从"的概念，但力矩分配上又用了平均。**有点矛盾。**

### 13.6 loader：从 URDF 读出配置

```cpp
// multi_actuator_transmission_loader.cpp

TransmissionSharedPtr MultiActuatorTransmissionLoader::load(const TransmissionInfo& transmission_info)
{
  // ① 读执行器配置
  std::vector<double> act_reduction;
  const bool act_config_ok = getActuatorConfig(transmission_info, act_reduction);
  if (!act_config_ok)
    return TransmissionSharedPtr();      // 返回空指针 = 失败

  // ② 读关节配置
  double jnt_reduction, jnt_offset;
  getJointConfig(transmission_info, jnt_reduction, jnt_offset);

  // ③ 构造
  try
  {
    TransmissionSharedPtr transmission(
        new MultiActuatorTransmission(transmission_info, act_reduction, jnt_reduction, jnt_offset));
    return transmission;
  }
  catch (const TransmissionInterfaceException& ex)
  {
    using hardware_interface::internal::demangledTypeName;
    ROS_ERROR_STREAM_NAMED("parser", "Failed to construct transmission '"
                                         << transmission_info.name_ << "' of type '"
                                         << demangledTypeName<MultiActuatorTransmissionLoader>() << "'. " << ex.what());
    return TransmissionSharedPtr();
  }
}
```

#### `TransmissionSharedPtr()`

`TransmissionSharedPtr` 是 ros_control 定义的类型别名（智能指针）。默认构造 = **空指针**。
`TransmissionInterfaceLoader` 看到 loader 返回空，就知道"加载失败"（并会打印错误）。

#### `demangledTypeName<T>()`

C++ 的 `typeid(T).name()` 返回的是**修饰过的名字**（mangled name），比如 `N20MultiActuator...`。
`demangle` 就是"还原成人能看懂的名字"。ROS 提供了这个工具函数用于调试输出。

#### `getActuatorConfig`

```cpp
bool MultiActuatorTransmissionLoader::getActuatorConfig(const TransmissionInfo& transmission_info,
                                                        std::vector<double>& actuator_reduction)
{
  const std::string actuator_role = "main";
  static unsigned int act_num = transmission_info.actuators_.size();   // ← static！只初始化一次
  std::vector<TiXmlElement> act_elements(act_num, "");
  std::vector<std::string> act_names(act_num);
  std::vector<std::string> act_roles(act_num);

  for (unsigned int i = 0; i < act_num; ++i)
  {
    act_names[i] = transmission_info.actuators_[i].name_;
    act_elements[i] = loadXmlElement(transmission_info.actuators_[i].xml_element_);
    std::string& act_role = act_roles[i];
    getActuatorRole(act_elements[i], act_names[i], transmission_info.name_, true,  // Required
                    act_role);
  }

  if (!(actuator_role == act_roles[0]))     // ① 第 0 个必须是 main
  {
    ROS_ERROR_STREAM_NAMED("parser", "Could not find main actuator");
    return false;
  }

  actuator_reduction.resize(act_num);
  for (unsigned int i = 0; i < act_num; ++i)
  {
    getActuatorReduction(act_elements[i], act_names[i], transmission_info.name_, true, actuator_reduction[i]);
  }
  return true;
}
```

#### `static unsigned int act_num = ...` 是个 bug

```cpp
static unsigned int act_num = transmission_info.actuators_.size();
```

`static` 局部变量**只在第一次调用时初始化**，之后一直保留。
如果程序里有**两个不同执行器个数**的 transmission（比如一个 2 电机、一个 3 电机），
第二个用的是**第一个的 act_num**！→ 越界访问或数据错乱。

**正确写法**：去掉 `static`。

### 13.7 URDF 里怎么写

```xml
<transmission name="my_joint_trans">
    <type>transmission_interface/MultiActuatorTransmission</type>

    <!-- 第 1 个执行器，role 必须是 main -->
    <actuator name="motor_a">
        <mechanicalReduction>1.0</mechanicalReduction>
        <role>main</role>
    </actuator>

    <!-- 第 2 个执行器 -->
    <actuator name="motor_b">
        <mechanicalReduction>1.0</mechanicalReduction>
        <role>secondary</role>
    </actuator>

    <joint name="my_joint">
        <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
        <mechanicalReduction>1.0</mechanicalReduction>
        <offset>0.0</offset>
    </joint>
</transmission>
```

**注意三处**：
1. `<type>` 写的是**插件名字**（XML 里的 `name` 属性），不是 C++ 类名。
2. 每个 `<actuator>` 都要标"角色"，第 0 个必须是 `main`（`getActuatorRole` 会读，读不到就报错返回）。
3. `<joint>` 里也有 `<mechanicalReduction>`（关节减速比）。

> ⚠️ **"角色"的写法随 ros_control 版本不同**：有的版本是 `<actuator>` 的属性
> `role="main"`，有的是子元素 `<role>main</role>`。
> **动手前先看一眼你装的版本**：
> ```bash
> sudo apt-get install ros-noetic-transmission-interface
> rosed transmission_interface transmission_loader.h    # 看 getActuatorRole 的注释
> ```
> 标准 `SimpleTransmission` 完全不需要角色（只有一个执行器，谈不上"主从"）。

### 13.8 插件三件套再检查一遍

```text
① package.xml
   <export><transmission_interface plugin="${prefix}/rm_hw_loader_plugins.xml"/></export>
                                                    │
② rm_hw_loader_plugins.xml                          ▼
   <library path="lib/librm_hw_loader_plugins">
       <class name="transmission_interface/MultiActuatorTransmission"        ← URDF 的 <type> 用这个
              type="transmission_interface::MultiActuatorTransmissionLoader" ← C++ 类名
              base_class_type="transmission_interface::TransmissionLoader"/>
   </library>
                                                    │
③ multi_actuator_transmission_loader.cpp            ▼
   PLUGINLIB_EXPORT_CLASS(transmission_interface::MultiActuatorTransmissionLoader,
                          transmission_interface::TransmissionLoader)
```

**三处必须完全一致**。任何一处写错，运行时都会报 "Failed to load plugin"。

### 13.9 本章小结

| 方向 | 物理量 | 公式 | 备注 |
| --- | --- | --- | --- |
| 执行器→关节 | 力矩 | `jr * Σ(τ_i * ar_i)` | 力矩叠加 |
| 执行器→关节 | 速度 | `Σ(ω_i/ar_i) / (2*jr)` | **硬编码 2**，只适用于 2 个同向电机 |
| 执行器→关节 | 位置 | `(θ_0/ar_0)/jr + jo` | 只用第 0 个 |
| 关节→执行器 | 力矩 | `(τ_j/jr)/(n*ar_i)` | 平均分配 |
| 关节→执行器 | 速度/位置 | **空实现** | 不支持位置控制 |

**已知问题**：
- `static act_num`（多 transmission 时出错）
- 减速比检查从 `i=1` 开始（漏了第 0 个）
- 速度公式硬编码 `2.0`
- 位置只用第 0 个

#### 📝 本章小结（第 13 章）

`MultiActuatorTransmission` = "n 个电机驱动 1 个关节"的换算法。核心就是 4 个非空函数里的几个除法/乘法，
真正难点在**搞清你的机构属于哪种数学关系**，而不是代码本身。

#### 🧠 自测题（第 13 章）

1. URDF 里 `<role>` 少写一个会怎样？
2. 如果两个执行器减速比不同，`jointToActuatorEffort` 会平均分还是按比例分？
3. 为什么 `actuatorToJointVelocity` 和 `jointToActuatorEffort` 对 `ar` 的用法相反？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 12 章 gpio_manager.h / .cpp —— 用文件操作控制引脚](#第-12-章-gpio_managerh--cpp--用文件操作控制引脚) ｜ ➡️ [下一章：第 14 章 config/*.yaml —— 参数从哪来](#第-14-章-configyaml--参数从哪来)

---

## 第 14 章 config/*.yaml —— 参数从哪来

```text
📄 涉及文件  config/actuator_coefficient.yaml（32 行）+ config/hw_config_template.yaml（37 行）
🎚️ 难度  ★★☆☆☆      🧩 前置  第 10 章
🎯 读完你能  给自己机器人写一份能跑通的配置
```

代码读完了，现在反过头看"喂给代码的数据"。**这一章配合第 10 章看效果最好。**

### 14.1 两个 YAML 的分工

```mermaid
flowchart LR
    Y["YAML 文件"] -->|"rosparam load"| P[("ROS 参数服务器<br/>/rm_hw/...")]
    P -->|"getParam"| V["XmlRpc::XmlRpcValue<br/>万能变量"]
    V -->|"parseActCoeffs"| CO["ActCoeff"]
    V -->|"parseActData"| AD["ActData"]
    V -->|"parseImuData"| IM["ImuData"]
    V -->|"parseGpioData"| GP["GpioData"]
    AD -->|"new"| LP["LowPassFilter<br/>自己读 lp_cutoff_frequency"]
    AD --> HD["Handle"]
    HD --> IF["Interface"]
```

| 文件 | 内容 | 特点 |
| --- | --- | --- |
| `actuator_coefficient.yaml` | 电机型号的换算系数 | **所有机器人共用**（数据手册里的常数） |
| `hw_config_template.yaml` | 具体机器人的硬件配置 | **每种机器人一份**（哪些电机接在哪路 CAN 上） |

典型的 launch 加载方式：

```xml
<!-- 系数：固定不变，放 rm_hw 命名空间下 -->
<rosparam file="$(find rm_hw)/config/actuator_coefficient.yaml" command="load" ns="rm_hw"/>

<!-- 硬件配置：按 robot_type 选一份 -->
<rosparam file="$(find rm_hw)/config/$(arg robot_type).yaml" command="load"/>
```

### 14.2 actuator_coefficient.yaml 逐段

> 🔗 [rosparam 用法](https://wiki.ros.org/rosparam) ｜ [YAML 语法](https://yaml.org/spec/1.2.2/)

```yaml
actuator_coefficient:          # ← 对应 init() 里的 getParam("actuator_coefficient", ...)
  rm_3508:                     # ← 型号名（type 字段引用它）
    act2pos: 0.0007669903      # 2π/8192
    act2vel: 0.1047197551      # 2π/60
    act2effort: 1.90702994e-5  # 20/16384*0.0156223893
    effort2act: 52437.561519   # 1/act2effort
    max_out: 16384
```

#### 系数之间的一致性检查

`effort2act` 和 `act2effort` 是**互为倒数**的关系：

```text
1 / 1.90702994e-5 = 52437.56...   ✓ 对上了
```

**为什么两者都写，不直接用 `1/act2effort` 算？**
- 为了**清晰**（读配置的人一眼知道两个方向都有）
- 为了**微调**（实际标定时两个方向可能有细微差别，比如摩擦）

但你复现时要注意：**如果只改了一个，另一个忘了改，就会出现"指令给 1 N·m，实际出 0.9 N·m"的怪现象**。

#### 三个型号的对比

|  | rm_3508 | rm_6020 | rm_2006 |
| --- | --- | --- | --- |
| `act2pos` | 0.0007669903 | 0.0007670840 | 2.13078897e-5 |
| 含义 | 无减速，直连 | 无减速 | **自带 36:1 减速** |
| `act2vel` | 0.10472 | 0.10472 | 0.00290888 |
| `act2effort` | 1.907e-5 | 5.881e-5 | 1.8e-4 |
| `max_out` | 16384 | 30000 | 10000 |

**注意 `rm_6020` 的 `max_out: 30000`** —— 超过了 int16 的正上限 32767，但还在范围内。
如果写成 40000 就会**溢出**（打包时 `static_cast<int16_t>` 会变成负数！）——这是个需要警惕的隐患。

**`rm_2006` 的 `act2pos` 为什么是 3508 的 1/36？**
因为 2006 电机自带宽 36:1 减速箱，编码器在电机轴。所以 `1 计数 = 2π/8192/36`。
**这种"把减速比塞进系数"的做法让配置简单，但会让 transmission 的减速比失效**（必须配 1.0）。

#### cheetah 段

```yaml
cheetah:
  act2pos: 3.81475547e-4   # 25/65535     读：原始 → 弧度
  act2vel: 0.0317446031    # 130/4095     读：原始 → rad/s
  act2effort: 0.008791208  # 36/4095      读：原始 → N·m
  pos2act: 2621.4          # 65535/25     写：弧度 → 原始
  vel2act: 31.5            # 4095/130     写：rad/s → 原始
  effort2act: 113.75       # 4095/36      写：N·m → 原始
  max_out: 0                              ← 0！表示不限幅
  act2pos_offset: -12.5    # 位置中点
  act2vel_offset: -65.0    # 速度中点
  act2effort_offset: -18.0 # 力矩中点
  kp2act: 8.19             # 4095/500
  kd2act: 819              # 4095/5
```

**`max_out: 0` 意味着什么？**

回到 `can_bus.cpp` 的 RM 分支：

```cpp
double cmd = minAbs(act_coeff.effort2act * item.second.exe_effort, act_coeff.max_out);
```

但 cheetah 走的是**另一个分支**（`else if (type.find("cheetah")...)`），那里**根本不调用 `minAbs`**。
所以 `max_out: 0` 对 cheetah 无影响——它不需要限幅（因为 12 位定点数本身就是天然的限幅）。

#### 定点数量程（MIT 电机协议）

```text
量         位宽    实际范围       换算
位置       16 位   -12.5~12.5 rad   act2pos = 25/65535
速度       12 位   -65~65 rad/s     act2vel = 130/4095
力矩       12 位   -18~18 N·m       act2effort = 36/4095
kp         12 位   0~500            kp2act = 4095/500
kd         12 位   0~5              kd2act = 4095/5
```

**验证**：`(12.5 - (-12.5)) / 65535 = 25/65535 = 3.8147e-4` ✓
**注意位置是"无符号原始值 + 中点偏移"**，所以读的时候要 `+ act2pos_offset`（-12.5）。

### 14.3 hw_config_template.yaml 逐段

```yaml
rm_hw:                                # ← 节点私有命名空间（第 4 章讲的）
  bus:                                # ← init() 里的 getParam("bus", ...)
    - can0                            #   TypeArray，每项一路 CAN
    - can1
  loop_frequency: 1000                # ← control_loop 读，1kHz
  cycle_time_error_threshold: 0.001    # ← 允许 1ms 的周期误差
  # ↑ 注意：这里缺了 thread_priority！会导致程序启动抛异常

  actuators:                          # ← parseActData
    right_front_wheel_motor:          #    电机名（会进 ActData::name）
      bus: can0                       #    接在哪路 CAN
      id: 0x201                       #    电机 ID
      type: rm_3508                   #    型号（去 actuator_coefficient 里查）
      lp_cutoff_frequency: 150        #    ↓ 这个不是 parseActData 读的！
                                      #      是 LowPassFilter 通过 nh("actuators/名字") 读的
  #     need calibration: true        ← 注释里的写法是错的，实际是 need_calibration

  imus:                               # ← parseImuData
    gimbal_imu:
      frame_id: gimbal_imu            #    TF 坐标系名
      bus: can1
      id: 0x300                       #    陀螺仪帧；加速度是 0x301；触发是 0x302
      orientation_covariance_diagonal: [ 0.0012, 0.0012, 0.0012 ]
      angular_velocity_covariance:      [ 0.0004, 0.0004, 0.0004 ]
      linear_acceleration_covariance:   [ 0.01, 0.01, 0.01 ]
      angular_vel_coeff: 0.0010652644  #   gyro 原始值 → rad/s
      accel_coeff: 0.0017944335        #   accel 原始值 → m/s²
      temp_coeff: 0.125                #   温度系数
      temp_offset: 23.0                #   温度偏移
      filter: complementary            #   滤波器类型
      do_bias_estimation: false        #   ↓ 这几个是滤波器自己读的
      do_adaptive_gain: true
      gain_acc: 0.0003

  gpios:                              # ← parseGpioData
    front_lamp:
      pin: 245                        #   GPIO 编号
      direction: out                  #   "out" 输出 / "in" 输入
    back_lamp:
      pin: 246
      direction: out
```

#### `lp_cutoff_frequency` 为什么不在这段代码里

```cpp
ros::NodeHandle nh = ros::NodeHandle(robot_hw_nh, "actuators/" + it->first);
...
.lp_filter = new LowPassFilter(nh)
```

`robot_hw_nh` 是 `/rm_hw`，加上 `actuators/right_front_wheel_motor` 就成了
`/rm_hw/actuators/right_front_wheel_motor`。

`LowPassFilter(ros::NodeHandle& nh)` 内部会 `nh.getParam("lp_cutoff_frequency", ...)`。
所以这个参数**是滤波器自己读的**，不在 `parse.cpp` 里出现。

**这就是"把 NodeHandle 传下去"的价值**：子模块自己读自己的参数，父模块不用管。

#### IMU 的系数从哪来

`angular_vel_coeff: 0.0010652644` 是怎么算的？

```text
IMU 量程设为 ±2000°/s
  → 换成弧度：2000 * π / 180 = 34.9 rad/s
  → 16 位有符号原始值范围：±32768
  → 灵敏度：34.9 / 32768 = 0.001065 rad/s per LSB   ✓ 对上了
```

**这是 IMU 数据手册里的"灵敏度"参数**，不同型号不同。填错的话角速度就是错的（而且看起来"很合理"，很难发现）。

### 14.4 配置检查清单（现场调试用）

```text
□ 节点名（launch 里的 name）和 yaml 第一行的 key 一致吗？
□ bus 列表里的名字（can0/can1）在系统里存在且 up 吗？（ip link show）
□ 每个电机的 id 和实际接线一致吗？（candump can0 看反馈）
□ 同一个 bus 上 id 有重复吗？
□ type 能在 actuator_coefficient.yaml 里找到吗？
□ loop_frequency / cycle_time_error_threshold / thread_priority 三个都有吗？
□ URDF 里的 <transmission> 的 actuator name 和 yaml 里的电机名一致吗？
□ URDF 里的 <joint> 的 hardwareInterface 是 EffortJointInterface 吗？
```

**第 7 条特别容易错**：yaml 里叫 `right_front_wheel_motor`，URDF 里写 `right_front_wheel`，
两者必须**完全一致**（transmission loader 靠名字匹配）。

### 14.5 YAML 语法速查

| 语法 | 例子 | 含义 |
| --- | --- | --- |
| 键值对 | `key: value` | 冒号后**必须有空格** |
| 嵌套 | 缩进 2 空格 | **只能用空格，不能用 Tab** |
| 数组 | `- can0` | 每行一个 `-` |
| 行内数组 | `[1, 2, 3]` | 方括号 |
| 注释 | `# 后面是注释` |  |
| 十六进制 | `0x201` | YAML 1.1 支持，XmlRpc 会读成 int |
| 科学计数 | `1.9e-5` | 读成 double |
| 布尔 | `true` / `false` |  |

**三个常见坑**：
1. **缩进不一致** → 整个文件解析失败
2. **冒号后没空格**（`key:value`）→ 被当成一个字符串，不是键值对
3. **同一个 key 写了两次** → 后面的覆盖前面的（不报错！）

#### 📝 本章小结（第 14 章）

配置分两层：**系数**（型号级，全机器人共用）+ **硬件**（机器人级，谁接在哪路 CAN）。
yaml 的 key 路径必须和代码里 `getParam("xxx")` 的路径逐层对上，
第一层 `rm_hw:` 由节点命名空间决定。

#### 🧠 自测题（第 14 章）

1. `lp_cutoff_frequency` 被谁读走了？为什么在 `parse.cpp` 里搜不到它？
2. `rm_6020` 的 `max_out: 30000` 如果改成 `40000`，打包时会发生什么？
3. 同一个 yaml 里把 `rm_3508` 的 `effort2act` 改大 10 倍，电机表现会怎样？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 13 章 transmission —— 多个电机驱动同一个关节](#第-13-章-transmission--多个电机驱动同一个关节) ｜ ➡️ [下一章：第 15 章 launch 与 test —— 怎么把这一切跑起来](#第-15-章-launch-与-test--怎么把这一切跑起来)

---

## 第 15 章 launch 与 test —— 怎么把这一切跑起来

```text
📄 涉及文件  launch/rm_hw.launch（23 行）+ test/ 下 4 个文件
🎚️ 难度  ★★☆☆☆      🧩 前置  第 4、14 章
🎯 读完你能  把节点、控制器、参数正确拼起来并启动
```

### 15.1 正式 launch：rm_hw.launch

> 🔗 [roslaunch/XML 标签说明](https://wiki.ros.org/roslaunch/XML) ｜ [xacro](https://wiki.ros.org/xacro)

```mermaid
flowchart LR
    subgraph L["launch 文件"]
        direction TB
        A1["arg robot_type<br/>默认取环境变量 ROBOT_TYPE"]
        A2["xacro 展开成 URDF"]
        A3["actuator_coefficient.yaml"]
        A4["robot_type 同名 yaml<br/>本机硬件配置"]
        A5["node name = rm_hw"]
    end
    A1 --> A2
    A1 --> A4
    A2 -->|"载入 /robot_description"| PS[("ROS 参数服务器")]
    A3 -->|"ns = rm_hw"| PS
    A4 --> PS
    A5 -->|"启动时读参数"| APP["rm_hw 进程"]
    SP["controller_spawner"] -->|"调 service 加载控制器"| APP
```

```xml
<launch>
    <!-- ① 参数 -->
    <arg name="robot_type" default="$(env ROBOT_TYPE)" doc="Robot type [standard, hero, engineer, sentry]"/>
    <arg name="debug" default="false"/>
    <arg name="load_chassis" default="true"/>
    <arg name="load_gimbal" default="true"/>
    <arg name="load_shooter" default="true"/>
    <arg name="load_arm" default="true"/>

    <!-- ② 调试前缀 -->
    <arg unless="$(arg debug)" name="launch_prefix" value="true"/>
    <arg if="$(arg debug)" name="launch_prefix" value="gdbserver :1234"/>

    <!-- ③ 生成 URDF，放到 /robot_description -->
    <param name="robot_description" command="$(find xacro)/xacro $(find rm_description)/urdf/$(arg robot_type)/$(arg robot_type).urdf.xacro
         load_chassis:=$(arg load_chassis) load_gimbal:=$(arg load_gimbal) load_shooter:=$(arg load_shooter)
         load_arm:=$(arg load_arm)
         use_simulation:=false roller_type:=none
"/>

    <!-- ④ 加载系数 -->
    <rosparam file="$(find rm_hw)/config/actuator_coefficient.yaml" command="load" ns="rm_hw"/>
    <!-- ⑤ 加载具体机器人配置 -->
    <rosparam file="$(find rm_hw)/config/$(arg robot_type).yaml" command="load"/>

    <!-- ⑥ 启动节点 -->
    <node name="rm_hw" launch-prefix="$(arg launch_prefix)" pkg="rm_hw" type="rm_hw" respawn="false"
          clear_params="true"/>
</launch>
```

#### ① `<arg>` 和 `$(env ROBOT_TYPE)`

```xml
<arg name="robot_type" default="$(env ROBOT_TYPE)"/>
```

`$(env ROBOT_TYPE)` 读**环境变量** `ROBOT_TYPE`。所以你需要先：

```bash
export ROBOT_TYPE=standard
roslaunch rm_hw rm_hw.launch
```

**这是本项目"一套代码适配多种机器人"的核心机制**：
环境变量决定加载哪个 URDF 和哪个 yaml。

#### ② `unless` / `if` 的巧妙用法

```xml
<arg unless="$(arg debug)" name="launch_prefix" value="true"/>
<arg if="$(arg debug)"     name="launch_prefix" value="gdbserver :1234"/>
```

- `debug=false` → 第一个生效，`launch_prefix="true"`
- `debug=true` → 第二个生效，`launch_prefix="gdbserver :1234"`

**为什么第一行是 `value="true"`？** 这是个**bug**：`true` 会被当成**命令名**去执行
`true`（Linux 的 `true` 命令，什么都不做，返回成功）。所以相当于"不加前缀"——**碰巧能达到目的**，
但写法很不规范。应该写 `value=""`（空字符串）。

对比 `test_motor.launch` 里就写对了：

```xml
<arg unless="$(arg debug)" name="launch_prefix" value=""/>
```

#### ③ `<param command="...">`

```xml
<param name="robot_description" command="$(find xacro)/xacro ..."/>
```

`command` 属性表示"**把这条命令的输出**当作参数值"。这里执行的是 xacro 处理器，
把 `.xacro` 文件展开成纯 URDF 文本，存进 `/robot_description`。

**为什么用 xacro 而不是直接 URDF？** 因为 xacro 支持变量、宏、条件包含：

```xml
<xacro:if value="${load_chassis}">
  <!-- 只有 load_chassis:=true 时这部分才出现 -->
</xacro:if>
```

这样就能用 `load_chassis:=false` 关掉底盘（比如单独调试云台）。

**多行 `command` 是允许的**——XML 属性值里可以换行，roslaunch 会把它们拼起来。

#### ④ `ns="rm_hw"`

```xml
<rosparam file=".../actuator_coefficient.yaml" command="load" ns="rm_hw"/>
```

`actuator_coefficient.yaml` 的第一行已经是 `actuator_coefficient:`，所以加载后参数路径是：

```text
/rm_hw/actuator_coefficient/rm_3508/act2pos
    │
    └─ ns="rm_hw" 贡献的
```

而 `init()` 里 `robot_hw_nh`（= `/rm_hw`）调用 `getParam("actuator_coefficient", ...)`
正好读到。**一致**。

⑤ 没有 `ns="rm_hw"`，因为 `$(arg robot_type).yaml` 的第一行已经是 `rm_hw:`。**两种写法效果一样**，
只要最终参数路径是 `/rm_hw/xxx` 就行。

> ⚠️ **`config/$(arg robot_type).yaml`（比如 `config/standard.yaml`）在本仓库里是不存在的**——
> 它通常由使用方（比如 `rm_description` 或整车仓库）提供，或者你自己照着
> `hw_config_template.yaml` 写一份。
> 直接 `roslaunch rm_hw rm_hw.launch` 会报 "file not found"，**这不是你的错**。
> 学习阶段建议先用 `test/test_motor.launch`。

#### ⑥ `clear_params="true"`

```xml
<node ... clear_params="true"/>
```

启动前**清空这个节点的私有命名空间**（`/rm_hw/*`）。

**⚠️ 这有个大坑**：`clear_params` 会清掉 `/rm_hw` 下**所有**参数，包括你刚才用
`ns="rm_hw"` 加载的 `actuator_coefficient`！

roslaunch 内部会处理这个（先清后加载？还是按顺序？）——实际行为是：
**`<node>` 的 `clear_params` 在节点启动时执行，会删掉该命名空间下的参数**。

如果 `actuator_coefficient` 被清了，`init()` 就会打印 "No actuator coefficient specified"，
然后所有电机都读不到系数（静默失败）。

> **实际项目里这个 launch 能工作**，说明 roslaunch 的执行顺序是
> "先处理所有 param/rosparam，再启动 node（带 clear_params）"——但如果你改了节点顺序就可能踩坑。
> **调试时如果发现"参数明明加载了但读不到"，先怀疑 `clear_params`。**

### 15.2 test launch：最小可跑的例子

> 🔗 [controller_manager 的 spawner](https://wiki.ros.org/controller_manager)

#### test_motor.launch

```xml
<launch>
    <arg name="debug" default="false"/>
    <arg unless="$(arg debug)" name="launch_prefix" value=""/>     <!-- 这里写对了 -->
    <arg if="$(arg debug)"     name="launch_prefix" value="gdbserver :1234"/>

    <!-- ① 系数 -->
    <rosparam file="$(find rm_hw)/config/actuator_coefficient.yaml" command="load" ns="rm_hw"/>
    <!-- ② 硬件配置（测试专用）-->
    <rosparam file="$(find rm_hw)/test/test_motor.yaml" command="load"/>
    <!-- ③ URDF（从 yaml 里 load！这是个 hack）-->
    <rosparam file="$(find rm_hw)/test/test_motor.xacro" command="load" ns="robot_description"/>

    <!-- ④ 启动硬件节点 -->
    <node name="rm_hw" launch-prefix="$(arg launch_prefix)" pkg="rm_hw" type="rm_hw" respawn="false"
          output="screen"/>

    <!-- ⑤ 启动控制器 -->
    <node name="controller_spawner" pkg="controller_manager" type="spawner" respawn="false"
          output="screen" args="
                   controllers/joint_state_controller
                   controllers/robot_state_controller
                   controllers/joint_mit_cheetah_position_controller
    "/>
</launch>
```

#### ③ 那个 `<rosparam ... ns="robot_description"/>` 很特别

```xml
<rosparam file="$(find rm_hw)/test/test_motor.xacro" command="load" ns="robot_description"/>
```

正常应该是：

```xml
<param name="robot_description" command="$(find xacro)/xacro ..."/>
```

但这里**直接把 xacro 当 YAML 加载**！为什么能工作？

因为 `test_motor.xacro` 的内容其实**既是合法 XML 也是合法 YAML**：

```yaml
<?xml version="1.0" encoding="utf-8"?>
<robot name="test">
  <link name="base_link"/>
  ...
```

`rosparam` 加载时会把它解析成 YAML 的**字符串**（因为整个文件不是 YAML 结构，会被当成一个长字符串）。
于是 `/robot_description` 参数的值就是**整个文件的文本**——恰好就是 `loadUrdf()` 要的内容！

**这是个"歪打正着"的 hack**，但确实能用。**你自己写的时候应该用标准的 `<param command="xacro"/>`。**

#### ⑤ controller_spawner 是什么

`controller_manager` 包里的一个工具节点。它做的事：

```text
1. 读参数服务器上 controllers: 这一段的配置
2. 对每个控制器，调 /controller_manager/load_controller 服务（加载插件）
3. 再调 /controller_manager/switch_controller 服务（启动）

args 里的 "controllers/xxx" 是要启动的控制器名（对应 yaml 里 controllers: 下的 key）
```

#### test_motor.yaml 的 controllers 段

```yaml
controllers:
  robot_state_controller:
    type: robot_state_controller/RobotStateController
    publish_rate: 100

  joint_state_controller:
    type: joint_state_controller/JointStateController
    publish_rate: 100

  joint_mit_cheetah_position_controller:
    type: effort_controllers/JointEffortController   # 名字叫 position，实际是 effort
    joint: mit_joint                                  # 控制哪个关节
    pid: { p: 100.0, i: 5.0, d: 5.0 }                 # 行内 YAML
```

**注意第 3 个**：名字叫 `joint_mit_cheetah_position_controller`，但类型是 `JointEffortController`。
所以它**输出的是力矩**，PID 参数根本没用到（`JointEffortController` 不认 `pid`）。
**这是个容易误解的地方**——名字和类型不一致。

#### test_motor.xacro 的 transmission

```xml
<transmission name="mit_joint_trans">
    <type>transmission_interface/SimpleTransmission</type>      <!-- 用自带插件 -->
    <actuator name="mit_joint_motor">                            <!-- 必须和 yaml 里的电机名一致 -->
        <mechanicalReduction>1.0</mechanicalReduction>
    </actuator>
    <joint name="mit_joint">
        <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
        <offset>-0.004</offset>
    </joint>
</transmission>
```

**`<hardwareInterface>` 标签决定了创建哪种 Interface**：
- `EffortJointInterface` → 控制器能发力矩指令
- 如果写 `PositionJointInterface`，但本包的 `jointToActuatorPosition` 是空实现 → **位置指令传不下去**

#### test_imu.launch

```xml
<launch>
    <rosparam file="$(find rm_hw)/test/test_imu.yaml" command="load"/>
    <node name="controller_spawner" ... args="controllers/imu_sensor_controller"/>
    <node name="rm_hw" pkg="rm_hw" type="rm_hw" respawn="false"/>
</launch>
```

**注意**：这个 launch **没有加载 `actuator_coefficient.yaml`**，也**没有设置 `robot_description`**。

后果：
- `init()` 会打印 "No actuator coefficient specified"（警告，能继续）
- `loadUrdf()` 会失败（`/robot_description` 为空）→ `init()` 返回 false
- 但 `control_loop.cpp` **不检查 init 的返回值** → 程序继续跑
- 结果：IMU 数据能读（`CanBus` 已经建好了），但 transmission 和 joint limit 都没建立

**所以 `test_imu.launch` 能工作，靠的是"init 失败但被忽略"这个 bug**。
你复现时应该补上 `robot_description`（哪怕是空的 xacro）。

### 15.3 一条完整的启动命令

```bash
# 环境准备
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
export ROBOT_TYPE=standard

# CAN 准备（一次性）
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
sudo ip link set can1 type can bitrate 1000000
sudo ip link set can1 up

# 启动
roslaunch rm_hw rm_hw.launch

# 另一个终端：看数据有没有来
rostopic hz /joint_states
rostopic echo /actuator_states | head -50
```

### 15.4 launch 语法速查

| 标签/属性 | 作用 |
| --- | --- |
| `<arg name="" default="">` | 定义参数（可在命令行覆盖：`roslaunch pkg file.launch arg:=value`） |
| `<arg ... value="">` | 定义**固定值**参数（不可覆盖） |
| `if=` / `unless=` | 条件包含 |
| `$(find pkg)` | 包的路径 |
| `$(env VAR)` | 环境变量 |
| `$(arg name)` | 引用参数 |
| `<param name="" value="">` | 设一个参数 |
| `<param name="" command="">` | 用命令输出作为参数值 |
| `<rosparam file="" command="load"/>` | 从 YAML 加载一整段 |
| `<rosparam ... ns="xxx"/>` | 加载到某个命名空间下 |
| `<node pkg="" type="" name=""/>` | 启动节点。`pkg` 是包名，`type` 是可执行文件名，`name` 是节点名（可不同） |
| `output="screen"` | 日志输出到终端（默认到 log 文件） |
| `respawn="true"` | 崩溃自动重启 |
| `launch-prefix="gdb -ex run --args"` | 用 gdb 启动 |
| `clear_params="true"` | 启动前清空私有参数 |

### 15.5 剩下两个文件：README.md 和 CHANGELOG.rst

这两个文件**不需要读代码那样细看**，但要知道它们是什么：

#### `README.md`（228 行）

**这是一份没改完的模板**。它是从 `ros_best_practices` 这个教学仓库复制过来的，
所以你会在里面看到这样的内容：

```text
### rm_hw
Reads temperature measurements and computed the average.
#### Subscribed Topics
* **`/temperature`** ([sensor_msgs/Temperature])
```

`rm_hw` 根本不读温度传感器、也没有 `/temperature` 话题——这是模板里的示例文字没删干净。

**有用的部分**只有三块：
1. 依赖列（第 59~73 行）——能看出需要 `socketcan_interface`、`angles`、`tf2_ros`、`kdl_parser` 等；
2. 构建步骤（`catkin_make`）；
3. 支持的 ROS 版本（Melodic / Noetic）。

**结论**：当文档看没价值，当"依赖清单"看可以。

#### `CHANGELOG.rst`（338 行）

**自动生成**的提交历史（`catkin_generate_changelog` 的产物）。格式是 reStructuredText。

**怎么用它**：搜关键词，看某个问题是什么时候修的。比如搜 "Filter out actuator data"：

```text
* Filter out actuator data with short time difference.
```

这正好对应 `can_bus.cpp` 里那句 `if ((frame_stamp.stamp - act_data.stamp).toSec() < 0.0005) continue;`
——**说明"去重"是后加的补丁，不是一开始就有的设计**。

> **读源码的实用技巧**：搞不懂某段奇怪代码时，`git log -S "那段代码"` 或翻 CHANGELOG，
> 往往能看到"为了解决什么问题"的上下文。

#### 📝 本章小结（第 15 章）

- launch 的核心：`arg` 定义变量、`param`/`rosparam` 填参数、`node` 起进程。
- `ROBOT_TYPE` 环境变量决定加载哪份配置——这是"一套代码多种机器人"的机制。
- `clear_params`、`launch_prefix` 的写法、`ns` 的层级，都是容易踩坑的点。

#### 🧠 自测题（第 15 章）

1. `ns="rm_hw"` 和 yaml 第一行写 `rm_hw:` 这两种方式，最终参数路径一样吗？
2. `test_motor.launch` 里为什么把 `.xacro` 当 YAML 加载还能工作？
3. 如果 `controller_spawner` 里写的控制器名在 yaml 里不存在，会发生什么？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 14 章 config/*.yaml —— 参数从哪来](#第-14-章-configyaml--参数从哪来) ｜ ➡️ [下一章：第 16 章 全景串联：把 1 毫秒走一遍](#第-16-章-全景串联把-1-毫秒走一遍)

---

## 第 16 章 全景串联：把 1 毫秒走一遍

```text
📄 涉及文件  —（综合，无新文件）
🎚️ 难度  ★★★☆☆      🧩 前置  前面全部
🎯 读完你能  闭眼把 1ms 里的 10 个步骤按顺序讲出来
```

前面每一章都是"单个文件"。这一章把**所有文件串成一个时间轴**——这是检验你有没有真懂的标准。

### 16.1 场景设定

假设机器人配置如下：

```yaml
rm_hw:
  bus: [can0]
  loop_frequency: 1000
  actuators:
    wheel_motor:
      bus: can0
      id: 0x201
      type: rm_3508
```

URDF 里：

```xml
<transmission name="wheel_trans">
  <type>transmission_interface/SimpleTransmission</type>
  <actuator name="wheel_motor">
    <mechanicalReduction>19.0</mechanicalReduction>   <!-- 19:1 减速箱 -->
  </actuator>
  <joint name="wheel_joint">
    <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
  </joint>
</transmission>
```

控制器：一个 `JointEffortController`，目标力矩 0.5 N·m。

### 16.2 启动阶段（只发生一次）

```text
t = 0
│
├─ main() 开始
│   ├─ ros::init("rm_hw")
│   └─ AsyncSpinner(2).start()               → 2 个回调线程待命
│
├─ new RmRobotHW()                           （空对象）
│
├─ RmRobotHWLoop 构造函数
│   ├─ 读 /rm_hw/loop_frequency = 1000       → loop_hz_ = 1000
│   ├─ 读 /rm_hw/cycle_time_error_threshold  → 0.001
│   ├─ 读 /rm_hw/thread_priority             → 假设 10（配置里得有！）
│   │
│   ├─ hw->init(nh, /rm_hw)
│   │   ├─ parseActCoeffs   → type2act_coeffs_["rm_3508"] = {...}
│   │   ├─ parseActData     → bus_id2act_data_["can0"][0x201] = ActData{...}
│   │   │                      ├─ ActuatorStateHandle → act_state_interface_
│   │   │                      ├─ ActuatorExtraHandle → act_extra_interface_
│   │   │                      └─ ActuatorHandle(exe_effort) → effort_act_interface_
│   │   ├─ parseImuData     → 无（配置里没有）
│   │   ├─ parseTofData     → 无
│   │   ├─ parseGpioData    → 无
│   │   ├─ 创建 CanBus("can0")  ★★★
│   │   │   ├─ socket(PF_CAN, SOCK_RAW, CAN_RAW)     → fd
│   │   │   ├─ ioctl(SIOCGIFINDEX)                   → ifindex
│   │   │   ├─ bind                                   → 绑定 can0
│   │   │   ├─ pthread_create(socketcan_receiver_thread)
│   │   │   │      └─► 新的接收线程开始跑 select() 循环
│   │   │   └─ rm_frame0_.can_id = 0x200, dlc = 8
│   │   ├─ loadUrdf         → urdf_string_, urdf_model_
│   │   ├─ setupTransmission
│   │   │   ├─ TransmissionInterfaceLoader(this, &robot_transmissions_)
│   │   │   ├─ load(urdf_string_)
│   │   │   │    ├─ 解析 <transmission>
│   │   │   │    ├─ pluginlib 找 SimpleTransmissionLoader
│   │   │   │    ├─ 创建 SimpleTransmission(reduction=19.0, offset=0)
│   │   │   │    └─ 注册 ActuatorToJointStateInterface / JointToActuatorEffortInterface
│   │   │   │       EffortJointInterface / JointStateInterface ...
│   │   │   └─ 取 act_to_jnt_state_ / jnt_to_act_effort_，收集 joint 句柄
│   │   ├─ setupJointLimit  → 读 URDF <limit>，注册 saturation handle
│   │   ├─ registerInterface(robot_state / gpio_*)
│   │   ├─ 创建 /actuator_states 发布器
│   │   └─ advertiseService("imu_trigger")
│   │
│   ├─ new ControllerManager(hw)
│   ├─ last_time_ = clock::now()
│   ├─ loop_running_ = true
│   ├─ std::thread(update 循环)  ★★★ 控制线程开始跑
│   └─ pthread_setschedparam(SCHED_FIFO, 10)
│
└─ ros::waitForShutdown()  （主线程阻塞）

【此时三条线程都在跑】
  - 2 个 ROS 回调线程
  - 1 个 CAN 接收线程
  - 1 个控制循环线程
```

### 16.3 一个周期的完整时间轴（t = 1ms）

```mermaid
sequenceDiagram
    autonumber
    participant HW as 物理世界
    participant RX as 接收线程
    participant CT as 控制线程
    participant CM as ControllerManager

    Note over HW: 电机每 1 ms 主动广播 0x201
    HW->>RX: 8 字节 CAN 帧
    RX->>RX: 加锁 push 进 read_buffer_

    rect rgb(235,245,255)
    Note over CT: t = 1.000 ms
    CT->>CT: read 取帧解码
    CT->>CT: q_raw 4096 → pos 3.1416 rad
    CT->>CT: 执行器 → 关节，除以 19
    end

    rect rgb(240,255,240)
    CT->>CM: update
    CM-->>CT: 关节指令 0.5 N·m
    end

    rect rgb(255,245,235)
    CT->>CT: write 两次 propagate 加限幅
    CT->>CT: 0.5 除以 19 乘 52437 = 1379.9
    CT->>HW: 0x200 帧 data = 05 63
    end
    CT->>CT: sleep_until t = 2.000 ms
```

### 16.4 数值追溯表（跟着数字走一遍）

| 阶段 | 变量 | 值 | 单位 | 出处 |
| --- | --- | --- | --- | --- |
| CAN 原始 | `data[0..1]` | `0x10 0x00` | — | 硬件 |
|  | `q_raw` | 4096 | 计数 | `can_bus.cpp:read` |
|  | `qd_raw` | 100 | rpm | 同上 |
|  | `cur` | 500 | 电流单位 | 同上 |
| 执行器物理量 | `ActData.pos` | 3.14159 | rad | 同上 |
|  | `ActData.vel` | 10.472 → 10.47 | rad/s | 同上 + 滤波 |
|  | `ActData.effort` | 0.009535 | N·m | 同上 |
| 关节物理量 | `joint_pos` | 0.16535 | rad | `propagate` |
|  | `joint_vel` | 0.55116 | rad/s | 同上 |
|  | `joint_eff` | 0.18117 | N·m | 同上 |
| 关节指令 | `joint_cmd` | 0.5 | N·m | 控制器 |
| 执行器指令 | `exe_effort` | 0.026316 | N·m | `propagate` |
|  | `cmd_effort` | 0.026316 | N·m | `write` 保存 |
| CAN 打包 | `cmd` | 1379.9 → 1379 | 电流单位 | `can_bus.cpp:write` |
|  | `data[0..1]` | `0x05 0x63` | — | 同上 |

**关键验证**：`1379 / 52437.561519 = 0.026299 ≈ 0.026316` ✓（截断误差）

### 16.5 如果你只记一张图

```mermaid
flowchart LR
    subgraph P["物理世界"]
        direction TB
        P1["电机"]
    end
    subgraph K["内核与线程"]
        direction TB
        K1["socket 接收队列"]
        K2["接收线程 select"]
        K3[("read_buffer_")]
    end
    subgraph H["rm_hw 本包"]
        direction TB
        H1["read 解码 × 系数"]
        H2["propagate 执行器 → 关节"]
        H3["propagate 关节 → 执行器"]
        H4["write 打包"]
    end
    P1 -->|"CAN 帧"| K1 --> K2 --> K3 --> H1 --> H2
    H2 --> C1["控制器 update<br/>读状态、写指令"]
    C1 --> H3 --> H4 -->|"CAN 帧"| P1
    H4 --> PUB["/actuator_states 100Hz<br/>排查问题的第一现场"]
```

📎 [目录](#目录) ｜ ⬅️ [上一章：第 15 章 launch 与 test —— 怎么把这一切跑起来](#第-15-章-launch-与-test--怎么把这一切跑起来) ｜ ➡️ [下一章：第 17 章 如何自己复现（7 步走）](#第-17-章-如何自己复现7-步走)

---

## 第 17 章 如何自己复现（7 步走）

```text
📄 涉及文件  —（动手实操）
🎚️ 难度  ★★★☆☆      🧩 前置  前面全部
🎯 读完你能  从 candump 一路做到用力矩控住一个电机
```

**不要一上来就照抄整个包。** 按下面 7 步来，每步都有明确的"验收标准"。
走完一遍，你就真的会了。

### 第 0 步：环境准备

```bash
# 1. 确认 ROS 环境
source /opt/ros/noetic/setup.bash
rosversion -d          # 应输出 noetic

# 2. 建一个空包
cd ~/catkin_ws/src
catkin_create_pkg my_hw roscpp hardware_interface controller_interface \
                controller_manager transmission_interface joint_limits_interface \
                urdf realtime_tools

# 3. 编译
cd ~/catkin_ws && catkin_make
```

**验收**：`rospack find my_hw` 能找到你的包。

### 第 1 步：先跑通"能看到 CAN 帧"

**这一步不写 ROS，只写一个纯 C++ 程序。这是最重要的一步**——如果 CAN 本身不通，后面全是白搭。

```bash
# 硬件准备
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
candump can0              # 应该能看到 0x201 等帧不断刷新
```

如果 `candump` 没输出 → **先解决硬件问题**，不要往下走。

写 `can_test.cpp`：

```cpp
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>

int main()
{
  // ① 建 socket
  int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) { perror("socket"); return 1; }

  // ② 查接口索引
  struct ifreq ifr {};
  std::strncpy(ifr.ifr_name, "can0", IFNAMSIZ - 1);
  if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) { perror("ioctl"); return 1; }

  // ③ bind
  struct sockaddr_can addr {};
  addr.can_family  = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (bind(fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) { perror("bind"); return 1; }

  // ④ 循环读
  struct can_frame frame {};
  for (int i = 0; i < 20; ++i)
  {
    int nbytes = read(fd, &frame, sizeof(frame));
    if (nbytes < 0) { perror("read"); break; }

    printf("id=0x%03X dlc=%d data=", frame.can_id, frame.can_dlc);
    for (int j = 0; j < frame.can_dlc; ++j)
      printf("%02X ", frame.data[j]);
    printf("\n");
  }

  close(fd);
  return 0;
}
```

```bash
g++ -o can_test can_test.cpp
./can_test
```

**验收**：能打印出类似

```text
id=0x201 dlc=8 data=10 00 00 64 01 F4 29 00
```

**对照检查**（第 8 章的协议表）：
- `data[0..1] = 0x10 0x00` → `q_raw = 4096` → 4096/8192 × 360° = **180°**
- `data[2..3] = 0x00 0x64` → `qd_raw = 100` → **100 rpm**
- `data[4..5] = 0x01 0xF4` → `cur = 500`
- `data[6] = 0x29` → **41°C**

**用手转动电机**，看 `q_raw` 是否跟着变——这验证了字节序的猜测是对的。

### 第 2 步：抄 types.h

把 `ActCoeff`、`ActData` 抄过来（`ImuData`、`TofData` 可以先不抄）。

**验收**：能编译通过。

> **提示**：先不抄 `lp_filter`（那个指针），把 `ActData` 简化成纯 POD。
> 等第 4 步需要滤波时再加。

### 第 3 步：抄 socketcan（或者先写个简化版）

两个选择：

**选择 A（推荐初学）**：写一个只阻塞读的简化版，**不要线程**：

```cpp
class SimpleCan
{
public:
  bool open(const std::string& name)
  {
    fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) return false;
    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, name.c_str(), IFNAMSIZ - 1);
    if (ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) return false;
    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    return bind(fd_, (struct sockaddr*)&addr, sizeof(addr)) == 0;
  }
  int  fd() const { return fd_; }
  bool read(can_frame& frame) { return ::read(fd_, &frame, sizeof(frame)) == sizeof(frame); }
  void write(const can_frame& frame) { ::write(fd_, &frame, sizeof(frame)); }
private:
  int fd_ = -1;
};
```

然后在主循环里**非阻塞地读**（配合 `select` 或 `O_NONBLOCK`）。

**选择 B**：直接抄原版的 `socketcan.cpp`（含线程 + select）。

**验收**：能读出帧并打印。

### 第 4 步：抄 can_bus 的 read()（先只做 RM 电机）

只写"读"，不写"写"。目标：把原始字节变成 `ActData.pos/vel/effort`。

```cpp
void decode_rm(const can_frame& f, ActData& d, const ActCoeff& c)
{
  d.q_raw  = (f.data[0] << 8) | f.data[1];
  d.qd_raw = (f.data[2] << 8) | f.data[3];
  int16_t cur = (f.data[4] << 8) | f.data[5];
  d.temp = f.data[6];

  // 多圈
  if (d.seq != 0)
  {
    if (d.q_raw - d.q_last > 4096)       d.q_circle--;
    else if (d.q_raw - d.q_last < -4096) d.q_circle++;
  }
  d.q_last = d.q_raw;
  d.seq++;

  d.pos    = c.act2pos    * (d.q_raw + 8192 * d.q_circle) + d.offset;   // 注意：用 8192！
  d.vel    = c.act2vel    * d.qd_raw;
  d.effort = c.act2effort * cur;
}
```

**验收**：
- 用手正转电机，`pos` 持续增加；反转，持续减少
- `vel` 和你用转速表读到的接近（× 2π/60）
- `effort` 在电机静止时不发力时接近 0

**这一步最容易出错的地方**：

| 现象 | 可能原因 |
| --- | --- |
| `pos` 跳变 | 字节序错了（试 `(data[1]<<8)\| data[0]`） |
| 转过零点后 `pos` 突然回绕 | 忘了多圈计数 |
| `vel` 符号相反 | 电机装反了（在系数里取负，或改接线） |
| `effort` 恒定不变 | 读错了字节 |

### 第 5 步：抄 can_bus 的 write()

目标：能让电机转起来。

```cpp
void send_rm(const ActData& d, const ActCoeff& c, int fd, int can_id)
{
  can_frame f {};
  f.can_id  = 0x200;                      // 帧 0x200 管 0x201~0x204
  f.can_dlc = 8;

  int id = can_id - 0x201;                // 0~3（注意 ActData 里没有 id 字段，得传进来）
  double cmd = c.effort2act * d.exe_effort;
  // 限幅（保留符号）
  if (cmd >  c.max_out) cmd =  c.max_out;
  if (cmd < -c.max_out) cmd = -c.max_out;

  int16_t v = static_cast<int16_t>(cmd);
  f.data[2*id]     = static_cast<uint8_t>(v >> 8);
  f.data[2*id + 1] = static_cast<uint8_t>(v);
  ::write(fd, &f, sizeof(f));
}
```

**验收**（⚠️ 安全第一！）：

```cpp
// 先给一个很小的力矩，确认方向对不对
d.exe_effort = 0.05;                    // 很小的值
// 观察电机是否朝你预期的方向转
// 对了再加大
```

**必须遵守的安全流程**：

```text
1. 电机架空（轮子离地）
2. 给 0 力矩 → 确认能发帧（candump 看到 0x200）
3. 给很小的正力矩 → 看方向
4. 给很小的负力矩 → 看是否反向
5. 逐步加大
```

### 第 6 步：接 ros_control

到这里你已经有"能读能写"的底层了。现在套上 ros_control 的壳。

#### 6.1 最简 RobotHW（先不用 transmission）

```cpp
#include <hardware_interface/robot_hw.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/joint_state_interface.h>

class MyRobotHW : public hardware_interface::RobotHW
{
public:
  MyRobotHW()
  {
    // 关节名 = 电机名（先一对一，不做换算）
    hardware_interface::JointStateHandle state_handle("wheel_joint", &pos_, &vel_, &eff_);
    jnt_state_interface_.registerHandle(state_handle);
    registerInterface(&jnt_state_interface_);

    hardware_interface::JointHandle cmd_handle(jnt_state_interface_.getHandle("wheel_joint"), &cmd_);
    eff_jnt_interface_.registerHandle(cmd_handle);
    registerInterface(&eff_jnt_interface_);
  }

  void read(const ros::Time&, const ros::Duration&) override
  {
    can_.read(frame_);          // 读一帧
    decode_rm(frame_, act_, coeff_);
    pos_ = act_.pos;
    vel_ = act_.vel;
    eff_ = act_.effort;
  }

  void write(const ros::Time&, const ros::Duration&) override
  {
    act_.exe_effort = cmd_;     // 直接用关节指令当电机指令（reduction = 1）
    send_rm(act_, coeff_, can_.fd());
  }

private:
  double pos_{}, vel_{}, eff_{}, cmd_{};
  // ... 省略成员
};
```

**验收**：`rosrun` 起来后能看到 `/joint_states` 有数据；用 `rostopic pub` 给
`/my_controller/command` 一个力矩，电机能动。

#### 6.2 加上 control_loop

抄 `control_loop.cpp` 的三行核心：

```cpp
while (running)
{
  hw.read(ros::Time::now(), dt);
  cm.update(ros::Time::now(), dt);
  hw.write(ros::Time::now(), dt);
  std::this_thread::sleep_until(t0 + 1ms);
}
```

**验收**：`rostopic hz /joint_states` 显示 100Hz（由 controller 的 publish_rate 决定），
`/actuator_states`（如果加了）显示 100Hz。

#### 6.3 加上 transmission

把 `SimpleTransmission` 用起来（不用自己写，ros_control 自带）：

```xml
<transmission name="t">
  <type>transmission_interface/SimpleTransmission</type>
  <actuator name="wheel_motor"><mechanicalReduction>19</mechanicalReduction></actuator>
  <joint name="wheel_joint">
    <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
  </joint>
</transmission>
```

然后在 `init()` 里用 `TransmissionInterfaceLoader`（照抄第 10 章 `setupTransmission`）。

**验收**：把减速比从 19 改成 1，同样的指令，关节力矩读数应该差 19 倍。

### 第 7 步：补全其他部分

按需加：
- **IMU**：抄 `parseImuData` + `can_bus.cpp` 的 IMU 分支（注意**小端**）
- **GPIO**：抄 `gpio_manager`
- **多电机传动**：抄 `multi_actuator_transmission`（记得改掉那个 `static act_num`）
- **参数解析**：抄 `parse.cpp`（可以先用硬编码，跑通了再改成参数化）

### 17.1 复现检查清单

```text
□ can0 已 up，candump 能看到帧
□ 能正确解码 q_raw（手转电机验证）
□ 能正确解码符号（正反转）
□ 多圈计数正确（连续转 3 圈，pos 连续增加 6π）
□ 能发 0x200 帧（candump 能看到自己发的）
□ 小力矩方向正确
□ 限幅有效（给 100 N·m，看 candump 里的值是否被砍到 max_out）
□ /joint_states 有数据且频率正确
□ 控制器能读到关节状态（rostopic echo /controller/state）
□ 关节指令能传到电机（改指令，电机响应变化）
□ 减速比换算正确（对比电机 pos 和 joint pos）
```

### 17.2 常见"卡住"的地方

| 现象 | 排查 |
| --- | --- |
| `candump` 没输出 | 波特率、接线（CAN_H/CAN_L 是否反）、终端电阻（120Ω） |
| `bind` 失败 | `can0` 没 up，或名字写错（`ip link show`） |
| 收到帧但全是 0 | 电机没上电（大疆电机要 24V） |
| 电机嗡嗡响不转 | 力矩太小 / 减速箱卡死 / 使能没给（有些电机要 ID 配置） |
| 转一下就停 | 看 `/actuator_states` 的 `halted`，可能是超时或过温 |
| 位置跳变 | 多圈计数逻辑错，或去重阈值不对 |
| 控制器加载失败 | `controllers:` 的 yaml 段落没加载，或插件名拼错 |

📎 [目录](#目录) ｜ ⬅️ [上一章：第 16 章 全景串联：把 1 毫秒走一遍](#第-16-章-全景串联把-1-毫秒走一遍) ｜ ➡️ [下一章：第 18 章 源码里的小坑与小 bug](#第-18-章-源码里的小坑与小-bug)

---

## 第 18 章 源码里的小坑与小 bug

```text
📄 涉及文件  —（全包复盘）
🎚️ 难度  ★★☆☆☆      🧩 前置  前面全部
🎯 读完你能  知道哪 10 处不能照抄，以及怎么自己找这类问题
```

> **读源码最重要的一课：作者也会写错。**
> 这一章不是"挑刺"，而是让你知道：**哪些地方你必须自己改，哪些地方必须留意**。

### 18.1 严重程度：高（会让程序静默失效或崩溃）

#### 🐛 #1 `init()` 的返回值被忽略

📍 `control_loop.cpp:63`

```cpp
hardware_interface_->init(nh, nh_p);      // 返回 bool，但没接
```

**后果**：CAN 打不开、URDF 缺失、参数错误时，程序**不会退出**，而是带着半初始化的对象继续跑。
表现：机器人完全不动，但 `rosnode list` 显示节点活着，日志里可能只有一条 ERROR。

**修复**：

```cpp
if (!hardware_interface_->init(nh, nh_p))
  throw std::runtime_error("hardware interface init failed");
```

#### 🐛 #2 异常类型不匹配

📍 `rm_hw.cpp:65` vs `control_loop.cpp:56`

```cpp
// 抛出方
throw std::runtime_error(error_message);

// 捕获方
catch (const ros::Exception& e)
```

`ros::Exception` **继承自** `std::runtime_error`（子类）。`catch (子类)` **抓不到父类**。
所以参数缺失时，异常会穿透 `main` → `std::terminate()` → abort。

**现象**：

```text
terminate called after throwing an instance of 'std::runtime_error'
  what():  could not retrieve one of the required parameters ...
Aborted (core dumped)
```

**修复**：

```cpp
catch (const std::exception& e)     // 能接住所有标准异常
```

#### 🐛 #3 配置里缺 `thread_priority`

📍 `config/hw_config_template.yaml`（缺这个字段）+ `control_loop.cpp:49`

```cpp
error += !nh_p.getParam("thread_priority", thread_priority);
```

三个参数只要缺一个就 `throw`。而**本仓库里的 3 份 yaml（`hw_config_template.yaml`、`test_motor.yaml`、`test_imu.yaml`）都没有 `thread_priority`**！

**后果**：照模板配出来的机器人，一启动就 abort（配合 #2，还看不到友好提示）。

**修复**：yaml 里加上

```yaml
rm_hw:
  thread_priority: 10        # 或者 80，视系统权限而定
```

或改代码给它默认值：

```cpp
if (!nh_p.getParam("thread_priority", thread_priority))
  thread_priority = 10;      // 默认值
```

#### 🐛 #4 `parseGpioData` 没有 try/catch

📍 `parse.cpp:400-443`

对比其他 4 个 parse 函数，都有 `try { ... } catch (XmlRpc::XmlRpcException& e) { ... return false; }`，
**只有 `parseGpioData` 没有**。

而它里面有这一行：

```cpp
if (std::string(gpio_datas[it->first]["direction"]) == "in")
```

如果某个 GPIO 配置**漏了 `direction` 字段**，`operator[]` 会插入一个无效节点，
`std::string(...)` 转换时**抛 `XmlRpcException`** → 一路穿透到 `main` → 崩溃。

**修复**：加上字段检查和 try/catch。

#### 🐛 #5 `can_bus.cpp` 里多圈计数用了 8191

📍 `can_bus.cpp:166`

```cpp
act_data.pos = act_coeff.act2pos * static_cast<double>(act_data.q_raw + 8191 * act_data.q_circle) + act_data.offset;
//                                                                        ↑
//                                                                 应该是 8192
```

**后果**：每跨一圈，位置少算 `act2pos ≈ 7.67e-4 rad`（0.044°）。转 100 圈累积误差 4.4°。
对需要绝对位置的云台（Yaw 轴经常转很多圈）影响明显。

**修复**：改成 `8192`。

### 18.2 严重程度：中（特定场景下出错）

#### 🐛 #6 `multi_actuator_transmission` 的速度公式硬编码 `2.0`

📍 `multi_actuator_transmission.h:92`

```cpp
*jnt_data.velocity[0] = ad / (2.0 * jnt_reduction_);
```

**后果**：
- 2 个同向等速电机：正确
- 4 个电机：速度算出来是真实值的 2 倍
- 2 个反向电机（差速）：算出 0（但实际不为 0）

**修复**：按你的机构推导。通用写法可能是 `ad / (act_number_ * jnt_reduction_)`，
但差速机构需要完全不同的公式（要区分"同向"和"反向"）。

#### 🐛 #7 `static unsigned int act_num`

📍 `multi_actuator_transmission_loader.cpp:45`

```cpp
static unsigned int act_num = transmission_info.actuators_.size();
```

`static` 局部变量**只在第一次调用时初始化**。

**后果**：如果 URDF 里有两个 transmission（一个 2 电机、一个 3 电机），
第二个会用第一个的 `act_num`（2）→ 少读一个执行器 → 数据错乱 / 越界。

**修复**：去掉 `static`。

#### 🐛 #8 减速比检查从 `i = 1` 开始

📍 `multi_actuator_transmission.h:64`

```cpp
for (int i = 1; i < act_number_; ++i)     // ← 跳过了 i = 0
```

**后果**：第 0 个执行器的减速比为 0 时不会被检查到。
而 `actuatorToJointPosition` 里有 `(*act_data.position[0] / ar[0])` → **除零**。

**修复**：改成 `i = 0`。

#### 🐛 #9 `read()` 的返回值赋给了 `size_t`

📍 `socketcan.cpp:151`

```cpp
size_t len = read(sock->sock_fd_, &rx_frame, CAN_MTU);
if (len < 0)      // ← 永远为假
  continue;
```

`read()` 返回 `ssize_t`（有符号，失败返回 -1）。赋给 `size_t`（无符号）后，-1 变成 `18446744073709551615`，
所以 `len < 0` **永远不成立**。

**实际影响**：很小（后面还有 `if (handler != nullptr)` 兜底，只是可能处理一帧垃圾数据）。
但这是个**教科书级的类型 bug**，值得记住。

**修复**：`ssize_t len = read(...);`

#### 🐛 #10 字符串拷贝没有长度检查

📍 `socketcan.cpp:68-70`

```cpp
char name[16] = {};  // avoid stringop-truncation
strncpy(name, interface.c_str(), interface.size());
strncpy(interface_request_.ifr_name, name, IFNAMSIZ);
```

如果 `interface` 长度 ≥ 16，第一行 `strncpy` 就**缓冲区溢出**（16 字节的栈数组）。

**实际影响**：CAN 接口名一般是 `can0`~`can9`，不会超。但如果有人把 USB 设备重命名成
`can_very_long_name` 就危险了。

**修复**：

```cpp
if (interface.size() >= IFNAMSIZ) { ROS_ERROR("name too long"); return false; }
```

#### 🐛 #11 `enableImuTrigger` 跨线程写 socket

📍 `hardware_interface.cpp:241`

```cpp
bus->write(&frame);      // 在 service 回调线程里
```

而 `CanBus::write()`（无参版）在控制线程里每秒调用 1000 次。
虽然 `write()` 系统调用本身线程安全，但**帧顺序不可控**，且如果以后加了共享状态就会出问题。

**建议**：加把锁，或者把"待发送的触发帧"放到队列里，由控制线程统一发。

#### 🐛 #12 `joint_limits` 定义在循环外

📍 `parse.cpp:549-550`

```cpp
joint_limits_interface::JointLimits joint_limits;     // 循环外
for (const auto& joint_handle : effort_joint_handles_)
{
  if (joint_limits_interface::getJointLimits(urdf_joint, joint_limits)) ...
}
```

`getJointLimits` 只修改"它认识的字段"，**不认识的字段保留原值**（即上一个关节的值）。

**后果**：如果关节 A 有 `max_effort`、关节 B 没有，那 B 会**继承 A 的 max_effort**。

**修复**：把声明移到循环里。

### 18.3 严重程度：低（代码整洁度 / 潜在隐患）

> 关于第 30 条：`rm_control::RobotStateHandle` 的构造需要 `(std::string name, tf2_ros::Buffer* buffer)`，
> 本包里**从来没构造过它**。所以 `RobotStateInterface` 是个空接口。
> 如果你的控制器 `getHandle("xxx")` 报 "Could not find resource"，先来这里找原因。
> 想修的话，在 `init()` 里补一句（`tf_buffer_` 要自己加成员）：
> ```cpp
> robot_state_interface_.registerHandle(rm_control::RobotStateHandle("robot_state", &tf_buffer_));
> ```


| # | 位置 | 问题 | 影响 |
| --- | --- | --- | --- |
| 13 | `parse.cpp:106-109` | `hasMember("kp2act")` 写了两次，第二个应该是 `"kd2act"`；且都赋给 `kp2act` | kp2act/kd2act 在本包未被使用，暂无影响 |
| 14 | `socketcan.cpp:96` | `while (receiver_thread_running_);` 忙等 | CPU 空转；应该 `pthread_join` |
| 15 | `socketcan.cpp:174-175` | `pthread_setschedparam` 返回值没检查 | 优先级设置失败静默 |
| 16 | `can_bus.cpp` / `parse.cpp` | `new CanBus` / `new LowPassFilter` / `new ImuComplementaryFilter` 从不 delete | 内存泄漏（进程级无害） |
| 17 | `hardware_interface.h:182` | `int thread_priority_;` 未初始化 | 若 `setCanBusThreadPriority` 没被调用，用垃圾值 |
| 18 | `types.h:70` | `LowPassFilter* lp_filter;` 裸指针 | 同上（且阻止了 `unique_ptr` 的更好设计） |
| 19 | `parse.cpp:52` 等 | 用 `ROS_ASSERT` 校验用户配置 | Release 下消失，Debug 下直接 abort |
| 20 | `gpio_manager.cpp` | 没做 `export`；1kHz 下反复 `fopen/fclose` | GPIO 目录不存在就失败；实时性差 |
| 21 | `gpio_manager.cpp:42` | `fd == -1` 时也调用 `close(fd)` | `close(-1)` 返回 EBADF（无害） |
| 22 | `rm_hw.launch:9` | `launch_prefix` 默认值写成 `"true"`（执行 `true` 命令） | 碰巧能用，但不规范（`test_motor.launch` 写对了） |
| 23 | `test_imu.launch` | 没提供 `robot_description` | 依赖 #1 的 bug 才能跑起来 |
| 24 | `test_motor.launch:15` | 把 `.xacro` 当 YAML 加载 | 碰巧能用（整文件变成一个字符串） |
| 25 | `can_bus.cpp:213` | cheetah 的 `lp_filter->input(vel)` 不带时间戳 | 用内部固定 dt，采样不稳时滤波不准 |
| 26 | `can_bus.cpp:189-197` | cheetah 多圈用 `8π` 但与 `q_circle` 的单位搭配不严谨 | 位置精度差（当成纯力矩用时可忽略） |
| 27 | `hardware_interface.cpp:130` | `halted` 判定的 `try/catch` 吞掉异常 | 时钟异常时静默跳过检测 |
| 28 | `publishActuatorState` | 21 个 `push_back` 靠人工保证顺序 | 漏一行 → 后面字段全部错位 |
| 29 | `parse.cpp` | 缺字段只 `ROS_ERROR` 不 `return false` | 系数为 0 → 静默读出全 0 |
| 30 | `hardware_interface.cpp:110` | 注册了 `robot_state_interface_`，但**从不注册任何 `RobotStateHandle`** | 这个接口是空的；依赖它的控制器（`robot_state_controller`）取句柄会失败（见下方说明） |

### 18.4 你应该怎么改（复现时的推荐修正）

如果你要**自己抄一份**，建议做这几个改动（不影响理解，但更正确）：

```cpp
// 1. control_loop.cpp —— 检查返回值
if (!hardware_interface_->init(nh, nh_p))
  throw std::runtime_error("hardware interface init failed");

// 2. rm_hw.cpp —— 捕获所有标准异常
catch (const std::exception& e) { ... }

// 3. can_bus.cpp:166 —— 8191 → 8192
act_data.pos = act_coeff.act2pos * (act_data.q_raw + 8192 * act_data.q_circle) + act_data.offset;

// 4. multi_actuator_transmission_loader.cpp:45 —— 去掉 static
unsigned int act_num = transmission_info.actuators_.size();

// 5. multi_actuator_transmission.h:64 —— i 从 0 开始
for (int i = 0; i < act_number_; ++i)

// 6. socketcan.cpp:151 —— 用 ssize_t
ssize_t len = read(...);

// 7. parse.cpp:106 —— 修正 kd2act
if (it->second.hasMember("kd2act"))
  act_coeff.kd2act = xmlRpcGetDouble(act_coeffs[it->first], "kd2act", 819);

// 8. parse.cpp:549 —— joint_limits 移进循环
for (...) { joint_limits_interface::JointLimits joint_limits; ... }

// 9. 给 thread_priority 一个默认值
if (!nh_p.getParam("thread_priority", thread_priority))
  thread_priority = 10;

// 10. parseGpioData 加 try/catch 和 direction 检查
```

### 18.5 从这些 bug 里能学到什么

| bug | 教训 |
| --- | --- |
| #1 忽略返回值 | **返回 bool 就一定要检查**。C++ 没有"必须检查"的强制（不像 Rust），靠自觉 |
| #2 异常类型 | `catch(子类)` 抓不到父类。跨模块抛/接异常时，用 `std::exception` |
| #3 参数缺失 | **配置和代码要同步演进**。加参数时一定要更新模板 |
| #5 8191/8192 | **魔法数字永远是 bug 之源**。应该写 `constexpr int kCountsPerRev = 8192;` |
| #6 硬编码 2.0 | **"看起来对"的常数最危险**。它只在特定场景成立 |
| #7 static 局部变量 | `static` 在函数里意味着"只初始化一次"，多实例场景必错 |
| #9 size_t | **无符号类型做 `< 0` 判断永远为假**。这是 C++ 高频 bug |
| #10 strncpy | `strncpy` 不保证 `'\0'` 结尾，且不检查目标大小 |
| #11 跨线程写 | **共享资源的写入一定要想清楚谁在写** |
| #12 复用变量 | 循环内外复用结构体时，要确认每个字段都被重写 |

### 18.6 怎么高效地找这类 bug

1. **打开 `-Wall -Wextra`**——本包已经开了 `-Wall -Werror`，但 `-Wextra` 能发现更多。
   `len < 0` 这种问题，`-Wtype-limits`（在 `-Wextra` 里）会直接警告。
2. **用 `clang-tidy` / `cppcheck` 扫一遍**：

   ```bash
   cppcheck --enable=all --inconclusive src/
   ```

3. **看 `git log`**——有些 bug 后来被修了（比如 CHANGELOG 里提到
   "Filter out actuator data with short time difference"，就是第 8 章的去重逻辑）。
4. **跑起来看**：`rostopic echo /actuator_states` 的 `frequency` 字段——
   如果不是 1000，说明去重逻辑或 CAN 有问题。

📎 [目录](#目录) ｜ ⬅️ [上一章：第 17 章 如何自己复现（7 步走）](#第-17-章-如何自己复现7-步走) ｜ ➡️ [下一章：第 19 章 术语速查表](#第-19-章-术语速查表)

---

## 第 19 章 术语速查表

```text
📄 涉及文件  —（速查表）
🎚️ 难度  ★☆☆☆☆      🧩 前置  无
🎯 读完你能  遇到不认识的词能 10 秒内查到
```

### 19.1 ROS / ros_control

| 术语 | 说明 |
| --- | --- |
| **RobotHW** | 硬件抽象基类，实现 `read()` / `write()` |
| **ControllerManager** | 管理控制器（加载、启动、停止、周期调用 `update()`） |
| **Controller** | 控制器插件，在 `update()` 里读状态、算指令 |
| **Interface** | 接口，"业务窗口"，管理一堆 Handle |
| **Handle** | 句柄，"存折"，存名字 + 数据指针 |
| **transmission** | 传动，在 actuator 空间和 joint 空间之间换算 |
| **Actuator** | 执行器（电机本体），单位是原始计数/rpm/电流 |
| **Joint** | 关节，单位是 rad / rad/s / N·m |
| **URDF** | 机器人描述文件（XML），含 link/joint/transmission |
| **xacro** | URDF 的宏语言，能写变量和条件 |
| **pluginlib** | 运行时动态加载插件的机制（`dlopen`） |
| **NodeHandle** | 参数/话题/服务的句柄；`~` 表示私有命名空间 |
| **AsyncSpinner** | 多线程处理 ROS 回调 |
| **RealtimePublisher** | 非阻塞发布器（`trylock`，丢帧不阻塞） |
| **joint_limits_interface** | 关节限幅（硬饱和 / 软限位） |
| **Realtime / SCHED_FIFO** | Linux 实时调度策略，需要 CAP_SYS_NICE |

### 19.2 CAN / 硬件

| 术语 | 说明 |
| --- | --- |
| **CAN** | 差分总线，两线（CAN_H/CAN_L），1Mbps |
| **can_frame** | CAN 帧结构体：`can_id` + `can_dlc` + `data[8]` |
| **can_dlc** | Data Length Code，数据长度（0~8） |
| **socketcan** | Linux 的 CAN 驱动框架，把 CAN 当网络接口 |
| **0x200 / 0x1FF** | RoboMaster 电机的广播控制帧 ID |
| **0x201~0x208** | RoboMaster 电机的反馈帧 ID |
| **q_raw** | 原始编码器值，0~8191（一圈 8192） |
| **qd_raw** | 原始转速，单位 rpm |
| **大端 / 小端** | 高字节在前 / 低字节在前 |
| **多圈计数** | `q_circle`，因为绝对编码器只报圈内位置 |
| **MIT 电机** | 用 16/12/12/12/12 位定点数编码位置/速度/kp/kd/力矩 |

### 19.3 公式速查

```text
【RM 电机读】
pos    = act2pos    * (q_raw + 8192 * q_circle) + offset     ← 注意 8192
vel    = act2vel    * qd_raw
effort = act2effort * cur

【RM 电机写】
cmd     = clamp(effort2act * exe_effort, ±max_out)
data[2i]   = (int16)cmd >> 8
data[2i+1] = (int16)cmd & 0xFF

【SimpleTransmission（N = 减速比）】
joint_pos = act_pos / N + offset
joint_vel = act_vel / N
joint_eff = act_eff * N
act_eff   = joint_eff / N

【MultiActuatorTransmission（n 个执行器）】
τ_joint = jr * Σ(τ_i * ar_i)
ω_joint = Σ(ω_i / ar_i) / (2 * jr)          ← 硬编码 2
θ_joint = (θ_0 / ar_0) / jr + jo
τ_i     = (τ_joint / jr) / (n * ar_i)

【安全判定】
halted = (now - stamp > 0.1s) || (temp > 99°C)

【温度解码（IMU）】
temp_raw = (data[6] << 3) | (data[7] >> 5)      // 11 位
if (temp_raw > 1023) temp_raw -= 2048
temperature = temp_raw * temp_coeff + temp_offset
```

### 19.4 文件索引（按"该先读哪个"排序）

| 顺序 | 文件 | 行数 | 一句话 |
| --- | --- | --- | --- |
| 1 | `package.xml` | 30 | 依赖与插件声明 |
| 2 | `CMakeLists.txt` | 130 | 编出可执行文件 + 插件库 |
| 3 | `rm_hw_loader_plugins.xml` | 11 | 插件映射（name ↔ C++ 类） |
| 4 | `src/rm_hw.cpp` | 73 | 入口：init + spinner + 控制循环 |
| 5 | `include/rm_hw/control_loop.h` | 102 | 控制循环类声明 |
| 6 | `src/control_loop.cpp` | 125 | 1kHz 心跳 + read/ctrl/write |
| 7 | `include/rm_hw/hardware_interface/types.h` | 100 | 4 个核心结构体 |
| 8 | `include/rm_hw/hardware_interface/socketcan.h` | 102 | socket 封装声明 |
| 9 | `src/hardware_interface/socketcan.cpp` | 179 | socket + 接收线程 |
| 10 | `include/rm_hw/hardware_interface/can_bus.h` | 97 | 协议层声明 |
| 11 | `src/hardware_interface/can_bus.cpp` | 277 | **逐字节协议解析（核心）** |
| 12 | `include/rm_hw/hardware_interface/hardware_interface.h` | 221 | 类结构总览 |
| 13 | `src/hardware_interface/parse.cpp` | 616 | YAML → 对象 + 句柄 |
| 14 | `src/hardware_interface/hardware_interface.cpp` | 253 | init / read / write |
| 15 | `include/rm_hw/hardware_interface/gpio_manager.h` | 30 | GPIO 声明 |
| 16 | `src/hardware_interface/gpio_manager.cpp` | 100 | sysfs 读写引脚 |
| 17 | `include/rm_hw/transmission/multi_actuator_transmission.h` | 112 | 多电机传动（含实现） |
| 18 | `include/rm_hw/transmission/multi_actuator_transmission_loader.h` | 23 | loader 声明 |
| 19 | `src/transmission/multi_actuator_transmission_loader.cpp` | 91 | 从 URDF 读配置 |
| 20 | `config/actuator_coefficient.yaml` | 32 | 电机换算系数 |
| 21 | `config/hw_config_template.yaml` | 37 | 硬件配置模板 |
| 22 | `launch/rm_hw.launch` | 23 | 正式启动 |
| 23 | `test/test_motor.*` | 24+29+39 | 单电机测试 |
| 24 | `test/test_imu.*` | 12+24 | IMU 测试 |

### 19.5 最终自测（综合题）

如果你能不看文档回答下面全部问题，你就真的掌握了：

**架构类**
1. 画出 `read → controller → write` 的数据流，标出 transmission 在哪两个位置。
2. 本程序一共开了几条线程？各自负责什么？
3. `Interface` 和 `Handle` 的区别？为什么说"零拷贝"？

**代码类**
4. `ControlLoop::update()` 里为什么用 `sleep_until` 而不用 `sleep_for`？
5. `write()` 里为什么调用两次 `jnt_to_act_effort_->propagate()`？
6. `read()` 里为什么把关节指令清零，而且放在 `read` 而不是 `write`？

**协议类**
7. RM 电机反馈帧 8 个字节各是什么？字节序？
8. `q_circle` 怎么算出来的？阈值为什么是 4096？
9. 0x200 和 0x1FF 分别控制哪些 ID 的电机？0x209 的电机怎么控？
10. IMU 的三个 CAN ID（id, id+1, id+2）分别是什么？哪个是写方向？

**配置类**
11. `yaml` 第一行 `rm_hw:` 和 `ros::init(..., "rm_hw")`、`<node name="rm_hw">` 三者什么关系？
12. `actuator_coefficient.yaml` 的 key（如 `rm_3508`）被谁引用？
13. URDF 的 `<type>` 写的是插件名还是 C++ 类名？

**Debug 类**
14. 电机不动，你按什么顺序排查？（提示：candump → /actuator_states → halted → frequency → cmd/exec）
15. `/actuator_states` 的 `commanded_effort` 和 `executed_effort` 不一致说明什么？

📎 [目录](#目录) ｜ ⬅️ [上一章：第 18 章 源码里的小坑与小 bug](#第-18-章-源码里的小坑与小-bug) ｜ ➡️ [下一章：附录 A 外部链接速查（知识点跳转）](#附录-a-外部链接速查知识点跳转)

---

## 附录 A 外部链接速查（知识点跳转）

> 全部链接都在写这份文档时实际访问过。ROS 1 的 wiki 已经进入归档阶段，但页面仍可访问。

#### A.1 ROS / ros_control

| 知识点 | 链接 | 一句话 |
| --- | --- | --- |
| ros_control 总览 | [wiki.ros.org/ros_control](https://wiki.ros.org/ros_control) | 本包所属框架的地基 |
| hardware_interface | [wiki.ros.org/hardware_interface](https://wiki.ros.org/hardware_interface) | `RobotHW`、各种 Interface/Handle |
| controller_manager | [wiki.ros.org/controller_manager](https://wiki.ros.org/controller_manager) | 加载/切换控制器，`spawner` 工具 |
| transmission_interface | [wiki.ros.org/transmission_interface](https://wiki.ros.org/transmission_interface) | 关节 ⇄ 电机 的换算框架 |
| joint_limits_interface | [wiki.ros.org/joint_limits_interface](https://wiki.ros.org/joint_limits_interface) | 力矩限幅（饱和 / 软限位） |
| realtime_tools | [wiki.ros.org/realtime_tools](https://wiki.ros.org/realtime_tools) | `RealtimePublisher`，实时循环里发话题 |
| pluginlib | [wiki.ros.org/pluginlib](https://wiki.ros.org/pluginlib) | 运行时加载插件的三件套 |
| roscpp 概览 | [wiki.ros.org/roscpp/Overview](https://wiki.ros.org/roscpp/Overview) | 节点、句柄、回调 |
| AsyncSpinner | [wiki.ros.org/roscpp/Overview/Callbacks and Spinning](https://wiki.ros.org/roscpp/Overview/Callbacks%20and%20Spinning) | 多线程处理回调 |
| NodeHandle 私有名 | [wiki.ros.org/roscpp/Overview/NodeHandles](https://wiki.ros.org/roscpp/Overview/NodeHandles) | `~` 就是 `/节点名/` |
| Parameter Server | [wiki.ros.org/Parameter Server](https://wiki.ros.org/Parameter%20Server) | YAML 最终去哪了 |
| rosparam | [wiki.ros.org/rosparam](https://wiki.ros.org/rosparam) | 命令行读写参数 |
| roslaunch XML | [wiki.ros.org/roslaunch/XML](https://wiki.ros.org/roslaunch/XML) | `arg` / `param` / `node` 全标签 |
| xacro | [wiki.ros.org/xacro](https://wiki.ros.org/xacro) | URDF 的宏语言 |
| catkin CMakeLists | [wiki.ros.org/catkin/CMakeLists.txt](https://wiki.ros.org/catkin/CMakeLists.txt) | `catkin_package` 等宏 |
| urdf | [wiki.ros.org/urdf](https://wiki.ros.org/urdf) | 机器人描述格式 |

#### A.2 单位与约定

| 知识点 | 链接 | 一句话 |
| --- | --- | --- |
| REP-103 | [ros.org/reps/rep-0103](https://www.ros.org/reps/rep-0103.html) | ROS 统一用 SI 单位：rad、N·m、m/s² |
| REP-145 | [ros.org/reps/rep-0145](https://www.ros.org/reps/rep-0145.html) | 关节方向的约定（正负怎么定） |

#### A.3 CAN 与 Linux

| 知识点 | 链接 | 一句话 |
| --- | --- | --- |
| CAN 总线 | [Wikipedia: CAN bus](https://en.wikipedia.org/wiki/CAN_bus) | 差分总线、仲裁、帧格式 |
| SocketCAN 文档 | [kernel.org: networking/can](https://www.kernel.org/doc/html/latest/networking/can.html) | `socket(PF_CAN...)` 的全部细节，`CAN_MTU == 16` |
| can(7) | [man7.org: can(7)](https://man7.org/linux/man-pages/man7/can.7.html) | CAN 协议族的 man 手册 |
| socket(2) | [man7.org: socket(2)](https://man7.org/linux/man-pages/man2/socket.2.html) | 建套接字 |
| ioctl(2) | [man7.org: ioctl(2)](https://man7.org/linux/man-pages/man2/ioctl.2.html) | `SIOCGIFINDEX` 查接口索引 |
| bind(2) | [man7.org: bind(2)](https://man7.org/linux/man-pages/man2/bind.2.html) | 绑定到 can0 |
| select(2) | [man7.org: select(2)](https://man7.org/linux/man-pages/man2/select.2.html) | **timeout 会被改写**，每轮必须重设 |
| open(2) | [man7.org: open(2)](https://man7.org/linux/man-pages/man2/open.2.html) | GPIO 通过文件操作 |
| sysfs | [Wikipedia: sysfs](https://en.wikipedia.org/wiki/Sysfs) | "一切皆文件" |
| CMake add_definitions | [cmake.org](https://cmake.org/cmake/help/latest/command/add_definitions.html) | `-Wall -Werror` |
| YAML 规范 | [yaml.org/spec/1.2.2](https://yaml.org/spec/1.2.2/) | 缩进、冒号后空格 |

#### A.4 C++ 语法

| 语法点 | 出现在 | 链接 |
| --- | --- | --- |
| `override` | 第 9 章 | [cppreference](https://en.cppreference.com/w/cpp/language/override) |
| 指定初始化器 `.x = 1` | 第 10、11 章 | [cppreference: aggregate initialization](https://en.cppreference.com/w/cpp/language/aggregate_initialization) |
| `std::unordered_map` | 第 6 章 | [cppreference](https://en.cppreference.com/w/cpp/container/unordered_map) |
| `std::lock_guard` / RAII | 第 7、8 章 | [lock_guard](https://en.cppreference.com/w/cpp/thread/lock_guard) ｜ [RAII](https://en.cppreference.com/w/cpp/language/raii) |
| `std::unique_ptr` / `shared_ptr` | 第 9 章 | [unique_ptr](https://en.cppreference.com/w/cpp/memory/unique_ptr) |
| `std::move` | 第 5、13 章 | [cppreference](https://en.cppreference.com/w/cpp/utility/move) |
| lambda `[&](){}` | 第 5 章 | [cppreference](https://en.cppreference.com/w/cpp/language/lambda) |
| `std::chrono` 时间 | 第 5 章 | [cppreference](https://en.cppreference.com/w/cpp/chrono) |
| `std::thread` | 第 5 章 | [cppreference](https://en.cppreference.com/w/cpp/thread/thread) |
| `std::atomic` | 第 5 章 | [cppreference](https://en.cppreference.com/w/cpp/atomic/atomic) |
| 位运算打包 | 第 8 章 | [cppreference: bitwise](https://en.cppreference.com/w/cpp/language/operator_arithmetic) |
| `dynamic_cast` 等四种 cast | 第 7 章 | [cppreference](https://en.cppreference.com/w/cpp/language/static_cast) |

📎 [目录](#目录) ｜ ⬅️ [上一章：第 19 章 术语速查表](#第-19-章-术语速查表) ｜ ➡️ [下一章：附录 B C++ 语法卡片（本包出现的全部语法点）](#附录-b-c-语法卡片本包出现的全部语法点)

---

## 附录 B C++ 语法卡片（本包出现的全部语法点）

> 每张卡片：**长什么样 → 什么意思 → 在本包哪里出现**。
> 想深入就点链接（对应附录 A.4）。

| # | 语法 | 长什么样 | 意思 | 在哪 |
| --- | --- | --- | --- | --- |
| 1 | `#pragma once` | `#pragma once` | 头文件只 include 一次 | 所有 `.h` |
| 2 | 命名空间 | `namespace rm_hw { ... }` | 防止符号重名 | 所有文件 |
| 3 | 类内默认值 | `int sock_fd_ = -1;` | 不赋值时用这个，避免垃圾值 | 第 7、9 章 |
| 4 | `= default` | `RmRobotHW() = default;` | 让编译器生成默认实现 | 第 9 章 |
| 5 | `override` | `void read(...) override;` | 明确"我在重写虚函数" | 第 9 章 |
| 6 | `explicit` | `explicit GpioManager();` | 禁止隐式转换 | 第 12 章 |
| 7 | 成员初始化列表 | `: nh_(nh), hw_(std::move(hw))` | 函数体前初始化成员 | 第 5、13 章 |
| 8 | 值初始化 | `ActCoeff act_coeff{};` | 全部清零 | 第 10 章 |
| 9 | 指定初始化器 | `ActData{ .name = "a", .pos = 0 }` | 按名字赋值，可读性高 | 第 10、11 章 |
| 10 | `auto` | `auto& act = it->second;` | 让编译器推类型 | 到处 |
| 11 | 范围 for | `for (auto& x : vec)` | 遍历容器 | 到处 |
| 12 | lambda | `[&]() { while (...) update(); }` | 匿名函数，可捕获外部变量 | 第 5 章 |
| 13 | `std::move` | `std::move(handler)` | 转移资源而非拷贝 | 第 5、7、13 章 |
| 14 | 智能指针 | `std::make_shared<T>()` / `unique_ptr<T>` | 自动释放 | 第 4、9 章 |
| 15 | `lock_guard` | `std::lock_guard<std::mutex> g(m_);` | 构造加锁、析构解锁 | 第 7、8 章 |
| 16 | `atomic` | `std::atomic_bool running_;` | 线程安全的读写 | 第 5 章 |
| 17 | `static_cast` | `static_cast<int16_t>(cmd)` | 合理转换（截断） | 第 8 章 |
| 18 | `reinterpret_cast` | `reinterpret_cast<sockaddr*>(&a)` | 二进制重新解释（危险） | 第 7 章 |
| 19 | 位运算 | `(d[0] << 8) \| d[1]` | 拼字节 / 拆字节 | 第 8 章 |
| 20 | 位掩码 | `d[6] & 1` | 取某一位 | 第 8 章 |
| 21 | `try/catch` | `try { ... } catch (std::runtime_error& e) { }` | 异常处理，注意父子类 | 第 5、8 章 |
| 22 | `npos` | `s.find("rm") != std::string::npos` | "找不到" | 第 8、10 章 |
| 23 | 模板函数 | `template<typename T> T minAbs(T a, T b)` | 类型参数化 | `rm_common` |
| 24 | 三元运算 | `(a < 0) ? -1 : 1` | 简写 if | 第 8 章 |
| 25 | `std::fill` | `std::fill(std::begin(d), std::end(d), 0)` | 批量赋 0（安全清零） | 第 8 章 |
| 26 | 函数指针作回调 | `boost::function<void(const can_frame&)>` | 把函数当参数传 | 第 7、8 章 |
| 27 | `boost::bind` | `boost::bind(&CanBus::frameCallback, this, _1)` | 把成员函数变成普通函数 | 第 8 章 |
| 28 | `static` 局部变量 | `static unsigned int n = ...` | 只初始化一次（多实例会出错） | 第 13 章 |
| 29 | 枚举 | `enum GpioType { INPUT, OUTPUT };` | 具名常量 | 第 12 章 |
| 30 | 纯虚函数 | `virtual void f() = 0;` | 接口，子类必须实现 | 第 13 章 |

📎 [目录](#目录) ｜ ⬅️ [上一章：附录 A 外部链接速查（知识点跳转）](#附录-a-外部链接速查知识点跳转) ｜ ➡️ [下一章：附录 C 读这份文档的"最短路径"](#附录-c-读这份文档的最短路径)

---

## 附录 C 读这份文档的"最短路径"

如果你只有 1 小时，按这个顺序看（每段都配了图）：

```text
1. 图 1（0.1）         → 这个包是干什么的
2. 图 2（0.2）         → 三层结构 + 三行心跳
3. 图 19（16.3）       → 1 毫秒里到底发生了什么   ★最重要
4. 图 20（16.5）       → 把所有环节串成一张图
5. 图 20 里看不懂的箭头 → 跳到对应章节（8、11、13 章）
6. 第 18 章的 bug 表    → 知道哪里不能照抄
```

看完这 6 步，你已经能向别人解释清楚 rm_hw 是干什么的了。

📎 [目录](#目录) ｜ ⬅️ [上一章：附录 B C++ 语法卡片（本包出现的全部语法点）](#附录-b-c-语法卡片本包出现的全部语法点) ｜ ➡️ [下一章：结语](#结语)

---

## 结语

这个包看起来有 3000 多行，但**核心只有三件事**：

1. **把 CAN 字节翻译成物理量**（`can_bus.cpp`）
2. **把物理量接进 ros_control**（`hardware_interface.cpp` + `parse.cpp`）
3. **用 1kHz 的节奏驱动上面两件事**（`control_loop.cpp`）

其他文件都是为这三件事服务的"脚手架"。

**复现的建议路径**：从"能 candump"开始，一路做到"能用力矩控一个电机"，
再逐步补 IMU / GPIO / 多电机 / 参数化。**不要跳步**，每一步都要有可验证的结果。

最后提醒三件事：

1. **安全第一**。第一次给力矩一定要小（0.05 N·m），电机架空，手不离电源开关。
2. **怀疑一切**。这份文档列了 30 个问题，还有没列出来的。源码是"当时能用"，不是"永远正确"。
3. **多打日志**。`/actuator_states` 里什么都有，比猜快 100 倍。

祝调试顺利 🚀

📎 [目录](#目录) ｜ ⬅️ [上一章：附录 C 读这份文档的"最短路径"](#附录-c-读这份文档的最短路径)

---
