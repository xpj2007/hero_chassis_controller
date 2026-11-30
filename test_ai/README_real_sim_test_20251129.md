# 2026-11-29 实车链路模拟测试（索引）

本轮验证 `src/hero_chassis_controller` 的**实车链路**能否完整跑通。没有真实电机：
用正式 `run_real.launch` + `rm_hw` + `can0`(vcan) + 一个 M3508/C620 模拟电机脚本，
把 `/cmd_vel → 控制器 → rm_hw → CAN → 电机 → 反馈 → 关节 → odom/tf` 整条链路跑起来。

- 主报告：[`real_sim_test/REPORT.md`](real_sim_test/REPORT.md)
- 复现说明：[`real_sim_test/README.md`](real_sim_test/README.md)
- 汇总表：[`real_sim_test/analysis/aggregate.md`](real_sim_test/analysis/aggregate.md)
- 完整性核对：[`real_sim_test/analysis/verify_real.json`](real_sim_test/analysis/verify_real.json)
- 模拟电机脚本：[`real_sim_test/scripts/motor_emulator.py`](real_sim_test/scripts/motor_emulator.py)

## 结论速览

| 项目 | 结果 |
|---|---|
| 正式 `run_real.launch` | **跑通**（`chain_official` 用例） |
| 4 个电机 | ID `0x201~0x204` 全部在线，反馈 997–1003 Hz，`halted=false` |
| 传动/单位 | `joint=act/19.2032` 中位数 1.0000；`joint_effort=act_effort×19.2032` 中位数 1.000 |
| 控制器闭环 | 0.3 m/s：关节 −1.3%、odom −1.3%；1.0 m/s：−2.9%；0 fatal / 0 cycle warning |
| cmd 超时 | **无看门狗**：1 帧 0.3 m/s 后沉默 8 s，仍走 2.057 m（P0） |
| CAN 反馈丢失 | `rm_hw` 0.110 s 置 halted；控制器积分饱和到 5 N·m；恢复瞬间关节速度 6.722 rad/s（目标 2.623，2.56×），0.165 s 恢复（P1） |
| 实车里程计 | `controllers_real.yaml` 的 `k/r` 仍为 0，回退名义值，未标定（P1） |

完整问题清单与修改建议见主报告第 5 节。
