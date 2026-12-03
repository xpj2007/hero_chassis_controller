# legacy_20251123：历史归档（2026-11-23 ~ 11-28）

这里是 hero_chassis_controller 上一轮测试的产物，**仅作历史证据保留**，不是当前结论。
当前有效套件在 [`../sim_test/`](../sim_test/)，结论以 [`../sim_test/REPORT.md`](../sim_test/REPORT.md) 为准。

## 这一轮是什么

- 对象：旧参数 / 旧提交（`config/controllers.yaml`，后来被 `controllers_sim.yaml` 取代）。
- 内容：434 s 主工况 + stale/pidzero/thr1/spawnlow 诊断 + mode0/fc20 A/B，以及参数扫描/打分材料。
- 报告（本目录根下，与 `analysis/` 同级，图片链接仍可用）：
  - `仿真偏差分析与测试报告.md`（主报告，54 KB）
  - `修复后复测报告.md`
  - `重测与标定报告.md`
  - `最优参数.md`
- 产物：
  - `analysis/`：旧图（各 case 的 static/steps/trajectory/overview、compare 对比图）
  - `data/`：旧原始 CSV/JSON（约 721 MB）
  - `logs/`、`.ros/`：旧 roslaunch/记录器日志与 ROS_HOME
  - `scripts/`：旧脚本 `analyze.py`、`record_scenarios.py`、`calibrate_ai.py`、
    `run_session.sh`、`run_ab.sh`、`run_calib.sh`、`tf_check.py` 等
  - `launch/test_bringup.launch`：旧测试 bringup
  - `params/`、`calib/`、`opt/`：旧 A/B 参数、标定结果、参数寻优材料

## 为什么旧脚本不能直接复跑

1. `run_session.sh` / `run_ab.sh` 里硬编码
   `T=/home/ros/catkin_ws/src/hero_chassis_controller/test_ai`，归档后路径变成
   `.../test_ai/legacy_20251123/`，且脚本默认参数指向已删除的 `config/controllers.yaml`。
2. 旧 `test_bringup.launch` 默认读取 `config/controllers.yaml`（该文件已被
   `controllers_sim.yaml` 取代并删除），直接 `roslaunch` 会报 “file does not exist”；
   world 本身仍是 `rm_gazebo/empty.world`，但参数默认值已失效。
3. 旧脚本的数据路径（`test_ai/data/...`）现在位于 `legacy_20251123/data/...`。

所以本目录**只读**：要跑新测试请用 `../sim_test/scripts/run_all.sh`。
旧报告里的 `analysis/...` 图片链接是相对本目录根解析的，移动报告时请保持与 `analysis/`
同级，否则图会断。
