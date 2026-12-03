#!/bin/bash
# 清理实车链路测试进程；不要动 can0（vcan 由外部准备）
T=${T:-/home/ros/catkin_ws/src/hero_chassis_controller/test_ai/real_sim_test}
for n in roslaunch rosmaster rosout; do pkill -KILL -x "$n" 2>/dev/null; done
pkill -KILL -f "[r]m_hw" 2>/dev/null
pkill -KILL -f "controller_manager/spawner" 2>/dev/null
pkill -KILL -f "[m]otor_emulator.py" 2>/dev/null
rm -f "$T/data/can_pause.flag" 2>/dev/null
sleep 0.5
