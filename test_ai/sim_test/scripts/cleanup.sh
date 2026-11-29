#!/bin/bash
# 清理容器内残留的 ROS/Gazebo 进程（只清本次测试相关的）
# 注意：pkill -f 的模式不要匹配到测试脚本自身的命令行，否则会自杀
for n in gzserver gzclient rosmaster rosout roslaunch; do
  pkill -KILL -x "$n" 2>/dev/null
done
pkill -KILL -f "[s]pawn_model" 2>/dev/null
pkill -KILL -f "controller_manager/spawner" 2>/dev/null
pkill -KILL -f "[r]m_hw" 2>/dev/null
sleep 1
