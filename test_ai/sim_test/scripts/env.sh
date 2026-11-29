#!/bin/bash
# 容器内环境（仅 test_ai 使用）
export WS=/home/ros/catkin_ws
export T=$WS/src/hero_chassis_controller/test_ai/sim_test
source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_HOME=$T/.ros
export ROS_LOG_DIR=$ROS_HOME/log
mkdir -p "$ROS_LOG_DIR" "$T/data" "$T/logs" "$T/analysis"
