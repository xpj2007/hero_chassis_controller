#!/bin/bash
# 快速探针：paused 状态下哪些话题在发布、controller_manager 服务是否响应
source "$(dirname "$0")/env.sh"
"$(dirname "$0")/cleanup.sh"
roslaunch "$T/launch/bringup.launch" gui:=false paused:=true > "$T/logs/probe_launch.log" 2>&1 &
LPID=$!
for _ in $(seq 1 240); do
  rosservice list 2>/dev/null | grep -q "/controller_manager/list_controllers" && break
  sleep 0.5
done
sleep 3
echo "== nodes =="; rosnode list
echo "== echo while paused (timeout 3 each) =="
for t in /odom /joint_states /gazebo/model_states; do
  echo "-- $t"; timeout 3 rostopic echo -n1 $t >/dev/null 2>&1 && echo "OK" || echo "NO DATA"
done
echo "== list_controllers while paused =="
timeout -s KILL 5 rosservice call /controller_manager/list_controllers 2>&1 | head -5; echo "rc=$?"
echo "== unpause =="
timeout 5 rosservice call /gazebo/unpause_physics >/dev/null 2>&1
sleep 3
echo "== list_controllers while running =="
timeout -s KILL 5 rosservice call /controller_manager/list_controllers 2>&1 | head -12; echo "rc=$?"
for t in /odom /joint_states /gazebo/model_states; do
  echo -n "$t: "; timeout 3 rostopic hz $t 2>/dev/null | grep -m1 "average rate" || echo "NO DATA"
done
kill -INT $LPID 2>/dev/null; sleep 5; kill -KILL $LPID 2>/dev/null
"$(dirname "$0")/cleanup.sh"
