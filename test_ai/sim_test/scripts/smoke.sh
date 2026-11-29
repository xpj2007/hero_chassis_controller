#!/bin/bash
# 冒烟测试：验证 headless Gazebo + rm_robot_hw_sim + 控制器插件能正常加载与运动
source "$(dirname "$0")/env.sh"
set -u
"$(dirname "$0")/cleanup.sh"
LOG=$T/logs/smoke_launch.log
roslaunch "$T/launch/bringup.launch" > "$LOG" 2>&1 &
LPID=$!
ok=0
for _ in $(seq 1 240); do
  kill -0 $LPID 2>/dev/null || { echo "roslaunch died"; tail -50 "$LOG"; exit 1; }
  if rosservice list 2>/dev/null | grep -q "/controller/hero_chassis_controller/left_front_wheel_pid/set_parameters"; then ok=1; break; fi
  sleep 0.5
done
[ "$ok" = 1 ] || { echo "controller not loaded"; tail -80 "$LOG"; exit 1; }
echo "== controller loaded =="
rosservice call /gazebo/unpause_physics >/dev/null
sleep 4
echo "== rates =="
timeout 8 rostopic hz /odom /joint_states /gazebo/model_states 2>&1 | grep -E "topic|average rate" | head -12
echo "== pub 0.3 m/s =="
timeout 3 rostopic pub -r 50 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' >/dev/null 2>&1
sleep 1
echo "== odom =="; timeout 3 rostopic echo -n1 /odom | head -30
echo "== joint_states =="; timeout 3 rostopic echo -n1 /joint_states | head -30
echo "== gt =="; timeout 3 rostopic echo -n1 /gazebo/model_states | head -30
echo "== zero =="
timeout 2 rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}' >/dev/null 2>&1
kill -INT $LPID 2>/dev/null
for _ in $(seq 1 30); do kill -0 $LPID 2>/dev/null || break; sleep 0.5; done
kill -KILL $LPID 2>/dev/null
"$(dirname "$0")/cleanup.sh"
echo "== smoke done =="
