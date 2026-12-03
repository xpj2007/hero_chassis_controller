#!/bin/bash
# 手工探针：启动模拟电机 + 真实 rm_hw + 控制器，验证链路是否通
source "$(dirname "$0")/env_real.sh"
set -u
"$(dirname "$0")/cleanup_real.sh"

EMU_LOG=$T/data/probe_emulator.csv
EMU_SUM=$T/data/probe_emulator.json

python3 "$T/scripts/motor_emulator.py" \
  --can can0 --hw-config "$WS/src/hero_chassis_controller/config/hero_hw.yaml" \
  --coeff-file "$WS/src/rm_hw/config/actuator_coefficient.yaml" \
  --log "$EMU_LOG" --summary "$EMU_SUM" --duration 90 \
  > "$T/logs/probe_emulator.log" 2>&1 &
EPID=$!
sleep 0.8
roslaunch "$T/launch/bringup_real.launch" rviz:=false > "$T/logs/probe_launch.log" 2>&1 &
LPID=$!

for _ in $(seq 1 120); do
  kill -0 $LPID 2>/dev/null || { echo "roslaunch died"; tail -60 "$T/logs/probe_launch.log"; kill $EPID; exit 1; }
  if rosservice list 2>/dev/null | grep -q "/controller/hero_chassis_controller/left_front_wheel_pid/set_parameters"; then break; fi
  sleep 0.5
done
sleep 2
echo "== nodes =="; rosnode list
echo "== controller =="; rosservice call /controller_manager/list_controllers 2>&1 | head -30
echo "== topics =="; rostopic list | grep -E "odom|joint|actuator|tf|cmd_vel"
echo "== hz =="; timeout 4 rostopic hz /odom /joint_states /actuator_states /tf 2>&1 | grep -E "topic|average rate" | head -12
echo "== actuator_states once =="; timeout 3 rostopic echo -n1 /actuator_states | head -50
echo "== joint_states once =="; timeout 3 rostopic echo -n1 /joint_states | head -25
echo "== drive 0.3 m/s =="
timeout 3 rostopic pub -r 50 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3}}' >/dev/null 2>&1
sleep 1
echo "== odom =="; timeout 3 rostopic echo -n1 /odom | head -30
echo "== joint_states =="; timeout 3 rostopic echo -n1 /joint_states | head -25
echo "== actuator_states =="; timeout 3 rostopic echo -n1 /actuator_states | head -45
timeout 2 rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}' >/dev/null 2>&1
kill -INT $LPID 2>/dev/null; sleep 3; kill -KILL $LPID 2>/dev/null
kill -TERM $EPID 2>/dev/null; sleep 1; kill -KILL $EPID 2>/dev/null
"$(dirname "$0")/cleanup_real.sh"
echo "== probe done =="
