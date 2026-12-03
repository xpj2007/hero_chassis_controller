#!/bin/bash

current_speed=$1
cmd_speed=$(awk "BEGIN {printf \"%.4f\", $current_speed * 0.07625}")

rostopic pub -r 10 /cmd_vel geometry_msgs/Twist \
  "{linear: {x: $cmd_speed, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"



