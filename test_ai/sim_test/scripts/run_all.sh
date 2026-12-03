#!/bin/bash
# 串行跑完整测试矩阵（每次用独立 roslaunch，跑完彻底清理，避免互相污染）
# 用法: run_all.sh [case ...]   不带参数则跑全部
source "$(dirname "$0")/env.sh"
set -u

CFG=$WS/src/hero_chassis_controller/config/controllers_sim.yaml
M0=$T/params/mode0.yaml
PZ=$T/params/pidzero.yaml

ALL_CASES="default_static lowspawn_static pidzero_static mode0_steps mode0_sweep mode0_square mode0_circle mode1_world mode1_arc cmd_timeout mode0_stress"
CASES="${*:-$ALL_CASES}"

case_params() {
  case "$1" in
    default_static|lowspawn_static|mode1_world|mode1_arc|cmd_timeout) echo "$CFG" ;;
    mode0_*) echo "$M0" ;;
    pidzero_static) echo "$PZ" ;;
    *) echo "$CFG" ;;
  esac
}
case_z() {
  case "$1" in
    lowspawn_static) echo "0.1466" ;;
    *) echo "0.5" ;;
  esac
}

mkdir -p "$T/logs" "$T/data"
SUMMARY=$T/logs/run_all.log
: > "$SUMMARY"
for c in $CASES; do
  P=$(case_params "$c")
  Z=$(case_z "$c")
  echo "########## $c  params=$(basename "$P")  spawn_z=$Z  $(date -Is)" | tee -a "$SUMMARY"
  timeout 900 "$T/scripts/run_case.sh" "$c" "$P" "$Z" 800 2>&1 | tee -a "$SUMMARY" | tail -5
  rc=${PIPESTATUS[0]}
  echo "########## $c rc=$rc" | tee -a "$SUMMARY"
done
echo "ALL DONE $(date -Is)" | tee -a "$SUMMARY"
