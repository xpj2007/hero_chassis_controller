#!/bin/bash
# 实车链路单用例：模拟电机 -> rm_hw -> 控制器 -> 场景驱动/记录 -> 清理
# 用法: run_chain_case.sh CASE [TIMEOUT_S]
source "$(dirname "$0")/env_real.sh"
set -u

CASE=${1:?case name}
TIMEOUT=${2:-300}
LAUNCH_MODE=${3:-test}      # test=test_ai 的等价 bringup, official=正式 run_real.launch
SCEN=$T/scenarios/$CASE.json
[ -f "$SCEN" ] || { echo "找不到场景 $SCEN"; exit 1; }
[ -e /sys/class/net/can0 ] || { echo "can0(vcan) 不存在"; exit 1; }

EMU_LOG=$T/data/${CASE}_emulator.csv
EMU_SUM=$T/data/${CASE}_emulator.json
PAUSE=$T/data/can_pause.flag
LAUNCH_LOG=$T/logs/${CASE}_launch.log
LPID=""
EPID=""

cleanup_all() {
  rm -f "$PAUSE"
  [ -n "$LPID" ] && kill -INT "$LPID" 2>/dev/null
  sleep 1
  [ -n "$LPID" ] && kill -KILL "$LPID" 2>/dev/null
  [ -n "$EPID" ] && kill -TERM "$EPID" 2>/dev/null
  sleep 1
  [ -n "$EPID" ] && kill -KILL "$EPID" 2>/dev/null
  "$(dirname "$0")/cleanup_real.sh"
}
trap cleanup_all EXIT INT TERM

"$(dirname "$0")/cleanup_real.sh"
rm -f "$PAUSE"
echo "=== [$CASE] start emulator on can0"
python3 "$T/scripts/motor_emulator.py" \
  --can can0 \
  --hw-config "$WS/src/hero_chassis_controller/config/hero_hw.yaml" \
  --coeff-file "$WS/src/rm_hw/config/actuator_coefficient.yaml" \
  --log "$EMU_LOG" --summary "$EMU_SUM" \
  --pause-file "$PAUSE" --duration $((TIMEOUT + 60)) \
  > "$T/logs/${CASE}_emulator.log" 2>&1 &
EPID=$!
sleep 0.8
kill -0 $EPID 2>/dev/null || { echo "模拟电机启动失败"; cat "$T/logs/${CASE}_emulator.log"; exit 1; }

echo "=== [$CASE] launch rm_hw + controllers (mode=$LAUNCH_MODE)"
if [ "$LAUNCH_MODE" = official ]; then
  roslaunch hero_chassis_controller run_real.launch rviz:=false keyboard:=false spawn:=true \
    > "$LAUNCH_LOG" 2>&1 &
else
  roslaunch "$T/launch/bringup_real.launch" rviz:=false > "$LAUNCH_LOG" 2>&1 &
fi
LPID=$!

ok=0
for _ in $(seq 1 120); do
  kill -0 $LPID 2>/dev/null || { echo "[$CASE] roslaunch 退出"; tail -60 "$LAUNCH_LOG"; exit 1; }
  if rosservice list 2>/dev/null | grep -q "/controller/hero_chassis_controller/left_front_wheel_pid/set_parameters" \
     && rostopic list 2>/dev/null | grep -q "^/actuator_states$"; then
    ok=1; break
  fi
  sleep 0.5
done
[ "$ok" = 1 ] || { echo "[$CASE] 控制器/actuator_states 未就绪"; tail -80 "$LAUNCH_LOG"; exit 1; }
echo "=== [$CASE] controller loaded"
sleep 1

# CPU 统计（rm_hw 与模拟电机）
RMPID=""
for p in $(pgrep -x rm_hw); do
  st=$(awk '{print $3}' /proc/$p/stat 2>/dev/null)
  [ -n "$st" ] && [ "$st" != "Z" ] && { RMPID=$p; break; }
done
CPU0_RM=$(awk '{print $14+$15}' /proc/$RMPID/stat 2>/dev/null || echo 0)
CPU0_EM=$(awk '{print $14+$15}' /proc/$EPID/stat 2>/dev/null || echo 0)
CPU_T0=$(date +%s.%N)

# 现场快照
rosparam dump "$T/data/${CASE}_rosparams.yaml" >/dev/null 2>&1
{
  echo "--- rosnode list ---"; rosnode list
  echo "--- controller list (before) ---"; timeout -s KILL 10 rosservice call /controller_manager/list_controllers 2>&1
  echo "--- rm_hw node info ---"; timeout -s KILL 10 rosnode info /rm_hw 2>&1
  echo "--- can0 ---"; cat /sys/class/net/can0/type; ls -l /sys/class/net/can0
} > "$T/logs/${CASE}_state_before.txt" 2>&1

echo "=== [$CASE] record scenario"
python3 "$T/scripts/recorder.py" --scenario "$SCEN" --out "$T/data/$CASE" \
  --pause-file "$PAUSE" > "$T/logs/${CASE}_record.log" 2>&1
RC=$?

{
  echo "--- controller list (after) ---"; timeout -s KILL 10 rosservice call /controller_manager/list_controllers 2>&1
} >> "$T/logs/${CASE}_state_before.txt"

# 在杀掉进程之前读 CPU
CPU_T1=$(date +%s.%N)
CPU1_RM=0; [ -n "${RMPID:-}" ] && CPU1_RM=$(awk '{print $14+$15}' /proc/$RMPID/stat 2>/dev/null || echo 0)
CPU1_EM=0; [ -n "${EPID:-}" ] && CPU1_EM=$(awk '{print $14+$15}' /proc/$EPID/stat 2>/dev/null || echo 0)

echo "=== [$CASE] stopping"
kill -INT $LPID 2>/dev/null
for _ in $(seq 1 10); do kill -0 $LPID 2>/dev/null || break; sleep 0.5; done
kill -KILL $LPID 2>/dev/null; LPID=""
kill -TERM $EPID 2>/dev/null
for _ in $(seq 1 10); do kill -0 $EPID 2>/dev/null || break; sleep 0.3; done
kill -KILL $EPID 2>/dev/null; EPID=""
rm -f "$PAUSE"
"$(dirname "$0")/cleanup_real.sh"
trap - EXIT INT TERM

HZ=$(getconf CLK_TCK)
python3 - "$T/data/${CASE}_cpu.json" "${CPU0_RM:-0}" "${CPU1_RM:-0}" "${CPU0_EM:-0}" "${CPU1_EM:-0}" "${CPU_T0}" "${CPU_T1}" "$HZ" <<'PY'
import json,sys
out=sys.argv[1]; c0r,c1r,c0e,c1e,w0,w1,hz = sys.argv[2],sys.argv[3],sys.argv[4],sys.argv[5],float(sys.argv[6]),float(sys.argv[7]),float(sys.argv[8])
wall=w1-w0
r=(float(c1r)-float(c0r))/hz
e=(float(c1e)-float(c0e))/hz
json.dump({"wall":wall,"rm_hw_cpu_seconds":r,"rm_hw_cores_avg":r/wall if wall>0 else None,
           "emulator_cpu_seconds":e,"emulator_cores_avg":e/wall if wall>0 else None,
           "rm_hw_pid":None}, open(out,"w"), indent=2)
print("=== cpu: rm_hw %.2fs (%.2f cores), emulator %.2fs (%.2f cores) over %.1fs" % (r,r/wall if wall else 0,e,e/wall if wall else 0,wall))
PY

ROWS=0; [ -f "$T/data/$CASE.csv" ] && ROWS=$(wc -l < "$T/data/$CASE.csv")
echo "=== [$CASE] recorder rc=$RC rows=$ROWS"
if [ -f "$EMU_SUM" ]; then
  python3 - "$EMU_SUM" <<'PY'
import json,sys
d=json.load(open(sys.argv[1]))
print("=== emulator: cycles=%d avg=%.1fHz p99=%.2fms max=%.2fms rx=%d tx=%d paused=%.2fs"
      % (d["cycles"], d["avg_rate"], d["dt_p99_ms"], d["dt_max_ms"],
         d["rx_cmd"], d["tx_fb"], d["paused_seconds"]))
PY
fi
echo "=== [$CASE] done"
exit $RC
