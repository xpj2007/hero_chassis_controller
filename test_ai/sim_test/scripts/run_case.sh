#!/bin/bash
# 单个测试用例：干净启动 -> 等待控制器 -> 记录 -> 收集现场 -> 彻底清理
# 用法: run_case.sh CASE [PARAMS] [SPAWN_Z] [TIMEOUT_S]
# 说明: PARAMS 为空时用正式 config/controllers_sim.yaml
source "$(dirname "$0")/env.sh"
set -u

CASE=${1:?case name}
PARAMS=${2:-$WS/src/hero_chassis_controller/config/controllers_sim.yaml}
SPAWN_Z=${3:-0.5}
TIMEOUT=${4:-900}
SCEN=$T/scenarios/$CASE.json
[ -f "$SCEN" ] || { echo "找不到场景 $SCEN"; exit 1; }

LOG=$T/logs/${CASE}_launch.log
LPID=""
trap 'kill -KILL ${LPID:-0} 2>/dev/null; "$(dirname "$0")/cleanup.sh"' EXIT INT TERM
"$(dirname "$0")/cleanup.sh"

echo "=== [$CASE] params=$PARAMS spawn_z=$SPAWN_Z"
roslaunch "$T/launch/bringup.launch" params:="$PARAMS" spawn_z:="$SPAWN_Z" \
  gui:=false paused:=true > "$LOG" 2>&1 &
LPID=$!

ok=0
for _ in $(seq 1 240); do
  kill -0 $LPID 2>/dev/null || { echo "[$CASE] roslaunch 退出"; tail -40 "$LOG"; exit 1; }
  if rosservice list 2>/dev/null | grep -q "/controller/hero_chassis_controller/left_front_wheel_pid/set_parameters"; then
    ok=1; break
  fi
  sleep 0.5
done
[ "$ok" = 1 ] || { echo "[$CASE] 控制器未加载"; tail -80 "$LOG"; exit 1; }
echo "=== [$CASE] controller loaded"

# 现场核对：参数实际值（rosparam 走 master，暂停状态也能取）
rosparam dump "$T/data/${CASE}_rosparams.yaml" >/dev/null 2>&1
{
  echo "--- rosservice list (controller related) ---"
  rosservice list 2>/dev/null | grep -E "controller|gazebo/unpause"
} > "$T/logs/${CASE}_controllers.txt"

# Gazebo 会有一个 launcher 和一个真正干活的 gzserver：只取“活着的”不够，
# 要把当前所有非僵尸的 gzserver 进程都统计进去（launcher 的 CPU 近似为 0）。
ps -eo pid,ppid,stat,comm,args | grep -E "gazebo|gzserver|gzclient" | grep -v grep \
  > "$T/logs/${CASE}_procs.txt"
GZPIDS=""
for p in $(pgrep -x gzserver); do
  st=$(awk '{print $3}' /proc/$p/stat 2>/dev/null)
  if [ -n "$st" ] && [ "$st" != "Z" ]; then GZPIDS="$GZPIDS $p"; fi
done
GZPIDS=${GZPIDS# }
GZPID=$(echo "$GZPIDS" | awk '{print $1}')
CPU0=0
for p in $GZPIDS; do CPU0=$((CPU0 + $(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null || echo 0))); done
WALL0=$(date +%s.%N)

python3 "$T/scripts/record.py" --scenario "$SCEN" --out "$T/data/$CASE"
RC=$?

WALL1=$(date +%s.%N)
CPU1=0
for p in $GZPIDS; do CPU1=$((CPU1 + $(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null || echo 0))); done

# 世界已经跑起来，controller_manager 的服务此时才会被 update 线程处理；
# 暂停状态下直接调 list_controllers 会永久阻塞（probe_paused.sh 已验证）。
{
  echo "--- list_controllers (after run, world running) ---"
  timeout -s KILL 10 rosservice call /controller_manager/list_controllers 2>&1
} >> "$T/logs/${CASE}_controllers.txt"
HZ=$(getconf CLK_TCK)
python3 - "$T/data/$CASE" "$CPU0" "$CPU1" "$WALL0" "$WALL1" "$HZ" "$GZPID" <<'PY'
import json, sys
out = sys.argv[1]
c0, c1, w0, w1 = map(float, sys.argv[2:6])
hz = float(sys.argv[6])
pid = sys.argv[7]
wall = w1 - w0
cpu = (c1 - c0) / hz
meta_path = out + ".json"
try:
    meta = json.load(open(meta_path))
except Exception:
    meta = {}
meta["gzserver_pid"] = int(pid) if pid else None
meta["gzserver_cpu_seconds"] = cpu
meta["gzserver_cpu_cores_avg"] = cpu / wall if wall > 0 else None
json.dump(meta, open(meta_path, "w"), indent=2, sort_keys=True)
print("=== gzserver cpu=%.2fs over wall=%.2fs (%.2f cores)" % (cpu, wall, cpu / wall if wall else 0))
PY

ROWS=0; [ -f "$T/data/$CASE.csv" ] && ROWS=$(wc -l < "$T/data/$CASE.csv")
echo "=== [$CASE] recorder rc=$RC rows=$ROWS"

kill -INT $LPID 2>/dev/null
for _ in $(seq 1 20); do kill -0 $LPID 2>/dev/null || break; sleep 0.5; done
kill -KILL $LPID 2>/dev/null
"$(dirname "$0")/cleanup.sh"
echo "=== [$CASE] done"
exit $RC
