#!/bin/bash

# 获取电机电流
M1=${1:-0}; M2=${2:-0}; M3=${3:-0}; M4=${4:-0}

# 组合命令帧
HEX=$(gawk -v t1=$M1 -v t2=$M2 -v t3=$M3 -v t4=$M4 '
BEGIN {
    Kt = 0.0156223893;
    max_cur = 20.0;
    max_raw = 16384.0;
}

# 计算函数
function calc(v) {
    if (v == 0) return "0000";
    
    raw = int((v) * (max_raw / max_cur) + 0.5);
    
    if (raw > 16384) raw = 16384;
    if (raw < -16384) raw = -16384;
    
    if (raw < 0) raw += 65536;
    return sprintf("%04X", raw);
}

# 执行逻辑
BEGIN {
    printf "%s%s%s%s\n", calc(t1), calc(t2), calc(t3), calc(t4);
}
')

echo "发送: cansend can0 200#$HEX"
# cansend can0 200#$HEX
