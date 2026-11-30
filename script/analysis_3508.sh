#!/bin/bash

while read -r line; do
    # 提取 CAN ID
    can_id=$(echo "$line" | awk '{print $3}')
    
    # 判断 ID 是否匹配
    if [ "$can_id" == "$1" ]; then
        data=($(echo "$line" | awk '{print $5, $6, $7, $8, $9, $10, $11, $12}'))
        
        # 角度
        enc=$(( 16#${data[0]} * 256 + 16#${data[1]} ))
        # 转速
        spd=$(( 16#${data[2]} * 256 + 16#${data[3]} ))
        [ $spd -gt 32767 ] && spd=$((spd - 65536))
        # 电流
        cur=$(( 16#${data[4]} * 256 + 16#${data[5]} ))
        [ $cur -gt 32767 ] && cur=$((cur - 65536))
        # 温度
        temp=$(( 16#${data[6]} ))
        # 错误码
        err=$(( 16#${data[7]} ))

        #单位换算
        angle=$(awk "BEGIN{printf \"%.2f\", $enc * 360.0 / 8192.0}")
        current_a=$(awk "BEGIN{printf \"%.2f\", $cur * 20.0 / 16384.0}")
        
        #打印输出
        echo "ID:$can_id | 角度:${angle}° | 转速:$spd RPM | 电流:${current_a} A | 温度:${temp}℃ | 错误:$err"
    fi
done