#!/usr/bin/env bash
# 后台启动 USB2CAN -> SocketCAN 桥接。
# 用法: ./tools/start_can.sh [接口名] [串口设备] [CAN波特率索引]
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IFACE="${1:-vcan0}"
DEVICE="${2:-/dev/ttyACM0}"
CAN_BAUD="${3:-0}"
PIDFILE="/tmp/dm_can_bridge.pid"
LOGFILE="/tmp/dm_can_bridge.log"

if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
    echo "桥接已在运行，PID $(cat "$PIDFILE")"
    exit 1
fi

ip link show "$IFACE" >/dev/null 2>&1 || {
    echo "接口 $IFACE 不存在，请先执行: ./tools/setup_can.sh $IFACE" >&2
    exit 1
}

[ -e "$DEVICE" ] || {
    echo "串口 $DEVICE 不存在，请检查 USB 连接" >&2
    exit 1
}

nohup python3 "$DIR/dm_can_bridge.py" -i "$IFACE" -d "$DEVICE" --can-baud "$CAN_BAUD" >>"$LOGFILE" 2>&1 &
echo $! >"$PIDFILE"
sleep 0.5

if kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
    echo "桥接已启动，PID $(cat "$PIDFILE")，日志 $LOGFILE"
    tail -n 5 "$LOGFILE"
else
    echo "桥接启动失败，日志内容：" >&2
    tail -n 20 "$LOGFILE" >&2
    rm -f "$PIDFILE"
    exit 1
fi
