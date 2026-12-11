#!/usr/bin/env bash
# 停止后台桥接进程。
set -euo pipefail

PIDFILE="/tmp/dm_can_bridge.pid"

if [ ! -f "$PIDFILE" ]; then
    echo "没有找到 PID 文件，桥接可能未运行"
    exit 0
fi

PID="$(cat "$PIDFILE")"
if ! kill -0 "$PID" 2>/dev/null; then
    echo "进程 $PID 已不存在，清理 PID 文件"
    rm -f "$PIDFILE"
    exit 0
fi

kill -TERM "$PID"
for _ in $(seq 1 20); do
    if ! kill -0 "$PID" 2>/dev/null; then
        rm -f "$PIDFILE"
        echo "桥接已停止"
        exit 0
    fi
    sleep 0.2
done

echo "进程未在 4 秒内退出，强制结束"
kill -KILL "$PID" 2>/dev/null || true
rm -f "$PIDFILE"
