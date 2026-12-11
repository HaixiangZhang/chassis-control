#!/usr/bin/env bash
# 创建并启用用于桥接的虚拟 CAN 接口（需要 root）。
# 用法: ./tools/setup_can.sh [接口名]   默认 vcan0
set -euo pipefail

IFACE="${1:-vcan0}"

for mod in can can_raw vcan; do
    sudo modprobe "$mod"
done

if ip link show "$IFACE" >/dev/null 2>&1; then
    echo "接口 $IFACE 已存在，未做改动："
    ip -d link show "$IFACE"
    exit 0
fi

sudo ip link add dev "$IFACE" type vcan
sudo ip link set "$IFACE" up
ip -details link show "$IFACE"

echo
echo "提示：该接口是虚拟接口，不能用于配置真实 CAN 波特率。"
echo "设备侧 CAN 波特率请用: ./tools/test_can.py --set-baud <索引>"
