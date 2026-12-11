#!/usr/bin/env python3
"""测试工具：

1. 默认：在 SocketCAN 接口上做一次发送-接收回环校验（不需要硬件）。
   示例: ./test_can.py -i vcan0 --id 123 --data 1122334455667788

2. --set-baud <索引>：向 USB2CAN 发送 CAN 波特率设置命令并等待结果。
   索引: 0=1000k 1=800k 2=666k 3=500k 4=400k 5=250k 6=200k
         7=125k 8=100k 9=80k 10=50k 11=40k 12=20k 13=10k 14=5k

3. --ping：向 USB2CAN 发送握手/心跳命令并打印原始回复。

串口命令格式见 usb-2-can 帧格式文档：55 05 <索引> AA 55 / 55 04 AA 55。
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
import time

import serial

CAN_EFF_FLAG = 0x80000000
CAN_SFF_MASK = 0x7FF


def open_raw(interface: str) -> socket.socket:
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((interface,))
    return sock


def parse_id(text: str) -> tuple[int, bool]:
    value = int(text, 16)
    if value > CAN_SFF_MASK:
        return value, True
    return value, False


def vcan_roundtrip(interface: str, can_id: int, extended: bool, payload: bytes) -> bool:
    tx = open_raw(interface)
    rx = open_raw(interface)
    rx.settimeout(1.0)
    try:
        cid = can_id | (CAN_EFF_FLAG if extended else 0)
        tx.send(struct.pack("<IB3x8s", cid, len(payload), payload.ljust(8, b"\x00")))
        raw = rx.recv(16)
    except (OSError, socket.timeout) as exc:
        print(f"[FAIL] 未收到回环帧：{exc}")
        return False
    finally:
        tx.close()
        rx.close()

    got_id, dlc, data = struct.unpack("<IB3x8s", raw)
    expected = can_id | (CAN_EFF_FLAG if extended else 0)
    ok = got_id == expected and dlc == len(payload) and data[: len(payload)] == payload
    status = "PASS" if ok else "FAIL"
    print(
        f"[{status}] {interface} id=0x{got_id & 0x1FFFFFFF:X} dlc={dlc} "
        f"data={data[:dlc].hex()}（期望 id=0x{can_id:X} data={payload.hex()}）"
    )
    print("提示：这是电脑内部回环，不代表达妙硬件已参与通信。")
    return ok


def send_serial_command(
    device: str, baud: int, command: bytes, expect_cmd: int, allow_no_reply: bool = False
) -> bool:
    try:
        ser = serial.Serial(device, baud, timeout=0.2)
    except (serial.SerialException, OSError) as exc:
        print(f"[FAIL] 打开 {device} 失败：{exc}")
        return False

    try:
        print(f"发送: {command.hex(' ')}")
        ser.write(command)
        deadline = time.monotonic() + 1.0
        buf = bytearray()
        while time.monotonic() < deadline and len(buf) < 16:
            buf.extend(ser.read(ser.in_waiting or 1))
    finally:
        ser.close()

    if not buf:
        if allow_no_reply:
            print("[PASS] 命令已发送（该固件不回复波特率设置命令，属正常）")
            return True
        print("[FAIL] 1 秒内无回复（检查设备是否已连接、是否被其它程序占用）")
        return False

    print(f"收到: {bytes(buf).hex(' ')}")
    for i, byte in enumerate(buf):
        if byte == 0xAA and i + 15 < len(buf) and buf[i + 15] == 0x55:
            cmd = buf[i + 1]
            if cmd == expect_cmd:
                print("[PASS] 命令执行成功")
                return True
            print(f"[FAIL] 回复命令 0x{cmd:02X}，期望 0x{expect_cmd:02X}")
            return False
    print("[FAIL] 未能在回复中定位完整 16 字节帧")
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description="USB2CAN 桥接测试工具")
    parser.add_argument("-i", "--interface", default="vcan0", help="SocketCAN 接口，默认 vcan0")
    parser.add_argument("-d", "--device", default="/dev/ttyACM0", help="串口设备，默认 /dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=921600, help="串口波特率字段，默认 921600")
    parser.add_argument("--id", default="123", help="CAN ID（十六进制），默认 123")
    parser.add_argument("--data", default="1122334455667788", help="数据字节（十六进制），默认 1122334455667788")
    parser.add_argument("--set-baud", type=int, metavar="索引", help="设置设备 CAN 波特率")
    parser.add_argument("--ping", action="store_true", help="发送握手/心跳命令")
    args = parser.parse_args()

    if args.set_baud is not None:
        if not 0 <= args.set_baud <= 14:
            print("索引范围 0..14")
            return 2
        command = bytes((0x55, 0x05, args.set_baud, 0xAA, 0x55))
        return (
            0
            if send_serial_command(args.device, args.baud, command, 0x13, allow_no_reply=True)
            else 1
        )

    if args.ping:
        return 0 if send_serial_command(args.device, args.baud, bytes((0x55, 0x04, 0xAA, 0x55)), 0x00) else 1

    can_id, extended = parse_id(args.id)
    payload = bytes.fromhex(args.data)
    if len(payload) > 8:
        print("经典 CAN 数据最多 8 字节")
        return 2
    return 0 if vcan_roundtrip(args.interface, can_id, extended, payload) else 1


if __name__ == "__main__":
    sys.exit(main())
