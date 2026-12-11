#!/usr/bin/env python3
"""张大头 Emm42 V5 电机 CAN 测试工具（经达妙 USB2CAN）。

协议要点（实机验证）：
  - 扩展帧，CAN ID = (电机地址 << 8) | 包号
  - 数据段 = [功能码][数据...][0x6B]
  - 命令回帧 = [功能码][命令状态][0x6B]，命令状态 0x02 = 命令正确且已执行

注意：本工具独占 /dev/ttyACM0，运行前必须先停止桥接（./stop_can.sh）。

用法示例：
    ./motor_test.py scan
    ./motor_test.py read --id 1
    ./motor_test.py enable --id 1
    ./motor_test.py disable --id 1
    ./motor_test.py run --id 1 --rpm 30 --secs 2
    ./motor_test.py move --id 1 --pulses 65536 --rpm 30
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import serial

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

import config
from dm_can_bridge import FrameParser, build_tx_frame

BAUD_INDEX = {
    1000000: 0, 800000: 1, 666666: 2, 500000: 3, 400000: 4, 250000: 5,
    200000: 6, 125000: 7, 100000: 8, 80000: 9, 50000: 10, 40000: 11,
    20000: 12, 10000: 13, 5000: 14,
}

CMD_VER = 0x1F
CMD_VBUS = 0x24
CMD_ENC = 0x31
CMD_VEL = 0x35
CMD_POS = 0x36
CMD_FLAG = 0x3A
CMD_ENABLE = 0xF3
CMD_VEL_CTRL = 0xF6
CMD_POS_CTRL = 0xFD
CHECKSUM = 0x6B
PULSES_PER_REV = config.PULSES_PER_REV       # 位置命令单位（默认 16 细分）
ENCODER_PER_REV = config.ENCODER_PER_REV     # 0x36 位置反馈单位

FLAG_BITS = [
    (0x01, "使能"), (0x02, "到位"), (0x04, "堵转"), (0x08, "堵转保护"),
    (0x10, "失步"), (0x20, "超速"), (0x40, "超温"), (0x80, "保留"),
]


def bridge_running() -> bool:
    try:
        with open("/tmp/dm_can_bridge.pid", encoding="utf-8") as fh:
            pid = int(fh.read().strip())
        os.kill(pid, 0)
        return True
    except (OSError, ValueError):
        return False


class MotorBus:
    def __init__(self, port: str, can_baud: int | None) -> None:
        self.ser = serial.Serial(port, 921600, timeout=0.05)
        self.parser = FrameParser()
        if can_baud is not None:
            self.ser.write(bytes([0x55, 0x05, BAUD_INDEX[can_baud], 0xAA, 0x55]))
            time.sleep(0.4)

    def close(self) -> None:
        self.ser.close()

    def _collect(self, seconds: float) -> list[bytes]:
        frames: list[bytes] = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            chunk = self.ser.read(1)
            pending = self.ser.in_waiting
            if pending:
                chunk += self.ser.read(pending)
            if chunk:
                frames += self.parser.feed(chunk)
        return frames

    def _send(self, addr: int, data: bytes, wait: float = 0.3) -> list[bytes]:
        """发送逻辑帧。超过 8 字节时按 7 字节分包，每包重复功能码，包号在 ID 低字节。"""
        if len(data) <= 8:
            self.ser.write(build_tx_frame(addr << 8, True, False, data, 1, 1, cmd=0x01))
        else:
            code, payload = data[0], data[1:]
            for index in range(0, len(payload), 7):
                chunk = bytes([code]) + payload[index:index + 7]
                self.ser.write(build_tx_frame((addr << 8) | (index // 7), True, False,
                                              chunk, 1, 1, cmd=0x01))
                time.sleep(0.02)
        return self._collect(wait)

    def read(self, addr: int, code: int, extra: bytes = b"", wait: float = 0.3) -> bytes:
        """发送只读命令，返回去掉校验的完整数据段（含功能码，多包已拼接）。"""
        frames = self._send(addr, bytes([code]) + extra + bytes([CHECKSUM]), wait)
        packets: list[tuple[int, bytes]] = []
        for frame in frames:
            if frame[1] != 0x11:          # 0x11 才是 CAN 数据
                continue
            cid = int.from_bytes(frame[3:7], "little")
            if cid >> 8 != addr:
                continue
            packets.append((cid & 0xFF, frame[7:7 + (frame[2] & 0x3F)]))
        packets.sort()
        return b"".join(data for _, data in packets)

    def command(self, addr: int, data: bytes, wait: float = 0.3) -> int | None:
        """发送控制命令，返回命令状态字节（0x02 表示正确执行）。"""
        frames = self._send(addr, data, wait)
        for frame in frames:
            if frame[1] != 0x11:
                continue
            cid = int.from_bytes(frame[3:7], "little")
            if cid >> 8 != addr:
                continue
            payload = frame[7:7 + (frame[2] & 0x3F)]
            if len(payload) == 3 and payload[-1] == CHECKSUM:
                return payload[1]
        return None

    # ---------- 查询 ----------
    def version(self, addr: int) -> str:
        raw = self.read(addr, CMD_VER)
        return raw[1:-1].hex(" ") if raw else ""

    def vbus(self, addr: int) -> float | None:
        raw = self.read(addr, CMD_VBUS)
        return int.from_bytes(raw[1:3], "big") / 1000 if len(raw) >= 4 else None

    def encoder(self, addr: int) -> int | None:
        raw = self.read(addr, CMD_ENC)
        return int.from_bytes(raw[1:3], "big") if len(raw) >= 4 else None

    def speed(self, addr: int) -> int | None:
        raw = self.read(addr, CMD_VEL)
        return int.from_bytes(raw[2:4], "big") if len(raw) >= 5 else None

    def position(self, addr: int) -> int | None:
        raw = self.read(addr, CMD_POS)
        return int.from_bytes(raw[2:6], "big") if len(raw) >= 7 else None

    def status(self, addr: int) -> int | None:
        raw = self.read(addr, CMD_FLAG)
        return raw[1] if len(raw) >= 3 else None

    # ---------- 控制 ----------
    def enable(self, addr: int, state: bool, sync: bool = False) -> int | None:
        return self.command(addr, bytes([CMD_ENABLE, 0xAB, int(state), int(sync), CHECKSUM]))

    def velocity(self, addr: int, rpm: int, acc: int = 10, direction: int = 0,
                 sync: bool = False) -> int | None:
        rpm = max(0, min(rpm, 5000))
        data = bytes([CMD_VEL_CTRL, direction & 0x01, rpm >> 8, rpm & 0xFF,
                      acc & 0xFF, int(sync), CHECKSUM])
        return self.command(addr, data)

    def stop(self, addr: int, acc: int = 10) -> int | None:
        return self.velocity(addr, 0, acc)

    def move(self, addr: int, pulses: int, rpm: int = 30, acc: int = 10,
             direction: int = 0, absolute: bool = False) -> int | None:
        pulses = max(0, min(pulses, 0xFFFFFFFF))
        data = bytes([CMD_POS_CTRL, direction & 0x01, rpm >> 8, rpm & 0xFF, acc & 0xFF,
                      (pulses >> 24) & 0xFF, (pulses >> 16) & 0xFF,
                      (pulses >> 8) & 0xFF, pulses & 0xFF,
                      int(absolute), 0, CHECKSUM])
        return self.command(addr, data, wait=0.35)

    def wait_standstill(self, addr: int, timeout: float) -> bool:
        end = time.monotonic() + timeout
        stable = 0
        while time.monotonic() < end:
            if self.speed(addr) == 0:
                stable += 1
                if stable >= 2:
                    return True
            else:
                stable = 0
            time.sleep(0.2)
        return False


def format_status(value: int) -> str:
    bits = [name for mask, name in FLAG_BITS if value & mask]
    return f"0x{value:02X} ({'/'.join(bits) if bits else '无标志'})"


def main() -> int:
    parser = argparse.ArgumentParser(description="张大头 Emm42 V5 电机 CAN 测试工具")
    parser.add_argument("-p", "--port", default=config.CAN_PORT)
    parser.add_argument("--can-baud", type=int, default=config.CAN_BAUD,
                        help="CAN 速率，默认取 config.CAN_BAUD（设为 0 表示不重新配置）")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("scan", help="扫描地址 1-16 的电机")

    p_read = sub.add_parser("read", help="读取电压/编码器/速度/位置/状态")
    p_read.add_argument("--id", type=int, required=True)

    for name in ("enable", "disable", "status", "stop"):
        p = sub.add_parser(name)
        p.add_argument("--id", type=int, required=True)

    p_run = sub.add_parser("run", help="速度模式点动（到时自动停止）")
    p_run.add_argument("--id", type=int, required=True)
    p_run.add_argument("--rpm", type=int, default=30)
    p_run.add_argument("--acc", type=int, default=10)
    p_run.add_argument("--dir", type=int, default=0, choices=[0, 1])
    p_run.add_argument("--secs", type=float, default=2.0)

    p_move = sub.add_parser("move", help="位置模式运动")
    p_move.add_argument("--id", type=int, required=True)
    p_move.add_argument("--pulses", type=int, required=True)
    p_move.add_argument("--rpm", type=int, default=30)
    p_move.add_argument("--acc", type=int, default=10)
    p_move.add_argument("--dir", type=int, default=0, choices=[0, 1])
    p_move.add_argument("--abs", action="store_true", help="绝对位置（默认相对）")
    p_move.add_argument("--timeout", type=float, default=15.0)

    args = parser.parse_args()

    if bridge_running():
        print("错误：桥接正在运行，串口被占用。请先执行 ./stop_can.sh", file=sys.stderr)
        return 1

    can_baud = args.can_baud or None
    try:
        bus = MotorBus(args.port, can_baud)
    except serial.SerialException as exc:
        print(f"错误：无法打开串口 {args.port}，请检查适配器是否插入：{exc}",
              file=sys.stderr)
        return 1
    try:
        if args.cmd == "scan":
            found = []
            for addr in range(1, 17):
                ver = bus.version(addr)
                if ver:
                    found.append(addr)
                    print(f"地址 {addr:2d}: 版本 {ver}")
            print(f"共发现 {len(found)} 台: {found}")
            return 0 if found else 2

        addr = args.id
        if args.cmd == "read":
            vbus = bus.vbus(addr)
            enc = bus.encoder(addr)
            speed = bus.speed(addr)
            pos = bus.position(addr)
            flag = bus.status(addr)
            print(f"电机 {addr}  版本 {bus.version(addr)}")
            print(f"  母线电压 {vbus:.2f} V" if vbus is not None else "  母线电压 无响应")
            print(f"  编码器   {enc}" if enc is not None else "  编码器   无响应")
            print(f"  速度     {speed} RPM" if speed is not None else "  速度     无响应")
            print(f"  位置     {pos}" if pos is not None else "  位置     无响应")
            print(f"  状态     {format_status(flag)}" if flag is not None else "  状态     无响应")
            return 0

        if args.cmd in ("enable", "disable"):
            state = args.cmd == "enable"
            status = bus.enable(addr, state)
            print(f"电机 {addr} {'使能' if state else '失能'}：{ack_text(status)}")
            time.sleep(0.2)
            flag = bus.status(addr)
            print(f"  当前状态 {format_status(flag)}" if flag is not None else "  状态无响应")
            return 0 if status == 0x02 else 3

        if args.cmd == "status":
            flag = bus.status(addr)
            print(f"电机 {addr} 状态 {format_status(flag)}" if flag is not None
                  else f"电机 {addr} 无响应")
            return 0 if flag is not None else 2

        if args.cmd == "stop":
            status = bus.stop(addr)
            print(f"电机 {addr} 停止：{ack_text(status)}")
            return 0 if status == 0x02 else 3

        if args.cmd == "run":
            if args.secs <= 0:
                print("错误：--secs 必须大于 0", file=sys.stderr)
                return 1
            status = bus.velocity(addr, args.rpm, args.acc, args.dir)
            print(f"电机 {addr} 启动 {args.rpm} RPM：{ack_text(status)}")
            if status != 0x02:
                return 3
            deadline = time.monotonic() + args.secs
            while time.monotonic() < deadline:
                time.sleep(0.3)
                print(f"  {bus.speed(addr)} RPM")
            bus.stop(addr)
            time.sleep(0.4)
            print(f"已停止，残余速度 {bus.speed(addr)} RPM，位置 {bus.position(addr)}")
            return 0

        if args.cmd == "move":
            start = bus.position(addr)
            status = bus.move(addr, args.pulses, args.rpm, args.acc, args.dir, args.abs)
            print(f"电机 {addr} 目标 {args.pulses} 脉冲：{ack_text(status)}")
            if status != 0x02:
                return 3
            if bus.wait_standstill(addr, args.timeout):
                end = bus.position(addr)
                if start is not None and end is not None:
                    if args.abs:
                        theory = args.pulses * ENCODER_PER_REV / PULSES_PER_REV
                        print(f"已到位，位置 {start} -> {end}，"
                              f"理论绝对位置 {theory:.0f}")
                    else:
                        theory = args.pulses * ENCODER_PER_REV / PULSES_PER_REV
                        print(f"已到位，位置 {start} -> {end}（Δ={end - start}），"
                              f"理论位移 {theory:.0f} 计数")
                return 0
            print("超时未停稳，发送停止命令")
            bus.stop(addr)
            return 4
    finally:
        bus.close()
    return 0


def ack_text(status: int | None) -> str:
    if status is None:
        return "无应答"
    return "成功" if status == 0x02 else f"状态 0x{status:02X}"


if __name__ == "__main__":
    sys.exit(main())
