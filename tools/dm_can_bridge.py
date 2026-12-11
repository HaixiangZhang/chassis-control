#!/usr/bin/env python3
"""达妙 USB2CAN V3.0 <-> SocketCAN 用户态桥接。

原厂固件（USB VID:PID 2e88:4603）通过 CDC ACM 串口 /dev/ttyACM0 使用私有
二进制协议，不支持 SLCAN。本程序在该串口与一个 SocketCAN 接口（默认 vcan0）
之间双向转发经典 CAN 数据帧，上层程序（ROS2 / candump / cansend / python-can）
无需感知硬件差异。

协议来源：usb-2-can/communication-protocol/USB 转CAN 帧格式.xlsx、
usb-2-can 开源上位机 can.cs、motor-sdk/Python例程/u2can/DM_CAN.py。

发送帧（PC -> 设备，共 30 字节）：
    55 AA 1E <cmd>
    sendTimes u32 LE | interval u32 LE (单位 100us)
    idType u8 (0=标准帧 1=扩展帧) | canId u32 LE
    frameType u8 (0=数据帧 1=远程帧) | dlc u8 | idAcc u8 | dataAcc u8
    data[8] | crc8

接收帧（设备 -> PC，共 16 字节）：
    AA <cmd> <dlc:6|ide:1|rtr:1> <canId u32 LE> <data[8]> 55
    仅 cmd=0x11 携带 CAN 数据；0x00 心跳，0x12/0x02 发送结果，0x13/0x03 波特率结果。

注意：本桥接只做用户态转发，无法提供原生 CAN 控制器的错误状态、硬件时间戳
与位时序配置能力。
"""

from __future__ import annotations

import argparse
import logging
import queue
import signal
import socket
import struct
import sys
import threading
import time

import serial

LOG = logging.getLogger("dm_can_bridge")

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
CAN_SFF_MASK = 0x000007FF

TX_FRAME_LEN = 30
RX_FRAME_LEN = 16
RX_HEADER = 0xAA
RX_TAIL = 0x55

CMD_CAN_RX = 0x11          # 接收成功
CMD_HEARTBEAT = 0x00
CMD_TX_FAIL = 0x02
CMD_TX_OK = 0x12
CMD_BAUD_FAIL = 0x03
CMD_BAUD_OK = 0x13
CMD_ERROR = 0xEE

CMD_SEND_ONCE_NO_ACK = 0x03   # 转发 CAN 帧且不返回发送状态


def crc8_reflected(data: bytes) -> int:
    """与上位机 CRC_8 一致：反射多项式 0x8C，初值 0。设备底层暂不校验。"""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x01:
                crc = ((crc >> 1) ^ 0x8C) & 0xFF
            else:
                crc >>= 1
    return crc


def build_tx_frame(
    can_id: int,
    extended: bool,
    rtr: bool,
    data: bytes,
    send_times: int = 1,
    interval_100us: int = 1,
    cmd: int = CMD_SEND_ONCE_NO_ACK,
) -> bytes:
    dlc = len(data)
    if dlc > 8:
        raise ValueError(f"经典 CAN 数据长度不能超过 8 字节，实际 {dlc}")
    body = struct.pack(
        "<IIBIBBBB",
        send_times,
        interval_100us,
        1 if extended else 0,
        can_id,
        1 if rtr else 0,
        dlc,
        0,
        0,
    )
    frame = bytes((0x55, 0xAA, TX_FRAME_LEN, cmd)) + body + data.ljust(8, b"\x00")
    # 上位机对含末尾占位字节的整帧计算 CRC，此处保持一致
    return frame + bytes((crc8_reflected(frame + b"\x00"),))


class FrameParser:
    """从串口字节流中切出 16 字节接收帧。"""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, chunk: bytes) -> list[bytes]:
        self._buf.extend(chunk)
        frames: list[bytes] = []
        while True:
            start = self._buf.find(RX_HEADER)
            if start < 0:
                self._buf.clear()
                break
            if start:
                del self._buf[:start]
            if len(self._buf) < RX_FRAME_LEN:
                break
            if self._buf[RX_FRAME_LEN - 1] != RX_TAIL:
                del self._buf[:1]
                continue
            frames.append(bytes(self._buf[:RX_FRAME_LEN]))
            del self._buf[:RX_FRAME_LEN]
        if len(self._buf) > 4096:
            del self._buf[:-RX_FRAME_LEN]
        return frames


class Bridge:
    def __init__(
        self,
        interface: str,
        device: str,
        serial_baud: int,
        can_baud_index: int | None = None,
        queue_size: int = 2048,
    ) -> None:
        self.interface = interface
        self.device = device
        self.serial_baud = serial_baud
        self.can_baud_index = can_baud_index

        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((interface,))
        self.sock.settimeout(0.2)

        self.ser: serial.Serial | None = None
        self.tx_queue: queue.Queue[bytes] = queue.Queue(maxsize=queue_size)
        self.stop_event = threading.Event()
        self.stats = {"to_can": 0, "to_host": 0, "dropped": 0, "serial_errors": 0}

    # ---------- 串口 ----------
    def _connect_serial(self) -> bool:
        try:
            self.ser = serial.Serial(
                self.device,
                self.serial_baud,
                timeout=0.1,
                write_timeout=1.0,
            )
            LOG.info("已连接 %s（CDC ACM，波特率字段对 CDC 无效）", self.device)
            if self.can_baud_index is not None:
                # 55 05 <索引> AA 55：设备侧 CAN 速率，断电后会丢失，每次连接都要设
                self.ser.write(bytes((0x55, 0x05, self.can_baud_index, 0xAA, 0x55)))
                time.sleep(0.1)
                self.ser.reset_input_buffer()
                LOG.info("已下发 CAN 波特率索引 %d", self.can_baud_index)
            return True
        except (serial.SerialException, OSError) as exc:
            LOG.error("打开 %s 失败：%s", self.device, exc)
            self.ser = None
            return False

    def _close_serial(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001 - 关闭失败无需中断桥接
                pass
            self.ser = None

    def _serial_rx_loop(self) -> None:
        parser = FrameParser()
        while not self.stop_event.is_set():
            if self.ser is None or not self.ser.is_open:
                if not self._connect_serial():
                    self.stop_event.wait(1.0)
                    continue
            try:
                head = self.ser.read(1)
                waiting = self.ser.in_waiting
                chunk = head + (self.ser.read(waiting) if waiting else b"")
            except (serial.SerialException, OSError) as exc:
                LOG.error("串口读取异常：%s", exc)
                self.stats["serial_errors"] += 1
                self._close_serial()
                parser = FrameParser()
                continue
            if not chunk:
                continue
            for frame in parser.feed(chunk):
                self._handle_device_frame(frame)

    def _handle_device_frame(self, frame: bytes) -> None:
        cmd = frame[1]
        flags = frame[2]
        dlc = flags & 0x3F
        extended = bool(flags & 0x40)
        rtr = bool(flags & 0x80)

        if cmd == CMD_CAN_RX:
            if dlc > 8:
                LOG.warning("设备上报 DLC=%d 超过 8，已截断", dlc)
                dlc = 8
            can_id = struct.unpack_from("<I", frame, 3)[0]
            can_id &= CAN_EFF_MASK if extended else CAN_SFF_MASK
            if extended:
                can_id |= CAN_EFF_FLAG
            if rtr:
                can_id |= CAN_RTR_FLAG
            payload = frame[7 : 7 + dlc].ljust(8, b"\x00")
            try:
                # struct can_frame: can_id(u32) + dlc(u8) + pad(3) + data(8) = 16 字节
                self.sock.send(struct.pack("<IB3x8s", can_id, dlc, payload))
            except OSError as exc:
                LOG.error("写入 %s 失败：%s", self.interface, exc)
                return
            self.stats["to_host"] += 1
            LOG.debug("CAN->host id=0x%X dlc=%d data=%s", can_id, dlc, payload[:dlc].hex())
        elif cmd == CMD_ERROR:
            LOG.error("设备通讯错误，错误码 0x%02X", frame[2])
        elif cmd in (CMD_TX_OK, CMD_TX_FAIL):
            LOG.debug("设备发送状态：%s", "成功" if cmd == CMD_TX_OK else "失败")
        elif cmd in (CMD_BAUD_OK, CMD_BAUD_FAIL):
            LOG.info("设备波特率设置：%s", "成功" if cmd == CMD_BAUD_OK else "失败")
        elif cmd == CMD_HEARTBEAT:
            LOG.debug("设备心跳")
        else:
            LOG.debug("未识别命令 0x%02X：%s", cmd, frame.hex())

    def _serial_tx_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                frame = self.tx_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            if self.ser is None or not self.ser.is_open:
                # 串口未就绪时丢弃，避免旧帧在恢复后突发
                self.stats["dropped"] += 1
                continue
            try:
                self.ser.write(frame)
            except (serial.SerialException, OSError) as exc:
                LOG.error("串口写入异常：%s", exc)
                self.stats["serial_errors"] += 1
                self._close_serial()

    # ---------- SocketCAN ----------
    def _handle_socket_frame(self, raw: bytes) -> None:
        can_id, dlc, payload = struct.unpack("<IB3x8s", raw)
        if can_id & CAN_ERR_FLAG:
            return
        if dlc > 8:
            LOG.warning("丢弃 DLC=%d 的帧（设备仅支持经典 CAN）", dlc)
            self.stats["dropped"] += 1
            return
        extended = bool(can_id & CAN_EFF_FLAG)
        rtr = bool(can_id & CAN_RTR_FLAG)
        can_id &= CAN_EFF_MASK if extended else CAN_SFF_MASK
        frame = build_tx_frame(can_id, extended, rtr, payload[:dlc])
        try:
            self.tx_queue.put_nowait(frame)
        except queue.Full:
            self.stats["dropped"] += 1
            LOG.warning("发送队列已满，丢弃 id=0x%X", can_id)
            return
        self.stats["to_can"] += 1
        LOG.debug("host->CAN id=0x%X dlc=%d data=%s", can_id, dlc, payload[:dlc].hex())

    def run(self) -> None:
        threading.Thread(target=self._serial_rx_loop, name="serial-rx", daemon=True).start()
        threading.Thread(target=self._serial_tx_loop, name="serial-tx", daemon=True).start()
        LOG.info("桥接已启动：%s <-> %s", self.interface, self.device)
        while not self.stop_event.is_set():
            try:
                raw = self.sock.recv(16)
            except socket.timeout:
                continue
            except OSError as exc:
                LOG.error("读取 %s 失败：%s", self.interface, exc)
                break
            if len(raw) < 16:
                continue
            self._handle_socket_frame(raw)

    def stop(self) -> None:
        if not self.stop_event.is_set():
            LOG.info("正在停止桥接")
            self.stop_event.set()

    def close(self) -> None:
        self._close_serial()
        self.sock.close()
        LOG.info(
            "统计：host->CAN %d 帧，CAN->host %d 帧，丢弃 %d 帧，串口异常 %d 次",
            self.stats["to_can"],
            self.stats["to_host"],
            self.stats["dropped"],
            self.stats["serial_errors"],
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="达妙 USB2CAN V3.0 <-> SocketCAN 用户态桥接")
    parser.add_argument("-i", "--interface", default="vcan0", help="SocketCAN 接口名，默认 vcan0")
    parser.add_argument("-d", "--device", default="/dev/ttyACM0", help="串口设备，默认 /dev/ttyACM0")
    parser.add_argument(
        "-b",
        "--baud",
        type=int,
        default=921600,
        help="串口波特率字段，默认 921600；CDC ACM 下不影响实际速率",
    )
    parser.add_argument("-v", "--verbose", action="store_true", help="打印每帧详情")
    parser.add_argument(
        "--can-baud",
        type=int,
        default=None,
        metavar="索引",
        help="设备侧 CAN 速率索引（0=1M 3=500k 5=250k 7=125k），连接时自动下发",
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )

    try:
        bridge = Bridge(args.interface, args.device, args.baud, args.can_baud)
    except OSError as exc:
        LOG.error("绑定 %s 失败（接口是否已创建？）：%s", args.interface, exc)
        return 1

    def _handler(signum, _frame):
        LOG.info("收到信号 %s", signum)
        bridge.stop()

    signal.signal(signal.SIGINT, _handler)
    signal.signal(signal.SIGTERM, _handler)

    try:
        bridge.run()
    finally:
        bridge.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
