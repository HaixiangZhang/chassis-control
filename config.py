"""项目统一参数入口。

所有脚本的参数、硬件映射、几何尺寸、安全限幅都从这里读取，禁止在业务代码里
散落魔法数字。新增参数请先在此定义并写注释，再在代码中引用。

约定：
- 单位统一：长度 mm，速度 m/s，角速度 rad/s，转速 RPM，时间 s
- 标定后仍不确定的值保持 None，由使用方显式报错，避免带错误参数运行
"""

from __future__ import annotations

import os

# ---------------------------------------------------------------- CAN 适配器
CAN_PORT = os.environ.get("DM_CAN_PORT", "/dev/ttyACM0")
ADAPTER_SERIAL_BAUD = 921600
CAN_BAUD = 1_000_000          # 电机总线速率，掉电后需重新设置

# ---------------------------------------------------------------- 电机映射
# position：车轮位置；sign：正转方向修正（+1/-1），标定后修改
MOTORS = {
    1: {"position": "fl", "sign": 1},
    2: {"position": "fr", "sign": 1},
    3: {"position": "rl", "sign": 1},
    4: {"position": "rr", "sign": 1},
}

# ---------------------------------------------------------------- 底盘几何
# 麦克纳姆轮，单位 mm；测量后填写，未填写前底盘运动学拒绝运行
CHASSIS = {
    "wheel_diameter_mm": None,   # 胶轮外径
    "wheelbase_mm": None,        # 前后轮中心距
    "track_width_mm": None,      # 左右轮中心距
}

# ---------------------------------------------------------------- 协议常量
PULSES_PER_REV = 3200         # 位置命令单位
ENCODER_PER_REV = 65536       # 位置反馈单位
DEFAULT_ACC = 10              # 加速度档位
DEFAULT_RPM = 30              # 默认测试转速

# ---------------------------------------------------------------- 安全限幅
LIMITS = {
    "max_rpm": 60,            # 单轮最大转速
    "max_linear_mps": 0.3,    # 最大线速度
    "max_angular_rps": 1.0,   # 最大角速度
    "watchdog_s": 0.5,        # 指令中断后自动停止时间
}

# ---------------------------------------------------------------- 路径
BRIDGE_LOG = "/tmp/dm_can_bridge.log"
BRIDGE_PID = "/tmp/dm_can_bridge.pid"


def require_chassis() -> dict:
    """返回底盘几何；缺项时报错，避免用占位值跑运动学。"""
    missing = [key for key, value in CHASSIS.items() if value is None]
    if missing:
        raise RuntimeError(f"底盘参数未填写，请在 config.py 的 CHASSIS 中补齐: {missing}")
    return CHASSIS
