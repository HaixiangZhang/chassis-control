# 四轮麦轮步进电机 CAN 控制系统

基于张大头 Emm42 闭环步进电机与达妙 USB2CAN 的四轮底盘控制系统。
当前阶段在 Ubuntu 上完成链路验证与单机控制，后续移植到**单片机 C 语言**实现。

| 阶段 | 状态 |
| --- | --- |
| CAN 链路（1 Mbps / 扩展帧） | ✅ 已验证 |
| 四电机读取（版本/电压/编码器/速度/位置/状态） | ✅ 已验证 |
| 使能 / 速度模式 / 位置模式 | ✅ 已验证 |
| 麦轮底盘运动学 | 🚧 开发中 |
| 单片机 C 实现 | 📋 规划中 |

## 1. 项目简介

- 四台张大头 42 闭环步进电机，麦轮布局，地址 1–4
- 达妙 USB2CAN V3.0 把私有串口协议桥接为 SocketCAN `vcan0`，上层可用
  `candump` / `cansend` / python-can / ROS2
- 提供 `motor_test.py` 直接驱动电机，便于标定与排障
- 协议、参数、开发流程均有独立文档，便于后续用 C 在单片机上复刻

## 2. 功能现状

| 功能 | 入口 | 说明 |
| --- | --- | --- |
| 扫地址 | `./tools/motor_test.py scan` | 扫描 1–16 |
| 读状态 | `./tools/motor_test.py read --id 1` | 电压、编码器、速度、位置、状态 |
| 使能/失能 | `./tools/motor_test.py enable/disable` | 返回 `0x02` 为成功 |
| 速度模式 | `./tools/motor_test.py run --rpm --secs` | 到时自动停止 |
| 位置模式 | `./tools/motor_test.py move --pulses` | 相对/绝对，支持分包 |
| SocketCAN 桥接 | `./tools/start_can.sh` | `vcan0` ↔ `/dev/ttyACM0` |
| 回环自检 | `./tools/test_can.py` | 不依赖电机 |

## 3. 硬件组成

| 部件 | 型号/参数 | 备注 |
| --- | --- | --- |
| 电机 | 张大头 42 闭环步进 ×4 | 固件回复 `03 82`，地址 1–4 |
| CAN 适配器 | 达妙 DM USB2CAN V3.0 | USB `2e88:4603`，CDC ACM |
| 总线 | 经典 CAN，1 Mbps | 扩展帧，两端 120Ω 终端 |
| 底盘 | 四轮麦克纳姆 | 几何参数待填入 `config.py` |

## 4. 软件结构

```
上层应用 / ROS2 / candump / cansend
                ↕
        SocketCAN (vcan0)
                ↕
        dm_can_bridge.py          # USB2CAN 私有协议 ↔ can_frame
                ↕
        /dev/ttyACM0
                ↕
        达妙 USB2CAN V3.0
                ↕
        四台电机（地址 1–4）

motor_test.py ──直接串口──→ USB2CAN（与桥接互斥）
```

## 5. 目录结构

```
code/
├── config.py                  # 统一参数入口（唯一来源）
├── tools/
│   ├── dm_can_bridge.py       # USB2CAN ↔ SocketCAN 桥接
│   ├── motor_test.py          # 电机测试工具
│   ├── test_can.py            # vcan 回环与自检
│   ├── setup_can.sh           # 创建 vcan0（需 sudo）
│   ├── start_can.sh           # 启动桥接
│   └── stop_can.sh            # 停止桥接
├── EMM42_CAN_protocol.md      # 电机 CAN 协议（权威）
├── firmware/
│   └── f407/
│       └── third_party/imu/   # 复用 IMU 驱动（含许可证）
├── DEVELOPMENT_PROTOCOL.md    # 开发规范
├── TODO.md                    # 后续任务清单
├── README.md
├── .githooks/pre-push         # 禁止直推 main
└── .gitignore
```

## 6. 快速开始

### 6.1 依赖

```bash
sudo apt install can-utils python3-serial
python3 -c "import serial; print(serial.__version__)"
```

### 6.2 首次使用

```bash
cd /home/z/Documents/Competitions/gcs/code

# 1) 创建虚拟 CAN 接口（重启后需重新执行）
./tools/setup_can.sh vcan0

# 2) 启动桥接（第 3 个参数为速率索引，0 = 1 Mbps）
./tools/start_can.sh vcan0 /dev/ttyACM0 0

# 3) 观察总线
candump vcan0

# 4) 验证链路
for id in 1 2 3 4; do cansend vcan0 00000${id}00#1F6B; done
```

### 6.3 直接控制电机

`motor_test.py` 占用串口，**运行前先停止桥接**：

```bash
./tools/stop_can.sh

./tools/motor_test.py scan
./tools/motor_test.py read   --id 1
./tools/motor_test.py enable --id 1
./tools/motor_test.py run    --id 1 --rpm 30 --secs 2
./tools/motor_test.py move   --id 1 --pulses 3200 --rpm 20        # 相对 1 圈
./tools/motor_test.py move   --id 1 --pulses 16000 --abs          # 绝对位置
./tools/motor_test.py stop   --id 1
```

### 6.4 常用命令速查

| 目的 | 命令 |
| --- | --- |
| 读版本 | `cansend vcan0 00000100#1F6B` |
| 读电压 | `cansend vcan0 00000100#246B` |
| 读位置 | `cansend vcan0 00000100#366B` |
| 使能 | `cansend vcan0 00000100#F3AB01006B` |
| 30 RPM 正转 | `cansend vcan0 00000100#F600001E0A006B` |
| 停止 | `cansend vcan0 00000100#F60000000A006B` |

## 7. 参数配置

所有可调参数集中在 [config.py](config.py)，业务代码不得硬编码：

| 分组 | 内容 |
| --- | --- |
| CAN | 串口名、适配器波特率、总线速率 |
| 电机 | 地址 → 轮位映射、方向修正 `sign` |
| 底盘 | 轮径、轴距、轮距（未测量时为 `None`，运行运动学前会报错） |
| 协议 | 3200 脉冲/圈、65536 计数/圈、默认加速度与转速 |
| 安全 | 最大转速、最大线速度/角速度、看门狗时间 |

## 8. 电机协议摘要

完整协议见 [EMM42_CAN_protocol.md](EMM42_CAN_protocol.md)。

- 扩展帧，`CAN_ID = (地址 << 8) | 包号`
- 数据段 `[功能码][参数][0x6B]`
- 应答 `[功能码][状态][0x6B]`，`0x02` = 正确执行
- 关键功能码：`0x1F` 版本、`0x24` 电压、`0x35` 速度、`0x36` 位置、
  `0x3A` 状态、`0xF3` 使能、`0xF6` 速度模式、`0xFD` 位置模式
- 长帧按“功能码 + 7 字节”分包，位置命令固定 2 包
- 位置命令 3200 脉冲/圈，位置反馈 65536 计数/圈

## 9. 适配器协议摘要

达妙 USB2CAN 使用 30 字节私有帧：

| 偏移 | 内容 |
| --- | --- |
| 0–1 | `55 AA` |
| 2 | 帧长 `0x1E` |
| 3 | 命令：`0x01` 转发并回状态 / `0x03` 只转发 |
| 4–7 | 发送次数 u32 LE |
| 8–11 | 发送间隔 u32 LE（单位 100 µs） |
| 12 | ID 类型：0 标准帧 / 1 扩展帧 |
| 13–16 | CAN ID u32 LE |
| 17 | 帧类型：0 数据帧 / 1 远程帧 |
| 18 | DLC |
| 19–20 | idAcc / dataAcc |
| 21–28 | data[8] |
| 29 | CRC8（设备暂不校验） |

接收为 16 字节：`AA <cmd> <dlc:6|ide:1|rtr:1> <CANID u32 LE> <data[8]> 55`，
仅 `cmd=0x11` 是 CAN 数据；`0x12/0x02` 为发送状态，`0x13/0x03` 为波特率结果。

CAN 速率设置命令 `55 05 <索引> AA 55`（设备不回复，断电丢失）。索引：
0=1M 1=800k 2=666k 3=500k 4=400k 5=250k 6=200k 7=125k 8=100k 9=80k
10=50k 11=40k 12=20k 13=10k 14=5k。

## 10. 开发规范

完整规范见 [DEVELOPMENT_PROTOCOL.md](DEVELOPMENT_PROTOCOL.md)，核心几条：

- `main` 受保护，**禁止直接推送**，走 `feature/*` 分支 + 合并请求
- 提交用 Conventional Commits，一次只做一件事
- 参数只能来自 `config.py`
- 硬件改动必须注明实机验证条件
- 首次动作测试架空、≤30 RPM、看门狗 0.5 s

## 11. 后续规划：STM32F407 C 实现

主控确定为 **STM32F407**：去掉 PC 与 USB2CAN，通过 CAN 收发器（如 TJA1050 /
SN65HVD230）直接挂在电机总线上。

### 11.1 移植要点

| 项目 | 要求 |
| --- | --- |
| CAN 外设 | 经典 CAN，1 Mbps，扩展帧（29 位 ID），8 字节数据 |
| 位时序 | 按 MCU 主频计算，采样点建议 75%–80% |
| 帧组装 | 复用 `EMM42_CAN_protocol.md` 的命令表与分包规则 |
| 应答处理 | 300 ms 超时、最多重试 2 次、`0x02` 判定成功 |
| 实时性 | 速度指令周期 ≤ 50 ms，看门狗 500 ms 内无指令自动停 |
| 单位 | 与 PC 侧保持一致（3200 脉冲/圈、65536 计数/圈） |

### 11.2 目录规划

```
firmware/
├── f407/
│   ├── third_party/
│   │   └── imu/            # 复用 IMU 驱动（ICMM0/MSPM0，含许可证）
│   │       ├── core/       # imu_parse、imu_protocol
│   │       ├── stm32_hal/  # I2C 驱动、UART DMA/IRQ 示例
│   │       └── licenses/   # 原项目许可证与声明
│   ├── main.c
│   ├── can_port.c/h        # CAN HAL 适配层
│   └── motor_can.c/h       # 电机协议实现（可跨平台复用）
└── motor_can_config.h      # 固件侧参数（对应 config.py）
```

`third_party/imu` 复制自 `opensource/f407_reuse`，仅做了原样搬运，未修改代码；
使用时请先阅读 `licenses/` 下的许可证与声明。

### 11.3 C 编码约定

- C11，禁止动态内存，全部静态分配
- 中断只做收发入队，协议解析放主循环
- 协议层与 HAL 层分离，`motor_can.c` 不直接调用 HAL
- 参数集中在 `motor_can_config.h`，与 `config.py` 字段一一对应
- 对外接口建议：`motor_init / motor_set_speed / motor_set_position /
  motor_read_status / motor_stop_all`
- 移植顺序：单电机读版本 → 四电机读取 → 使能 → 速度 → 位置 → 底盘运动学

## 12. 已知限制

- 适配器私有协议依赖用户态桥接，无法提供原生 CAN 错误状态与硬件时间戳
- 设备侧 CAN 速率断电丢失，桥接启动时重新下发
- `0x42/0x43` 多包回复字段尚未解析
- 状态位 bit1–bit7 含义未完全验证
- 电机参数写入命令（地址、速率、细分）未获取，目前需厂家上位机修改
- 底盘几何参数未填写，运动学尚不可运行

## 13. 故障排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| `lsusb` 无 `2e88:4603` | USB 松动/未供电 | 重插，检查供电 |
| 所有速率发送返回 `0x02` | CAN_H/CAN_L 接反 | 断电对调 |
| 读命令无回复 | 地址错误或速率不对 | `./tools/motor_test.py scan` |
| 桥接启动报串口占用 | `motor_test.py` 仍在运行 | `./tools/stop_can.sh`、`fuser -v /dev/ttyACM0` |
| `vcan0` 不存在 | 重启后丢失 | `./tools/setup_can.sh vcan0` |
| 位置偏差成倍 | 单位混用 | 回看 3200/65536 换算 |
| 命令成功但不动 | 未使能或模式不对 | 先 `enable`，再 `run` |
| 电机不停 | 未发停止/看门狗失效 | `stop`，必要时断电 |

## 14. 安全须知

- 首次动作测试必须架空，轮子离地
- 低速起步（≤30 RPM / ≤0.2 m/s），逐级提升
- 运动脚本必须有超时停止与速度限幅
- 不发送未验证的功能码
- 上电顺序：电机电源 → USB2CAN → 设置 CAN 速率
- `dm_can_bridge.py` 与 `motor_test.py` 不能同时运行

## 15. 文档索引

| 文档 | 内容 |
| --- | --- |
| [EMM42_CAN_protocol.md](EMM42_CAN_protocol.md) | 电机 CAN 协议（权威） |
| [DEVELOPMENT_PROTOCOL.md](DEVELOPMENT_PROTOCOL.md) | 分支、提交、合并、测试规范 |
| [TODO.md](TODO.md) | 后续任务清单与里程碑 |
| [config.py](config.py) | 统一参数入口 |
