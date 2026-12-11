/**
 * @file    imu_protocol.h
 * @brief   ICMM0 / MSPM0 陀螺仪模块主机侧协议常量与命令构造
 *
 * 依据：MSPM0_IMU-master 的 cfg/proto_std.h、param/param_std.c
 *       以及《MSPM0 陀螺仪操作与使用手册》第 3、5 章。
 *
 * 帧格式（标准格式）：
 *   上行 11 字节：0x55 | TYPE | D1_L D1_H | D2_L D2_H | D3_L D3_H | D4_L D4_H | SUM
 *   下行 5 字节 ：0xFF 0xAA ADDR DATA_L DATA_H
 *   读寄存器   ：0xFF 0xAA 0x27 ADDR 0x00
 *
 * 所有多字节量都是小端、int16 二补码；SUM = 前 10 字节累加取低 8 位。
 */
#ifndef IMU_PROTOCOL_H
#define IMU_PROTOCOL_H

#include <stdint.h>

#define IMU_UART_BAUD           115200u
#define IMU_I2C_ADDR7           0x50u
#define IMU_I2C_ADDR8           (IMU_I2C_ADDR7 << 1)
#define IMU_FRAME_LEN           11u
#define IMU_DOWNLINK_LEN        5u

/* 上行 TYPE */
#define IMU_TYPE_ACC            0x51u
#define IMU_TYPE_GYRO           0x52u
#define IMU_TYPE_ANGLE          0x53u
#define IMU_TYPE_QUAT           0x59u
#define IMU_TYPE_REGVALUE       0x5Fu

/* 寄存器地址（标准格式） */
#define IMU_REG_SAVE            0x00u
#define IMU_REG_CALSW           0x01u
#define IMU_REG_RSW             0x02u
#define IMU_REG_RATE            0x03u
#define IMU_REG_BAUD            0x04u
#define IMU_REG_AXOFFSET        0x05u
#define IMU_REG_AYOFFSET        0x06u
#define IMU_REG_AZOFFSET        0x07u
#define IMU_REG_GXOFFSET        0x08u
#define IMU_REG_GYOFFSET        0x09u
#define IMU_REG_GZOFFSET        0x0Au
#define IMU_REG_IICADDR         0x1Au
#define IMU_REG_LEDOFF          0x1Bu
#define IMU_REG_GYRORANGE       0x20u
#define IMU_REG_ACCRANGE        0x21u
#define IMU_REG_ORIENT          0x23u
#define IMU_REG_AXIS6           0x24u
#define IMU_REG_READADDR        0x27u
#define IMU_REG_VERSION         0x2Eu
#define IMU_REG_FWVER           0x2Fu
#define IMU_REG_AX              0x34u
#define IMU_REG_AY              0x35u
#define IMU_REG_AZ              0x36u
#define IMU_REG_GX              0x37u
#define IMU_REG_GY              0x38u
#define IMU_REG_GZ              0x39u
#define IMU_REG_ROLL            0x3Du
#define IMU_REG_PITCH           0x3Eu
#define IMU_REG_YAW             0x3Fu
#define IMU_REG_GYROBAIS        0x4Cu
#define IMU_REG_PGSCALE         0x50u
#define IMU_REG_GSCALERANGE     0x60u
#define IMU_REG_CALIYAW         0x76u
#define IMU_REG_SETYAW          0x77u
#define IMU_REG_AUTOCAL0        0x7Bu
#define IMU_REG_AUTOCAL1        0x7Cu
#define IMU_REG_AUTOCAL2        0x7Du
#define IMU_REG_BUILD           0x7Eu

/* SAVE 寄存器取值 */
#define IMU_SAVE_PARAM          0x0000u
#define IMU_SAVE_RESTART        0x00FFu
#define IMU_SAVE_FACTORY        0x0001u

/* CALSW 取值 */
#define IMU_CAL_GYROACC         0x0001u
#define IMU_CAL_ANGLEZ          0x0004u

/* RATE 编码 */
#define IMU_RATE_10HZ           0x06u
#define IMU_RATE_100HZ          0x09u
#define IMU_RATE_125HZ          0x0Au
#define IMU_RATE_200HZ          0x0Bu
#define IMU_RATE_ONCE           0x0Cu
#define IMU_RATE_NONE           0x0Du

/* BAUD 编码 */
#define IMU_BAUD_115200         0x06u
#define IMU_BAUD_230400         0x07u
#define IMU_BAUD_460800         0x08u
#define IMU_BAUD_921600         0x09u
#define IMU_BAUD_1M             0x0Au
#define IMU_BAUD_2M             0x0Bu

/* 物理量换算：raw -> 物理量 */
static inline float imu_raw_to_acc(int16_t raw)
{
    return (float)raw * (16.0f / 32768.0f);
}

static inline float imu_raw_to_gyro(int16_t raw)
{
    return (float)raw * (2000.0f / 32768.0f);
}

static inline float imu_raw_to_angle(int16_t raw)
{
    return (float)raw * (180.0f / 32768.0f);
}

static inline float imu_raw_to_temp(int16_t raw)
{
    return (float)raw / 100.0f;
}

static inline float imu_raw_to_quat(int16_t raw)
{
    return (float)raw / 32767.0f;
}

static inline float imu_raw_to_bias(int16_t raw)
{
    return (float)raw / 100.0f;
}

/* 校验与组帧 */
uint8_t  imu_sum8(const uint8_t *p, uint16_t n);
uint16_t imu_build_write(uint8_t reg, uint16_t val, uint8_t out[5]);
uint16_t imu_build_read(uint8_t reg, uint8_t out[5]);
int16_t  imu_frame_i16(const uint8_t *frame, uint8_t idx);

/* 常用命令 */
uint16_t imu_build_save(uint8_t out[5]);
uint16_t imu_build_restart(uint8_t out[5]);
uint16_t imu_build_factory(uint8_t out[5]);
uint16_t imu_build_calse(uint8_t out[5]);
uint16_t imu_build_caliyaw(uint8_t out[5]);
uint16_t imu_build_setyaw(float deg, uint8_t out[5]);

#endif /* IMU_PROTOCOL_H */
