/**
 * @file    imu_parse.h
 * @brief   ICMM0 / MSPM0 陀螺仪模块上行帧解析器（F407 主机侧）
 *
 * 来源：MSPM0_陀螺仪操作与使用手册 3.10 节 mspm0_parse.c/h。
 * 移植改动：
 *   1. 前缀 mspm0_ 改为 imu_，避免和模块固件符号混用；
 *   2. 增加 imu_parser_consume()，不再由调用者直接改 len；
 *   3. feed() 增加缓冲区越界保护；
 *   4. data() 的短帧判断由 <= 改为 <，修正 5 字节帧会读到校验字节的问题。
 *
 * 纯 C99，无动态内存、无浮点。逐字节喂入，校验失败自动重同步。
 */
#ifndef IMU_PARSE_H
#define IMU_PARSE_H

#include <stdint.h>

/* 帧形态：上电时按模块型号选择，选错会一直解析不到数据 */
#define IMU_FMT_WT      0u  /* 通用格式 1：11 字节，0x55 头 */
#define IMU_FMT_LK6     1u  /* 通用格式 2 · 六轴：11 字节，0x5A 头 */
#define IMU_FMT_LK1     2u  /* 通用格式 2 · 单轴：5 字节，0x5A 头 */

/* 帧类型：三种形态统一编号 */
typedef enum {
    IMU_FRAME_NONE = 0,
    IMU_FRAME_ACC,      /* 加速度：d[0..2] + 温度 */
    IMU_FRAME_GYRO,     /* 角速度：d[0..2] + 温度 */
    IMU_FRAME_ANGLE,    /* 角度：d[0..2]（Roll/Pitch/Yaw）+ 温度 */
    IMU_FRAME_QUAT,     /* 四元数：d[0..3] */
    IMU_FRAME_REG       /* 寄存器读回：d[0..3] */
} imu_frame_t;

typedef struct {
    uint8_t  fmt;       /* IMU_FMT_xxx */
    uint8_t  len;       /* 当前缓存长度；取完数据后必须 consume */
    uint8_t  buf[11];
    uint32_t ok_cnt;    /* 有效帧计数 */
    uint32_t err_cnt;   /* 校验错计数 */
} imu_parser_t;

void    imu_parser_init(imu_parser_t *p, uint8_t fmt);
uint8_t imu_parser_feed(imu_parser_t *p, uint8_t byte);
void    imu_parser_data(const imu_parser_t *p, int16_t d[4]);
void    imu_parser_consume(imu_parser_t *p);

#endif /* IMU_PARSE_H */
