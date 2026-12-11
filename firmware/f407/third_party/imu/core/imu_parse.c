/**
 * @file    imu_parse.c
 * @brief   ICMM0 / MSPM0 陀螺仪模块上行帧解析器实现
 */
#include "imu_parse.h"

void imu_parser_init(imu_parser_t *p, uint8_t fmt)
{
    uint8_t i;

    p->fmt = (fmt <= IMU_FMT_LK1) ? fmt : IMU_FMT_WT;
    p->len = 0u;
    p->ok_cnt = 0u;
    p->err_cnt = 0u;
    for (i = 0u; i < (uint8_t)sizeof p->buf; i++) {
        p->buf[i] = 0u;
    }
}

void imu_parser_consume(imu_parser_t *p)
{
    p->len = 0u;
}

/**
 * @brief 把 buf[2..9] 拼成 4 个 int16（小端）；短帧缺位补 0。
 *
 * 注意：帧最后一个字节是 SUM，不能当数据。5 字节帧只有 d[0] 有效。
 */
void imu_parser_data(const imu_parser_t *p, int16_t d[4])
{
    uint8_t i;

    for (i = 0u; i < 4u; i++) {
        uint8_t lo = (uint8_t)(2u + i * 2u);
        if ((uint8_t)(lo + 1u) < p->len) {
            d[i] = (int16_t)((uint16_t)p->buf[lo]
                             | ((uint16_t)p->buf[lo + 1u] << 8));
        } else {
            d[i] = 0;
        }
    }
}

/* 通用格式 1 的类型码 */
static uint8_t wt_type(uint8_t t)
{
    switch (t) {
        case 0x51u: return (uint8_t)IMU_FRAME_ACC;
        case 0x52u: return (uint8_t)IMU_FRAME_GYRO;
        case 0x53u: return (uint8_t)IMU_FRAME_ANGLE;
        case 0x59u: return (uint8_t)IMU_FRAME_QUAT;
        case 0x5Fu: return (uint8_t)IMU_FRAME_REG;
        default:    return (uint8_t)IMU_FRAME_NONE;
    }
}

/* 通用格式 2 的类型码（六轴 CC 是加速度，单轴 CC 是索引读回） */
static uint8_t lk_type(uint8_t fmt, uint8_t t)
{
    switch (t) {
        case 0xAAu: return (uint8_t)IMU_FRAME_GYRO;
        case 0xBBu: return (uint8_t)IMU_FRAME_ANGLE;
        case 0xCCu: return (uint8_t)((fmt == IMU_FMT_LK6)
                                     ? IMU_FRAME_ACC : IMU_FRAME_REG);
        case 0xDDu: return (uint8_t)((fmt == IMU_FMT_LK6)
                                     ? IMU_FRAME_QUAT : IMU_FRAME_NONE);
        case 0xEEu: return (uint8_t)((fmt == IMU_FMT_LK6)
                                     ? IMU_FRAME_REG : IMU_FRAME_NONE);
        default:    return (uint8_t)IMU_FRAME_NONE;
    }
}

uint8_t imu_parser_feed(imu_parser_t *p, uint8_t b)
{
    uint8_t need;
    uint8_t sum = 0u;
    uint8_t i;
    uint8_t head;

    /* 调用者忘了 consume 时保护缓冲区，避免 buf[11] 越界 */
    if (p->len >= (uint8_t)sizeof p->buf) {
        p->err_cnt++;
        p->len = 0u;
    }

    /* 找帧头：格式 1 = 0x55，格式 2 = 0x5A */
    if (p->len == 0u) {
        head = (p->fmt == IMU_FMT_WT) ? 0x55u : 0x5Au;
        if (b == head) {
            p->buf[p->len++] = b;
        }
        return (uint8_t)IMU_FRAME_NONE;
    }

    p->buf[p->len++] = b;
    need = (p->fmt == IMU_FMT_LK1) ? 5u : 11u;

    if (p->len < need) {
        return (uint8_t)IMU_FRAME_NONE;
    }

    for (i = 0u; i < (uint8_t)(need - 1u); i++) {
        sum = (uint8_t)(sum + p->buf[i]);
    }
    if (sum != p->buf[need - 1u]) {
        p->err_cnt++;
        p->len = 0u;            /* 丢弃并重新找帧头 */
        return (uint8_t)IMU_FRAME_NONE;
    }

    /* 保留 buf 供 imu_parser_data() 取数，取完由调用者 consume */
    {
        uint8_t type = p->buf[1];
        uint8_t ret = (p->fmt == IMU_FMT_WT)
                      ? wt_type(type) : lk_type(p->fmt, type);
        p->ok_cnt++;
        p->len = need;
        return ret;
    }
}
