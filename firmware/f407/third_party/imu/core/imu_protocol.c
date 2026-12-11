/**
 * @file    imu_protocol.c
 * @brief   ICMM0 / MSPM0 陀螺仪模块主机侧协议实现
 */
#include "imu_protocol.h"

uint8_t imu_sum8(const uint8_t *p, uint16_t n)
{
    uint8_t s = 0u;
    uint16_t i;

    for (i = 0u; i < n; i++) {
        s = (uint8_t)(s + p[i]);
    }
    return s;
}

uint16_t imu_build_write(uint8_t reg, uint16_t val, uint8_t out[5])
{
    out[0] = 0xFFu;
    out[1] = 0xAAu;
    out[2] = reg;
    out[3] = (uint8_t)(val & 0xFFu);
    out[4] = (uint8_t)(val >> 8);
    return IMU_DOWNLINK_LEN;
}

uint16_t imu_build_read(uint8_t reg, uint8_t out[5])
{
    out[0] = 0xFFu;
    out[1] = 0xAAu;
    out[2] = IMU_REG_READADDR;
    out[3] = reg;
    out[4] = 0x00u;
    return IMU_DOWNLINK_LEN;
}

int16_t imu_frame_i16(const uint8_t *frame, uint8_t idx)
{
    uint8_t lo = (uint8_t)(2u + idx * 2u);

    return (int16_t)((uint16_t)frame[lo]
                     | ((uint16_t)frame[lo + 1u] << 8));
}

uint16_t imu_build_save(uint8_t out[5])
{
    return imu_build_write(IMU_REG_SAVE, IMU_SAVE_PARAM, out);
}

uint16_t imu_build_restart(uint8_t out[5])
{
    return imu_build_write(IMU_REG_SAVE, IMU_SAVE_RESTART, out);
}

uint16_t imu_build_factory(uint8_t out[5])
{
    return imu_build_write(IMU_REG_SAVE, IMU_SAVE_FACTORY, out);
}

uint16_t imu_build_calse(uint8_t out[5])
{
    return imu_build_write(IMU_REG_CALSW, IMU_CAL_GYROACC, out);
}

uint16_t imu_build_caliyaw(uint8_t out[5])
{
    return imu_build_write(IMU_REG_CALIYAW, 0x0000u, out);
}

uint16_t imu_build_setyaw(float deg, uint8_t out[5])
{
    int32_t raw = (int32_t)(deg * (32768.0f / 180.0f));

    if (raw > 32767) {
        raw = 32767;
    } else if (raw < -32768) {
        raw = -32768;
    }
    return imu_build_write(IMU_REG_SETYAW, (uint16_t)(int16_t)raw, out);
}
