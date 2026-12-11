/**
 * @file    imu_i2c.c
 * @brief   ICMM0 / MSPM0 陀螺仪模块 I2C 主机驱动实现（STM32 HAL）
 */
#include "imu_i2c.h"
#include "imu_protocol.h"

int imu_i2c_read_u16(I2C_HandleTypeDef *hi2c, uint16_t reg, uint16_t *out)
{
    uint8_t b[2];

    if ((hi2c == 0) || (out == 0)) {
        return -1;
    }

    if (HAL_I2C_Mem_Read(hi2c, IMU_I2C_ADDR8, reg, I2C_MEMADD_SIZE_16BIT,
                         b, (uint16_t)sizeof b, IMU_I2C_TIMEOUT_MS) != HAL_OK) {
        return -1;
    }

    *out = (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
    return 0;
}

int imu_i2c_write_u16(I2C_HandleTypeDef *hi2c, uint16_t reg, uint16_t val)
{
    uint8_t b[2];

    if (hi2c == 0) {
        return -1;
    }

    b[0] = (uint8_t)(val & 0xFFu);
    b[1] = (uint8_t)(val >> 8);

    return (HAL_I2C_Mem_Write(hi2c, IMU_I2C_ADDR8, reg, I2C_MEMADD_SIZE_16BIT,
                              b, (uint16_t)sizeof b, IMU_I2C_TIMEOUT_MS)
            == HAL_OK) ? 0 : -1;
}
