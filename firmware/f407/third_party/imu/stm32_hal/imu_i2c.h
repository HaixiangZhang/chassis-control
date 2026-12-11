/**
 * @file    imu_i2c.h
 * @brief   ICMM0 / MSPM0 陀螺仪模块 I2C 主机驱动（STM32 HAL）
 *
 * 来源：MSPM0 手册 3.8.2 节 STM32 HAL 示例。
 * 移植改动：
 *   1. 不绑定 hi2c1，改为传入 I2C_HandleTypeDef 指针；
 *   2. 增加空指针检查；
 *   3. HAL 头文件可通过 IMU_HAL_HEADER 覆盖（F4 默认 stm32f4xx_hal.h）。
 *
 * 接线：模块 SDA/SCL 已板载 4.7 kΩ 上拉，外部无需再加。
 * 注意：读操作必须用 HAL_I2C_Mem_Read（内部发 Sr）；
 *       先写地址再单独读会插入 STOP，模块会从寄存器 0 返回。
 */
#ifndef IMU_I2C_H
#define IMU_I2C_H

#include <stdint.h>

#ifndef IMU_HAL_HEADER
#define IMU_HAL_HEADER "stm32f4xx_hal.h"
#endif
#include IMU_HAL_HEADER

#define IMU_I2C_TIMEOUT_MS      20u

int imu_i2c_read_u16(I2C_HandleTypeDef *hi2c, uint16_t reg, uint16_t *out);
int imu_i2c_write_u16(I2C_HandleTypeDef *hi2c, uint16_t reg, uint16_t val);

#endif /* IMU_I2C_H */
