/**
 * @file    imu_uart_dma_example.c
 * @brief   F407 + HAL：IMU UART DMA + 空闲中断接收示例
 *
 * 来源：MSPM0 手册 8.3 节（STM32 HAL，DMA + 空闲中断）。
 * 使用前提：
 *   1. CubeMX 已生成 USART1，波特率 115200 8N1，开启 DMA RX；
 *   2. 工程里包含 core/imu_parse.c、core/imu_protocol.c；
 *   3. 本文件是示例，HAL_UARTEx_RxEventCallback 全工程只能有一处定义。
 *
 * 数据放在 g_imu_* 全局变量里，主循环直接读；量产代码建议改成队列/回调。
 */
#include "main.h"
#include "imu_parse.h"
#include "imu_protocol.h"

extern UART_HandleTypeDef huart1;

static uint8_t s_dma_buf[128];
static imu_parser_t s_parser;

volatile int16_t  g_imu_acc[3];
volatile int16_t  g_imu_gyro[3];
volatile int16_t  g_imu_angle[3];
volatile int16_t  g_imu_quat[4];
volatile int16_t  g_imu_temp;
volatile uint32_t g_imu_frames;

void imu_uart_start(void)
{
    imu_parser_init(&s_parser, IMU_FMT_WT);
    g_imu_frames = 0u;

    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_dma_buf,
                                       (uint16_t)sizeof s_dma_buf);
    /* 关半传输中断，只在空闲/全满时处理一整批 */
    if (huart1.hdmarx != 0) {
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t Size)
{
    uint16_t i;

    if ((h == 0) || (h->Instance != USART1)) {
        return;
    }

    for (i = 0u; i < Size; i++) {
        uint8_t t = imu_parser_feed(&s_parser, s_dma_buf[i]);
        int16_t d[4];

        if (t == (uint8_t)IMU_FRAME_NONE) {
            continue;
        }

        imu_parser_data(&s_parser, d);
        g_imu_temp = d[3];

        switch (t) {
            case IMU_FRAME_ACC:
                g_imu_acc[0] = d[0];
                g_imu_acc[1] = d[1];
                g_imu_acc[2] = d[2];
                break;
            case IMU_FRAME_GYRO:
                g_imu_gyro[0] = d[0];
                g_imu_gyro[1] = d[1];
                g_imu_gyro[2] = d[2];
                break;
            case IMU_FRAME_ANGLE:
                g_imu_angle[0] = d[0];
                g_imu_angle[1] = d[1];
                g_imu_angle[2] = d[2];
                break;
            case IMU_FRAME_QUAT:
                g_imu_quat[0] = d[0];
                g_imu_quat[1] = d[1];
                g_imu_quat[2] = d[2];
                g_imu_quat[3] = d[3];
                break;
            default:
                break;
        }

        g_imu_frames++;
        imu_parser_consume(&s_parser);
    }

    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_dma_buf,
                                       (uint16_t)sizeof s_dma_buf);
}

/* 发送命令：先组帧，再阻塞发送（命令只有 5 字节） */
void imu_uart_send(const uint8_t *buf, uint16_t len)
{
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 20u);
}

void imu_uart_example_commands(void)
{
    uint8_t cmd[5];

    (void)imu_build_calse(cmd);
    imu_uart_send(cmd, IMU_DOWNLINK_LEN);

    (void)imu_build_caliyaw(cmd);
    imu_uart_send(cmd, IMU_DOWNLINK_LEN);

    (void)imu_build_save(cmd);
    imu_uart_send(cmd, IMU_DOWNLINK_LEN);
}
