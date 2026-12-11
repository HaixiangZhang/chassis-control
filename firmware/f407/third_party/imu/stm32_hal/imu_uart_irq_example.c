/**
 * @file    imu_uart_irq_example.c
 * @brief   F407 + HAL：IMU UART 单字节中断接收示例
 *
 * 来源：MSPM0 手册 8.4 节（STM32 HAL，单字节中断）。
 * 使用前提：
 *   1. CubeMX 已生成 USART1，115200 8N1，开启 USART1 全局中断；
 *   2. 工程里包含 core/imu_parse.c、core/imu_protocol.c；
 *   3. 中断里只入环形缓冲，解析放在主循环 imu_uart_poll()。
 *
 * 建议波特率 ≤230400；更高波特率优先用 DMA + 空闲中断版本。
 */
#include "main.h"
#include "imu_parse.h"
#include "imu_protocol.h"

extern UART_HandleTypeDef huart1;

#define IMU_RING_SZ     256u

static uint8_t s_byte;
static uint8_t s_ring[IMU_RING_SZ];
static volatile uint16_t s_head;
static volatile uint16_t s_tail;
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
    s_head = 0u;
    s_tail = 0u;
    g_imu_frames = 0u;

    (void)HAL_UART_Receive_IT(&huart1, &s_byte, 1u);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if ((h != 0) && (h->Instance == USART1)) {
        uint16_t n = (uint16_t)((s_head + 1u) % IMU_RING_SZ);

        if (n != s_tail) {          /* 满则丢新，绝不阻塞中断 */
            s_ring[s_head] = s_byte;
            s_head = n;
        }
        (void)HAL_UART_Receive_IT(&huart1, &s_byte, 1u);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if ((h != 0) && (h->Instance == USART1)) {
        __HAL_UART_CLEAR_OREFLAG(h);
        (void)HAL_UART_Receive_IT(&huart1, &s_byte, 1u);
    }
}

/* 主循环调用：把环形缓冲里的字节逐个喂给解析器 */
void imu_uart_poll(void)
{
    while (s_tail != s_head) {
        uint8_t b = s_ring[s_tail];
        uint8_t t;
        int16_t d[4];

        s_tail = (uint16_t)((s_tail + 1u) % IMU_RING_SZ);
        t = imu_parser_feed(&s_parser, b);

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
}
