/**
 * @file    status_uart.c
 * @brief   电机状态 -> UART9 -> ESP32 状态屏（见 status_uart.h 的协议说明）
 *
 * 设计取舍：
 *   · 用 **UART9 (PD14/PD15, 115200)**：这对串口在 main.c 里已初始化，但应用层
 *     没有任何模块使用（nav 那行是注释掉的），所以拿来发状态最安全，不影响
 *     遥控(ued  huart5)/裁判系统(huart1)/视觉(huart7)。
 *   · 用 HAL_UART_Transmit 阻塞发送，单帧 ~50 字节 @115200 ≈ 4.3ms。
 *     50Hz 发一次 = 每 20ms 阻塞 4.3ms —— 对 200Hz 的 RobotCMDTask 偏重，
 *     所以频率降到 50Hz 并用"非阻塞状态机"：上一条发完才发下一条。
 *   · 数据全部来自各模块的公开 getter，不直接摸电机结构体（低耦合）。
 */
#include "status_uart.h"

#if ENABLE_STATUS_UART

#include "usart.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "gimbal.h"
#include "shoot.h"
#include <stdio.h>
#include <string.h>

volatile uint32_t status_uart_sent = 0;

/* 非阻塞发送用 */
static uint8_t  s_busy = 0;
static char     s_buf[256];
static float    s_last_tx_ms = 0;

/** 拼一行：$M,id,NAME,rpm,cur_x10,temp,on */
static int fmt_motor(char *dst, int id, const char *name,
                     int32_t rpm, int32_t cur_x10, int32_t temp, uint8_t online)
{
    return snprintf(dst, 64, "$M,%d,%s,%ld,%ld,%ld,%d\n",
                    id, name, (long)rpm, (long)cur_x10, (long)temp, (int)online);
}

void StatusUart_SendOnce(void)
{
    int n = 0;

    if (s_busy) { return; }            /* 上一帧还没发完，跳过这次 */

    /* ---- 云台三轴 ---- */
    n += Gimbal_StatusLines(&s_buf[n], (int)sizeof(s_buf) - n);

    /* ---- 射击（发射/摩擦轮/拨弹）---- */
    n += Shoot_StatusLines(&s_buf[n], (int)sizeof(s_buf) - n);

    if (n <= 0) { return; }
    if (n > (int)sizeof(s_buf)) { n = (int)sizeof(s_buf); }

    s_busy = 1;
    /* 超时 5ms：正常 50 字节@115200 只要 4.3ms；超时就放弃这一帧，避免拖住任务 */
    if (HAL_UART_Transmit(&huart9, (uint8_t *)s_buf, (uint16_t)n, 5) == HAL_OK) {
        status_uart_sent++;
    }
    s_busy = 0;
}

void StatusUart_Task(float now_ms)
{
    const float period = 1000.0f / (float)STATUS_UART_HZ;

    if ((now_ms - s_last_tx_ms) < period) { return; }
    s_last_tx_ms = now_ms;

    StatusUart_SendOnce();
}

#endif /* ENABLE_STATUS_UART */
