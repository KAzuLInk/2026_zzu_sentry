/**
 * @file    status_uart.h
 * @brief   把云台/射击电机状态通过 UART9 发出去，给 ESP32 状态屏用
 *
 * ============ 接线 ============
 *   STM32H723  UART9 :  PD14 = TX, PD15 = RX   (115200 8N1)
 *   ESP32-C6         :  GPIO1 = RX  <- 接 PD14
 *                       GND     <- 接 GND（必须共地）
 *   ESP32 的 TX 不用接（单向足够）。
 *
 * ============ 协议（一行一个电机，ASCII，便于两端排查）============
 *   $M,<id>,<name>,<rpm>,<cur_x10>,<temp>,<online>\n
 *     例: $M,0,PITCH,1234,25,42,1
 *
 * ============ 开关 ============
 *   不想发就把 ENABLE_STATUS_UART 改 0（编译期彻底去掉，不占 CPU）。
 */
#ifndef STATUS_UART_H
#define STATUS_UART_H

#include <stdint.h>

/** 1 = 打开状态串口（默认）；0 = 关闭 */
#define ENABLE_STATUS_UART   1

/** 发送频率（Hz）。ESP32 端显示刷新 10Hz，50Hz 足够且不占带宽 */
#define STATUS_UART_HZ       50

/** 发送计数（调试用）*/
extern volatile uint32_t status_uart_sent;

/**
 * @brief 周期调用（内部按 STATUS_UART_HZ 限频），建议放在 RobotCMDTask 里
 * @param now_ms 当前毫秒时基（DWT_GetTimeline_ms()）
 */
void StatusUart_Task(float now_ms);

/** 立刻发一帧（调试用） */
void StatusUart_SendOnce(void);

#endif /* STATUS_UART_H */
