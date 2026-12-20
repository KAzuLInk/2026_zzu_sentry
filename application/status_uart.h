#pragma once
#include <stdint.h>

// UART7 PE8 TX -> ESP32 GPIO1 RX, common GND, 115200 8N1.
// $S,mode,valid,pitch,big_yaw,small_yaw,vx,vy,wz (tenths, angles in degrees).
// Valid bits: 0 pitch, 1 big yaw motor, 2 small yaw motor, 3 IMU.
#define ENABLE_STATUS_UART 1
extern volatile uint32_t status_uart_sent;
void StatusUart_Task(unsigned mode, float vx, float vy, float wz);
