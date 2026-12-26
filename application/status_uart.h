#pragma once
#include <stdint.h>

// UART7 PE8 TX -> ESP32 GPIO1 RX, common GND, 115200 8N1.
// $H,known,online,mode,PPPPBBBBLLLLS*XOR
// P/B/L: DM ERR masks since last send (pitch/big yaw/loader); S: small yaw local safety.
// Bits: board, IMU, pitch, small yaw, big yaw, wheels ID1..4, loader, friction ID1..2.
#define ENABLE_STATUS_UART 1
extern volatile uint32_t status_uart_sent;
void StatusUart_Task(uint8_t wheels, unsigned mode);
