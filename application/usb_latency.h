#pragma once

#include <stdint.h>

// 低优先级周期任务负责发送和统计，接收中断只做应答时间戳记录。
void UsbLatencyTask(void);
void UsbLatencyOnEcho(void);
