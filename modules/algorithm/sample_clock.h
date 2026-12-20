#ifndef SAMPLE_CLOCK_H
#define SAMPLE_CLOCK_H

#include <stdint.h>

// 返回本次上电的单调微秒。任务、CAN 和 USB 中断共用同一时基。
uint64_t SampleClockUs(void);

#endif
