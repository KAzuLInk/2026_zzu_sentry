#include "sample_clock.h"
#include "main.h"

// DWT 已由 BSP 启动。IMU 每毫秒调用一次，远短于 32 位周期计数器的回绕时间。
// 临界区只扩展周期数，避免高优先级中断与任务同时更新高位；除法放在区外。
uint64_t SampleClockUs(void)
{
    static uint32_t last_cycles;
    static uint32_t wraps;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t cycles = DWT->CYCCNT;
    if (cycles < last_cycles)
        wraps++;
    last_cycles = cycles;
    uint32_t high = wraps;
    __set_PRIMASK(mask);

    return (((uint64_t)high << 32) | cycles) / (SystemCoreClock / 1000000u);
}
