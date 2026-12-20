#include "SEGGER_RTT.h"

#include <stdarg.h>
#include <stdint.h>

// Ozone 运行时开关。默认只放行 USB 测试与视觉对时，写 1 恢复原有诊断和标定日志。
volatile struct
{
    uint32_t other_logs;
} g_rtt;

// Makefile 将工程内的 printf 和 WriteString 调用转到这里。
// USB 测试与视觉对时使用 SEGGER_RTT_Write 整行写入，不经过这两个入口。
int __wrap_SEGGER_RTT_printf(unsigned channel, const char *format, ...)
{
    if (channel == 0 && !g_rtt.other_logs)
    {
        return 0;
    }

    va_list args;
    va_start(args, format);
    int count = SEGGER_RTT_vprintf(channel, format, &args);
    va_end(args);
    return count;
}

extern unsigned __real_SEGGER_RTT_WriteString(unsigned channel, const char *text);

unsigned __wrap_SEGGER_RTT_WriteString(unsigned channel, const char *text)
{
    if (channel == 0 && !g_rtt.other_logs)
    {
        return 0;
    }

    return __real_SEGGER_RTT_WriteString(channel, text);
}
