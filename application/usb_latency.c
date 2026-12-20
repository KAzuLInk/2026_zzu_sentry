#include "usb_latency.h"

#include "robot_def.h"

#if defined(VISION_USE_VCP) && (defined(GIMBAL_BOARD) || defined(ONE_BOARD))
#include "FreeRTOS.h"
#include "task.h"
#include "usbd_cdc_if.h"
#include "seasky_protocol.h"
#include "SEGGER_RTT.h"
#include <stdio.h>
#include <inttypes.h>
#include <stdarg.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceHS;

typedef enum
{
    USB_TEST_IDLE,       // 关闭，保留上一轮统计
    USB_TEST_SEND,       // 等待发送周期和空闲端点
    USB_TEST_WAIT_ECHO,  // 等待单字节应答
} UsbTestState_e;

typedef struct
{
    uint32_t sent;        // CDC 已接受的请求数
    uint32_t samples;     // 在超时前收到的应答数
    uint32_t timeouts;    // 超时次数，不计入延迟统计
    uint32_t busy;        // 端点忙而推迟发送的次数
    uint32_t tx_errors;   // CDC 提交失败次数
    uint32_t log_drops;   // RTT 缓冲不足时丢弃的行数
    uint32_t last_us;     // 最近一次往返时间（μs）
    uint32_t min_us;      // 最小往返时间（μs）
    uint32_t max_us;      // 最大往返时间（μs）
    uint32_t avg_us;      // 平均往返时间（μs）
    uint32_t jitter_us;   // 本轮峰峰抖动，即 max_us - min_us
} UsbTestStats_s;

// Ozone 中先设定包数，再写 enable = 1。写 0 提前结束，统计保留到下轮开始。
volatile struct
{
    uint32_t       enable;
    uint32_t       target;      // 下轮请求数，默认 6000 包，理想情况下约 1 分钟
    UsbTestState_e state;
    uint32_t       configured;  // 最近一次发送检查时，USB 是否已完成枚举
    UsbTestStats_s stats;
} g_usb_test = {
    .target = 6000,
};

enum
{
    PROBE_PERIOD_MS  = 10,   // 目标 100 Hz
    PROBE_TIMEOUT_MS = 100,  // 超时后再留一个超时窗口，丢弃迟到的裸字节
};

static struct
{
    uint32_t          target;
    uint32_t          sequence;
    uint32_t          first_ms;
    uint32_t          sent_ms;
    uint32_t          next_ms;
    uint32_t          sent_cycles;
    uint64_t          total_us;
    volatile uint32_t pending;
    volatile uint32_t received;
    volatile uint32_t rx_cycles;
} probe;

/* ==================== J-Link RTT 日志 ==================== */

// 仅本任务写入。逐行提交给 RTT 0，空间不足时暂存，不阻塞 USB 和控制任务。
static struct
{
    char     lines[16][224];
    uint32_t head;
    uint32_t count;
} log_queue;

static void FlushLog(void)
{
    if (log_queue.count == 0)
    {
        return;
    }

    const char *line = log_queue.lines[log_queue.head];
    unsigned length = strlen(line);
    if (SEGGER_RTT_Write(0, line, length) == length)
    {
        log_queue.head = (log_queue.head + 1) % (sizeof(log_queue.lines) / sizeof(log_queue.lines[0]));
        log_queue.count--;
    }
}

// 预留一行给汇总。即使 RTT 未连接，延迟统计也继续进行。
static void LogLine(uint8_t summary, const char *format, ...) __attribute__((format(printf, 2, 3)));
static void LogLine(uint8_t summary, const char *format, ...)
{
    const uint32_t capacity = sizeof(log_queue.lines) / sizeof(log_queue.lines[0]);
    if (log_queue.count >= capacity - (summary ? 0u : 1u))
    {
        g_usb_test.stats.log_drops++;
        return;
    }

    uint32_t tail = (log_queue.head + log_queue.count) % capacity;
    va_list args;
    va_start(args, format);
    int size = vsnprintf(log_queue.lines[tail], sizeof(log_queue.lines[tail]), format, args);
    va_end(args);

    if (size > 0 && (size_t)size < sizeof(log_queue.lines[tail]))
    {
        log_queue.count++;
    }
    else
    {
        g_usb_test.stats.log_drops++;
    }
}

static void LogPacket(const char *status, uint32_t us)
{
    LogLine(0, "USBRTT,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%s,%" PRIu32 "\r\n",
            g_usb_test.stats.sent, probe.sequence, probe.sent_ms, status, us);
}

static void FinishTest(const char *reason)
{
    const volatile UsbTestStats_s *s = &g_usb_test.stats;
    uint32_t span_ms = s->sent > 1 ? probe.sent_ms - probe.first_ms : 0;

    LogLine(1, "USBRTT,%s,sent=%" PRIu32 ",ok=%" PRIu32 ",timeout=%" PRIu32
               ",span_ms=%" PRIu32 ",min_us=%" PRIu32 ",max_us=%" PRIu32
               ",avg_us=%" PRIu32 ",jitter_us=%" PRIu32 ",log_drops=%" PRIu32 "\r\n",
            reason, s->sent, s->samples, s->timeouts, span_ms,
            s->min_us, s->max_us, s->avg_us, s->jitter_us, s->log_drops);

    g_usb_test.enable = 0;
    g_usb_test.state  = USB_TEST_IDLE;
}

/* ==================== 发送和接收 ==================== */

// MiniPC 只返回裸字节 0x01。中断只记录第一个应答，统计和日志交给任务。
void UsbLatencyOnEcho(void)
{
    if (probe.pending && !probe.received)
    {
        probe.rx_cycles = DWT->CYCCNT;
        probe.received  = 1;
    }
}

static void StartTest(void)
{
    g_usb_test.stats = (UsbTestStats_s){0};
    probe.target     = g_usb_test.target;
    probe.total_us   = 0;
    probe.next_ms    = HAL_GetTick() + PROBE_TIMEOUT_MS;

    LogLine(0, "USBRTT,START,target=%" PRIu32 ",period_ms=%u,timeout_ms=%u\r\n",
            probe.target, PROBE_PERIOD_MS, PROBE_TIMEOUT_MS);
    LogLine(0, "USBRTT,HINT,100 Hz / MiniPC RX 0x1E -> TX raw 0x01 immediately / enable=0 stops test.\r\n");
    LogLine(0, "USBRTT,index,seq,send_ms,status,rtt_us\r\n");
    g_usb_test.state = USB_TEST_SEND;
}

static void SendProbe(void)
{
    if ((int32_t)(HAL_GetTick() - probe.next_ms) < 0)
    {
        return;
    }

    // CDC 异步引用发送缓冲。即使上一包已超时，也要等端点空闲才能复用。
    static uint8_t frame[6 + sizeof(uint32_t)];

    // 保护端点检查与提交，防止其间被正常发送任务或 USB 断开中断打断。
    taskENTER_CRITICAL();
    USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    g_usb_test.configured = hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc != NULL;
    if (g_usb_test.configured)
    {
        if (cdc->TxState != 0)
        {
            g_usb_test.stats.busy++;
        }
        else
        {
            uint32_t sequence = ++probe.sequence;
            uint16_t size = seasky_send(MSG_ID_USB_ECHO, (const uint8_t *)&sequence,
                                        sizeof(sequence), frame);
            probe.received    = 0;
            probe.sent_ms     = HAL_GetTick();
            probe.next_ms     = probe.sent_ms + PROBE_PERIOD_MS;
            probe.sent_cycles = DWT->CYCCNT;
            if (CDC_Transmit_HS(frame, size) == USBD_OK)
            {
                if (g_usb_test.stats.sent == 0)
                {
                    probe.first_ms = probe.sent_ms;
                }
                probe.pending    = 1;
                g_usb_test.state = USB_TEST_WAIT_ECHO;
                g_usb_test.stats.sent++;
            }
            else
            {
                g_usb_test.stats.tx_errors++;
            }
        }
    }
    taskEXIT_CRITICAL();
}

static void RecordSample(uint32_t us)
{
    volatile UsbTestStats_s *stats = &g_usb_test.stats;
    if (stats->samples == 0 || us < stats->min_us)
    {
        stats->min_us = us;
    }
    if (us > stats->max_us)
    {
        stats->max_us = us;
    }

    probe.total_us  += us;
    stats->samples++;
    stats->last_us   = us;
    stats->avg_us    = probe.total_us / stats->samples;
    stats->jitter_us = stats->max_us - stats->min_us;
}

static void CheckEcho(void)
{
    // 超时时刻只结算一次，避免刚好到达的中断和任务各记一次。
    taskENTER_CRITICAL();
    uint32_t received = probe.received;
    uint32_t cycles   = (received ? probe.rx_cycles : DWT->CYCCNT) - probe.sent_cycles;
    uint32_t limit    = (SystemCoreClock / 1000u) * PROBE_TIMEOUT_MS;
    uint32_t stop     = !g_usb_test.enable;
    if (received || cycles >= limit || stop)
    {
        probe.pending = 0;
    }
    taskEXIT_CRITICAL();

    // 100 ms 小于 DWT 回绕周期。无符号相减可跨过一次计数器回绕。
    if (cycles >= limit)
    {
        g_usb_test.stats.timeouts++;
        probe.next_ms = HAL_GetTick() + PROBE_TIMEOUT_MS;
        LogPacket("TIMEOUT", 0);
    }
    else if (received)
    {
        RecordSample(cycles / (SystemCoreClock / 1000000u));
        LogPacket("OK", g_usb_test.stats.last_us);
    }
    else if (stop)
    {
        LogPacket("CANCEL", 0);
    }
    else
    {
        return;
    }

    if (g_usb_test.stats.sent >= probe.target && (received || cycles >= limit))
    {
        FinishTest("DONE");
    }
    else if (stop)
    {
        FinishTest("STOP");
    }
    else
    {
        g_usb_test.state = USB_TEST_SEND;
    }
}

// 停止后继续排空日志队列，下一轮仍从新的提示行开始。
void UsbLatencyTask(void)
{
    FlushLog();

    switch (g_usb_test.state)
    {
    case USB_TEST_IDLE:
        if (g_usb_test.enable)
        {
            StartTest();
            if (probe.target == 0)
            {
                FinishTest("EMPTY");
            }
        }
        break;

    case USB_TEST_SEND:
        if (g_usb_test.enable)
        {
            SendProbe();
        }
        else
        {
            FinishTest("STOP");
        }
        break;

    case USB_TEST_WAIT_ECHO:
        CheckEcho();
        break;
    }
}
#endif
