#include "vision_sync.h"
#include "robot_cmd.h"
#include "seasky_protocol.h"
#include "sample_clock.h"
#include "buzzer.h"
#include "SEGGER_RTT.h"
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// 四时间戳只估计两个单调时钟间的偏移，不修改 HAL tick 或控制环的 dt。
typedef enum
{
    SYNC_IDLE,       // 非视觉档
    SYNC_MEASURING,  // 每轮 5 s，连续探测
    SYNC_LOCKED,     // 通过后继续复核时差
} SyncState_e;

enum
{
    WINDOW_US        = 5000000,
    PROBE_US         = 20000,
    TRACK_US         = 100000,
    MAX_AGE_US       = 500000,
    MAX_EXCHANGE_US  = 10000,
    MAX_RTT_US       = 1500,
    MAX_ERROR_US     = 1000,
    MIN_GOOD_SAMPLES = 50,
    FILTER_SIZE      = 8,
};

// Ozone：offset_us = MiniPC 时间 - 云台板时间。bound_us 为最近窗口的估计误差上界。
static volatile struct
{
    SyncState_e state;
    uint32_t    session;
    uint32_t    attempts;
    uint32_t    sent;
    uint32_t    good;
    uint32_t    rejected;   // 成功匹配，但时间戳或延迟不合格
    uint32_t    timeouts;   // 超过交换时限，仍未收到匹配的回包
    uint32_t    ignored;    // 长度、会话、序号、t1 不匹配，或重复、迟到的回包
    uint32_t    rtt_us;
    uint32_t    bound_us;
    int64_t     offset_us;
    uint32_t    log_level;  // Ozone：0 关闭，1 进度，2 对时逐包，3 含锁定后复核包
    uint32_t    log_drops;  // 本次进档以来 RTT 未能写入的行数
} g_vision_sync = {
    .log_level = 2,
};

#pragma pack(push, 1)
typedef struct
{
    uint32_t session;
    uint32_t seq;
    uint64_t t1;
} SyncProbe_s;

typedef struct
{
    SyncProbe_s probe;
    uint64_t    t2;
    uint64_t    t3;
} SyncReply_s;
#pragma pack(pop)

_Static_assert(sizeof(SyncProbe_s) == 16, "0x16 payload size");
_Static_assert(sizeof(SyncReply_s) == 32, "0x06 payload size");

typedef struct
{
    int64_t  offset;
    uint32_t half_rtt;
} ClockSample_s;

static struct
{
    uint8_t       mode;
    uint8_t       start_pending;
    uint8_t       log_tx;
    uint64_t      next_report_us;
    uint64_t      start_us;
    uint64_t      next_us;
    uint64_t      first_good_us;
    uint64_t      last_good_us;
    uint64_t      last_lock_us;
    ClockSample_s samples[FILTER_SIZE];
    SyncProbe_s   tx;
} sync_run;

// 同一时间只有一帧请求在途。中断先写数据，最后置位；任务消费完成后再发送下一帧。
static struct
{
    SyncReply_s reply;
    uint64_t    t4;
    volatile uint8_t pending;
    volatile uint8_t ready;
} inbox;

static BuzzzerInstance *sync_buzzer;
static uint64_t         beep_start_us;
static uint8_t          beep_count;

void VisionSyncInit(void)
{
    Buzzer_config_s cfg = {
        .alarm_level = ALARM_LEVEL_MEDIUM,
        .octave      = OCTAVE_8,
        .loudness    = 0.40f,  // 仅调整对时提示音的 PWM 占空比
    };
    sync_buzzer = BuzzerRegister(&cfg);
}

// 由指令任务按时间推进，守护任务负责刷新 PWM，全程不阻塞控制线程。
static void UpdateBeeps(uint64_t now)
{
    if (!sync_buzzer)
        return;
    uint32_t period = beep_count == 2 ? 240000u : 120000u;
    uint64_t age    = now - beep_start_us;
    if (age >= beep_count * period)
        beep_count = 0;
    AlarmSetStatus(sync_buzzer, beep_count && age % period < period / 2 ? ALARM_ON : ALARM_OFF);
}

/* ==================== 视觉对时 RTT 0 日志 ==================== */

// 只在机器人任务里格式化。RTT 空间不足时跳过整行，不能等调试器读走数据。
static void SyncLog(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void SyncLog(const char *format, ...)
{
    if (!g_vision_sync.log_level)
        return;

    char line[256];
    va_list args;
    va_start(args, format);
    int n = vsnprintf(line, sizeof(line), format, args);
    va_end(args);

    if (n <= 0 || (size_t)n >= sizeof(line) || SEGGER_RTT_Write(0, line, (unsigned)n) != (unsigned)n)
        g_vision_sync.log_drops++;
}

// nano.specs 下不依赖 printf 的 64 位格式支持，保留完整的微秒时间及偏移符号。
static const char *TimeText(char buf[21], int64_t us)
{
    char *p = buf + 20;
    uint64_t value = us < 0 ? 0u - (uint64_t)us : (uint64_t)us;
    *p = '\0';
    do
    {
        *--p = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    if (us < 0)
        *--p = '-';
    return p;
}

static uint8_t TracePackets(void)
{
    return g_vision_sync.log_level >= (g_vision_sync.state == SYNC_LOCKED ? 3u : 2u);
}

// 只有 CDC 已接受的请求才登记，下一次机器人任务先打印发送记录，再处理回包。
static void LogSent(void)
{
    if (!sync_run.log_tx)
        return;
    sync_run.log_tx = 0;
    if (!TracePackets())
        return;

    const SyncProbe_s *tx = &sync_run.tx;
    char t1[21];
    if (tx->seq == 1)
        SyncLog("VSYNC,TX,0x15,sid=%" PRIu32 ",mode=%u\r\n", tx->session, (unsigned)sync_run.mode);
    SyncLog("VSYNC,TX,0x16,sid=%" PRIu32 ",seq=%" PRIu32 ",t1=%s\r\n",
            tx->session, tx->seq, TimeText(t1, tx->t1));
}

static void LogProgress(const char *event, uint64_t now)
{
    if (!g_vision_sync.log_level)
        return;
    char offset[21];
    SyncLog("VSYNC,%s,sid=%" PRIu32 ",ms=%" PRIu32 ",sent=%" PRIu32 ",ok=%" PRIu32
            ",reject=%" PRIu32 ",timeout=%" PRIu32 ",ignored=%" PRIu32 ",rtt_us=%" PRIu32
            ",offset_us=%s,bound_us=%" PRIu32 ",log_drops=%" PRIu32 "\r\n",
            event, g_vision_sync.session, (uint32_t)((now - sync_run.start_us) / 1000u),
            g_vision_sync.sent, g_vision_sync.good, g_vision_sync.rejected, g_vision_sync.timeouts,
            g_vision_sync.ignored, g_vision_sync.rtt_us, TimeText(offset, g_vision_sync.offset_us),
            g_vision_sync.bound_us, g_vision_sync.log_drops);
}

/* ==================== 对时窗口与回包处理 ==================== */

static void StartWindow(uint8_t mode, uint64_t now)
{
    inbox.pending = 0;
    inbox.ready   = 0;
    memset(&sync_run, 0, sizeof(sync_run));
    sync_run.mode           = mode;
    sync_run.start_pending  = 1;
    sync_run.start_us       = now;
    sync_run.next_report_us = now + 1000000u;
    g_vision_sync.state     = SYNC_MEASURING;
    g_vision_sync.session++;
    g_vision_sync.attempts++;
    g_vision_sync.sent      = 0;
    g_vision_sync.good      = 0;
    g_vision_sync.rejected  = 0;
    g_vision_sync.timeouts  = 0;
    g_vision_sync.ignored   = 0;
    g_vision_sync.rtt_us    = 0;
    g_vision_sync.bound_us  = 0;
    g_vision_sync.offset_us = 0;

    SyncLog("VSYNC,START,sid=%" PRIu32 ",attempt=%" PRIu32 ",mode=%s,window_ms=%u,limit_us=%u\r\n",
            g_vision_sync.session, g_vision_sync.attempts, mode == SENTRY_VISION ? "VISION" : "DEBUG",
            WINDOW_US / 1000u, (unsigned)MAX_ERROR_US);
    SyncLog("VSYNC,HINT,MiniPC: reply to 0x16 with 0x06 (sid,seq,t1,t2,t3); times in us; offset=PC-board\r\n");
}

void VisionSyncReceive(const uint8_t *payload, uint16_t size, uint64_t t4_us)
{
    if (!inbox.pending || size != sizeof(SyncReply_s) ||
        memcmp(payload, &sync_run.tx, sizeof(SyncProbe_s)) != 0)
    {
        if (g_vision_sync.state != SYNC_IDLE)
            g_vision_sync.ignored++;
        return;
    }

    memcpy(&inbox.reply, payload, sizeof(inbox.reply));
    inbox.t4      = t4_us;
    inbox.pending = 0;
    __DMB();
    inbox.ready   = 1;
}

// 取最近 8 个有效偏移的均值。每个样本还要计入链路可能不对称带来的半程误差。
static void EstimateOffset(uint64_t now)
{
    int64_t mean = 0;
    for (unsigned i = 0; i < FILTER_SIZE; i++)
        mean += sync_run.samples[i].offset;
    mean /= FILTER_SIZE;

    uint64_t bound = 0;
    for (unsigned i = 0; i < FILTER_SIZE; i++)
    {
        int64_t delta = sync_run.samples[i].offset - mean;
        uint64_t err  = (uint64_t)(delta < 0 ? -delta : delta) + sync_run.samples[i].half_rtt;
        if (err > bound)
            bound = err;
    }
    g_vision_sync.bound_us = bound > UINT32_MAX ? UINT32_MAX : (uint32_t)bound;
    if (bound <= MAX_ERROR_US)
    {
        g_vision_sync.offset_us = mean;
        sync_run.last_lock_us   = now;
    }
}

// 超过交换时限的回包原本也不能参与估计。与 USB 中断互斥地撤销等待，避免重复计数。
static void CheckTimeout(uint64_t now)
{
    if (!inbox.pending || now - sync_run.tx.t1 <= MAX_EXCHANGE_US)
        return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t expired = inbox.pending;
    inbox.pending = 0;
    __set_PRIMASK(mask);

    if (expired)
    {
        g_vision_sync.timeouts++;
        if (TracePackets())
            SyncLog("VSYNC,TIMEOUT,sid=%" PRIu32 ",seq=%" PRIu32 ",limit_us=%u\r\n",
                    sync_run.tx.session, sync_run.tx.seq, (unsigned)MAX_EXCHANGE_US);
    }
}

static const char *CheckReply(const SyncReply_s *rx, uint64_t total, uint64_t host)
{
    if (total > MAX_EXCHANGE_US)
        return "LATE";
    if (!rx->t2 || rx->t2 > rx->t3 || rx->t3 > (uint64_t)INT64_MAX / FILTER_SIZE || host > total)
        return "BAD_TIME";
    if (total - host > MAX_RTT_US)
        return "HIGH_RTT";
    return NULL;
}

static void ConsumeReply(void)
{
    if (!inbox.ready)
        return;
    __DMB();
    // 消费期间 pending 为零，下一次发送成功之前中断不会改写这份回包。
    SyncReply_s rx = inbox.reply;
    uint64_t t4    = inbox.t4;
    inbox.ready    = 0;

    uint64_t total = t4 - rx.probe.t1;
    uint64_t host  = rx.t3 - rx.t2;
    const char *error = CheckReply(&rx, total, host);
    if (error)
    {
        g_vision_sync.rejected++;
        if (TracePackets())
        {
            char elapsed[21], processing[21];
            SyncLog("VSYNC,RX,0x06,sid=%" PRIu32 ",seq=%" PRIu32 ",%s,total_us=%s,host_us=%s\r\n",
                    rx.probe.session, rx.probe.seq, error, TimeText(elapsed, total), TimeText(processing, host));
        }
        return;
    }

    uint32_t rtt   = (uint32_t)(total - host);
    int64_t offset = (int64_t)rx.t2 - (int64_t)rx.probe.t1 - (int64_t)(rtt / 2u);
    uint8_t jump   = g_vision_sync.state == SYNC_LOCKED &&
                     (offset > g_vision_sync.offset_us + MAX_ERROR_US || offset < g_vision_sync.offset_us - MAX_ERROR_US);
    if (TracePackets())
    {
        char t2[21], t3[21], end[21], delta[21];
        SyncLog("VSYNC,RX,0x06,sid=%" PRIu32 ",seq=%" PRIu32 ",%s,t2=%s,t3=%s,t4=%s,rtt_us=%" PRIu32 ",offset_us=%s\r\n",
                rx.probe.session, rx.probe.seq, jump ? "JUMP" : "OK", TimeText(t2, rx.t2), TimeText(t3, rx.t3),
                TimeText(end, t4), rtt, TimeText(delta, offset));
    }
    if (jump)
    {
        // MiniPC 重启或时基跳变；不允许在锁定状态下直接换用新的时基。
        g_vision_sync.rejected++;
        sync_run.last_lock_us = 0;
        return;
    }
    if (!g_vision_sync.good)
        sync_run.first_good_us = t4;
    sync_run.last_good_us = t4;
    g_vision_sync.rtt_us  = rtt;
    sync_run.samples[g_vision_sync.good % FILTER_SIZE] = (ClockSample_s){offset, (rtt + 1u) / 2u};
    g_vision_sync.good++;
    if (g_vision_sync.good >= FILTER_SIZE)
        EstimateOffset(t4);
}

// 判定条件与 RTT 的重试原因共用同一处，避免日志和实际门限不一致。
static const char *WindowFailure(uint64_t now)
{
    if (!g_vision_sync.sent)
        return "RETRY,reason=NO_TX";
    if (g_vision_sync.good < MIN_GOOD_SAMPLES)
        return "RETRY,reason=TOO_FEW";
    if (sync_run.last_good_us - sync_run.first_good_us < 4000000u)
        return "RETRY,reason=SHORT_SPAN";
    if (now - sync_run.last_good_us > MAX_AGE_US)
        return "RETRY,reason=STALE";
    if (g_vision_sync.bound_us > MAX_ERROR_US)
        return "RETRY,reason=BOUND";
    return NULL;
}

static void Retry(uint64_t now, const char *reason)
{
    LogProgress(reason, now);
    beep_count    = 3;
    beep_start_us = now;
    StartWindow(sync_run.mode, now);
}

void VisionSyncUpdate(uint8_t mode)
{
    uint64_t now = SampleClockUs();
    LogSent();
    if (sync_run.mode && sync_run.mode != mode)
        LogProgress("STOP", now);

    if (mode != SENTRY_VISION && mode != SENTRY_VISION_DEBUG)
    {
        inbox.pending       = 0;
        inbox.ready         = 0;
        beep_count          = 0;
        g_vision_sync.state = SYNC_IDLE;
        sync_run.mode       = 0;
        UpdateBeeps(now);
        return;
    }
    if (sync_run.mode != mode)
    {
        g_vision_sync.attempts  = 0;
        g_vision_sync.log_drops = 0;
        beep_count              = 0;
        StartWindow(mode, now);
    }
    CheckTimeout(now);
    ConsumeReply();
    now = SampleClockUs();
    switch (g_vision_sync.state)
    {
    case SYNC_MEASURING:
    {
        if (now - sync_run.start_us < WINDOW_US)
        {
            if (now >= sync_run.next_report_us)
            {
                LogProgress("PROGRESS", now);
                sync_run.next_report_us += 1000000u;
            }
            break;
        }
        const char *failure = WindowFailure(now);
        if (failure)
        {
            Retry(now, failure);
            break;
        }
        g_vision_sync.state = SYNC_LOCKED;
        beep_count          = 2;
        beep_start_us       = now;
        LogProgress("LOCKED", now);
        break;
    }
    case SYNC_LOCKED:
        if (now - sync_run.last_lock_us > MAX_AGE_US)
            Retry(now, sync_run.last_lock_us ? "RETRY,reason=LOST" : "RETRY,reason=JUMP");
        break;
    default:
        break;
    }
    UpdateBeeps(now);
}

uint8_t VisionSyncWaiting(void)
{
    return g_vision_sync.state == SYNC_MEASURING;
}


// 端点空闲时追加对时帧，调用方在同一临界区内提交并登记序号。
uint16_t VisionSyncAppend(uint8_t *dst)
{
    if (g_vision_sync.state == SYNC_IDLE)
        return 0;
    uint64_t now = SampleClockUs();
    if (now < sync_run.next_us)
        return 0;

    inbox.pending = 0;
    if (inbox.ready)
        return 0;
    uint16_t len = 0;
    if (sync_run.start_pending)
    {
        uint8_t start[5];
        uint32_t session = g_vision_sync.session;
        memcpy(start, &session, sizeof(session));
        start[4] = sync_run.mode;
        len = seasky_send(MSG_ID_SYNC_START, start, sizeof(start), dst);
    }
    sync_run.tx = (SyncProbe_s){g_vision_sync.session, g_vision_sync.sent + 1, SampleClockUs()};
    return len + seasky_send(MSG_ID_SYNC_PROBE, (const uint8_t *)&sync_run.tx, sizeof(sync_run.tx), dst + len);
}

void VisionSyncSent(void)
{
    sync_run.start_pending = 0;
    sync_run.log_tx        = 1;
    sync_run.next_us       = sync_run.tx.t1 + (g_vision_sync.state == SYNC_LOCKED ? TRACK_US : PROBE_US);
    g_vision_sync.sent++;
    __DMB();
    inbox.pending = 1;
}

void VisionSyncStatus(VisionClock_s *clock)
{
    clock->session   = sync_run.mode ? g_vision_sync.session : 0;
    clock->mode      = sync_run.mode;
    clock->state     = g_vision_sync.state;
    clock->bound_us  = g_vision_sync.bound_us > UINT16_MAX ? UINT16_MAX : (uint16_t)g_vision_sync.bound_us;
    clock->offset_us = g_vision_sync.state == SYNC_LOCKED ? g_vision_sync.offset_us : 0;
}
