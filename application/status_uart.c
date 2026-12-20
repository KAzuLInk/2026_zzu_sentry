#include "status_uart.h"
#include "robot_def.h"
#if ENABLE_STATUS_UART && defined(GIMBAL_BOARD)
#include "usart.h"
#include "gimbal.h"
#include "shoot.h"
#include "ins_task.h"
#include "sample_clock.h"
#include <math.h>
#include <stdio.h>

volatile uint32_t status_uart_sent;

static int fresh(uint64_t now, uint64_t sample)
{
    return sample && now - sample < 1000000ULL;
}

static long tenths(float value)
{
    return isfinite(value) && fabsf(value) < 10000000.0f ? lroundf(value * 10.0f) : 0;
}

void StatusUart_Task(unsigned mode, float vx, float vy, float wz)
{
    static uint32_t last_ms;
    static char frame[160];
    uint32_t ms = HAL_GetTick();
    if (ms - last_ms < 50 || huart7.gState != HAL_UART_STATE_READY)
        return;
    last_ms = ms;

    uint64_t big_us, small_us, pitch_us;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    GimbalGetSampleTimes(&big_us, &small_us, &pitch_us);
    uint64_t imu_us = INS_GetSampleTimeUs();
    float pitch = GimbalGetPitchPosition() * 57.2957795f;
    float big = GimbalGetImuYawDegrees();
    float small = GimbalGetSmallYawPosition();
    __set_PRIMASK(mask);
    uint64_t now = SampleClockUs();
    unsigned valid = (fresh(now, pitch_us) && isfinite(pitch)) |
                     (fresh(now, big_us) << 1) |
                     ((fresh(now, small_us) && isfinite(small)) << 2) |
                     ((INS_init_done && fresh(now, imu_us) && isfinite(big)) << 3);
    int n = snprintf(frame, sizeof(frame), "$S,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld\n",
                     mode, valid, tenths(pitch), tenths(big), tenths(small),
                     tenths(vx), tenths(vy), tenths(wz));
    if (n <= 0 || n >= (int)sizeof(frame)) return;
    int extra = Shoot_StatusLines(frame + n, sizeof(frame) - n);
    if (extra > 0 && extra < (int)sizeof(frame) - n) n += extra;
    if (HAL_UART_Transmit_IT(&huart7, (uint8_t *)frame, n) == HAL_OK)
        ++status_uart_sent;
}
#endif
