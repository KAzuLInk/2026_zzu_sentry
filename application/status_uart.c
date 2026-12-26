#include "status_uart.h"
#include "robot_def.h"
#if ENABLE_STATUS_UART && defined(GIMBAL_BOARD)
#include "usart.h"
#include "gimbal.h"
#include "shoot.h"
#include "ins_task.h"
#include "sample_clock.h"

#include <stdio.h>

volatile uint32_t status_uart_sent;

static int fresh(uint64_t now, uint64_t sample)
{
    return sample && now - sample < 1000000ULL;
}

void StatusUart_Task(uint8_t wheels, unsigned mode)
{
    static uint32_t last_ms;
    static char frame[32];
    static uint16_t pitch_err, big_err, loader_err;
    uint8_t small_err;
    uint32_t ms = HAL_GetTick();
    if (ms - last_ms < 50 || huart7.gState != HAL_UART_STATE_READY) return;
    last_ms = ms;

    uint64_t big, small, pitch, loader, right, left;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    GimbalGetSampleTimes(&big, &small, &pitch);
    uint64_t imu = INS_GetSampleTimeUs();
    ShootGetSampleTimes(&loader, &right, &left);
    GimbalTakeFaults(&pitch_err, &big_err, &small_err);
    loader_err |= ShootTakeFaults();
    __set_PRIMASK(irq);

    uint64_t now = SampleClockUs();
    unsigned known = 0xE1F;
    unsigned online = 1u | ((INS_init_done && fresh(now, imu)) << 1)
        | (fresh(now, pitch) << 2) | (fresh(now, small) << 3)
        | (fresh(now, big) << 4) | (fresh(now, loader) << 9)
        | (fresh(now, right) << 10) | (fresh(now, left) << 11);
    if ((wheels & 0xf0) == 0xa0) {
        known |= 0x1E0;
        online |= (wheels & 15u) << 5;
    }
    if (snprintf(frame, sizeof(frame), "$H,%03X,%03X,%u,%04X%04X%04X%X",
                 known, online, mode, (unsigned)pitch_err, (unsigned)big_err,
                 (unsigned)loader_err, (unsigned)small_err) != 26) return;
    unsigned sum = 0;
    for (int i = 1; i < 26; ++i) sum ^= (unsigned char)frame[i];
    if (snprintf(frame + 26, sizeof(frame) - 26, "*%02X\n", sum) != 4) return;
    if (HAL_UART_Transmit_IT(&huart7, (uint8_t *)frame, 30) == HAL_OK) {
        pitch_err = big_err = loader_err = 0;
        ++status_uart_sent;
    }
}
#endif
