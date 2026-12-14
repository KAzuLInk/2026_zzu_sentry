#ifndef PITCH_TEST_TRAJECTORY_H
#define PITCH_TEST_TRAJECTORY_H

#include <math.h>
#include <stdint.h>
#include <string.h>

/* 离线轨迹规划器：仅产生目标，不发送CAN，不使能电机。
 * 首轮范围固定为已验证的-0.32~-0.17rad，不允许直接扫机械全行程。
 * 完成后停留HOLD；FAULT只是停止生成轨迹，执行层必须另行处理负载承接。 */
typedef enum
{
    PITCH_TEST_IDLE = 0,
    PITCH_TEST_ACQUIRE,
    PITCH_TEST_POSITION,
    PITCH_TEST_SETTLE,
    PITCH_TEST_OUTBOUND,
    PITCH_TEST_RETURN,
    PITCH_TEST_HOLD,
    PITCH_TEST_FAULT,
} Pitch_Test_State_e;

typedef struct
{
    Pitch_Test_State_e state;
    Pitch_Test_State_e next_state;
    uint32_t last_tick;
    uint32_t segment_tick;
    uint32_t stable_ms;
    uint32_t hold_ms;
    float segment_start;
    float segment_end;
    float segment_seconds;
    float position_ref;
    float velocity_ref;
    float activation_gain;
} Pitch_Test_Trajectory_s;

static inline void PitchTestBeginSegment(Pitch_Test_Trajectory_s *test,
                                        Pitch_Test_State_e state,
                                        float destination, uint32_t now)
{
    test->state = state;
    test->segment_tick = now;
    test->segment_start = test->position_ref;
    test->segment_end = destination;
    /* 五次曲线峰值速度=1.875*距离/时间，限制在0.04rad/s。 */
    test->segment_seconds = 1.875f * fabsf(destination - test->position_ref) / 0.04f;
    if (test->segment_seconds < 0.5f)
        test->segment_seconds = 0.5f;
}

static inline uint8_t PitchTestStart(Pitch_Test_Trajectory_s *test,
                                    float position, float velocity, uint32_t now)
{
    if (test == 0 || test->state != PITCH_TEST_IDLE ||
        !isfinite(position) || !isfinite(velocity) ||
        position < -0.34f || position > -0.15f || fabsf(velocity) > 0.05f)
        return 0;

    memset(test, 0, sizeof(*test));
    test->state = PITCH_TEST_ACQUIRE;
    test->last_tick = now;
    test->segment_tick = now;
    test->position_ref = position;
    return 1;
}

static inline void PitchTestUpdate(Pitch_Test_Trajectory_s *test,
                                  float position, float velocity,
                                  uint8_t feedback_online, uint32_t now)
{
    if (test == 0 || test->state == PITCH_TEST_IDLE || test->state == PITCH_TEST_FAULT)
        return;

    uint32_t dt_ms = now - test->last_tick;
    test->last_tick = now;
    if (!feedback_online || !isfinite(position) || !isfinite(velocity) ||
        position < -0.36f || position > -0.13f || fabsf(velocity) > 0.5f ||
        fabsf(position - test->position_ref) > 0.08f || dt_ms > 30)
    {
        test->state = PITCH_TEST_FAULT;
        test->velocity_ref = 0.0f;
        return;
    }

    if (test->state == PITCH_TEST_ACQUIRE)
    {
        float progress = (float)(now - test->segment_tick) / 500.0f;
        if (progress > 1.0f)
            progress = 1.0f;
        test->activation_gain = progress * progress * (3.0f - 2.0f * progress);
        if (progress >= 1.0f)
            PitchTestBeginSegment(test, PITCH_TEST_POSITION, -0.32f, now);
        return;
    }

    if (test->state == PITCH_TEST_SETTLE)
    {
        if (fabsf(position - test->position_ref) < 0.01f && fabsf(velocity) < 0.05f)
            test->stable_ms += dt_ms;
        else
            test->stable_ms = 0;

        if (test->stable_ms >= 1000)
        {
            if (test->next_state == PITCH_TEST_HOLD)
                test->state = PITCH_TEST_HOLD;
            else
                PitchTestBeginSegment(test, test->next_state,
                    test->next_state == PITCH_TEST_OUTBOUND ? -0.17f : -0.32f, now);
        }
        else if (now - test->segment_tick > 5000)
            test->state = PITCH_TEST_FAULT;
        return;
    }

    if (test->state == PITCH_TEST_HOLD)
    {
        test->hold_ms += dt_ms;
        return; // 保留目标，不以自动失能代替承重保持。
    }

    float elapsed = (float)(now - test->segment_tick) * 0.001f;
    float progress = elapsed / test->segment_seconds;
    if (progress > 1.0f)
        progress = 1.0f;
    float p2 = progress * progress;
    float p3 = p2 * progress;
    float blend = p3 * (10.0f + progress * (-15.0f + 6.0f * progress));
    float derivative = 30.0f * p2 * (1.0f - progress) * (1.0f - progress);
    float distance = test->segment_end - test->segment_start;
    test->position_ref = test->segment_start + distance * blend;
    test->velocity_ref = distance * derivative / test->segment_seconds;
    if (progress >= 1.0f)
    {
        test->position_ref = test->segment_end;
        test->velocity_ref = 0.0f;
        test->next_state = test->state == PITCH_TEST_POSITION ? PITCH_TEST_OUTBOUND :
            test->state == PITCH_TEST_OUTBOUND ? PITCH_TEST_RETURN : PITCH_TEST_HOLD;
        test->state = PITCH_TEST_SETTLE;
        test->segment_tick = now;
        test->stable_ms = 0;
    }
}

#endif // PITCH_TEST_TRAJECTORY_H
