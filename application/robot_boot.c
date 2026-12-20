#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include "robot_def.h"
#include "buzzer.h"

// 可选开机音效。当前未创建该线程，日常蜂鸣器提示由守护任务处理。
void StartBOOTTASK(void const *argument)
{
    BuzzerInit();

#ifdef GIMBAL_BOARD
    {
        Buzzer_config_s boot_cfg = {
            .alarm_level = ALARM_LEVEL_LOW,   // 最低优先级, 不干扰报警
            .loudness    = 0.5f,
            .octave      = OCTAVE_1,
        };
        BuzzzerInstance *boot_buzzer = BuzzerRegister(&boot_cfg);

        // 前奏音: 0=休止, 1~7=中音 do~si, 8/9/10=高音 do/re/mi
        static const uint8_t boot_note[] = {
            5, 9, 8, 5, 5, 8, 9, 10, 9, 8, 9,
            5, 9, 8, 5, 5, 8, 9, 10, 9, 8, 9,
            5, 9, 8, 5, 5, 8, 9, 10, 9, 8, 9,
            5, 9, 8, 5,
        };
        // 时值编码: 2=八分, 4=四分, 8=二分(末拍 4-4 连音)
        static const uint8_t boot_dur[] = {
            4, 4, 4, 4, 4, 2, 2, 2, 2, 2, 2,
            4, 4, 4, 4, 4, 2, 2, 2, 2, 2, 2,
            4, 4, 4, 4, 4, 2, 2, 2, 2, 2, 2,
            4, 4, 4, 8,
        };
        const uint32_t boot_beat_ms = 172; // 一拍 172ms, 前奏(29拍) ≈ 5s

        while (!INS_init_done)
        {
            const uint32_t note_count = sizeof(boot_note) / sizeof(boot_note[0]);
            for (uint32_t i = 0; i < note_count; ++i)
            {
                uint32_t ms;
                switch (boot_dur[i])
                {
                case 2: ms = boot_beat_ms / 2; break; // 八分 86ms
                case 4: ms = boot_beat_ms;     break; // 四分 172ms
                case 8: ms = boot_beat_ms * 2; break; // 二分 344ms
                default: ms = boot_beat_ms / 2; break;
                }
                if (boot_note[i] == 0)
                    AlarmSetStatus(boot_buzzer, ALARM_OFF); // 休止
                else
                {
                    boot_buzzer->octave = (octave_e)(boot_note[i] - 1); // 1..10 -> OCTAVE_1..OCTAVE_10
                    AlarmSetStatus(boot_buzzer, ALARM_ON);
                }
                BuzzerTask(); // 应用 PWM 设置
                osDelay(ms);
            }
        }

        // 初始化完成: 滴滴两声 (高音 do)
        for (uint8_t i = 0; i < 2; ++i)
        {
            boot_buzzer->octave = OCTAVE_8;
            AlarmSetStatus(boot_buzzer, ALARM_ON);
            BuzzerTask();
            osDelay(150);
            AlarmSetStatus(boot_buzzer, ALARM_OFF);
            BuzzerTask();
            osDelay(100);
        }
    }
#endif

    vTaskDelete(NULL);  // 播放结束后删除当前任务。
    for (;;) {}
}
