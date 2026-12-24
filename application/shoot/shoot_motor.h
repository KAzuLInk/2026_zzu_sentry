#ifndef SHOOT_MOTOR_H
#define SHOOT_MOTOR_H

#include "dji_motor.h"
#include "dmmotor.h"

// 仅供发射应用内部使用。电机指针在初始化时绑定，调试时直接展开实例查看 PID。
typedef struct
{
    DJIMotorInstance *left;
    DJIMotorInstance *right;
    DMMotorInstance  *loader;

    volatile uint8_t left_enable;
    volatile uint8_t right_enable;
    volatile uint8_t loader_enable;

    volatile float friction_speed;      // 摩擦轮速度环参考值（°/s）
    volatile float friction_spinup_ms;  // 双轮起转等待时间（ms）
    volatile float loader_fire_speed;   // 拨盘正转速度（rad/s）
    volatile float single_shot_ms;      // 单发拨盘运行时间（ms）

    volatile float jam_torque;          // 触发反转的正向扭矩阈值（N·m）
    volatile float reverse_speed;       // 拨盘反转速度（rad/s）
    volatile float reverse_ms;          // 反转持续时间（ms）
} ShootMotor_s;

extern ShootMotor_s g_shoot;

void ShootMotorInit(void);
void ShootMotorStop(void);

#endif  // SHOOT_MOTOR_H
