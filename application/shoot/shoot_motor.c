#include "shoot_motor.h"
#include "shoot.h"

#include "servo_motor.h"
#include <stdio.h>

/* ==================== Ozone 运行参数 ==================== */

// 开关只允许对应电机参与控制，不能绕过整车失能或单独启动电机。
ShootMotor_s g_shoot = {
    .left_enable        = 1,
    .right_enable       = 1,
    .loader_enable      = 1,

    .friction_speed     = 80000.0f,  // °/s
    .friction_spinup_ms = 150.0f,
    .loader_fire_speed  = 20.0f,     // rad/s
    .single_shot_ms     = 80.0f,

    .jam_torque         = 3.0f,      // N·m
    .reverse_speed      = -5.0f,     // rad/s
    .reverse_ms         = 500.0f,
};

/* ==================== 电机与舵机注册 ==================== */

// 左右轮共用一组默认值。注册后各有独立的速度环、电流环和积分状态。
static DJIMotorInstance *InitFrictionWheel(uint8_t id, Motor_Reverse_Flag_e direction)
{
    Motor_Init_Config_s config = {
        .motor_type = M3508,
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id      = id,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type       = SPEED_LOOP,
            .close_loop_type       = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag    = direction,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp            = 20.0f,
                .Ki            = 0.0f,
                .Kd            = 0.0f,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 10000.0f,
                .MaxOut        = 30000.0f,
                .MaxOut_       = -30000.0f,
            },
            .current_PID = {
                .Kp            = 1.1f,
                .Ki            = 0.0f,
                .Kd            = 0.0f,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 10000.0f,
                .MaxOut        = 30000.0f,
                .MaxOut_       = -30000.0f,
            },
        },
    };
    return DJIMotorInit(&config);
}

// 达妙拨盘沿用驱动的 MIT 速度模式，应用层只给速度参考值。
static DMMotorInstance *InitLoader(void)
{
    Motor_Init_Config_s config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id      = 0x01,
            .rx_id      = 0x11,
        },
    };
    return DMMotorInit(&config);
}

// 保留原 PWM 初始化。当前发射任务没有弹舱盖动作。
static void InitLidServo(void)
{
    Servo_Init_Config_s config = {
        .servo_id   = 1,
        .servo_type = PWM_Servo,
        .pwm_init_config = {
            .htim      = &htim1,
            .channel   = TIM_CHANNEL_1,
            .dutyratio = 0,
            .period    = 20000 - 1,
        },
    };
    ServoInit(&config);
}

void ShootMotorInit(void)
{
    InitLidServo();
    g_shoot.left   = InitFrictionWheel(2, MOTOR_DIRECTION_NORMAL);
    g_shoot.right  = InitFrictionWheel(1, MOTOR_DIRECTION_REVERSE);
    g_shoot.loader = InitLoader();
    DMMotorSetRef(g_shoot.loader, 0.0f);
}

void ShootMotorStop(void)
{
    DJIMotorStop(g_shoot.left);
    DJIMotorStop(g_shoot.right);
    DMMotorStop(g_shoot.loader);

    DJIMotorSetRef(g_shoot.left, 0.0f);
    DJIMotorSetRef(g_shoot.right, 0.0f);
    DMMotorSetRef(g_shoot.loader, 0.0f);
}

/* ==================== ESP32 拨盘状态行 ==================== */

int Shoot_StatusLines(char *dst, int max)
{
    DMMotorInstance *loader = g_shoot.loader;
    if (!dst || max <= 0 || !loader)
        return 0;

    long rpm    = (long)(loader->measure.velocity * 60.0f / 6.28318f);
    long tq10   = (long)(loader->measure.torque * 10.0f);
    long temp   = (long)loader->measure.T_Rotor;
    int  online = loader->motor_daemon && DaemonIsOnline(loader->motor_daemon);

    return snprintf(dst, (size_t)max, "$M,3,LOADER,%ld,%ld,%ld,%d\n", rpm, tq10, temp, online);
}
