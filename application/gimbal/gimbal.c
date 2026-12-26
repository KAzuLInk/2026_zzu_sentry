/**
 * @file gimbal.c
 * @brief 云台三轴控制：大 Yaw、小 Yaw 和 Pitch。
 *
 * 阅读入口：GimbalTask() 选择模式，GimbalHandle...() 处理各模式的目标。
 * 参数入口：GimbalInit() 按小 Yaw、大 Yaw、Pitch 的顺序配置电机和 PID。
 * 辨识入口：GimbalHandlePitch() 限速到位，PitchIdentAutoUpdate() 分点采样并输出 RTT 日志。
 * 反馈接口：文件末尾提供视觉对准判断、电机反馈、底盘坐标变换和状态串口数据。
 */

#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "dmmotor.h"
#include "remote_control.h"
#include "robot_cmd.h"
#include "sample_clock.h"
#include <math.h>
#include <stdio.h>
#include "SEGGER_RTT.h"

/* ==================== 设备与控制状态 ==================== */

extern RC_ctrl_t *rc_data;  // 遥控器接收缓冲区

static attitude_t      *gimba_IMU_data;  // 云台 IMU 姿态与角速度
static DMMotorInstance *pitch_motor;     // Pitch，达妙 DM4310，CAN1

// 旧消息接口预留。当前任务直接读取遥控器、视觉和 IMU 数据。
static Subscriber_t         *chassis_feed_sub;
static Publisher_t          *gimbal_pub;
static Subscriber_t         *gimbal_sub;
static Gimbal_Upload_Data_s  gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s     gimbal_cmd_recv;
static Chassis_Upload_Data_s chassis_fetch_data;

static DMMotorInstance  *yaw_motor;        // 大 Yaw，达妙 DM4310，CAN1
static DJIMotorInstance *small_yaw_motor;  // 小 Yaw，GM6020，CAN2
static Vision_Recv_s    *vision_data;      // 视觉接收数据

static float speed_forward;       // 预留速度前馈
static float rotate_compensator;  // 预留旋转补偿

// 大 Yaw 双环与两轴共用的枪口目标。
static PIDInstance yaw_angle_pid;         // 角度外环
static PIDInstance yaw_speed_pid;         // 速度内环
static float       gun_angle_ref;         // 枪口惯性目标角（°）
static uint8_t     gun_angle_ref_locked;  // 是否已锁存初始枪口角

// Ozone 调速：GimbalTask 每周期把速度上限同步到对应角度环的正、负限幅。
volatile float small_yaw_max_vel = 2000.0f;  // 小 Yaw 速度上限（°/s）
volatile float big_yaw_max_vel   = 150.0f;   // 大 Yaw 速度上限（°/s）

// 小 Yaw 编码器只反映相对转动，用大 Yaw 的反向角速度作前馈。
volatile float small_yaw_stab_gain = 1.0f;  // 自稳增益，设为 0 时关闭前馈
static float   small_yaw_ff_speed  = 0.0f;  // 速度前馈（°/s）

volatile uint8_t small_yaw_disable = 0;  // 标定开关：非零时停止小 Yaw 输出

// Pitch 双环预留。当前默认走 MIT 位置控制，不调用这两个 PID。
static PIDInstance pitch_angle_pid;
static PIDInstance pitch_speed_pid;
static float       pitch_angle_ref;
static uint8_t     pitch_angle_ref_locked;

// 云台任务内部模式，与 robot_def.h 中的命令模式分开。
typedef enum
{
    GIMBAL_CTL_DISABLE = 0,  // 失能
    GIMBAL_CTL_FOLLOW,       // 手动跟随
    GIMBAL_CTL_SPEED,        // 大 Yaw 速度控制
    GIMBAL_CTL_VISION,       // 视觉跟踪
    GIMBAL_CTL_HOLD,         // 对时及等待新指令：三轴保持进档位置
    GIMBAL_CTL_CALIBRATE,    // DBUS 视觉标定：大 Yaw 保持，小 Yaw 手动
    GIMBAL_CTL_PITCH_RATE,   // DBUS 左中档：Yaw 手动跟随，Pitch 按角速度积分
} gimbal_ctl_mode_e;

static gimbal_ctl_mode_e gimbal_ctl_prev_mode = GIMBAL_CTL_DISABLE;  // 上一周期的模式

/* ==================== 电机与 PID 初始化 ==================== */

void GimbalInit()
{
    // 小 Yaw（GM6020，CAN2）：角度环输出目标转速，速度环输出电流指令。
    Motor_Init_Config_s small_yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id      = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp                = 20,
                .Ki                = 0,
                .Kd                = 0.0f,
                .DeadBand          = 0.1f,
                .Derivative_LPF_RC = 0.01f,
                .Output_LPF_RC     = 0.02f,
                .Improve           = PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit     = 100,
                .MaxOut            = small_yaw_max_vel,
                .MaxOut_           = -small_yaw_max_vel
            },
            .speed_PID = {
                .Kp            = 25.0f,
                .Ki            = 5.0f,
                .Kd            = 0.0f,
                .MaxOut        = 30000,
                .MaxOut_       = -30000,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 3000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };

    small_yaw_motor                    = DJIMotorInit(&small_yaw_config);
    small_yaw_motor->soft_limit_enable = 1;
    small_yaw_motor->soft_ecd_min      = SMALL_YAW_ECD_MIN;
    small_yaw_motor->soft_ecd_max      = SMALL_YAW_ECD_MAX;

    // 速度前馈由云台任务刷新，电机控制环通过指针读取。
    small_yaw_motor->motor_settings.feedforward_flag        = SPEED_FEEDFORWARD;
    small_yaw_motor->motor_controller.speed_feedforward_ptr = &small_yaw_ff_speed;

    // 大 Yaw（DM4310，CAN1）：配置收发 ID 和协议量程。
    Motor_Init_Config_s yaw_dm_config = {
        .can_init_config = {.can_handle = &hcan1, .tx_id = 0x01, .rx_id = 0x11},
    };

    yaw_motor         = DMMotorInit(&yaw_dm_config);
    yaw_motor->v_max  = 30.0f;
    yaw_motor->kp_max = 500.0f;
    yaw_motor->p_max  = 3.141593f;
    yaw_motor->v_max  = 30.0f;
    yaw_motor->t_max  = 18.0f;
    yaw_motor->kd_max = 5.0f;
    yaw_motor->kp_max = 5.0f;  // 此处覆盖上面的 500，最终值为 5

    DMMotorSetRef(yaw_motor, 0);

    // 大 Yaw 角度环：惯性系累计角（°）→ 目标角速度（°/s）。
    PID_Init_Config_s yaw_angle_config = {
        .Kp                = 3.0f,
        .Ki                = 0.03f,
        .Kd                = 0.2f,
        .MaxOut            = big_yaw_max_vel,
        .MaxOut_           = -big_yaw_max_vel,
        .DeadBand          = 0.0f,
        .IntegralLimit     = 3.0f,
        .Improve           = PID_Integral_Limit | PID_Derivative_On_Measurement,
        .Derivative_LPF_RC = 0.02f,
        .Output_LPF_RC     = 0.0f,
    };

    PIDInit(&yaw_angle_pid, &yaw_angle_config);

    // 大 Yaw 速度环：根据陀螺仪反馈修正速度指令，修正量限幅为 ±2 rad/s。
    PID_Init_Config_s yaw_speed_config = {
        .Kp                = 1.0f,
        .Ki                = 0.0f,
        .Kd                = 0.0f,
        .MaxOut            = 2.0f,
        .MaxOut_           = -2.0f,
        .DeadBand          = 0.0f,
        .IntegralLimit     = 1.0f,
        .Improve           = PID_Integral_Limit | PID_OutputFilter,
        .Derivative_LPF_RC = 0.0f,
        .Output_LPF_RC     = 0.01f,
    };

    PIDInit(&yaw_speed_pid, &yaw_speed_config);

    gun_angle_ref_locked = 0;

    // Pitch（DM4310，CAN1）：以下最大值用于协议换算，运动范围在目标生成时限制。
    Motor_Init_Config_s pitch_dm_config = {
        .can_init_config = {.can_handle = &hcan1, .tx_id = 0x02, .rx_id = 0x12},
    };

    pitch_motor         = DMMotorInit(&pitch_dm_config);
    pitch_motor->v_max  = 45.0f;   // 与电机端 VMAX 一致，用于速度反馈解码
    pitch_motor->kp_max = 500.0f;  // MIT 协议量程，不是控制刚度
    pitch_motor->p_max  = 3.141593f;
    pitch_motor->t_max  = 18.0f;
    pitch_motor->kd_max = 5.0f;

    // 默认使用 MIT 位置控制，位置模式的重力补偿由达妙电机模块处理。
    pitch_motor->native_mode        = DM_NATIVE_MODE_MIT;
    pitch_motor->mit.torque_control = 0;
    pitch_motor->mit.pos_ctrl       = 1;
    DMMotorSetRef(pitch_motor, 0);

    // 预留的 Pitch 角度环和速度环参数。
    PID_Init_Config_s pitch_angle_config = {
        .Kp            = 0.8f,
        .Ki            = 0.0f,
        .Kd            = 0.01f,
        .MaxOut        = 1.0f,
        .MaxOut_       = -1.0f,
        .DeadBand      = 0.03f,
        .IntegralLimit = 0.5f,
        .Improve       = PID_Integral_Limit | PID_Derivative_On_Measurement,
    };

    PIDInit(&pitch_angle_pid, &pitch_angle_config);
    PID_Init_Config_s pitch_speed_config = {
        .Kp            = 0.15f,
        .Ki            = 0.0f,
        .Kd            = 0.0f,
        .MaxOut        = 3.0f,
        .MaxOut_       = -3.0f,
        .DeadBand      = 0.2f,
        .IntegralLimit = 1.5f,
        .Improve       = PID_Integral_Limit,
    };

    PIDInit(&pitch_speed_pid, &pitch_speed_config);

    pitch_angle_ref_locked = 0;

    // 必须先注册达妙电机再创建控制任务，否则无实例时初始化会直接返回。
#ifdef DBUS
    // 指令任务收到有效启用组合之前，三轴均不输出。
    DMMotorStop(yaw_motor);
    DMMotorStop(pitch_motor);
    DJIMotorStop(small_yaw_motor);
#endif
    DMMotorControlInit();
}

/* ==================== Yaw 反馈与 Pitch 调试量 ==================== */

volatile float yaw_motor_ref_debug;         // 大 Yaw 电机速度指令（rad/s）
volatile float yaw_position_rad_debug;      // 电机原始位置（rad）
volatile float yaw_single_round_deg_debug;  // 未扣车头偏置的单圈角（°）

float              gyro_lpf_val;                // 滤波后的角速度（rad/s）
float              gyro_lpf_rc = 0.03f;         // 低通时间常数（s）
uint32_t           gyro_lpf_dwt;                // 上次滤波的 DWT 时间戳
static float       yaw_chassis_rate_rad_s;      // 底盘自转角速度（rad/s）
static const float yaw_chassis_ff_gain = 1.0f;  // 底盘角速度前馈增益

// Ozone 反馈：Pitch 的位置和速度均取自电机反馈。
volatile uint8_t rc_online;           // 遥控器在线标志
volatile float   pitch_debug_rockr;   // 预留摇杆观测量
volatile float   pitch_debug_ref;     // 目标位置（rad）
volatile float   pitch_debug_err;     // 目标位置减实测位置（rad）
volatile float   pitch_debug_vel;     // 实测速度（rad/s）
volatile float   pitch_debug_gyro;    // 预留陀螺仪观测量
volatile float   pitch_debug_out;     // 实测位置（rad）
volatile float   pitch_debug_torque;  // 反馈力矩（N·m）

// Pitch MIT 参数与反馈。位置模式和力矩测试共用重力补偿比例、刚度和阻尼。
volatile uint8_t  pitch_mit_arm              = 0;      // 驱动反馈的测试运行状态
volatile uint8_t  pitch_mit_request          = 0;      // 测试使能请求
volatile float    pitch_gravity_scale        = 0.93f;   // 重力补偿比例，设为 0 时关闭前馈
volatile float    pitch_gravity_ff           = 0.0f;   // 重力前馈力矩（N·m）
volatile float    pitch_mit_kp               = 20.0f;  // MIT 刚度
volatile float    pitch_mit_kd               = 0.34f;   // MIT 阻尼
volatile float    pitch_mit_command          = 0.0f;   // 力矩指令（N·m），位置模式下为重力前馈
volatile uint32_t pitch_mit_test_duration_ms = 500;    // 测试时长（ms）
volatile uint32_t pitch_mit_ramp_ms          = 200;    // 力矩测试斜坡时间（ms）
volatile float    pitch_mit_hold_offset_rad  = 0.0f;   // 力矩测试保持偏置（rad）

/* ==================== Pitch 静态辨识 ==================== */

volatile uint8_t pitch_ident_enable       = 0;      // 辨识使能
volatile float   pitch_ident_target_rad   = 0.0f;   // 目标位置（rad）
volatile float   pitch_ident_speed_limit  = 0.10f;  // 位置给定变化率上限（rad/s）
volatile uint8_t pitch_ident_settled      = 0;      // 到位标志
static uint8_t   pitch_ident_active       = 0;      // 已进入辨识控制
static uint8_t   pitch_ident_exit_hold    = 0;      // 退出后保持位置
static float     pitch_ident_last_ms      = 0.0f;   // 上次更新时刻（ms）
static float     pitch_ident_stable_ms    = 0.0f;   // 连续稳定时长（ms）
volatile uint8_t pitch_ident_auto         = 0;      // 0 空闲，1 启动或运行，2 完成，3 中止
volatile uint8_t pitch_ident_yaw_isolated = 0;      // 锁存后隔离大小 Yaw

// 自动辨识：逐点等待稳定，统计位置与力矩，再通过 RTT 输出每个点的结果。
static void PitchIdentAutoUpdate(void)
{
    // 目标角（rad）按往返顺序排列，重复角度对应不同的接近方向。
    static const float points[] = {-0.10f, -0.18f, -0.42f, -0.58f, -0.64f, -0.58f, -0.42f, -0.18f};
    static uint8_t     running, index, stable;
    static uint32_t    count;
    static float       start_ms, window_ms, qsum, tsum, tsq, qmin, qmax, tmin, tmax, vmax;

    float now = DWT_GetTimeline_ms();

    // 运行中撤销自动请求或关闭辨识，终止本轮采样。
    if (pitch_ident_auto != 1 || !pitch_ident_enable)
    {
        if (running)
        {
            SEGGER_RTT_WriteString(0, "PIDENT,ABORT\n");
            pitch_ident_auto   = 3;
            pitch_ident_enable = 0;
        }
        running = 0;
        return;
    }

    if (!running)
    {
        running  = 1;
        index    = 0;
        stable   = 0;
        count    = 0;
        start_ms = window_ms = now;
        SEGGER_RTT_WriteString(
            0,
            "PIDENT,index,target_mrad,q_mean_mrad,t_mean_mNm,t_std_mNm,t_min_mNm,t_max_mNm,q_span_mrad,v_peak_mrad_s,n\n");
    }

    // 每个目标点单独计时，超过 20 s 则中止整轮辨识。
    pitch_ident_target_rad = points[index];
    if (now - start_ms > 20000.0f)
    {
        SEGGER_RTT_WriteString(0, "PIDENT,TIMEOUT\n");
        pitch_ident_auto   = 3;
        pitch_ident_enable = 0;
        running            = 0;
        return;
    }

    // 位置、给定值或速度不满足条件时，重新开始判稳。
    float q = pitch_debug_out, t = pitch_debug_torque, v = fabsf(pitch_debug_vel);
    if (!isfinite(q) || !isfinite(t) || !isfinite(v) || fabsf(q - points[index]) > 0.01f ||
        fabsf(pitch_debug_ref - points[index]) > 0.001f || v > 0.07f)
    {
        stable              = 0;
        count               = 0;
        window_ms           = now;
        pitch_ident_settled = 0;
        return;
    }

    if (!count)
    {
        qsum = tsum = tsq = vmax = 0.0f;
        qmin = qmax = q;
        tmin = tmax = t;
        window_ms   = now;
    }

    count++;
    qsum += q;
    tsum += t;
    tsq += t * t;

    if (q < qmin)
        qmin = q;
    if (q > qmax)
        qmax = q;
    if (t < tmin)
        tmin = t;
    if (t > tmax)
        tmax = t;
    if (v > vmax)
        vmax = v;

    // 窗口内位置极差超过 3 mrad，丢弃本窗口的样本。
    if (qmax - qmin > 0.003f)
    {
        count               = 0;
        stable              = 0;
        pitch_ident_settled = 0;
        return;
    }

    // 先连续判稳 1 s，再清空计数，单独采集 2 s 的统计样本。
    pitch_ident_settled = stable;
    if (now - window_ms < (stable ? 2000.0f : 1000.0f))
        return;
    if (!stable)
    {
        stable = 1;
        count  = 0;
        return;
    }

    // RTT 使用整数记录：角度为 mrad，力矩为 mN·m，角速度为 mrad/s。
    float mean     = tsum / count;
    float variance = tsq / count - mean * mean;
    SEGGER_RTT_printf(0,
                      "PIDENT,%u,%d,%d,%d,%d,%d,%d,%d,%d,%u\n",
                      (unsigned)index,
                      (int)(points[index] * 1000),
                      (int)(qsum / count * 1000),
                      (int)(mean * 1000),
                      (int)(sqrtf(fmaxf(variance, 0.0f)) * 1000),
                      (int)(tmin * 1000),
                      (int)(tmax * 1000),
                      (int)((qmax - qmin) * 1000),
                      (int)(vmax * 1000),
                      (unsigned)count);

    index++;
    count    = 0;
    stable   = 0;
    start_ms = now;
    if (index >= sizeof(points) / sizeof(points[0]))
    {
        SEGGER_RTT_WriteString(0, "PIDENT,DONE\n");
        pitch_ident_auto = 2;
        running          = 0;
    }
}

/* ==================== 手动与视觉控制参数 ==================== */

volatile float    small_yaw_debug;             // 小 Yaw 累计角目标（°）
volatile uint16_t small_yaw_ecd;               // 小 Yaw 单圈编码值
volatile float    yaw_speed_ref_deg = 150.0f;  // 速度模式满杆角速度（°/s）

static uint16_t small_yaw_home_ecd = 0;  // 首次反馈的编码值
static uint8_t  small_yaw_ctl_init = 0;  // 是否已记录首次反馈

static uint8_t  last_vision_track  = 0;  // 上一视觉周期是否锁定
static uint8_t  vision_ever_locked = 0;  // 本次视觉模式是否曾锁定
static uint16_t pitch_startup_count;    // 重新使能时从反馈位置接管

// Ozone：只限制开机、切档、重连及重新锁定时的就位速度，正常跟踪不经过限速。
static volatile struct
{
    float   speed_rad_s;  // 就位速度，运行中可调
    float   target_rad;   // 目标源给出的位置
    float   ref_rad;      // 本周期实际下发位置
    uint8_t active;       // 正在缓慢就位
} g_pitch_ramp = {.speed_rad_s = 0.30f};

static uint64_t pitch_last_us;

static void PitchRampReset(void)
{
    g_pitch_ramp.active  = 1;
    g_pitch_ramp.ref_rad = pitch_motor->measure.position;
    pitch_last_us        = SampleClockUs();
}

static float PitchRampStep(float target)
{
    g_pitch_ramp.target_rad = target;
    if (g_pitch_ramp.active)
    {
        uint64_t now = SampleClockUs();
        uint64_t dt  = now - pitch_last_us;
        pitch_last_us = now;
        if (dt > 20000u)
            dt = 20000u;

        float speed = g_pitch_ramp.speed_rad_s;
        if (!isfinite(speed) || speed <= 0.0f || speed > 1.0f)
            speed = 0.30f;
        float step = speed * (float)dt * 1e-6f;
        float diff = target - g_pitch_ramp.ref_rad;
        if (fabsf(diff) > step)
        {
            g_pitch_ramp.ref_rad += copysignf(step, diff);
            return g_pitch_ramp.ref_rad;
        }
        g_pitch_ramp.active = 0;
    }
    g_pitch_ramp.ref_rad = target;
    return target;
}

volatile float  vision_yaw_offset = 0.0f;    // 视觉 Yaw 修正角（°）
volatile float  follow_max_vel    = 150.0f;  // 跟随模式满杆角速度（°/s）
static uint32_t follow_dwt        = 0;       // 跟随模式积分时间戳

// 视觉给出相对水平面的角度（°），转换后按电机位置范围（rad）限幅。
volatile float pitch_vision_horizon = 0.020f;  // 水平位置（rad）
volatile float pitch_vision_min     = -0.78f;  // 位置下限（rad）
volatile float pitch_vision_max     = 0.022f;  // 位置上限（rad）
volatile float pitch_vision_dir     = 1.0f;    // 视觉角到电机角的方向系数

#ifdef SBUS
volatile uint8_t vision_manual_test = 1;  // 仅天地飞保留原来的摇杆接管逻辑
#else
// Ozone：右上档只记录视觉目标与三轴实测值，不将这些目标写入电机。
static volatile struct
{
    uint8_t active;             // 当前处于视觉调试模式
    uint8_t locked;             // 视觉在线且目标有效
    float   yaw_deg;            // 视觉给出的总偏航角（°）
    float   pitch_deg;          // 视觉给出的俯仰角（°）
    float   big_yaw_deg;        // 大 Yaw 的 IMU 累计角（°）
    float   small_yaw_deg;      // 小 Yaw 相对机械中位的偏角（°）
    float   pitch_rad;          // Pitch 电机位置（rad）
    uint8_t big_yaw_held;       // 已锁存标定时的大 Yaw 方向
    uint8_t small_yaw_ready;    // 已从小 Yaw 实测编码值接管
    float   big_yaw_ref_deg;    // 进档时的大 Yaw 惯性角（°）
    float   small_yaw_ref_ecd;  // 小 Yaw 目标编码值，保留小数用于积分
} g_vision_debug;

static void UpdateVisionDebug(gimbal_ctl_mode_e mode)
{
    const Vision_Recv_s *rx = VisionGetRecv();
    g_vision_debug.active = mode != GIMBAL_CTL_DISABLE && RobotCMDMode() == SENTRY_VISION_DEBUG;
    g_vision_debug.locked = 0;
    if ((mode != GIMBAL_CTL_CALIBRATE && mode != GIMBAL_CTL_HOLD) ||
        (mode == GIMBAL_CTL_HOLD && gimbal_ctl_prev_mode != GIMBAL_CTL_HOLD) ||
        pitch_ident_yaw_isolated || pitch_ident_enable || pitch_ident_auto == 1)
    {
        g_vision_debug.big_yaw_held    = 0;
        g_vision_debug.small_yaw_ready = 0;
    }
    if (!g_vision_debug.active || rx == NULL)
        return;

    g_vision_debug.yaw_deg       = rx->yaw;
    g_vision_debug.pitch_deg     = rx->pitch;
    g_vision_debug.big_yaw_deg   = gimba_IMU_data ? gimba_IMU_data->YawTotalAngle : 0.0f;
    g_vision_debug.small_yaw_deg = GimbalGetSmallYawPosition();
    g_vision_debug.pitch_rad     = GimbalGetPitchPosition();
    g_vision_debug.locked        = VisionIsOnline() && rx->target_state == READY_TO_FIRE;
}
#endif

// 对准判断快照：仅在调用 GimbalVisionTargetAligned 时刷新，先检查就绪标志。
volatile float   vision_align_tolerance_deg;
volatile float   vision_align_yaw_target_deg;
volatile float   vision_align_yaw_actual_deg;
volatile float   vision_align_yaw_error_deg;
volatile float   vision_align_pitch_target_rad;
volatile float   vision_align_pitch_actual_rad;
volatile float   vision_align_pitch_error_deg;
volatile uint8_t vision_align_yaw_ready;
volatile uint8_t vision_align_pitch_ready;
volatile uint8_t vision_align_ready;

/* ==================== 双 Yaw 协同控制 ==================== */

// 选取离当前累计角最近的等效目标，避免跨圈时绕远。
static float WrapAngleDeg(float target, float current)
{
    float error = target - current;
    while (error > 180.0f)
        error -= 360.0f;
    while (error < -180.0f)
        error += 360.0f;

    return current + error;
}

// 底盘角速度异常时取消本次前馈，避免无效值进入速度环。
void GimbalSetChassisYawRate(float yaw_rate_rad_s)
{
    if (yaw_rate_rad_s != yaw_rate_rad_s || yaw_rate_rad_s > 20.0f || yaw_rate_rad_s < -20.0f)
        yaw_rate_rad_s = 0.0f;
    yaw_chassis_rate_rad_s = yaw_rate_rad_s;
}

// 小 Yaw 使用单圈编码值限位，电机角度环接收累计角目标。
static void SmallYawSetEcd(uint16_t ecd_target)
{
    if (small_yaw_motor == NULL || small_yaw_motor->feed_cnt <= 0)
        return;

    uint16_t ecd = small_yaw_motor->measure.ecd;

    // 越界后禁止继续向外运动，再将目标限制到机械范围内。
    if (ecd > SMALL_YAW_ECD_MAX && ecd_target > ecd)
        ecd_target = ecd;
    if (ecd < SMALL_YAW_ECD_MIN && ecd_target < ecd)
        ecd_target = ecd;
    if (ecd_target > SMALL_YAW_ECD_MAX)
        ecd_target = SMALL_YAW_ECD_MAX;
    if (ecd_target < SMALL_YAW_ECD_MIN)
        ecd_target = SMALL_YAW_ECD_MIN;

    // 把单圈编码差折算成角度增量，叠加到当前累计角上。
    float total_ref =
        small_yaw_motor->measure.total_angle + ((float)ecd_target - (float)ecd) * ECD_ANGLE_COEF_DJI;
    DJIMotorSetRef(small_yaw_motor, total_ref);
    small_yaw_debug = total_ref;
    small_yaw_ecd   = ecd;
}

static void BigYawAngleControl(float angle_ref);

// 枪口惯性角（°）为大 Yaw 的 IMU 累计角与小 Yaw 相对中心偏角之和。
static float GunAngleCurrent(void)
{
    float theta_big   = (gimba_IMU_data != NULL) ? gimba_IMU_data->YawTotalAngle : 0.0f;
    float theta_small = 0.0f;

    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0)
        theta_small = ((float)small_yaw_motor->measure.ecd - SMALL_YAW_ECD_CENTER) * ECD_ANGLE_COEF_DJI;

    return theta_big + theta_small;
}

// 等待姿态解算就绪，再以当前枪口方向作为切换后的初始目标。
static void GunAngleRefLock(void)
{
    if (!gun_angle_ref_locked && INS_init_done)
    {
        gun_angle_ref        = GunAngleCurrent();
        gun_angle_ref_locked = 1;
    }
}

// 大 Yaw 跟踪枪口目标，小 Yaw 在机械限位内补足剩余角度。
static void GunAngleControl(void)
{
    if (gimba_IMU_data == NULL || !INS_init_done)
        return;

    float theta_big = gimba_IMU_data->YawTotalAngle;
    BigYawAngleControl(gun_angle_ref);

    float small_deg  = gun_angle_ref - theta_big;
    float ecd_target = SMALL_YAW_ECD_CENTER + small_deg / ECD_ANGLE_COEF_DJI;
    if (ecd_target > SMALL_YAW_ECD_MAX)
        ecd_target = SMALL_YAW_ECD_MAX;
    else if (ecd_target < SMALL_YAW_ECD_MIN)
        ecd_target = SMALL_YAW_ECD_MIN;

    SmallYawSetEcd((uint16_t)ecd_target);
}

// 陀螺仪一阶低通。采样间隔超过 10 ms 时，本次按 1 ms 计算。
static float GyroLPF(float gyro_raw)
{
    float dt_lpf = DWT_GetDeltaT(&gyro_lpf_dwt);
    if (dt_lpf > 0.01f)
        dt_lpf = 0.001f;

    gyro_lpf_val =
        gyro_raw * dt_lpf / (gyro_lpf_rc + dt_lpf) + gyro_lpf_val * gyro_lpf_rc / (gyro_lpf_rc + dt_lpf);
    return gyro_lpf_val;
}

// 大 Yaw 速度环使用惯性系角速度（rad/s）作为目标和反馈。
static void BigYawSpeedControl(float target_vel_rad)
{
    if (gimba_IMU_data == NULL || !INS_init_done)
        return;

    float current_gyro_z = gimba_IMU_data->Gyro[2] * GYRO2GIMBAL_DIR_YAW;
    float gyro_lpf       = GyroLPF(current_gyro_z);

    // 扣除底盘自转分量，将惯性系速度目标换算为电机相对底盘的速度。
    float chassis_velocity_ff = -yaw_chassis_rate_rad_s * yaw_chassis_ff_gain;
    float motor_ref =
        target_vel_rad + chassis_velocity_ff + PIDCalculate(&yaw_speed_pid, gyro_lpf, target_vel_rad);

    yaw_motor_ref_debug = motor_ref;
    DMMotorSetRef(yaw_motor, motor_ref);
}

// 角度环输出为 °/s，传入速度环前转为 rad/s。
static void BigYawAngleControl(float angle_ref)
{
    if (gimba_IMU_data == NULL || !INS_init_done)
        return;

    float current_angle = gimba_IMU_data->YawTotalAngle;
    float target_vel    = PIDCalculate(&yaw_angle_pid, current_angle, angle_ref);
    BigYawSpeedControl(target_vel * DEGREE_2_RAD);
}

/* ==================== 模式选择与 Yaw 状态处理 ==================== */

// 仅采集遥控数据时固定失能；正常控制时按下方顺序判断拨杆组合。
static gimbal_ctl_mode_e GimbalDecodeMode(void)
{
#if RC_DATA_ACQUISITION_ONLY
    return GIMBAL_CTL_DISABLE;
#elif defined(DBUS)
    // 同一周期只在 CMD 中解码一次拨杆，标定档单独处理两路 Yaw。
    if (RobotCMDHoldGimbal())
        return GIMBAL_CTL_HOLD;
    switch (RobotCMDMode())
    {
    case SENTRY_MANUAL:
        return GIMBAL_CTL_FOLLOW;
    case SENTRY_GIMBAL_TEST:
        return GIMBAL_CTL_PITCH_RATE;
    case SENTRY_VISION_DEBUG:
        return GIMBAL_CTL_CALIBRATE;
    case SENTRY_VISION:
        // 未锁敌及越界帧只保持当前三轴位置，不把静止帧当成回水平指令。
        return VisionGetRecv()->target_state == READY_TO_FIRE ? GIMBAL_CTL_VISION : GIMBAL_CTL_HOLD;
    default:
        return GIMBAL_CTL_DISABLE;
    }
#else
    uint8_t sw_right = rc_data[TEMP].rc.switch_right;
    uint8_t sw_left  = rc_data[TEMP].rc.switch_left;

    // 左上且右拨杆在下或中位时优先失能；其余右中进入视觉，右下左中进入速度模式。
    if ((switch_is_down(sw_right) || switch_is_mid(sw_right)) && switch_is_up(sw_left))
        return GIMBAL_CTL_DISABLE;
    if (switch_is_mid(sw_right))
        return GIMBAL_CTL_VISION;
    if (switch_is_down(sw_right) && switch_is_mid(sw_left))
        return GIMBAL_CTL_SPEED;

    return GIMBAL_CTL_FOLLOW;
#endif
}

// 收到第一帧反馈后，记录速度模式的保持位置，并把角度环目标对齐到当前位置。
static void GimbalSmallYawInit(void)
{
    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0 && !small_yaw_ctl_init)
    {
        small_yaw_motor->motor_settings.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
        small_yaw_motor->motor_settings.outer_loop_type = ANGLE_LOOP;
        small_yaw_home_ecd                              = small_yaw_motor->measure.ecd;

        DJIMotorSetRef(small_yaw_motor, small_yaw_motor->measure.total_angle);
        small_yaw_ctl_init = 1;
    }
}

// 失能：撤销 Pitch 测试与辨识，清除枪口锁定，分别设置三轴输出。
static void GimbalHandleDisable(void)
{
    pitch_mit_arm           = 0;
    pitch_mit_request       = 0;
    pitch_motor->mit.arm    = 0;
    pitch_motor->mit.torque = 0;

    if (pitch_ident_auto == 1)
        pitch_ident_auto = 3;
    pitch_ident_enable    = 0;
    pitch_ident_active    = 0;
    pitch_ident_settled   = 0;
    pitch_ident_exit_hold = 0;

#ifdef DBUS
    DMMotorStop(yaw_motor);
    DMMotorStop(pitch_motor);
    DMMotorSetRef(yaw_motor, 0.0f);
    DMMotorSetRef(pitch_motor, pitch_motor->measure.position);
    pitch_motor->mit.request = 0;
    pitch_startup_count      = 0;
    g_pitch_ramp.active      = 0;
    small_yaw_ff_speed       = 0.0f;
    last_vision_track        = 0;
    vision_ever_locked       = 0;
#else
    // 天地飞保留原来的阻尼和 Pitch 保持位置。
    DMMotorSetRef(yaw_motor, 0);
    DMMotorSetRef(pitch_motor, 0.001f);
#endif
    if (small_yaw_motor != NULL)
        DJIMotorStop(small_yaw_motor);
    gun_angle_ref_locked = 0;
}

// 视觉模式：锁定后跟踪带偏置的目标，未锁定时保持枪口方向。
static void GimbalHandleVision(uint8_t vision_locked)
{
    if (vision_locked)
    {
        if (gimba_IMU_data == NULL)
            return;
        gun_angle_ref = WrapAngleDeg(vision_data->yaw + vision_yaw_offset, gimba_IMU_data->YawTotalAngle);
        GunAngleControl();
    }
    else
    {
        GunAngleRefLock();
        GunAngleControl();
    }
}

// 速度模式：小 Yaw 保持首次反馈位置，大 Yaw 由摇杆直接给定角速度。
static void GimbalHandleSpeed(void)
{
    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0)
    {
        float total_ref =
            small_yaw_motor->measure.total_angle +
            ((float)small_yaw_home_ecd - (float)small_yaw_motor->measure.ecd) * ECD_ANGLE_COEF_DJI;
        DJIMotorSetRef(small_yaw_motor, total_ref);
        small_yaw_debug = total_ref;
        small_yaw_ecd   = small_yaw_motor->measure.ecd;
    }

    // 跳过角度环，仅使用大 Yaw 速度环。
    if (gimba_IMU_data != NULL)
    {
        float stick = rc_data[TEMP].rc.rocker_r_;
        if (stick > -20.0f && stick < 20.0f)
            stick = 0.0f;

        float target_vel_deg = stick / 660.0f * yaw_speed_ref_deg;
        BigYawSpeedControl(target_vel_deg * DEGREE_2_RAD);
    }
}

// 遥控和标定共用横杆方向、死区和满杆速度，返回本周期角度增量（°）。
static float ManualYawStepDeg(void)
{
    float stick = -rc_data[TEMP].rc.rocker_r_;
    if (stick > -20.0f && stick < 20.0f)
        stick = 0.0f;
    float rate_deg = stick / 660.0f * follow_max_vel;

    float dt = DWT_GetDeltaT(&follow_dwt);
    if (dt > 0.02f)
        dt = 0.01f;
    return rate_deg * dt;
}

// 跟随模式：摇杆更新枪口惯性角，大小 Yaw 协同跟踪。
static void GimbalHandleFollow(void)
{
    if (gimba_IMU_data == NULL)
        return;

    GunAngleRefLock();
    gun_angle_ref += ManualYawStepDeg();
    GunAngleControl();
}

#ifdef DBUS
// 对时和标定都保持大 Yaw；标定放行后才允许横杆改变小 Yaw 的相对位置。
static void GimbalHandleFixedYaw(uint8_t allow_stick)
{
    if (gimba_IMU_data == NULL || !INS_init_done || !isfinite(gimba_IMU_data->YawTotalAngle))
    {
        g_vision_debug.big_yaw_held    = 0;
        g_vision_debug.small_yaw_ready = 0;
        DMMotorSetRef(yaw_motor, 0.0f);
        if (small_yaw_motor)
            DJIMotorStop(small_yaw_motor);
        return;
    }

    if (!g_vision_debug.big_yaw_held)
    {
        g_vision_debug.big_yaw_ref_deg = gimba_IMU_data->YawTotalAngle;
        g_vision_debug.big_yaw_held    = 1;
        yaw_angle_pid.Iout             = 0.0f;
        yaw_speed_pid.Last_Output      = 0.0f;
    }
    BigYawAngleControl(g_vision_debug.big_yaw_ref_deg);

    // 等待反馈或独立停机时不积累摇杆位移，恢复时从实测位置重新接管。
    if (small_yaw_disable || !small_yaw_motor || !small_yaw_motor->feed_cnt ||
        small_yaw_motor->safety_fault || !DaemonIsOnline(small_yaw_motor->daemon))
    {
        g_vision_debug.small_yaw_ready = 0;
        if (small_yaw_motor)
            DJIMotorStop(small_yaw_motor);
        return;
    }

    float target = g_vision_debug.small_yaw_ref_ecd;
    if (!g_vision_debug.small_yaw_ready)
    {
        target = small_yaw_motor->measure.ecd;
        DWT_GetDeltaT(&follow_dwt);
        g_vision_debug.small_yaw_ready = 1;
    }
    else if (allow_stick)
    {
        target += ManualYawStepDeg() / ECD_ANGLE_COEF_DJI;
    }

    // 限制积分值本身，长时间顶住限位后反向推杆也能立即返回。
    target = fminf(SMALL_YAW_ECD_MAX, fmaxf(SMALL_YAW_ECD_MIN, target));
    g_vision_debug.small_yaw_ref_ecd = target;
    SmallYawSetEcd((uint16_t)(target + 0.5f));
    DJIMotorEnable(small_yaw_motor);
}
#endif

/* ==================== Pitch 目标与力矩测试 ==================== */

#ifdef DBUS
// Ozone：左中档专用。只改变位置目标的生成方式，电机仍使用原有 MIT 参数。
static volatile struct
{
    float    speed_rad_s;  // 满杆角速度（rad/s）
    uint16_t deadband;     // 右纵杆回中死区（遥控器原始值）
} g_pitch_test = {.speed_rad_s = 0.30f, .deadband = 20};

static float PitchTestTarget(float stick, float lo, float hi)
{
    // 切档、启动和重连时，PitchRampReset 已用实测位置初始化参考值。
    // 只对上一拍实际下发的目标积分，回中保持，顶住限位也不会继续累积。
    float ref = g_pitch_ramp.ref_rad;
    if (!g_pitch_ramp.active)
    {
        uint64_t now = SampleClockUs();
        uint64_t dt  = now - pitch_last_us;
        pitch_last_us = now;

        float speed = g_pitch_test.speed_rad_s;
        float dead  = g_pitch_test.deadband;
        if (dt <= 20000u && isfinite(speed) && speed > 0.0f && speed <= 1.0f &&
            dead < 660.0f && fabsf(stick) > dead)
        {
            float ratio = (fminf(fabsf(stick), 660.0f) - dead) / (660.0f - dead);
            ref += copysignf(ratio * speed * (float)dt * 1e-6f, stick);
        }
    }
    return fminf(hi, fmaxf(lo, ref));
}
#endif

static float ManualPitchTarget(void)
{
    const float hi = 0.022f, lo = -0.78f;
    float stick = rc_data[TEMP].rc.rocker_r1;
#ifdef DBUS
    if (gimbal_ctl_prev_mode == GIMBAL_CTL_PITCH_RATE)
        return PitchTestTarget(stick, lo, hi);

    float ratio = (660.0f + stick) / 1320.0f;  // -660 对应下限，+660 对应上限
#else
    float ratio = (660.0f - stick) / 1320.0f;  // 天地飞沿用原方向
#endif
    return lo + fminf(1.0f, fmaxf(0.0f, ratio)) * (hi - lo);
}

// 目标优先级：辨识、退出辨识后的保持、视觉、手动。
static void GimbalHandlePitch(uint8_t vision_mode, uint8_t vision_locked)
{
    if (pitch_motor == NULL)
        return;

    static float pos_ref;

    // 离线时中止辨识并重置启动计数，重新上线后从实测位置接管。
    if (!pitch_motor->rx_count || !DaemonIsOnline(pitch_motor->motor_daemon))
    {
#ifdef DBUS
        DMMotorStop(pitch_motor);
#endif
        if (pitch_ident_auto == 1)
            pitch_ident_auto = 3;
        pitch_ident_enable  = 0;
        pitch_ident_active  = 0;
        pitch_ident_settled = 0;
        pitch_startup_count = 0;
        g_pitch_ramp.active = 0;
        pos_ref             = pitch_motor->measure.position;
        DMMotorSetRef(pitch_motor, pos_ref);
        return;
    }

    // 等待对时时锁住进档位置，不能把每次实测值当新目标，否则重力偏差会累积。
#ifdef DBUS
    if (pitch_startup_count == 0)
    {
        PitchRampReset();
        DMMotorSetRef(pitch_motor, g_pitch_ramp.ref_rad);
        DMMotorEnable(pitch_motor);
    }
    if (gimbal_ctl_prev_mode == GIMBAL_CTL_HOLD)
    {
        pitch_startup_count = 50;
        if (!g_pitch_ramp.active)
            PitchRampReset();
        pos_ref = g_pitch_ramp.ref_rad;
        g_pitch_ramp.target_rad = pos_ref;
        pitch_debug_ref = pos_ref;
        pitch_debug_out = pitch_motor->measure.position;
        pitch_debug_vel = pitch_motor->measure.velocity;
        pitch_debug_err = pos_ref - pitch_debug_out;
        pitch_debug_torque = pitch_motor->measure.torque;
        DMMotorSetRef(pitch_motor, pos_ref);
        return;
    }
#endif

    // 启动计数达到 50 前，目标始终跟随当前位置。
    if (pitch_startup_count < 50)
        pitch_startup_count++;
    if (pitch_startup_count < 50)
    {
        PitchRampReset();
        pos_ref = pitch_motor->measure.position;
        DMMotorSetRef(pitch_motor, pos_ref);
        return;
    }

    // 自动辨识和手动指定辨识角度共用同一条限速路径。
    if (pitch_ident_auto == 1 && !pitch_ident_active)
        pitch_ident_enable = 1;
    if (pitch_ident_enable)
    {
        float now_ms = DWT_GetTimeline_ms();

        // 首次进入辨识时，从当前角度起步，并在退出后保持最后的给定位置。
        if (!pitch_ident_active)
        {
            pos_ref                = pitch_motor->measure.position;
            pitch_ident_target_rad = pos_ref;
            pitch_ident_last_ms    = now_ms;
            pitch_ident_stable_ms  = 0.0f;
            pitch_ident_settled    = 0;
            pitch_ident_active     = 1;
            pitch_ident_exit_hold  = 1;
        }

        // 将时间差换算为秒；调试暂停等造成的异常间隔不计入本次位移。
        float dt            = (now_ms - pitch_ident_last_ms) * 0.001f;
        pitch_ident_last_ms = now_ms;
        if (dt < 0.0f || dt > 0.02f)
            dt = 0.0f;

        float target = pitch_ident_target_rad;
        if (!isfinite(target))
            target = pos_ref;

        // 辨识目标限于 [-0.75, 0] rad，给定速度不超过 0.5 rad/s。
        if (target < -0.75f)
            target = -0.75f;
        if (target > 0.0f)
            target = 0.0f;
        pitch_ident_target_rad = target;

        float speed = pitch_ident_speed_limit;
        if (!isfinite(speed) || speed <= 0.0f)
            speed = 0.10f;
        if (speed > 0.5f)
            speed = 0.5f;

        float step  = speed * dt;
        float delta = target - pos_ref;
        if (delta > step)
            delta = step;
        if (delta < -step)
            delta = -step;
        pos_ref += delta;

        // 实测位置、给定位置和反馈速度连续满足条件 1 s，标记到位。
        if (fabsf(target - pitch_motor->measure.position) < 0.01f && fabsf(target - pos_ref) < 0.001f &&
            fabsf(pitch_motor->measure.velocity) < 0.03f)
            pitch_ident_stable_ms += dt * 1000.0f;
        else
            pitch_ident_stable_ms = 0.0f;
        pitch_ident_settled = pitch_ident_stable_ms >= 1000.0f;
    }
    else if (pitch_ident_exit_hold)
    {
        pitch_ident_active  = 0;
        pitch_ident_settled = 0;

        // 退出后保持最后一次给定，直到 Pitch 摇杆幅值超过 200。
        if (rc_data[TEMP].rc.rocker_r1 > 200 || rc_data[TEMP].rc.rocker_r1 < -200)
            pitch_ident_exit_hold = 0;
    }
    else if (vision_mode)
    {
        if (vision_locked)
        {
            // 视觉角度以度为单位，超出有效范围时保持当前实测位置。
            float vp = vision_data->pitch;
            if (VisionAnglesValid(vision_data->yaw, vp))
            {
                float pitch_ref = pitch_vision_horizon + vp * DEGREE_2_RAD * pitch_vision_dir;
                if (pitch_ref > pitch_vision_max)
                    pitch_ref = pitch_vision_max;
                if (pitch_ref < pitch_vision_min)
                    pitch_ref = pitch_vision_min;
                pos_ref = pitch_ref;
            }
            else
                pos_ref = pitch_motor->measure.position;
        }
        else
        {
            // 首次锁定前保持水平，丢失目标后保持当前实测位置。
#ifdef DBUS
            // 刚切入时尚无正式指令，不能因为调试缓存被清空而突然回水平。
            if (!vision_data || !VisionIsOnline() || !vision_data->has_control)
                pos_ref = pitch_motor->measure.position;
            else
#endif
                pos_ref = vision_ever_locked ? pitch_motor->measure.position : pitch_vision_horizon;
        }
    }
    else
    {
        pos_ref = ManualPitchTarget();
    }

    // 辨识已有独立限速，不叠加就位斜坡。
    if (!pitch_ident_enable && !pitch_ident_exit_hold)
        pos_ref = PitchRampStep(pos_ref);

    // 下发位置目标，并记录本周期辨识和调试所需的反馈。
    pitch_debug_ref = pos_ref;
    pitch_debug_out = pitch_motor->measure.position;
    pitch_debug_vel = pitch_motor->measure.velocity;
    pitch_debug_err = pos_ref - pitch_motor->measure.position;
    DMMotorSetRef(pitch_motor, pos_ref);
    pitch_debug_torque = pitch_motor->measure.torque;

    // 以下仅用于 MIT 力矩测试，默认的位置控制不经过这里。
    if (pitch_motor->mit.torque_control)
    {
        static uint32_t mit_log_ms;
        float           q = pitch_motor->measure.position;
        float           v = pitch_motor->measure.velocity;

        if (!isfinite(q) || !isfinite(v) || q < -0.75f || q > 0.01f ||
            !DaemonIsOnline(pitch_motor->motor_daemon))
            pitch_mit_request = 0;

        // 限制测试时长和重力前馈比例。
        uint32_t duration = pitch_mit_test_duration_ms;
        if (!duration || duration > 2000)
            duration = 500;

        float scale = pitch_gravity_scale;
        if (!isfinite(scale) || scale < 0)
            scale = 0;
        if (scale > 1)
            scale = 1;
        pitch_gravity_ff = scale * (1.04338105f * cosf(q) - 0.25224013f * sinf(q));

        // 超出测试范围的增益只在本次计算中置零，不改写 Ozone 变量。
        float kp = pitch_mit_kp, kd = pitch_mit_kd;
        if (!isfinite(kp) || kp < 0 || kp > 10)
            kp = 0;
        if (!isfinite(kd) || kd < 0 || kd > 1)
            kd = 0;

        float cmd = kp * (pos_ref - q) - kd * v + pitch_gravity_ff;
        if (!isfinite(cmd))
        {
            cmd               = 0;
            pitch_mit_request = 0;
        }

        if (cmd > 2)
            cmd = 2;
        if (cmd < -2)
            cmd = -2;

        // 将限幅后的指令和请求写入电机实例，实际运行状态由驱动反馈。
        pitch_mit_command            = cmd;
        pitch_motor->mit.torque      = pitch_mit_command;
        pitch_motor->mit.duration_ms = duration;
        pitch_motor->mit.update_tick = HAL_GetTick();
        pitch_motor->mit.arm         = pitch_mit_request;
        pitch_mit_arm                = pitch_motor->mit.test_state == 1;

        if (HAL_GetTick() - mit_log_ms >= 50)
        {
            SEGGER_RTT_printf(
                0,
                "MITP,ms:%u,arm:%u,q_mrad:%d,ref_mrad:%d,v_mrad_s:%d,ff_mNm:%d,cmd_mNm:%d,feedback_mNm:%d\n",
                HAL_GetTick(),
                (unsigned)pitch_mit_arm,
                (int)(q * 1000),
                (int)(pos_ref * 1000),
                (int)(v * 1000),
                (int)(pitch_gravity_ff * 1000),
                (int)(pitch_mit_command * 1000),
                (int)(pitch_motor->measure.torque * 1000));
            mit_log_ms = HAL_GetTick();
        }
    }
}

/* ==================== 云台周期任务 ==================== */

void GimbalTask()
{
    static uint32_t small_log_ms;
    static uint8_t  small_last_fault = 255;
    uint32_t        now_log          = HAL_GetTick();

    // 小 Yaw 每 100 ms 记录一次状态，故障码变化时立即记录。
    if (small_yaw_motor &&
        (now_log - small_log_ms >= 100 || small_last_fault != small_yaw_motor->safety_fault))
    {
        SEGGER_RTT_printf(
            0,
            "SMALLYAW,ms:%u,ecd:%u,ref_mdeg:%d,angle_mdeg:%d,vel_mdeg_s:%d,ff_mdeg_s:%d,cmd:%d,current:%d,on:%u,fault:%u,isolated:%u\n",
            now_log,
            (unsigned)small_yaw_motor->measure.ecd,
            (int)(small_yaw_motor->motor_controller.pid_ref * 1000),
            (int)(small_yaw_motor->measure.total_angle * 1000),
            (int)(small_yaw_motor->measure.speed_aps * 1000),
            (int)(small_yaw_ff_speed * 1000),
            (int)small_yaw_motor->set_value,
            (int)small_yaw_motor->measure.real_current,
            (unsigned)DaemonIsOnline(small_yaw_motor->daemon),
            (unsigned)small_yaw_motor->safety_fault,
            (unsigned)pitch_ident_yaw_isolated);

        small_log_ms     = now_log;
        small_last_fault = small_yaw_motor->safety_fault;
    }

    // 调试角度保留电机零位；底盘坐标变换另用 GimbalGetYawSingleRoundAngle。
    if (yaw_motor != NULL)
    {
        yaw_position_rad_debug = yaw_motor->measure.position;
        float a                = yaw_position_rad_debug * RAD_2_DEGREE;
        if (a < 0.0f)
            a += 360.0f;
        yaw_single_round_deg_debug = a;
    }

    // 先解析拨杆，遥控器离线时强制失能。
    gimbal_ctl_mode_e mode = GimbalDecodeMode();
    if (!RemoteControlIsOnline())
        mode = GIMBAL_CTL_DISABLE;

#ifdef DBUS
    UpdateVisionDebug(mode);
#endif
    GimbalSmallYawInit();

    // 同步 Ozone 中调整的角度环输出限幅。
    if (small_yaw_motor != NULL)
    {
        small_yaw_motor->motor_controller.angle_PID.MaxOut  = small_yaw_max_vel;
        small_yaw_motor->motor_controller.angle_PID.MaxOut_ = -small_yaw_max_vel;
    }

    yaw_angle_pid.MaxOut  = big_yaw_max_vel;
    yaw_angle_pid.MaxOut_ = -big_yaw_max_vel;

    // 失能优先级最高，处理完直接退出本周期。
    if (mode == GIMBAL_CTL_DISABLE)
    {
        gimbal_ctl_prev_mode = mode;
        GimbalHandleDisable();
        rc_online = RemoteControlIsOnline();
        return;
    }

#ifdef DBUS
    if (gimbal_ctl_prev_mode != mode)
    {
        // 进档先用实测位置接管，再缓慢移向新目标。
        PitchRampReset();
        // 切换控制源后重新锁定当前朝向，不延续上一个模式的视觉目标。
        gun_angle_ref_locked = 0;
        last_vision_track    = 0;
        vision_ever_locked   = 0;
        if (mode == GIMBAL_CTL_VISION || mode == GIMBAL_CTL_HOLD || mode == GIMBAL_CTL_PITCH_RATE)
            pitch_ident_exit_hold = 0;
        if (gimbal_ctl_prev_mode == GIMBAL_CTL_DISABLE)
        {
            // Pitch 由 GimbalHandlePitch 在首帧真实反馈到达后接管。
            DMMotorEnable(yaw_motor);
            if (small_yaw_motor && small_yaw_motor->feed_cnt)
                DJIMotorSetRef(small_yaw_motor, small_yaw_motor->measure.total_angle);
        }
        gimbal_ctl_prev_mode = mode;
    }
#endif

    // 辨识时锁存 Yaw 隔离标志。标志保持期间只执行 Pitch 控制和辨识。
    if (pitch_ident_enable || pitch_ident_auto == 1)
        pitch_ident_yaw_isolated = 1;
    if (pitch_ident_yaw_isolated)
    {
        small_yaw_ff_speed = 0.0f;
        DJIMotorStop(small_yaw_motor);
        DMMotorSetRef(yaw_motor, 0.0f);
#ifdef DBUS
        // 辨识隔离尚未解除时，视觉档保持当前俯仰，不从摇杆接收位置。
        if (mode == GIMBAL_CTL_HOLD || mode == GIMBAL_CTL_VISION)
        {
            if (mode == GIMBAL_CTL_HOLD)
                GimbalHandlePitch(0, 0);
            else
                DMMotorSetRef(pitch_motor, g_pitch_ramp.ref_rad);
            return;
        }
#endif
        GimbalHandlePitch(0, 0);
        PitchIdentAutoUpdate();
        return;
    }

    // 标定档先对齐编码器目标再使能，避免执行上个模式的残留指令。
    if (small_yaw_motor != NULL && mode != GIMBAL_CTL_CALIBRATE && mode != GIMBAL_CTL_HOLD)
    {
        if (small_yaw_disable)
            DJIMotorStop(small_yaw_motor);
        else
            DJIMotorEnable(small_yaw_motor);
    }

#ifdef SBUS
    if (gimbal_ctl_prev_mode != mode)
        PitchRampReset();
    // 退出速度模式时重新锁定枪口，避免沿用切换前的角度目标。
    if (gimbal_ctl_prev_mode == GIMBAL_CTL_SPEED && mode != GIMBAL_CTL_SPEED)
        gun_angle_ref_locked = 0;
    gimbal_ctl_prev_mode = mode;
#endif

    // 首次需要控制时取得姿态和视觉数据指针。
    if (gimba_IMU_data == NULL)
        gimba_IMU_data = INS_Init();
    if (vision_data == NULL)
        vision_data = VisionGetRecv();

    // 标定档只控制小 Yaw 相对位置，关闭大 Yaw 角速度对它的前馈。
    if (gimba_IMU_data != NULL && mode != GIMBAL_CTL_CALIBRATE && mode != GIMBAL_CTL_HOLD)
        small_yaw_ff_speed =
            -small_yaw_stab_gain * gimba_IMU_data->Gyro[2] * GYRO2GIMBAL_DIR_YAW * RAD_2_DEGREE;
    else
        small_yaw_ff_speed = 0.0f;

    // 视觉锁定状态发生变化时，下一次保持从当前枪口角开始。
    uint8_t vision_online = 0, vision_locked = 0;
    if (mode == GIMBAL_CTL_VISION)
    {
        vision_online = VisionIsOnline();
        vision_locked = vision_online && vision_data != NULL && vision_data->target_state == READY_TO_FIRE;

        if (vision_locked != last_vision_track)
        {
            gun_angle_ref_locked = 0;
            PitchRampReset();
        }
        last_vision_track = vision_locked;
        if (vision_locked)
            vision_ever_locked = 1;
    }
    else
    {
        vision_ever_locked = 0;
    }

#ifdef SBUS
    // 天地飞保留原摇杆接管逻辑；DBUS 正式视觉档不读摇杆，也不因丢锁切回手动。
    uint8_t manual_override = 0;
    if (mode == GIMBAL_CTL_VISION && vision_manual_test)
    {
        float stick_yaw = rc_data[TEMP].rc.rocker_r_;
        float stick_pit = rc_data[TEMP].rc.rocker_r1;
        manual_override =
            (stick_yaw > 200.0f || stick_yaw < -200.0f || stick_pit > 200.0f || stick_pit < -200.0f);
    }

    if (manual_override)
        mode = GIMBAL_CTL_FOLLOW;
#endif

    switch (mode)
    {
#ifdef DBUS
    case GIMBAL_CTL_HOLD:
    case GIMBAL_CTL_CALIBRATE:
        GimbalHandleFixedYaw(mode == GIMBAL_CTL_CALIBRATE);
        break;
#endif
    case GIMBAL_CTL_VISION:
        GimbalHandleVision(vision_locked);
        break;
    case GIMBAL_CTL_SPEED:
        GimbalHandleSpeed();
        break;
    case GIMBAL_CTL_PITCH_RATE:
    case GIMBAL_CTL_FOLLOW:
    default:
        GimbalHandleFollow();
        break;
    }

    rc_online = RemoteControlIsOnline();
    GimbalHandlePitch(mode == GIMBAL_CTL_VISION, vision_locked);
    PitchIdentAutoUpdate();
}

/* ==================== 对准判断与反馈接口 ==================== */

uint8_t GimbalVisionTargetAligned(float tolerance_deg)
{
    if (tolerance_deg < 0.0f)
        tolerance_deg = -tolerance_deg;

    // 先清除就绪标志，避免提前返回时沿用上次的对准结果。
    vision_align_tolerance_deg = tolerance_deg;
    vision_align_yaw_ready     = 0;
    vision_align_pitch_ready   = 0;
    vision_align_ready         = 0;

    if (vision_data == NULL)
        vision_data = VisionGetRecv();
    if (gimba_IMU_data == NULL)
        gimba_IMU_data = INS_Init();

    if (!VisionIsOnline() || vision_data == NULL || vision_data->target_state != READY_TO_FIRE ||
        pitch_motor == NULL || pitch_motor->motor_daemon == NULL ||
        pitch_motor->motor_daemon->temp_count == 0)
        return 0;

    // 这里直接比较视觉原始目标与枪口累计角，不叠加控制偏置，也不做跨圈折算。
    float theta_big     = (gimba_IMU_data != NULL) ? gimba_IMU_data->YawTotalAngle : 0.0f;
    float small_yaw_deg = 0.0f;
    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0)
    {
        small_yaw_deg = ((float)small_yaw_motor->measure.ecd - SMALL_YAW_ECD_CENTER) * ECD_ANGLE_COEF_DJI;
    }

    float gun_deg   = theta_big + small_yaw_deg;
    float yaw_error = vision_data->yaw - gun_deg;
    if (yaw_error < 0.0f)
        yaw_error = -yaw_error;

    vision_align_yaw_target_deg = vision_data->yaw;
    vision_align_yaw_actual_deg = gun_deg;
    vision_align_yaw_error_deg  = yaw_error;
    vision_align_yaw_ready      = (yaw_error <= tolerance_deg) ? 1 : 0;

    // Pitch 沿用视觉控制的位置换算与限幅，再将误差转为度。
    float vp = vision_data->pitch;
    if (!VisionAnglesValid(vision_data->yaw, vp))
        return 0;

    float pitch_target = pitch_vision_horizon + vp * DEGREE_2_RAD * pitch_vision_dir;
    if (pitch_target > pitch_vision_max)
        pitch_target = pitch_vision_max;
    if (pitch_target < pitch_vision_min)
        pitch_target = pitch_vision_min;

    float pitch_error = (pitch_motor->measure.position - pitch_target) * RAD_2_DEGREE;
    if (pitch_error < 0.0f)
        pitch_error = -pitch_error;

    vision_align_pitch_target_rad = pitch_target;
    vision_align_pitch_actual_rad = pitch_motor->measure.position;
    vision_align_pitch_error_deg  = pitch_error;
    vision_align_pitch_ready      = (pitch_error <= tolerance_deg) ? 1 : 0;
    vision_align_ready            = (vision_align_yaw_ready && vision_align_pitch_ready) ? 1 : 0;

    return vision_align_ready;
}

// 视觉反馈顺序固定为大 Yaw、Pitch。协议字段 cur 存放力矩，不是电流。
void GimbalGetMotorFeedback(int16_t speed[2], int32_t pos[2], int16_t cur[2])
{
    DMMotorInstance *motors[2] = {yaw_motor, pitch_motor};

    for (uint8_t i = 0; i < 2; i++)
    {
        if (motors[i] == NULL)
        {
            speed[i] = 0;
            pos[i]   = 0;
            cur[i]   = 0;
            continue;
        }

        speed[i] = (int16_t)(motors[i]->measure.velocity * 100.0f);
        pos[i]   = (int32_t)(motors[i]->measure.position * 1000.0f);
        cur[i]   = (int16_t)(motors[i]->measure.torque * 1000.0f);
    }
}

// Called with CAN interrupts masked by StatusUart_Task.
void GimbalTakeFaults(uint16_t *pitch, uint16_t *big, uint8_t *small)
{
    if (pitch_motor) {
        *pitch |= pitch_motor->pending_errors;
        pitch_motor->pending_errors = 0;
        if (pitch_motor->measure.state > 1) *pitch |= 1u << pitch_motor->measure.state;
    }
    if (yaw_motor) {
        *big |= yaw_motor->pending_errors;
        yaw_motor->pending_errors = 0;
        if (yaw_motor->measure.state > 1) *big |= 1u << yaw_motor->measure.state;
    }
    *small = small_yaw_motor ? small_yaw_motor->safety_fault : 0;
}

void GimbalGetSampleTimes(uint64_t *big_yaw, uint64_t *small_yaw, uint64_t *pitch)
{
    *big_yaw   = yaw_motor ? yaw_motor->sample_us : 0;
    *small_yaw = small_yaw_motor ? small_yaw_motor->sample_us : 0;
    *pitch     = pitch_motor ? pitch_motor->sample_us : 0;
}

float GimbalGetPitchPosition(void)
{
    if (pitch_motor == NULL)
        return 0.0f;

    return pitch_motor->measure.position;
}

float GimbalGetYawSingleRoundAngle(void)
{
    if (yaw_motor == NULL)
        return 0.0f;

    // 扣除车头对齐偏置，将相对底盘前向的角度归一到 [-180°, 180°)。
    float angle_deg = (yaw_motor->measure.position - YAW_CHASSIS_ALIGN_POSITION_RAD) * RAD_2_DEGREE;
    while (angle_deg >= 180.0f)
        angle_deg -= 360.0f;
    while (angle_deg < -180.0f)
        angle_deg += 360.0f;

    return angle_deg;
}

float GimbalGetSmallYawPosition(void)
{
    if (small_yaw_motor == NULL)
        return 0.0f;

    return ((float)small_yaw_motor->measure.ecd - SMALL_YAW_ECD_CENTER) * ECD_ANGLE_COEF_DJI;
}

float GimbalGetImuYawDegrees(void)
{
    return gimba_IMU_data ? gimba_IMU_data->YawTotalAngle : 0.0f;
}

int Gimbal_StatusLines(char *dst, int max)
{
    if (dst == NULL || max <= 0)
        return 0;

    // 当前三行仅报告电机实例是否存在，其他数值字段用零占位。
    int n = snprintf(dst,
                     (size_t)max,
                     "$M,0,YAW,0,0,0,%u\n$M,1,PITCH,0,0,0,%u\n$M,2,SMALLYAW,0,0,0,%u\n",
                     (unsigned)(yaw_motor != NULL),
                     (unsigned)(pitch_motor != NULL),
                     (unsigned)(small_yaw_motor != NULL));

    return (n > 0 && n < max) ? n : 0;
}
