#ifndef DMMOTOR_H
#define DMMOTOR_H
#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"

#define DM_MOTOR_CNT 4

#define DM_P_MIN  (-12.5f)
#define DM_P_MAX  12.5f
#define DM_V_MIN  (-200.0f)
#define DM_V_MAX  200.0f
#define DM_T_MIN  (-10.0f)
#define DM_T_MAX   10.0f
#define DM_KP_MIN  0.0f
#define DM_KP_MAX  5.0f
#define DM_KD_MIN  0.0f
#define DM_KD_MAX  5.0f

typedef struct 
{
    uint8_t id;
    uint8_t state;
    float velocity;
    float last_position;
    float position;
    float torque;
    float T_Mos;
    float T_Rotor;
    int32_t total_round;
}DM_Motor_Measure_s;

typedef struct
{
    uint16_t position_des;
    uint16_t velocity_des;
    uint16_t torque_des;
    uint16_t Kp;
    uint16_t Kd;
}DMMotor_Send_s;
/* 单次MIT保持测试统计，结果保留到下一次有效请求。角度rad，力矩N*m。 */
typedef struct
{
    uint32_t test_id;
    uint32_t hold_samples; // 只统计爬升结束后的控制采样
    float scale;
    float start_position;
    float target_position;
    float end_position;
    float min_position;
    float max_position;
    float peak_speed;
    float feedback_correction_sum;
    float measured_torque_sum;
} DM_MIT_Test_Stats_s;

/* ==================== 位置/速度模式变量 ==================== */
typedef struct
{
    float pid_ref;                  // 目标位置: 原生 POSVEL 模式下直接作为 p_des 发给电机
    volatile Motor_Working_Type_e stop_flag; // 应用任务写入，电机任务读取
} DM_PosVel_s;

/* ==================== MIT 模式变量 ==================== */
typedef struct
{
    uint8_t torque_control;        // 定点保持测试(一次性), 不复用旧速度目标
    uint8_t pos_ctrl;              // 1=纯MIT位置模式: p_des=pid_ref, Kp/Kd可调, t_ff=重力前馈
    volatile uint8_t request;      // 应用层单次测试请求
    volatile uint8_t arm;          // MIT 使能
    volatile float torque;         // MIT 力矩
    volatile uint32_t update_tick; // 上次更新 tick
    volatile uint32_t duration_ms; // 测试时长
    volatile uint32_t exit_reason; // 1计时完成 2撤销请求 3离线 4错误态 5停止 6位移/速度 7参数
    volatile float exit_position;
    volatile float exit_velocity;
    volatile uint32_t test_state; // 0空闲 1进行中 2完成 3保护退出
    volatile uint32_t tx_start_tick;
    volatile uint32_t tx_stop_tick;
    volatile float hold_ref;           // 电机任务当前保持目标, rad
    DM_MIT_Test_Stats_s stats;         // 单次MIT保持测试统计
} DM_MIT_s;

typedef struct
{
    /* ---------- 公共: 测量 / 使能 / 设置 ---------- */
    DM_Motor_Measure_s measure;
    /* 2026-11-11：掉线重连标志。
     * 由 DMMotorLostCallback（daemon 超时回调）置 1；
     * 任务里检测到"反馈已恢复 + 本标志"时**补发一次**清错误和使能，然后清 0。
     * 只在断线重连时补发，不做周期性重发。*/
    volatile uint8_t need_reenable;
    Motor_Control_Setting_s motor_settings;

    /* ---------- 位置/速度模式变量 ---------- */
    DM_PosVel_s posvel;

    /* ---------- MIT 模式变量 ---------- */
    DM_MIT_s mit;

    /* ---------- 公共: CAN / 守护 / 诊断 ---------- */
    CANInstance *motor_can_instace;
    DaemonInstance *motor_daemon;
    uint32_t lost_cnt;
    volatile uint16_t pending_errors; // Bits indexed by feedback ERR nibble.
    volatile uint32_t rx_count;
    uint64_t sample_us;  // 本板收到该帧 CAN 反馈的单调时间（μs）
    volatile uint32_t last_rx_tick;
    volatile uint32_t rx_max_gap_ms;

    /* ---------- 公共: 范围 / 模式 / 寄存器 ---------- */
    float p_max;   // 位置映射范围
    float v_max;   // 速度映射范围
    float t_max;   // 扭矩映射范围
    float kp_max;  // Kp 范围上限
    float kd_max;  // Kd 范围上限
    uint8_t native_mode;        // 目标控制模式
    uint8_t cached_native_mode; // 已确认切换成功的模式(0=未知)
    // 寄存器读写响应捕获
    uint8_t reg_pending;        // 1=等待响应中
    uint8_t reg_addr;           // 请求的寄存器地址
    union {
        float f;      // float型寄存器 (KP, KI, PMAX...)
        uint32_t u32; // uint32型寄存器 (CTRL_MODE, MST_ID...)
    } reg_value;      // 响应数据
} DMMotorInstance;

/* 手册原生控制模式 (寄存器0x0A) */
#define DM_NATIVE_MODE_MIT      1
#define DM_NATIVE_MODE_POSVEL   2  // 位置速度
#define DM_NATIVE_MODE_VEL      3  // 速度
#define DM_NATIVE_MODE_POSCUR   4  // 力位混控

typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,   // 使能,会响应指令
    DM_CMD_RESET_MODE = 0xfd,   // 停止
    DM_CMD_ZERO_POSITION = 0xfe, // 将当前的位置设置为编码器零位
    DM_CMD_CLEAR_ERROR = 0xfb // 清除电机过热错误
}DMMotor_Mode_e;

DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);

void DMMotorSetRef(DMMotorInstance *motor, float ref);

void DMMotorOuterLoop(DMMotorInstance *motor,Closeloop_Type_e closeloop_type);

void DMMotorEnable(DMMotorInstance *motor);

void DMMotorStop(DMMotorInstance *motor);
void DMMotorCaliEncoder(DMMotorInstance *motor);
void DMMotorControlInit();
void DMMotorSwitchMode(DMMotorInstance *motor, uint8_t native_mode); // 切换原生控制模式(含读→失能→写→存→确认→使能)
#endif // !DMMOTOR
