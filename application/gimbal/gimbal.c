#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "dmmotor.h"
#include "remote_control.h"
#include <math.h>
#include <stdio.h>
#include "SEGGER_RTT.h"
extern RC_ctrl_t *rc_data;

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DMMotorInstance *pitch_motor;//Pitch用的达妙4310
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅??
static Publisher_t *gimbal_pub;                   // 云台应用消息发布??云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅??
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信??
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信??
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
static DMMotorInstance *yaw_motor; //达妙4310大yaw CAN1
static DJIMotorInstance *small_yaw_motor; //GM6020小yaw CAN2
static Vision_Recv_s *vision_data; // 视觉接收数据(右中自瞄?? 懒加??
static float speed_forward;
static float rotate_compensator;

// 双环PID: 角度??外环) + 速度??内环)
static PIDInstance yaw_angle_pid; // 角度?? YawTotalAngle ??目标角速度
static PIDInstance yaw_speed_pid; // 速度?? Gyro[2] ??电机速度指令
static float gun_angle_ref;          // 枪口惯性目标角 θ_gun_ref(°) ??大yaw/小yaw角度联动的唯一目标
static uint8_t gun_angle_ref_locked; // 是否已锁定初始枪口角(上电/切换后首次锁存当前θ_gun)

/* ==================== 视觉控制速度上限 (Ozone 实时可调, GimbalTask 每拍同步??PID) ==================== */
volatile float small_yaw_max_vel = 2000.0f; // 小yaw角度环输出上??°/s (bjy正常??000)
volatile float big_yaw_max_vel   = 150.0f;  // 大yaw角度环输出上??°/s (bjy正常??50)

/* ==================== 小yaw世界系自??(Ozone实时可调) ==================== */
/* 小yaw反馈本身是GM6020编码??相对大yaw), 看不到世界系运动??
 * ??IMU 陀螺仪 Gyro[2] 反向作为速度前馈灌进小yaw速度?? 大yaw受扰转动??
 * 小yaw反向补偿, 使枪口在惯性系保持指向, 而不是只相对大yaw锁编码器??
 *   gain=0: 关闭(纯大yaw?? 旧行??
 *   gain=1: 完全世界系自??
 *   gain<0: 方向反了, 取负值即??*/
volatile float small_yaw_stab_gain = 1.0f;   // 自稳增益 (Ozone可调)
static float small_yaw_ff_speed = 0.0f;      // 速度环前馈??deg/s, GimbalTask每拍刷新

/* 标定开?? 掐掉小yaw输出(0电流), 手动转动读机械限位??
 * Ozone??=掐掉(自由转动), 0=恢复闭环??*/
volatile uint8_t small_yaw_disable = 0;

// Pitch轴双环PID
static PIDInstance pitch_angle_pid;
static PIDInstance pitch_speed_pid;
static float pitch_angle_ref;
static uint8_t pitch_angle_ref_locked;

/* ==================== 控制模式状态机 ==================== */
/* 拨杆 ??控制模式 显式状态机, 每个状态一个处理函??
 * 注意: 这里??gimbal_ctl_mode_e, 避免??robot_def.h 里已有的
 *       gimbal_mode_e (CMD云台模式) 重名冲突 */
typedef enum {
    GIMBAL_CTL_DISABLE = 0,  // 急停失能: 停所有电??
    GIMBAL_CTL_FOLLOW,       // 手动跟随: 小yaw摇杆 + 大yaw回中
    GIMBAL_CTL_SPEED,        // 大yaw速控: 小yaw锁死 + 大yaw摇杆速控
    GIMBAL_CTL_VISION,       // 视觉自瞄: 锁敌/未锁敌两子状??
} gimbal_ctl_mode_e;

static gimbal_ctl_mode_e gimbal_ctl_prev_mode = GIMBAL_CTL_DISABLE; // 上一拍状?? 用于切换重锁


void GimbalInit()
{

    //姿态还没写，写了解除注??
    // gimba_IMU_data = INS_Init(); // IMU初始化在StartINSTASK中完??此处不需??

    //小YAW电机 GM6020 ??CAN2(编码器闭?? 锁住当前位置)
    Motor_Init_Config_s small_yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 20,
                .Ki = 0,
                .Kd = 0.0f,
                .DeadBand = 0.1f,
                .Derivative_LPF_RC = 0.01f,
                .Output_LPF_RC = 0.02f,
                .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = small_yaw_max_vel,
                .MaxOut_ = -small_yaw_max_vel
            },
            .speed_PID = {
                .Kp = 25.0f,
                .Ki = 5.0f,
                .Kd = 0.0f,
                .MaxOut = 30000,
                .MaxOut_ = -30000,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 3000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };
    small_yaw_motor = DJIMotorInit(&small_yaw_config);
    small_yaw_motor->soft_limit_enable = 1;
    small_yaw_motor->soft_ecd_min = SMALL_YAW_ECD_MIN;
    small_yaw_motor->soft_ecd_max = SMALL_YAW_ECD_MAX;

    // 世界系自?? 开启速度前馈, 前馈??= -gain * Gyro[2](rad/s→deg/s), 由GimbalTask每拍刷新
    small_yaw_motor->motor_settings.feedforward_flag = SPEED_FEEDFORWARD;
    small_yaw_motor->motor_controller.speed_feedforward_ptr = &small_yaw_ff_speed;

    //大yaw和pitch用的都是4310
    Motor_Init_Config_s yaw_dm_config = {
    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x01, .rx_id = 0x11},
    };
    yaw_motor = DMMotorInit(&yaw_dm_config);
    yaw_motor->v_max = 30.0f;
    yaw_motor->kp_max = 500.0f;
    yaw_motor ->p_max = 3.141593f;
    yaw_motor ->v_max = 30.0f;
    yaw_motor ->t_max = 18.0f;
    yaw_motor->kd_max = 5.0f;
    yaw_motor->kp_max = 5.0f;
    // yaw_motor->native_mode = DM_NATIVE_MODE_MIT; // 已切回MIT, 注释
    DMMotorSetRef(yaw_motor, 0);  // 初始停住

    // ====== 初始化角度环PID(外环) ======
    // 输入: YawTotalAngle(°)  输出: 目标角速度(°/s)  喂给速度??
    // 调参顺序: 先只给Kp, 手推云台能回弹不?? 再加Ki克服静摩?? 最后加Kd
    PID_Init_Config_s yaw_angle_config = {
        .Kp = 3.0f,                             // 角度误差比例增益
        .Ki = 0.03f,                            // 积分增益 ??消除稳态误?? 克服静摩??
        .Kd = 0.2f,                            // 微分增益 ??抑制超调震荡
        .MaxOut = big_yaw_max_vel,              // 输出上限 = 目标角速度 °/s (Ozone?? ??50)
        .MaxOut_ = -big_yaw_max_vel,
        .DeadBand = 0.0f,                      // 死区 0.05°
        .IntegralLimit = 3.0f,                   // 积分限幅 ??I最多贡献??°/s
        .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
        .Derivative_LPF_RC = 0.02f,             // 微分低通滤?? 抑制IMU噪声放大
        .Output_LPF_RC = 0.0f,
    };
    PIDInit(&yaw_angle_pid, &yaw_angle_config);

    // ====== 初始化速度环PID(内环) ======
    // 输入: target_vel_rad(rad/s) ??Gyro[2](rad/s), 两路统一??rad/s
    // 输出: MIT velocity_des (rad/s), 电机内部Kd=2.0叠加工作
    // 先内环后外环
    PID_Init_Config_s yaw_speed_config = {
        .Kp = 1.0f,                             // 速度误差比例增益 (rad/s→rad/s), 前馈兜底后P只做阻尼
        .Ki = 0.0f,                             // I=0, 前馈已保证稳态速度, 无需积分
        .Kd = 0.0f,                             // 微分 ??先关??
        .MaxOut = 2.0f,                        // 输出上限 = 修正??±2 rad/s(前馈目标在外部叠??
        .MaxOut_ = -2.0f,
        .DeadBand = 0.0f,                      // 死区 0.01 rad/s ??0.57°/s
        .IntegralLimit = 1.0f,                  // 积分限幅 ±1 rad/s
        .Improve = PID_Integral_Limit | PID_OutputFilter,
        .Derivative_LPF_RC = 0.0f,
        .Output_LPF_RC = 0.01f,                 // 输出低通滤?? 抑制毛刺
    };
    PIDInit(&yaw_speed_pid, &yaw_speed_config);

    gun_angle_ref_locked = 0; // 等待Task中首次读取IMU后锁??

    // ====== Pitch电机 DM4310 ??CAN1 ======
    Motor_Init_Config_s pitch_dm_config = {
        .can_init_config = {.can_handle = &hcan1, .tx_id = 0x02, .rx_id = 0x12},
    };
    pitch_motor = DMMotorInit(&pitch_dm_config);
    pitch_motor->v_max = 45.0f; // 与电机端 VMAX 一致：用于 CAN 速度反馈解码，并非运动速度上限
    pitch_motor->kp_max = 500.0f; // MIT协议Kp映射范围，与实际控制增益不同
    pitch_motor->p_max = 3.141593f;
    pitch_motor->t_max = 18.0f;
    pitch_motor->kd_max = 5.0f;
    pitch_motor->native_mode = DM_NATIVE_MODE_MIT; // 电机端已用上位机切到 MIT 模式
    pitch_motor->mit.torque_control = 0;            // 不走定点保持测试
    pitch_motor->mit.pos_ctrl = 1;                  // 纯 MIT 位置模式: p_des=目标角, Kp/Kd可调, t_ff=重力前馈
    DMMotorSetRef(pitch_motor, 0);

    // ====== Pitch角度环PID (裸电?? 关积分防饱和震荡, 上车后加?? ======
    PID_Init_Config_s pitch_angle_config = {
        .Kp = 0.8f,        // 裸电?? 0.8 | 上车: 2.0+
        .Ki = 0.0f,        // 裸电机关积分
        .Kd = 0.01f,       // 微分先行, Kd/dt??.0
        .MaxOut = 1.0f,    // 裸电?? 1.0 | 上车: 60
        .MaxOut_ = -1.0f,
        .DeadBand = 0.03f, // 裸电?? 0.03| 上车: 0.05
        .IntegralLimit = 0.5f,
        .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
    };
    PIDInit(&pitch_angle_pid, &pitch_angle_config);

    // ====== Pitch速度环PID (裸电?? 单速度?? 上车后加角度?? ======
    PID_Init_Config_s pitch_speed_config = {
        .Kp = 0.15f,       // 裸电?? 0.15| 上车: 1.0+
        .Ki = 0.0f,
        .Kd = 0.0f,
        .MaxOut = 3.0f,
        .MaxOut_ = -3.0f,
        .DeadBand = 0.2f,
        .IntegralLimit = 1.5f,
        .Improve = PID_Integral_Limit,
    };
    PIDInit(&pitch_speed_pid, &pitch_speed_config);

    pitch_angle_ref_locked = 0;

    /* ★★??2026-11-11 修：这里必须补上 DM 任务的创建??
     *
     * 现场证据（J-Link）：
     *   · pitch_motor 指针非空  ??DMMotorInit 跑过了，电机对象??
     *   · dm_diag_task_loop = 0 ??hf_count = 0 ??没有 HardFault，但 DM 任务**一次都没执??*
     *   · 加阶段标记后 dm_pitch_stage = 0 ??任务连第一行都没进 ??**任务根本没被创建**
     *
     * 原因：`DMMotorControlInit()` 只在 robot_task.h ??建任务函??末尾被调用一次，
     * 那一??`idx == 0`（DM 电机是在本函数里??DMMotorInit 的），函数里
     * `if (!idx) return;` 直接返回，于??*一??DM 任务都没??*??
     * 而本函数之后再也没有人调它??
     *
     * 表现正是"能收到回传（CAN 中断里解析）但无法使能（没有任务??0xFC 和控制帧????
     * 放在这里 = 所??DMMotorInit 之后，最稳。重复调用是安全的*/
    DMMotorControlInit();
}

/* 机器人云台控制核心任??后续考虑只保留IMU控制,不再需要电机的反馈 */

/* 云台双环PID控制 ??替代纯速度环补??
 *  外环(角度): YawTotalAngle 反馈, 保持云台在惯性空间指向不??
 *             积分项累积小角度偏差, 自动克服静摩?? 低速也有效
 *  内环(速度): Gyro[2] 反馈, 跟踪角度环输出的目标角速度, 提供阻尼
 *  级联输出 ??DMMotorSetRef ??MIT velocity_des
 */
volatile float yaw_motor_ref_debug; // 诊断?? 大yaw速度指令 ??DMMotorSetRef
volatile float yaw_position_rad_debug;     // 诊断: 大yaw DM4310 原始位置 (rad, [-pi,pi]) ??Ozone标定"车头方向"??
volatile float yaw_single_round_deg_debug; // 诊断: 大yaw 单圈角度 (deg, [0,360)) ??CalcOffsetAngle实际使用的??
float gyro_lpf_val;          // 陀螺仪滤波后的??(rad/s)
float gyro_lpf_rc = 0.03f;    // LPF的RC常数, Ozone可改: 越大滤波越强
uint32_t gyro_lpf_dwt;       // LPF时间??
static float yaw_chassis_rate_rad_s;            // 底盘IMU yaw角速度(rad/s)
static const float yaw_chassis_ff_gain = 1.0f;  // 电机相对底盘速度补偿比例
volatile uint8_t rc_online;        // 遥控器在线状??
volatile float pitch_debug_rockr;  // 摇杆
volatile float pitch_debug_ref;    // 目标角度 rad
volatile float pitch_debug_err;    // 位置误差 rad
volatile float pitch_debug_vel;    // 电机速度 rad/s
volatile float pitch_debug_gyro;   // (未使??
volatile float pitch_debug_out;    // 实际电机位置 rad（静态辨识采样）
volatile float pitch_debug_torque; // 电机实际扭矩 Nm (顶限位时飙升)
volatile uint8_t pitch_mit_arm = 0; // 默认失能，核对MIT模式并支撑负载后才可??
volatile uint8_t pitch_mit_request = 0; // 应用层请求；最终使能由DM电机任务管理
volatile float pitch_gravity_scale = 0.0f;
volatile float pitch_gravity_ff = 0.0f;
volatile float pitch_mit_kp = 55.0f; // MIT 刚度: Ozone 调好的值 (err~0.017rad 无补偿)
volatile float pitch_mit_kd = 1.4f;  // MIT 阻尼: Ozone 调好的值
volatile float pitch_mit_command = 0.0f;
volatile uint32_t pitch_mit_test_duration_ms = 500; // 调试使能自动截止，最????
volatile uint32_t pitch_mit_ramp_ms = 200;
volatile float pitch_mit_hold_offset_rad = 0.0f;
/* Ozone静态辨识：先置enable=1，再改target；退出后锁住最后目标，直到再次操作pitch摇杆??*/
volatile uint8_t pitch_ident_enable = 0; // 正常启动关闭辨识
volatile float pitch_ident_target_rad = 0.0f;
volatile float pitch_ident_speed_limit = 0.10f; // 软件目标斜坡 rad/s，最??.5
volatile uint8_t pitch_ident_settled = 0; // 误差<0.01rad且速度<0.03rad/s持续1??
static uint8_t pitch_ident_active = 0;
static uint8_t pitch_ident_exit_hold = 0;
static float pitch_ident_last_ms = 0.0f;
static float pitch_ident_stable_ms = 0.0f;
volatile uint8_t pitch_ident_auto = 0; // ??启动；完??，中??。不会上电自动运动??
volatile uint8_t pitch_ident_yaw_isolated = 0; // 正常启动不隔离；进入辨识后锁存隔??
static void PitchIdentAutoUpdate(void)
{
    // 独立验证????是换向准备点，不用于模型验证??
    static const float points[] = {-0.10f,-0.18f,-0.42f,-0.58f,-0.64f,-0.58f,-0.42f,-0.18f};
    static uint8_t running, index, stable;
    static uint32_t count;
    static float start_ms, window_ms, qsum, tsum, tsq, qmin, qmax, tmin, tmax, vmax;
    float now = DWT_GetTimeline_ms();
    if (pitch_ident_auto != 1 || !pitch_ident_enable)
    {
        if (running)
        {
            SEGGER_RTT_WriteString(0, "PIDENT,ABORT\n");
            pitch_ident_auto = 3;
            pitch_ident_enable = 0;
        }
        running = 0;
        return;
    }
    if (!running)
    {
        running = 1; index = 0; stable = 0; count = 0;
        start_ms = window_ms = now;
        SEGGER_RTT_WriteString(0, "PIDENT,index,target_mrad,q_mean_mrad,t_mean_mNm,t_std_mNm,t_min_mNm,t_max_mNm,q_span_mrad,v_peak_mrad_s,n\n");
    }
    pitch_ident_target_rad = points[index];
    if (now - start_ms > 20000.0f)
    {
        SEGGER_RTT_WriteString(0, "PIDENT,TIMEOUT\n");
        pitch_ident_auto = 3; pitch_ident_enable = 0; running = 0;
        return;
    }
    float q = pitch_debug_out, t = pitch_debug_torque, v = fabsf(pitch_debug_vel);
    if (!isfinite(q) || !isfinite(t) || !isfinite(v) ||
        fabsf(q - points[index]) > 0.01f ||
        fabsf(pitch_debug_ref - points[index]) > 0.001f || v > 0.07f)
    {
        stable = 0; count = 0; window_ms = now;
        pitch_ident_settled = 0;
        return;
    }
    if (!count)
    {
        qsum = tsum = tsq = vmax = 0.0f;
        qmin = qmax = q; tmin = tmax = t; window_ms = now;
    }
    count++; qsum += q; tsum += t; tsq += t*t;
    if(q < qmin) qmin=q;
    if(q > qmax) qmax=q;
    if(t < tmin) tmin=t;
    if(t > tmax) tmax=t;
    if(v > vmax) vmax=v;
    if (qmax-qmin > 0.003f)
    {
        count=0; stable=0; pitch_ident_settled=0; return;
    }
    pitch_ident_settled = stable;
    if (now-window_ms < (stable ? 2000.0f : 1000.0f)) return;
    if (!stable) { stable=1; count=0; return; }
    float mean = tsum/count;
    float variance = tsq/count-mean*mean;
    SEGGER_RTT_printf(0,"PIDENT,%u,%d,%d,%d,%d,%d,%d,%d,%d,%u\n",
        (unsigned)index,(int)(points[index]*1000),(int)(qsum/count*1000),
        (int)(mean*1000),(int)(sqrtf(fmaxf(variance,0.0f))*1000),
        (int)(tmin*1000),(int)(tmax*1000),(int)((qmax-qmin)*1000),
        (int)(vmax*1000),(unsigned)count);
    index++; count=0; stable=0; start_ms=now;
    if (index >= sizeof(points)/sizeof(points[0]))
    {
        SEGGER_RTT_WriteString(0,"PIDENT,DONE\n");
        pitch_ident_auto=2; running=0;
    }
}
volatile float small_yaw_debug;    // 小yaw的total_ref
volatile uint16_t small_yaw_ecd;   // 小yaw编码器??
volatile float yaw_speed_ref_deg = 150.0f;  // 速控满偏角速度 °/s, Ozone可调
static uint16_t small_yaw_home_ecd = 0;     // 小yaw上电锁定??速控模式??
static uint8_t  small_yaw_ctl_init = 0;     // 小yaw闭环初始化标??
static uint8_t  last_vision_track = 0;      // 上一拍是否视觉跟??锁敌), 用于切入时重锁定
static uint8_t  vision_ever_locked = 0;     // 本次视觉会话是否已锁过敌 (区分"首次进视????锁后丢失")

// 角度联动 (Ozone可调)
volatile float vision_yaw_offset = 0.0f;   // 视觉yaw零位 vs IMU零位的固定偏??°) ??上机标定
volatile float follow_max_vel    = 150.0f; // FOLLOW模式枪口角速度上限 °/s (满偏摇杆)
static uint32_t follow_dwt       = 0;      // FOLLOW角速度积分时间??

// 视觉俯仰映射
volatile float pitch_vision_horizon = 0.020f;  // 视觉pitch=0°(水平)对应的电机位??rad)
volatile float pitch_vision_min     = -0.78f;  // 俯仰下极??rad)
volatile float pitch_vision_max     = 0.022f;  // 俯仰上极??rad)
volatile float pitch_vision_dir     = 1.0f;    // 方向: 1=视觉向上=位置增大, -1=反向

// 测试: 视觉模式下遥控器手动接管开??(1=摇杆有输入则覆盖视觉控制云台, 0=纯视??
volatile uint8_t vision_manual_test = 1;

// 视觉射击到位诊断（Ozone直接观察??
volatile float vision_align_tolerance_deg;
volatile float vision_align_yaw_target_deg;
volatile float vision_align_yaw_actual_deg;
volatile float vision_align_yaw_error_deg;
volatile float vision_align_pitch_target_rad;
volatile float vision_align_pitch_actual_rad;
volatile float vision_align_pitch_error_deg;
volatile uint8_t vision_align_yaw_ready;
volatile uint8_t vision_align_pitch_ready;
volatile uint8_t vision_align_ready;

/*  返回绝对??*/
static float WrapAngleDeg(float target, float current)
{
    float error = target - current;
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    return current + error;
}

void GimbalSetChassisYawRate(float yaw_rate_rad_s)
{
    /* 拒绝NaN和明显异常值，双板通信离线时调用方????*/
    if (yaw_rate_rad_s != yaw_rate_rad_s ||
        yaw_rate_rad_s > 20.0f || yaw_rate_rad_s < -20.0f)
        yaw_rate_rad_s = 0.0f;
    yaw_chassis_rate_rad_s = yaw_rate_rad_s;
}

/* 小yaw位置闭环到指定ecd(绝对值映?? 不累??, 带机械限??*/
static void SmallYawSetEcd(uint16_t ecd_target)
{
    if (small_yaw_motor == NULL || small_yaw_motor->feed_cnt <= 0)
        return;
    uint16_t ecd = small_yaw_motor->measure.ecd;
    // 限位: 顶到限位时不反向?? 且目标不超机械范??
    if (ecd > SMALL_YAW_ECD_MAX && ecd_target > ecd) ecd_target = ecd;
    if (ecd < SMALL_YAW_ECD_MIN && ecd_target < ecd) ecd_target = ecd;
    if (ecd_target > SMALL_YAW_ECD_MAX) ecd_target = SMALL_YAW_ECD_MAX;
    if (ecd_target < SMALL_YAW_ECD_MIN) ecd_target = SMALL_YAW_ECD_MIN;
    float total_ref = small_yaw_motor->measure.total_angle
                    + ((float)ecd_target - (float)ecd) * ECD_ANGLE_COEF_DJI;
    DJIMotorSetRef(small_yaw_motor, total_ref);
    small_yaw_debug = total_ref;
    small_yaw_ecd   = ecd;
}

static void BigYawAngleControl(float angle_ref); // 前置声明(GunAngleControl在其定义前调??

/* 当前枪口惯性角 θ_gun = θ_big(IMU大yaw) + θ_small(小yaw相对大yaw) */
static float GunAngleCurrent(void)
{
    float theta_big = (gimba_IMU_data != NULL) ? gimba_IMU_data->YawTotalAngle : 0.0f;
    float theta_small = 0.0f;
    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0)
        theta_small = ((float)small_yaw_motor->measure.ecd - SMALL_YAW_ECD_CENTER) * ECD_ANGLE_COEF_DJI;
    return theta_big + theta_small;
}

/* 首次/切换?? 锁存当前枪口?? 防止目标跳变 */
static void GunAngleRefLock(void)
{
    /* IMU 就绪前不要锁?? 此时 YawTotalAngle 还是 0, 会锁到错误的枪口??*/
    if (!gun_angle_ref_locked && INS_init_done)
    {
        gun_angle_ref = GunAngleCurrent();
        gun_angle_ref_locked = 1;
    }
}

/* 角度联动: 大yaw角度环追θ_gun_ref, 小yaw位置环追残差(θ_gun_ref - θ_big)??
 * 小yaw是快环先吃掉误差, 大yaw是慢环慢慢追到θ_gun_ref后把小yaw顶回中位,
 * 卸载由大yaw角度环自然完?? 无需开环回中积分??*/
static void GunAngleControl(void)
{
    if (gimba_IMU_data == NULL || !INS_init_done)
        return;
    float theta_big = gimba_IMU_data->YawTotalAngle;
    BigYawAngleControl(gun_angle_ref);                   // 大yaw追枪口绝对角
    float small_deg = gun_angle_ref - theta_big;         // 小yaw残差(大yaw还没跟上的部??
    float ecd_target = SMALL_YAW_ECD_CENTER + small_deg / ECD_ANGLE_COEF_DJI;
    if (ecd_target > SMALL_YAW_ECD_MAX) ecd_target = SMALL_YAW_ECD_MAX;
    else if (ecd_target < SMALL_YAW_ECD_MIN) ecd_target = SMALL_YAW_ECD_MIN;
    SmallYawSetEcd((uint16_t)ecd_target);                // 小yaw位置闭环
}

/* 陀螺仪z轴一阶低?? 切断机械振动→速度环正反馈路径 (rad/s) */
static float GyroLPF(float gyro_raw)
{
    float dt_lpf = DWT_GetDeltaT(&gyro_lpf_dwt);
    if (dt_lpf > 0.01f) dt_lpf = 0.001f; // 首次调用防阶??
    gyro_lpf_val = gyro_raw * dt_lpf / (gyro_lpf_rc + dt_lpf)
                 + gyro_lpf_val * gyro_lpf_rc / (gyro_lpf_rc + dt_lpf);
    return gyro_lpf_val;
}

/* 大yaw速度?? 世界系目标角速度 ??电机相对底盘速度指令??*/
static void BigYawSpeedControl(float target_vel_rad)
{
    if (gimba_IMU_data == NULL || !INS_init_done)
        return;
    float current_gyro_z = gimba_IMU_data->Gyro[2] * GYRO2GIMBAL_DIR_YAW; // rad/s
    float gyro_lpf = GyroLPF(current_gyro_z);
    /* MIT的velocity_des是电机相对底盘的转速，而target_vel_rad是世界系云台角速度??
     * 因此提前减去底盘角速度，避免必须先产生角度误差才能抵消小陀螺旋转??*/
    float chassis_velocity_ff = -yaw_chassis_rate_rad_s * yaw_chassis_ff_gain;
    float motor_ref = target_vel_rad + chassis_velocity_ff
                    + PIDCalculate(&yaw_speed_pid, gyro_lpf, target_vel_rad);
    yaw_motor_ref_debug = motor_ref;
    DMMotorSetRef(yaw_motor, motor_ref);
}

/* 大yaw角度??+ 速度????DMMotorSetRef, ref为惯性空间绝对角(°) */
static void BigYawAngleControl(float angle_ref)
{
    if (gimba_IMU_data == NULL || !INS_init_done)
        return;
    float current_angle = gimba_IMU_data->YawTotalAngle;
    float target_vel = PIDCalculate(&yaw_angle_pid, current_angle, angle_ref); // °/s
    BigYawSpeedControl(target_vel * DEGREE_2_RAD);                              // °/s ??rad/s
}

/* 拨杆 ??控制模式 单一真值源 */
static gimbal_ctl_mode_e GimbalDecodeMode(void)
{
#if RC_DATA_ACQUISITION_ONLY
    return GIMBAL_CTL_DISABLE;
#else
    uint8_t sw_right = rc_data[TEMP].rc.switch_right;
    uint8_t sw_left  = rc_data[TEMP].rc.switch_left;

    // 失能: (右下 ??右中) ??左上
    if ((switch_is_down(sw_right) || switch_is_mid(sw_right)) && switch_is_up(sw_left))
        return GIMBAL_CTL_DISABLE;
    if (switch_is_mid(sw_right))                          // 右中 = 视觉自瞄
        return GIMBAL_CTL_VISION;
    if (switch_is_down(sw_right) && switch_is_mid(sw_left)) // 右下+左中 = 速控
        return GIMBAL_CTL_SPEED;
    return GIMBAL_CTL_FOLLOW; // 右下+左下, ??右上(默认跟随)
#endif
}

/* 小yaw上电一次性初始化: 闭环类型 + 锁定初始??*/
static void GimbalSmallYawInit(void)
{
    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0 && !small_yaw_ctl_init)
    {
        small_yaw_motor->motor_settings.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
        small_yaw_motor->motor_settings.outer_loop_type = ANGLE_LOOP;
        small_yaw_home_ecd = small_yaw_motor->measure.ecd; // 上电初始??
        // IMU 就绪前锁住当前位?? ??pid_ref=0 把编码器往 0 ??
        DJIMotorSetRef(small_yaw_motor, small_yaw_motor->measure.total_angle);
        small_yaw_ctl_init = 1;
    }
}

/* 状??DISABLE: 停所有电??*/
static void GimbalHandleDisable(void)
{
    pitch_mit_arm = 0;
    pitch_mit_request = 0;
    pitch_motor->mit.arm = 0;
    pitch_motor->mit.torque = 0;
    if (pitch_ident_auto == 1) pitch_ident_auto = 3;
    pitch_ident_enable = 0;
    pitch_ident_active = 0;
    pitch_ident_settled = 0;
    pitch_ident_exit_hold = 0;
    // 大yaw(MIT): vel_des=0 配合 Kd=2.0 主动阻尼刹车
    //   (DMMotorStop发全0?? Kd=0被固件拒收→电机疯转, 不能??
    DMMotorSetRef(yaw_motor, 0);
    // Pitch(POSVEL): 失能回到安全??0.001 rad (在行程范??-0.78~0.022 ??
    DMMotorSetRef(pitch_motor, 0.001f);
    // 小yaw(GM6020): 0电流失能
    if (small_yaw_motor != NULL) DJIMotorStop(small_yaw_motor);
    gun_angle_ref_locked = 0; // 重新使能后重锁定当前枪口?? 防猛转回旧ref
}

/* 状??VISION: 锁敌(追视觉总yaw) / 未锁??锁存当前枪口角保?? */
static void GimbalHandleVision(uint8_t vision_locked)
{
    if (vision_locked)
    {
        // ---- 锁敌: 视觉yaw = 枪口绝对目标?? 折到IMU当前角??80后直接使??----
        // 大yaw角度环追绝对目标?? 小yaw追残??gun_angle_ref - θ_big), 角度联动??
        if (gimba_IMU_data == NULL)
            return;
        gun_angle_ref = WrapAngleDeg(vision_data->yaw + vision_yaw_offset,
                                     gimba_IMU_data->YawTotalAngle);
        GunAngleControl();
    }
    else
    {
        // ---- 未锁?? 锁存当前枪口?? 两轴保持(防跳?? 不再回中/寻敌) ----
        GunAngleRefLock();
        GunAngleControl();
    }
}

/* 状??SPEED: 小yaw锁死 + 大yaw摇杆速控 */
static void GimbalHandleSpeed(void)
{
    // 小yaw: 锁死在上电初始位
    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0)
    {
        float total_ref = small_yaw_motor->measure.total_angle
                        + ((float)small_yaw_home_ecd - (float)small_yaw_motor->measure.ecd) * ECD_ANGLE_COEF_DJI;
        DJIMotorSetRef(small_yaw_motor, total_ref);
        small_yaw_debug = total_ref;
        small_yaw_ecd   = small_yaw_motor->measure.ecd;
    }

    // 大yaw: 摇杆速控(跳过角度??, 满偏 = yaw_speed_ref_deg
    if (gimba_IMU_data != NULL)
    {
        float stick = rc_data[TEMP].rc.rocker_r_;           // -660 ~ +660
        if (stick > -20.0f && stick < 20.0f) stick = 0.0f;  // 中心死区, 防漂??
        float target_vel_deg = stick / 660.0f * yaw_speed_ref_deg;
        BigYawSpeedControl(target_vel_deg * DEGREE_2_RAD);   // °/s ??rad/s
    }
}

/* 状??FOLLOW: 摇杆=枪口目标角速度(增量), 走角度联动分??*/
static void GimbalHandleFollow(void)
{
    if (gimba_IMU_data == NULL)
        return;
    GunAngleRefLock();

    // 摇杆线性映射到枪口角速度: 满偏 = follow_max_vel °/s, 中位死区防漂??
    float stick = -rc_data[TEMP].rc.rocker_r_;              // -660 ~ +660
    if (stick > -20.0f && stick < 20.0f) stick = 0.0f;
    float rate_deg = stick / 660.0f * follow_max_vel;
    float dt = DWT_GetDeltaT(&follow_dwt);
    if (dt > 0.02f) dt = 0.01f;
    gun_angle_ref += rate_deg * dt; // 增量积分进枪口目标角

    GunAngleControl();
}

/* Pitch?? 原生位置速度模式, 摇杆直接映射到角??(独立于yaw状?? */
static void GimbalHandlePitch(uint8_t vision_mode, uint8_t vision_locked)
{
    if (pitch_motor == NULL)
        return;

    static uint16_t startup_cnt = 0;
    static float    pos_ref    = 0;

    if (DaemonIsOnline(pitch_motor->motor_daemon) == 0)
    {
        if (pitch_ident_auto == 1) pitch_ident_auto = 3;
        pitch_ident_enable = 0;
        pitch_ident_active = 0;
        pitch_ident_settled = 0;
        startup_cnt = 0;
        pos_ref     = pitch_motor->measure.position;
        DMMotorSetRef(pitch_motor, pos_ref);
        return;
    }
    if (startup_cnt < 50) startup_cnt++;
    if (startup_cnt < 50)
    {
        pos_ref = pitch_motor->measure.position;
        DMMotorSetRef(pitch_motor, pos_ref);
        return;
    }

    // 目标位置: 视觉模式用视觉pitch(度→rad), 否则摇杆映射
    if (pitch_ident_auto == 1 && !pitch_ident_active) pitch_ident_enable = 1;
    if (pitch_ident_enable)
    {
        float now_ms = DWT_GetTimeline_ms();
        if (!pitch_ident_active)
        {
            pos_ref = pitch_motor->measure.position;
            pitch_ident_target_rad = pos_ref;
            pitch_ident_last_ms = now_ms;
            pitch_ident_stable_ms = 0.0f;
            pitch_ident_settled = 0;
            pitch_ident_active = 1;
            pitch_ident_exit_hold = 1;
        }
        float dt = (now_ms - pitch_ident_last_ms) * 0.001f;
        pitch_ident_last_ms = now_ms;
        if (dt < 0.0f || dt > 0.02f) dt = 0.0f;
        float target = pitch_ident_target_rad;
        if (!isfinite(target)) target = pos_ref;
        // 内缩于现有机械范围，采样不要触碰两端限位??
        if (target < -0.75f) target = -0.75f;
        if (target > 0.0f) target = 0.0f;
        pitch_ident_target_rad = target;
        float speed = pitch_ident_speed_limit;
        if (!isfinite(speed) || speed <= 0.0f) speed = 0.10f;
        if (speed > 0.5f) speed = 0.5f;
        float step = speed * dt;
        float delta = target - pos_ref;
        if (delta > step) delta = step;
        if (delta < -step) delta = -step;
        pos_ref += delta;
        if (fabsf(target - pitch_motor->measure.position) < 0.01f &&
            fabsf(target - pos_ref) < 0.001f &&
            fabsf(pitch_motor->measure.velocity) < 0.03f)
            pitch_ident_stable_ms += dt * 1000.0f;
        else
            pitch_ident_stable_ms = 0.0f;
        pitch_ident_settled = pitch_ident_stable_ms >= 1000.0f;
    }
    else if (pitch_ident_exit_hold)
    {
        pitch_ident_active = 0;
        pitch_ident_settled = 0;
        // 退出辨识不立刻跳回摇杆绝对位置；拨动pitch摇杆后恢复正常控制??
        if (rc_data[TEMP].rc.rocker_r1 > 200 || rc_data[TEMP].rc.rocker_r1 < -200)
            pitch_ident_exit_hold = 0;
    }
    else if (vision_mode)
    {
        if (vision_locked)
        {
            // 锁敌: 跟随视觉 pitch
            float vp = vision_data->pitch;
            if (vp > -90.0f && vp < 90.0f) // 异常数据过滤
            {
                float pitch_ref = pitch_vision_horizon + vp * DEGREE_2_RAD * pitch_vision_dir;
                if (pitch_ref > pitch_vision_max) pitch_ref = pitch_vision_max;
                if (pitch_ref < pitch_vision_min) pitch_ref = pitch_vision_min;
                pos_ref = pitch_ref;
            }
            else
                pos_ref = pitch_motor->measure.position; // 视觉数据异常: 保持
        }
        else
        {
            // 未锁?? 首次进视觉回水平, 锁后丢失保持当前位置, 防跳??
            pos_ref = vision_ever_locked ? pitch_motor->measure.position : pitch_vision_horizon;
        }
    }
    else
    {
        // 摇杆线性映射到机械范围
        float hi = 0.022f, lo = -0.78f;
        float stick = rc_data[TEMP].rc.rocker_r1;           // -660 ~ +660
        float ratio = (660.0f - stick) / 1320.0f;           // 方向反转: 推杆向上→ratio=0→lo, 向下→ratio=1→hi
        if      (ratio > 1.0f) ratio = 1.0f;
        else if (ratio < 0.0f) ratio = 0.0f;
        pos_ref = lo + ratio * (hi - lo);                   // lo ~ hi
    }

    pitch_debug_ref = pos_ref;
    pitch_debug_out = pitch_motor->measure.position;
    pitch_debug_vel = pitch_motor->measure.velocity;
    pitch_debug_err = pos_ref - pitch_motor->measure.position;
    DMMotorSetRef(pitch_motor, pos_ref);
    pitch_debug_torque = pitch_motor->measure.torque; // 顶限位时飙升
    if (pitch_motor->mit.torque_control)
    {
        static uint32_t mit_log_ms;
        float q = pitch_motor->measure.position;
        float v = pitch_motor->measure.velocity;
        if (!isfinite(q) || !isfinite(v) || q < -0.75f || q > 0.01f ||
            !DaemonIsOnline(pitch_motor->motor_daemon))
            pitch_mit_request = 0;

        uint32_t duration = pitch_mit_test_duration_ms;
        if (!duration || duration > 2000) duration = 500;
        float scale = pitch_gravity_scale;
        if (!isfinite(scale) || scale < 0) scale = 0;
        if (scale > 1) scale = 1;
        pitch_gravity_ff = scale * (1.04338105f*cosf(q)-0.25224013f*sinf(q));
        float kp = pitch_mit_kp, kd = pitch_mit_kd;
        if (!isfinite(kp) || kp < 0 || kp > 10) kp = 0;
        if (!isfinite(kd) || kd < 0 || kd > 1) kd = 0;
        float cmd = kp*(pos_ref-q)-kd*v+pitch_gravity_ff;
        if (!isfinite(cmd))
        {
            cmd = 0;
            pitch_mit_request = 0;
        }
        if(cmd > 2) cmd=2;
        if(cmd < -2) cmd=-2;
        pitch_mit_command = cmd;
        pitch_motor->mit.torque = pitch_mit_command;
        pitch_motor->mit.duration_ms = duration;
        pitch_motor->mit.update_tick = HAL_GetTick();
        pitch_motor->mit.arm = pitch_mit_request;
        pitch_mit_arm = pitch_motor->mit.test_state == 1;
        if (HAL_GetTick()-mit_log_ms >= 50)
        {
            SEGGER_RTT_printf(0,"MITP,ms:%u,arm:%u,q_mrad:%d,ref_mrad:%d,v_mrad_s:%d,ff_mNm:%d,cmd_mNm:%d,feedback_mNm:%d\n",
                HAL_GetTick(),(unsigned)pitch_mit_arm,(int)(q*1000),(int)(pos_ref*1000),
                (int)(v*1000),(int)(pitch_gravity_ff*1000),(int)(pitch_mit_command*1000),
                (int)(pitch_motor->measure.torque*1000));
            mit_log_ms=HAL_GetTick();
        }
    }
}

void GimbalTask()
{
    static uint32_t small_log_ms;
    static uint8_t small_last_fault = 255;
    uint32_t now_log = HAL_GetTick();
    if (small_yaw_motor && (now_log-small_log_ms >= 100 ||
        small_last_fault != small_yaw_motor->safety_fault))
    {
        SEGGER_RTT_printf(0,"SMALLYAW,ms:%u,ecd:%u,ref_mdeg:%d,angle_mdeg:%d,vel_mdeg_s:%d,ff_mdeg_s:%d,cmd:%d,current:%d,on:%u,fault:%u,isolated:%u\n",
            now_log,(unsigned)small_yaw_motor->measure.ecd,
            (int)(small_yaw_motor->motor_controller.pid_ref*1000),
            (int)(small_yaw_motor->measure.total_angle*1000),
            (int)(small_yaw_motor->measure.speed_aps*1000),(int)(small_yaw_ff_speed*1000),
            (int)small_yaw_motor->set_value,(int)small_yaw_motor->measure.real_current,
            (unsigned)DaemonIsOnline(small_yaw_motor->daemon),
            (unsigned)small_yaw_motor->safety_fault,(unsigned)pitch_ident_yaw_isolated);
        small_log_ms=now_log; small_last_fault=small_yaw_motor->safety_fault;
    }
    // 诊断: 每拍刷新大yaw编码器?? Ozone看这两个变量标定"车头方向"对应的角??
    if (yaw_motor != NULL)
    {
        yaw_position_rad_debug = yaw_motor->measure.position;
        float a = yaw_position_rad_debug * RAD_2_DEGREE;
        if (a < 0.0f) a += 360.0f;
        yaw_single_round_deg_debug = a;
    }

    gimbal_ctl_mode_e mode = GimbalDecodeMode();   // ??拨杆 ??状??
    if (!RemoteControlIsOnline()) mode = GIMBAL_CTL_DISABLE;
    GimbalSmallYawInit();                            // ??上电一次性初始化(与状态无??

    // 每拍同步 Ozone 可调速度上限 ??PID 结构??MaxOut (PID 内部存副?? 需手动同步)
    if (small_yaw_motor != NULL)
    {
        small_yaw_motor->motor_controller.angle_PID.MaxOut  = small_yaw_max_vel;
        small_yaw_motor->motor_controller.angle_PID.MaxOut_ = -small_yaw_max_vel;
    }
    yaw_angle_pid.MaxOut  = big_yaw_max_vel;
    yaw_angle_pid.MaxOut_ = -big_yaw_max_vel;

    // ??失能?? 停所有电机后立即返回
    if (mode == GIMBAL_CTL_DISABLE)
    {
        gimbal_ctl_prev_mode = mode;
        GimbalHandleDisable();
        rc_online = RemoteControlIsOnline();
        return;
    }

    if (pitch_ident_enable || pitch_ident_auto == 1) pitch_ident_yaw_isolated = 1;
    if (pitch_ident_yaw_isolated)
    {
        small_yaw_ff_speed = 0.0f;
        DJIMotorStop(small_yaw_motor);
        DMMotorSetRef(yaw_motor, 0.0f); // 大yaw仅保留原MIT速度零指令阻尼，不做角度联动
        GimbalHandlePitch(0, 0);
        PitchIdentAutoUpdate();
        return;
    }

    // ??非失?? 小yaw恢复使能 (失能分支用DJIMotorStop置停)
    if (small_yaw_motor != NULL) DJIMotorEnable(small_yaw_motor);

    // ④??标定: 掐掉小yaw输出(0电流), 手动转动读机械限?? Ozone??small_yaw_disable=1
    if (small_yaw_disable)
        DJIMotorStop(small_yaw_motor);

    // ??刚从速控切出: 重锁定当前枪口角, 防大yaw猛转回旧ref
    if (gimbal_ctl_prev_mode == GIMBAL_CTL_SPEED && mode != GIMBAL_CTL_SPEED)
        gun_angle_ref_locked = 0;
    gimbal_ctl_prev_mode = mode;

    // ??懒加载IMU/视觉数据指针
    if (gimba_IMU_data == NULL)
        gimba_IMU_data = INS_Init();
    if (vision_data == NULL)
        vision_data = VisionGetRecv();

    // ⑥??世界系自稳前?? 每拍??IMU yaw 角速度反向灌入小yaw速度??
    if (gimba_IMU_data != NULL)
        small_yaw_ff_speed = -small_yaw_stab_gain
                             * gimba_IMU_data->Gyro[2] * GYRO2GIMBAL_DIR_YAW * RAD_2_DEGREE;
    else
        small_yaw_ff_speed = 0.0f;

    // ??视觉锁敌子状??
    uint8_t vision_online = 0, vision_locked = 0;
    if (mode == GIMBAL_CTL_VISION)
    {
        vision_online = VisionIsOnline();
        vision_locked = vision_online && vision_data != NULL
                        && vision_data->target_state == READY_TO_FIRE;
        // 进入/退出跟踪子模式: 重锁枪口目标?? 防角度跳??
        if (vision_locked != last_vision_track)
            gun_angle_ref_locked = 0;
        last_vision_track = vision_locked;

        // 本次视觉会话一旦锁过敌就置?? 用于区分"首次进视????锁后丢失"
        if (vision_locked)
            vision_ever_locked = 1;
    }
    else
    {
        vision_ever_locked = 0; // 离开视觉模式, 下次重新进视觉按"首次"处理
    }

    // ??状态分??
    // 测试: 视觉模式下遥控器摇杆有输????手动接管控制云台(覆盖视觉), IMU回传不受影响
    uint8_t manual_override = 0;
    if (mode == GIMBAL_CTL_VISION && vision_manual_test)
    {
        float stick_yaw = rc_data[TEMP].rc.rocker_r_;
        float stick_pit = rc_data[TEMP].rc.rocker_r1;
        manual_override = (stick_yaw > 200.0f || stick_yaw < -200.0f ||
                           stick_pit > 200.0f || stick_pit < -200.0f);
    }

    if (manual_override)
        GimbalHandleFollow(); // 手动接管: 复用FOLLOW枪口角速度增量控制
    else
        switch (mode)
        {
            case GIMBAL_CTL_VISION: GimbalHandleVision(vision_locked); break;
            case GIMBAL_CTL_SPEED:  GimbalHandleSpeed();  break;
            default:                GimbalHandleFollow(); break;
        }

    rc_online = RemoteControlIsOnline(); // 看Ozone: 1=在线 0=离线

    // ??Pitch轴独立控?? 手动接管时走摇杆映射, 否则视觉
    GimbalHandlePitch(manual_override ? 0 : (mode == GIMBAL_CTL_VISION), vision_locked);
    PitchIdentAutoUpdate();
}

/*
 * 视觉开火到位判定：
 * yaw 比较视觉枪口绝对目标角与枪口实际惯性角(θ_big+θ_small)??
 * pitch 直接比较电机实际位置和视觉pitch对应的机械位置??
 */
uint8_t GimbalVisionTargetAligned(float tolerance_deg)
{
    if (tolerance_deg < 0.0f)
        tolerance_deg = -tolerance_deg;

    vision_align_tolerance_deg = tolerance_deg;
    vision_align_yaw_ready = 0;
    vision_align_pitch_ready = 0;
    vision_align_ready = 0;

    if (vision_data == NULL)
        vision_data = VisionGetRecv();
    if (gimba_IMU_data == NULL)
        gimba_IMU_data = INS_Init();

    if (!VisionIsOnline() || vision_data == NULL ||
        vision_data->target_state != READY_TO_FIRE ||
        pitch_motor == NULL ||
        pitch_motor->motor_daemon == NULL ||
        pitch_motor->motor_daemon->temp_count == 0)
        return 0;

    /*
     * 视觉yaw = 枪口绝对目标?? 到位误差比较视觉绝对角与枪口实际绝对角??
     * 枪口绝对??= θ_big(IMU大yaw) + θ_small(小yaw相对大yaw)??
     */
    float theta_big = (gimba_IMU_data != NULL) ? gimba_IMU_data->YawTotalAngle : 0.0f;
    float small_yaw_deg = 0.0f;
    if (small_yaw_motor != NULL && small_yaw_motor->feed_cnt > 0)
    {
        small_yaw_deg = ((float)small_yaw_motor->measure.ecd - SMALL_YAW_ECD_CENTER)
                      * ECD_ANGLE_COEF_DJI;
    }
    float gun_deg = theta_big + small_yaw_deg;   // 枪口实际绝对??
    float yaw_error = vision_data->yaw - gun_deg;
    if (yaw_error < 0.0f)
        yaw_error = -yaw_error;

    vision_align_yaw_target_deg = vision_data->yaw;
    vision_align_yaw_actual_deg = gun_deg;
    vision_align_yaw_error_deg = yaw_error;
    vision_align_yaw_ready = (yaw_error <= tolerance_deg) ? 1 : 0;

    /* 使用与GimbalTask相同的视觉pitch→电机位置映射，并复用机械限??*/
    float vp = vision_data->pitch;
    if (!(vp > -90.0f && vp < 90.0f))
        return 0;
    float pitch_target = pitch_vision_horizon
                       + vp * DEGREE_2_RAD * pitch_vision_dir;
    if (pitch_target > pitch_vision_max) pitch_target = pitch_vision_max;
    if (pitch_target < pitch_vision_min) pitch_target = pitch_vision_min;

    float pitch_error = (pitch_motor->measure.position - pitch_target) * RAD_2_DEGREE;
    if (pitch_error < 0.0f)
        pitch_error = -pitch_error;

    vision_align_pitch_target_rad = pitch_target;
    vision_align_pitch_actual_rad = pitch_motor->measure.position;
    vision_align_pitch_error_deg = pitch_error;
    vision_align_pitch_ready = (pitch_error <= tolerance_deg) ? 1 : 0;
    vision_align_ready = (vision_align_yaw_ready && vision_align_pitch_ready) ? 1 : 0;

    return vision_align_ready;
}

/* 云台电机反馈：DM4310 量纲??rad / rad/s / Nm，放大为整数回传（视觉侧按约定换算） */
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
        speed[i] = (int16_t)(motors[i]->measure.velocity * 100.0f); // rad/s × 100
        pos[i]   = (int32_t)(motors[i]->measure.position * 1000.0f); // rad × 1000 (mrad)
        cur[i]   = (int16_t)(motors[i]->measure.torque   * 1000.0f); // Nm × 1000 (mNm)
    }
}

/* 云台 pitch 轴电机位置（rad），0x12 回传??small_pitch 字段使用 */
float GimbalGetPitchPosition(void)
{
    if (pitch_motor == NULL)
        return 0.0f;
    return pitch_motor->measure.position;
}

/* 大yaw单圈角度（度），用于把导航速度从云台坐标系转换到底盘坐标系 */
float GimbalGetYawSingleRoundAngle(void)
{
    if (yaw_motor == NULL)
        return 0.0f;

    // 达妙位置反馈为rad，减去机械对齐标定值后转换为有符号角度??
    float angle_deg =
        (yaw_motor->measure.position - YAW_CHASSIS_ALIGN_POSITION_RAD) * RAD_2_DEGREE;
    while (angle_deg >= 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

/* 小yaw(GM6020)相对中心的偏转角(??，右正左负，0x12 回传??small_yaw 字段 */
float GimbalGetSmallYawPosition(void)
{
    if (small_yaw_motor == NULL)
        return 0.0f;
    return ((float)small_yaw_motor->measure.ecd - SMALL_YAW_ECD_CENTER) * ECD_ANGLE_COEF_DJI;
}

int Gimbal_StatusLines(char *dst, int max)
{
    if (dst == NULL || max <= 0)
        return 0;
    int n = snprintf(dst, (size_t)max, "$M,0,YAW,0,0,0,%u\n$M,1,PITCH,0,0,0,%u\n$M,2,SMALLYAW,0,0,0,%u\n",
                     (unsigned)(yaw_motor != NULL), (unsigned)(pitch_motor != NULL),
                     (unsigned)(small_yaw_motor != NULL));
    return (n > 0 && n < max) ? n : 0;
}
