#include "chassis.h"
#include "sample_clock.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include "ins_task.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "buzzer.h"
#include "power_meter.h"
#include "remote_control.h"
#include <string.h>

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
static CANInstance *chassis_gyro_can;     // 独立100Hz底盘yaw角速度单帧CAN
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD

static Publisher_t *chassis_pub;    // 用于发布底盘的数据
static Publisher_t *UI_Referee_pub; // 用于发布底盘的数据

static Subscriber_t *chassis_sub;           // 用于订阅底盘的控制命令
static Subscriber_t *chassis_power_sub;     // 用于订阅底盘的反馈数据
#endif                                      // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv; // 底盘接收到的控制命令
static Chassis_Power_Data_s chassis_power_recv;
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

#ifdef ONE_BOARD
static Referee_Upload_Data_s In_Chsaais_Referee_To_Vision; // 给视觉的信息
#endif

static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap;                                       // 超级电容
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

static PIDInstance chassis_follow_to_yaw_pid;
static PIDInstance chassis_yaw_hold_pid;
static BuzzzerInstance *buzzerc;
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static PowerMeterInstance *power_meter; // 功率计实例
extern RC_ctrl_t *rc_data;
/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;     // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb; // 底盘速度解算后的临时输出,待进行限幅

/* 直线航向保持诊断量：仅在普通平移模式下生效，小陀螺模式不会使用。 */
volatile float chassis_yaw_hold_target_debug;
volatile float chassis_yaw_hold_error_debug;
volatile float chassis_yaw_hold_output_debug;
volatile uint8_t chassis_yaw_hold_active_debug;

#define CHASSIS_YAW_HOLD_MOVE_THRESHOLD 500.0f // 低于此速度不锁航向，避免摇杆噪声触发
#define CHASSIS_YAW_HOLD_MAX_WZ 3000.0f        // 航向修正最大旋转量，单位同 chassis_cmd_recv.wz


void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 10, // 4.5
                .Ki = 0,  // 0
                .Kd = 0,  // 0
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 12000,
                .MaxOut_ = -12000},
            .current_PID = {.Kp = 0.5, // 0.4
                            .Ki = 0,   // 0
                            .Kd = 0,
                            .IntegralLimit = 3000,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .MaxOut = 3000,
                            .MaxOut_ = -3000},
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.

    PID_Init_Config_s chassis_follow_to_yaw_config = {
        .Kp = 50,
        .Ki = 0,
        .Kd = 5,
        .Derivative_LPF_RC = 0,
        .IntegralLimit = 3000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_DerivativeFilter,
        .MaxOut = 15000,
        .MaxOut_ = -15000,
        .DeadBand = 4};

    PIDInit(&chassis_follow_to_yaw_pid, &chassis_follow_to_yaw_config);

    /* 普通平移时锁定底盘当前yaw，输出仅作为wz修正；小陀螺模式跳过此PID。 */
    PID_Init_Config_s chassis_yaw_hold_config = {
        .Kp = 70.0f,
        .Ki = 0.0f,
        .Kd = 3.0f,
        .Derivative_LPF_RC = 0.05f,
        .IntegralLimit = 0.0f,
        .Improve = PID_Derivative_On_Measurement | PID_DerivativeFilter,
        .MaxOut = CHASSIS_YAW_HOLD_MAX_WZ,
        .MaxOut_ = -CHASSIS_YAW_HOLD_MAX_WZ,
        .DeadBand = 0.5f,
    };
    PIDInit(&chassis_yaw_hold_pid, &chassis_yaw_hold_config);

    chassis_motor_config.can_init_config.tx_id = 3; // 左前轮电调 ID
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4; // 右前轮电调 ID
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2; // 左后轮电调 ID
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 1; // 右后轮电调 ID
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rb = DJIMotorInit(&chassis_motor_config);
#ifdef DBUS
    // 上电默认就是零力模式，首帧到达前不会产生模式切换事件。
    DJIMotorStop(motor_lf);
    DJIMotorStop(motor_rf);
    DJIMotorStop(motor_lb);
    DJIMotorStop(motor_rb);
#endif

    referee_data = UITaskInit(&huart1, &ui_data); // 裁判系统初始化,会同时初始化UI

    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x210, // 超级电容默认接收id
            .rx_id = 0x211, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    PowerMeter_Init_Config_s power_meter_config = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x300,
            .rx_id = 0x301,
        }};

    power_meter = PowerMeterInit(&power_meter_config); // 功率计初始化
    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    // Chassis_IMU_data = INS_Init(); // IMU初始化移至StartINSTASK,避免init阶段PWM噪声

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化

    // gyro_z独立单帧上报，避免约95B完整反馈的50Hz分包延迟。
    CAN_Init_Config_s gyro_can_conf = {
        .can_handle = &hcan2,
        .tx_id = CAN_ID_CHASSIS_GYRO_Z,
        .rx_id = CAN_ID_GIMBAL_GYRO_Z,
    };
    chassis_gyro_can = CANRegister(&gyro_can_conf);
    CANSetDLC(chassis_gyro_can, 5);
#endif                                          // CHASSIS_BOARD

    Buzzer_config_s buzzer = {
        .alarm_level = ALARM_LEVEL_HIGH,
        .loudness = 0,
        .octave = OCTAVE_2,
    };
    buzzerc = BuzzerRegister(&buzzer);
#if defined(ONE_BOARD) && defined(SBUS)
    rc_data = RemoteControlInit(&huart5); // 仅单板在此初始化遥控器,双板时遥控器插在云台板上
#endif
#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_power_sub = SubRegister("power_cmd", sizeof(Chassis_Power_Data_s));

    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));

    UI_Referee_pub = PubRegister("UI_feed", sizeof(Referee_Upload_Data_s));

    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));

#endif // ONE_BOARD

}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
static void MecanumCalculate()
{
    vt_lf = +chassis_vx + chassis_vy + chassis_cmd_recv.wz * LF_CENTER;
    vt_rf = +chassis_vx - chassis_vy + chassis_cmd_recv.wz * RF_CENTER;
    vt_lb = -chassis_vx + chassis_vy + chassis_cmd_recv.wz * LB_CENTER;
    vt_rb = -chassis_vx - chassis_vy + chassis_cmd_recv.wz * RB_CENTER;
}

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;
    uint16_t tempPower = chassis_power_recv.chassis_power_mx * 1000; // 感觉没有使用
    uint8_t data[8];
    data[0] = tempPower >> 8;
    data[1] = tempPower;
    SuperCapSend(cap, data);
    // ★ 如果没收到 power_cmd，用默认电流上限（否则 MaxOut=0 电机不转）
    if (chassis_power_recv.motor_current_up[0] == 0) {
        // 没收到功率限制数据，设默认值
        motor_lf->motor_controller.current_PID.MaxOut  = 3000;
        motor_lf->motor_controller.current_PID.MaxOut_ = -3000;
        motor_rf->motor_controller.current_PID.MaxOut  = 3000;
        motor_rf->motor_controller.current_PID.MaxOut_ = -3000;
        motor_lb->motor_controller.current_PID.MaxOut  = 3000;
        motor_lb->motor_controller.current_PID.MaxOut_ = -3000;
        motor_rb->motor_controller.current_PID.MaxOut  = 3000;
        motor_rb->motor_controller.current_PID.MaxOut_ = -3000;
    } else {
        // 有功率限制数据时，用原本的逻辑
        motor_lf->motor_controller.current_PID.MaxOut  = chassis_power_recv.motor_current_up[0];
        motor_rf->motor_controller.current_PID.MaxOut  = chassis_power_recv.motor_current_up[1];
        motor_lb->motor_controller.current_PID.MaxOut  = chassis_power_recv.motor_current_up[2];
        motor_rb->motor_controller.current_PID.MaxOut  = chassis_power_recv.motor_current_up[3];
        motor_lf->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[0];
        motor_rf->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[1];
        motor_lb->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[2];
        motor_rb->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[3];
    }
    // motor_lf->motor_controller.current_PID.MaxOut = chassis_power_recv.motor_current_up[0];
    // motor_rf->motor_controller.current_PID.MaxOut = chassis_power_recv.motor_current_up[1];
    // motor_lb->motor_controller.current_PID.MaxOut = chassis_power_recv.motor_current_up[2];
    // motor_rb->motor_controller.current_PID.MaxOut = chassis_power_recv.motor_current_up[3];
    // motor_lf->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[0];
    // motor_rf->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[1];
    // motor_lb->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[2];
    // motor_rb->motor_controller.current_PID.MaxOut_ = chassis_power_recv.motor_current_down[3];
//     完成功率限制后进行电机参考输入设定
    DJIMotorSetRef(motor_lf, vt_lf);
    DJIMotorSetRef(motor_rf, vt_rf);
    DJIMotorSetRef(motor_lb, vt_lb);
    DJIMotorSetRef(motor_rb, vt_rb);

}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
/* 航向误差采用最短路径，避免yaw从+180跳到-180时产生大修正。 */
static float ChassisWrapYawError(float error)
{
    while (error > 180.0f)
        error -= 360.0f;
    while (error < -180.0f)
        error += 360.0f;
    return error;
}

static void ResetChassisYawHold(void)
{
    chassis_yaw_hold_pid.Iout = 0.0f;
    chassis_yaw_hold_pid.ITerm = 0.0f;
    chassis_yaw_hold_pid.Last_Err = 0.0f;
    chassis_yaw_hold_pid.Last_Measure = 0.0f;
    chassis_yaw_hold_pid.Last_Output = 0.0f;
    chassis_yaw_hold_pid.Last_Dout = 0.0f;
    chassis_yaw_hold_pid.Output = 0.0f;
    chassis_yaw_hold_target_debug = 0.0f;
    chassis_yaw_hold_error_debug = 0.0f;
    chassis_yaw_hold_output_debug = 0.0f;
    chassis_yaw_hold_active_debug = 0;
}

/* 普通平移时保持底盘当前航向；小陀螺/旋转模式不会调用此函数。 */
static void UpdateChassisYawHold(void)
{
    float current_yaw;
    float move_vx = chassis_cmd_recv.vx;
    float move_vy = chassis_cmd_recv.vy;

    if (move_vx < 0.0f) move_vx = -move_vx;
    if (move_vy < 0.0f) move_vy = -move_vy;
    if (move_vx < CHASSIS_YAW_HOLD_MOVE_THRESHOLD &&
        move_vy < CHASSIS_YAW_HOLD_MOVE_THRESHOLD)
    {
        ResetChassisYawHold();
        return;
    }

    INS_GetAttitude(&current_yaw, NULL, NULL);
    if (!chassis_yaw_hold_active_debug)
    {
        chassis_yaw_hold_target_debug = current_yaw;
        chassis_yaw_hold_active_debug = 1;
        /* 目标角刚锁定，避免沿用上一次运动的微分项。 */
        chassis_yaw_hold_pid.Iout = 0.0f;
        chassis_yaw_hold_pid.ITerm = 0.0f;
        chassis_yaw_hold_pid.Last_Err = 0.0f;
        chassis_yaw_hold_pid.Last_Measure = current_yaw;
        chassis_yaw_hold_pid.Last_Output = 0.0f;
        chassis_yaw_hold_pid.Last_Dout = 0.0f;
    }

    chassis_yaw_hold_error_debug = ChassisWrapYawError(chassis_yaw_hold_target_debug - current_yaw);
    /* 把误差折回当前角度附近，既处理±180°环绕，也保留角度微分阻尼。 */
    float target_yaw = current_yaw + chassis_yaw_hold_error_debug;
    /* PID的输出单位与底盘wz一致，正负方向由底盘yaw误差自动决定。 */
    chassis_cmd_recv.wz = PIDCalculate(&chassis_yaw_hold_pid,
                                        current_yaw,
                                        target_yaw);
    chassis_yaw_hold_output_debug = chassis_cmd_recv.wz;
}
#endif

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD 
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
    SubGetMessage(chassis_power_sub, &chassis_power_recv);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    // DBUS 单板直接使用 CMD 发布的模式，不能再从摇杆覆盖视觉或失能指令。
#ifdef SBUS
#if RC_DATA_ACQUISITION_ONLY
    chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_recv.vx = 0;
    chassis_cmd_recv.vy = 0;
    chassis_cmd_recv.wz = 0;
#else
    if (switch_is_up(rc_data[TEMP].rc.switch_left)) {
        // 左侧开关打上 → 急停
        chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_recv.vx = 0;
        chassis_cmd_recv.vy = 0;
        chassis_cmd_recv.wz = 0;
    } else {
        // 正常遥控模式
        // chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
            if (switch_is_up(rc_data[TEMP].rc.switch_right))
                 chassis_cmd_recv.chassis_mode = CHASSIS_ROTATE;
            else
            chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
        chassis_cmd_recv.vx = -26.0f * (float)rc_data[TEMP].rc.rocker_l_;
        chassis_cmd_recv.vy = -26.0f * (float)rc_data[TEMP].rc.rocker_l1;
        chassis_cmd_recv.wz = +15.0f * (float)rc_data[TEMP].rc.rocker_r_;
        
        
    
    }
#endif

#endif  // SBUS
#endif  // ONE_BOARD
#ifdef CHASSIS_BOARD
    // 在线且有新帧 → 更新指令；在线但本周期无新帧 → 保持上一帧(不清零,避免卡顿)
    if (CANCommIsOnline(chasiss_can_comm) && chasiss_can_comm->update_flag)
    {
        chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
    }
    // 真离线(daemon超时,约1s无帧) → 急停,防止CAN断线后电机失控
    else if (!CANCommIsOnline(chasiss_can_comm))
    {
        chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_recv.vx = 0;
        chassis_cmd_recv.vy = 0;
        chassis_cmd_recv.wz = 0;
    }
#endif // CHASSIS_BOARD

    // 仅在模式切换时改变电机使能状态,避免每周期重复设置
    static chassis_mode_e prev_mode = CHASSIS_ZERO_FORCE;
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        if (prev_mode != CHASSIS_ZERO_FORCE)
        {
            DJIMotorStop(motor_lf);
            DJIMotorStop(motor_rf);
            DJIMotorStop(motor_lb);
            DJIMotorStop(motor_rb);
            buzzerc->alarm_state = ALARM_ON;
        }
    }
    else
    {
        if (prev_mode == CHASSIS_ZERO_FORCE)
        {
            DJIMotorEnable(motor_lf);
            DJIMotorEnable(motor_rf);
            DJIMotorEnable(motor_lb);
            DJIMotorEnable(motor_rb);
            buzzerc->alarm_state = ALARM_OFF;
        }
    }
    prev_mode = chassis_cmd_recv.chassis_mode;

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
     case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态

        chassis_cmd_recv.wz = 0;
#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
        UpdateChassisYawHold(); // 普通平移时用底盘IMU修正航向
#endif
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,不单独设置pid,以误差角度平方为速度输出
#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
        ResetChassisYawHold();
#endif
        // chassis_cmd_recv.wz = -1.5 * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle) - REAL_WZ_RAT*gimbal_fetch_data.gimbal_imu_data.Gyro[2];
        chassis_cmd_recv.wz = PIDCalculate(&chassis_follow_to_yaw_pid, chassis_cmd_recv.offset_angle, 0) - 0.5 * REAL_WZ_RAT * gimbal_fetch_data.gimbal_imu_data.Gyro[2];
        break;
    case CHASSIS_ROTATE:              // 自旋,同时保持全向机动;当前wz维持定值,后续增加不规则的变速策略
#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
        ResetChassisYawHold();
#endif
        if (chassis_cmd_recv.wz == 0) // 视觉有数据就用视觉的
        {
            chassis_cmd_recv.wz = 2000;
        }
        else
        {
            chassis_cmd_recv.wz = chassis_cmd_recv.wz;
        }
        break;
    default:
#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
        ResetChassisYawHold();
#endif
        break;
    }

    // 导航/遥控输入以云台朝向为x正方向、左侧为y正方向；
    // 根据云台相对底盘的offset旋转到底盘坐标系后再做轮速解算。
    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    // 根据控制模式进行正运动学解算,计算底盘输出
    MecanumCalculate();

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    ui_data.chassis_mode = chassis_cmd_recv.chassis_mode;
    ui_data.friction_mode = chassis_cmd_recv.friction_mode;
    ui_data.bullet_speed = chassis_cmd_recv.bullet_speed;
    float_uint16_t temp;
    temp.f[0] = cap->cap_msg.cvol;
    ui_data.Chassis_Power_Data.chassis_power_mx = (temp.u[1] - 16256) / 24;

#ifdef ONE_BOARD
    float heat_limit = referee_data->GameRobotState.shooter_barrel_heat_limit;
    chassis_feedback_data.rest_heat = heat_limit > 0.0f
        ? (heat_limit - referee_data->PowerHeatData.shooter_17mm_1_barrel_heat) / heat_limit : 0.0f;
#else
    // 仅供云台板 USB 状态上报，未收到裁判数据时两个值均为零。
    uint8_t referee_online = RefereeIsOnline();
    chassis_feedback_data.status_version = CHASSIS_STATUS_V1;
    chassis_feedback_data.game_progress  = referee_online ? referee_data->GameState.game_progress : 0;
    chassis_feedback_data.current_hp     = referee_online ? referee_data->GameRobotState.current_HP : 0;
#endif

    chassis_feedback_data.chassis_level = referee_data->GameRobotState.robot_level;
    chassis_feedback_data.chassis_power_limit = referee_data->GameRobotState.chassis_power_limit;

    chassis_feedback_data.chassis_power = cap->cap_msg.power;
    chassis_feedback_data.chassis_cap_current = cap->cap_msg.current_ma;

    chassis_feedback_data.motor_speed[0] = motor_lf->measure.speed_aps / 6;
    chassis_feedback_data.motor_speed[1] = motor_rf->measure.speed_aps / 6;
    chassis_feedback_data.motor_speed[2] = motor_lb->measure.speed_aps / 6;
    chassis_feedback_data.motor_speed[3] = motor_rb->measure.speed_aps / 6;

    chassis_feedback_data.motor_current[0] = motor_lf->measure.real_current;
    chassis_feedback_data.motor_current[1] = motor_rf->measure.real_current;
    chassis_feedback_data.motor_current[2] = motor_lb->measure.real_current;
    chassis_feedback_data.motor_current[3] = motor_rb->measure.real_current;

    // 编码器累计位置（脉冲数）：总圈数×8192 + 当前 ecd（0~8191）
    chassis_feedback_data.motor_position[0] = motor_lf->measure.total_round * 8192 + motor_lf->measure.ecd;
    chassis_feedback_data.motor_position[1] = motor_rf->measure.total_round * 8192 + motor_rf->measure.ecd;
    chassis_feedback_data.motor_position[2] = motor_lb->measure.total_round * 8192 + motor_lb->measure.ecd;
    chassis_feedback_data.motor_position[3] = motor_rb->measure.total_round * 8192 + motor_rb->measure.ecd;

    chassis_feedback_data.real_wz = chassis_cmd_recv.wz / REAL_WZ_RAT;

#ifdef CHASSIS_BOARD
    // 底盘板 IMU 姿态 + 角速度，经 CANComm 回传云台板（0x12 末尾追加字段）
    {
        float yaw, pitch, roll, gx, gy, gz;
        INS_GetAttitude(&yaw, &pitch, &roll);
        INS_GetGyro(&gx, &gy, &gz);
        chassis_feedback_data.chassis_yaw    = yaw;
        chassis_feedback_data.chassis_pitch  = pitch;
        chassis_feedback_data.chassis_roll   = roll;
        chassis_feedback_data.chassis_gyro_x = gx;
        chassis_feedback_data.chassis_gyro_y = gy;
        chassis_feedback_data.chassis_gyro_z = gz;

        // ChassisTask当前100Hz；单独发送gyro_z只占一帧，不提高完整反馈包频率。
        memcpy(chassis_gyro_can->tx_buff, &gz, sizeof(gz));
        // Byte 4: tag + feedback bits in ESC ID order (1..4).
        DJIMotorInstance *wheels[] = {motor_rb, motor_lb, motor_lf, motor_rf};
        uint64_t samples[4];
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        for (unsigned i = 0; i < 4; ++i)
            samples[i] = wheels[i] ? wheels[i]->sample_us : 0;
        __set_PRIMASK(irq);
        uint64_t now = SampleClockUs();
        uint8_t flags = 0xA0;
        for (unsigned i = 0; i < 4; ++i)
            if (samples[i] && now - samples[i] < 1000000ULL)
                flags |= 1u << i;
        chassis_gyro_can->tx_buff[4] = flags;
        CANTransmit(chassis_gyro_can, 1.0f);
    }
#endif

    // 推送反馈消息
#ifdef ONE_BOARD
    In_Chsaais_Referee_To_Vision.life = referee_data->GameRobotState.current_HP;
    In_Chsaais_Referee_To_Vision.color = referee_data->referee_id.Robot_Color;
    In_Chsaais_Referee_To_Vision.allowance_17mm = referee_data->ProjectileAllowance.projectile_allowance_17mm;
    In_Chsaais_Referee_To_Vision.game_progress = referee_data->GameState.game_progress;

    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
    PubPushMessage(UI_Referee_pub, (void *)&In_Chsaais_Referee_To_Vision);
#endif
#ifdef CHASSIS_BOARD
    // 底盘反馈(含IMU)发送节流: ChassisTask @100Hz, 每2拍发一次 → 50Hz, 降低CAN负载
    static uint8_t chassis_fb_send_cnt = 0;
    if (++chassis_fb_send_cnt >= 2)
    {
        chassis_fb_send_cnt = 0;
        CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
    }
#endif // CHASSIS_BOARD
}
