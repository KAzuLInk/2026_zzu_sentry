#include "robot_def.h"
#include "robot_cmd.h"
#include "remote_control.h"

// 发射任务只读取 shoot_cmd，遥控器和视觉输入在这里统一解码。
RC_ctrl_t *rc_data;

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "buffer.h"
#include "gimbal.h"
#include "ins_task.h"
#include "master_process.h"
#include "vision_sync.h"
#include "message_center.h"
#include "general_def.h"
#include "status_uart.h"
#include "bsp_dwt.h"

#ifdef GIMBAL_BOARD
#include "can_comm.h"
#include "SEGGER_RTT.h"
#include <string.h>
#endif

/* ==================== 通信与运行状态 ==================== */

static struct
{
    Vision_Recv_s *vision;        // USB 虚拟串口接收区
#if !RC_DATA_ACQUISITION_ONLY
    buf_t         *yaw_history;   // 大偏航轴历史角度
#endif
    Publisher_t   *gimbal_pub;
    Subscriber_t  *gimbal_sub;
    Publisher_t   *shoot_pub;
    Subscriber_t  *referee_sub;
#ifdef ONE_BOARD
    Publisher_t   *chassis_pub;
    Subscriber_t  *chassis_sub;
#else
    CANCommInstance *chassis_can;
#endif
} cmd_link;

// Ozone 观察入口。反馈由订阅或 CAN 刷新，指令在每轮发布前更新。
static struct
{
    Robot_Status_e        state;
#ifdef DBUS
    SentryMode_e          mode;            // Ozone：本周期整车控制权
    uint8_t               sync_wait;       // 两个视觉档完成对时之前保持云台
    uint8_t               vision_ready;    // 正式视觉档收到新的控制帧
#endif
    Chassis_Ctrl_Cmd_s    chassis;
    Gimbal_Ctrl_Cmd_s     gimbal;
    Shoot_Ctrl_Cmd_s      shoot;
    Chassis_Upload_Data_s chassis_feed;
    Gimbal_Upload_Data_s  gimbal_feed;
    Referee_Upload_Data_s referee;
    float                 delayed_yaw;     // 延迟 10 个采样周期的累计偏航角（°）
    uint16_t              last_allowance;  // 上一轮的 17 mm 弹丸余量
    float                 heat;            // 估算的枪口热量
    float                 last_cool_s;     // 上次冷却的时间戳（s）
} g_cmd;

// Ozone 运行中可调。热量计算每轮直接读取，重启后恢复初值。
static volatile struct
{
    float per_bullet;
    float cool_rate;
    float max_heat;
    float stop_threshold;
} g_cmd_heat = {
    .per_bullet     = 10.0f,   // 单发增加的热量
    .cool_rate      = 30.0f,   // 每秒冷却量
    .max_heat       = 250.0f,  // 热量上限
    .stop_threshold = 210.0f,  // 请求停止拨弹的阈值
};

#ifdef GIMBAL_BOARD
// CAN 回调写入，指令任务读取。独立角速度帧超时后改用完整底盘反馈。
static volatile struct
{
    float   z;           // rad/s
    float   rx_time_ms;  // 最近一次有效接收时间（ms）
    uint8_t received;    // 已收到过有效帧
} chassis_gyro;

static volatile uint8_t wheel_flags;
static volatile uint32_t wheel_tick;

static void ChassisGyroRxCallback(CANInstance *can_instance)
{
    if (can_instance->rx_len == 5 && (can_instance->rx_buff[4] & 0xf0) == 0xa0)
    {
        wheel_flags = can_instance->rx_buff[4];
        wheel_tick = HAL_GetTick();
    }
    else if (can_instance->rx_len != sizeof(float))
    {
        return;
    }

    // CAN 硬件校验 CRC，这里再排除 NaN 和超出范围的角速度。
    float gyro_z;
    memcpy(&gyro_z, can_instance->rx_buff, sizeof(gyro_z));
    if (gyro_z != gyro_z || gyro_z > 20.0f || gyro_z < -20.0f)
    {
        return;
    }

    chassis_gyro.z          = gyro_z;
    chassis_gyro.rx_time_ms = DWT_GetTimeline_ms();
    chassis_gyro.received   = 1;
}
#endif

/* ==================== 初始化 ==================== */

static void RegisterCommandTopics(void)
{
    cmd_link.gimbal_pub  = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    cmd_link.gimbal_sub  = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    cmd_link.shoot_pub   = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    cmd_link.referee_sub = SubRegister("UI_feed", sizeof(Referee_Upload_Data_s));
}

static void InitChassisLink(void)
{
#ifdef ONE_BOARD
    cmd_link.chassis_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    cmd_link.chassis_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#else
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id      = 0x312,
            .rx_id      = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_link.chassis_can = CANCommInit(&comm_conf);

    CAN_Init_Config_s gyro_can_conf = {
        .can_handle          = &hcan1,
        .tx_id               = CAN_ID_GIMBAL_GYRO_Z,
        .rx_id               = CAN_ID_CHASSIS_GYRO_Z,
        .can_module_callback = ChassisGyroRxCallback,
    };
    CANInstance *gyro_can = CANRegister(&gyro_can_conf);
    CANSetDLC(gyro_can, sizeof(float));
#endif
}

void RobotCMDInit(void)
{
    rc_data              = RemoteControlInit(&huart5);
    cmd_link.vision      = VisionInit();
#ifdef DBUS
    VisionSyncInit();
#endif
#if !RC_DATA_ACQUISITION_ONLY
    cmd_link.yaw_history = BUFRegister();
#endif

    RegisterCommandTopics();
    InitChassisLink();

    g_cmd.gimbal.pitch     = 0;
#ifdef DBUS
    g_cmd.state            = ROBOT_STOP;
#else
    g_cmd.state            = ROBOT_READY;
#endif
    g_cmd.shoot.shoot_rate = 1.0f;
    g_cmd.last_cool_s      = DWT_GetTimeline_s();
}

/* ==================== 反馈与通信诊断 ==================== */

#ifdef GIMBAL_BOARD
static void UpdateChassisYawRate(void)
{
    // 先用独立角速度帧，超过 50 ms 则回退到板间反馈。两路都离线时置零。
    float age_ms = DWT_GetTimeline_ms() - chassis_gyro.rx_time_ms;
    if (chassis_gyro.received && age_ms < 50.0f)
    {
        GimbalSetChassisYawRate(chassis_gyro.z);
    }
    else if (CANCommIsOnline(cmd_link.chassis_can))
    {
        GimbalSetChassisYawRate(g_cmd.chassis_feed.chassis_gyro_z);
    }
    else
    {
        GimbalSetChassisYawRate(0.0f);
    }
}

static void ReportChassisLink(void)
{
    // 首轮和之后每 200 轮输出一次。对照接收帧数和完整包数排查丢包。
    static uint32_t count;
    if (count++ % 200u != 0u)
    {
        return;
    }

    FDCAN_ProtocolStatusTypeDef ps;
    FDCAN_ErrorCountersTypeDef  ec;
    (void)HAL_FDCAN_GetProtocolStatus(&hcan1, &ps);
    (void)HAL_FDCAN_GetErrorCounters(&hcan1, &ec);

    SEGGER_RTT_printf(0, "COMM rx_frame:%u rx_ok:%u online:%u | bo:%u ep:%u warn:%u "
                         "tec:%u rec:%u lec:%u txid:0x%x\r\n",
                      can_comm_rx_frame_cnt, can_comm_rx_ok_cnt,
                      (uint32_t)CANCommIsOnline(cmd_link.chassis_can),
                      (uint32_t)ps.BusOff, (uint32_t)ps.ErrorPassive, (uint32_t)ps.Warning,
                      (uint32_t)ec.TxErrorCnt, (uint32_t)ec.RxErrorCnt,
                      (uint32_t)ps.LastErrorCode, (uint32_t)cmd_link.chassis_can->can_ins->tx_id);
}
#endif

static void ReadFeedback(void)
{
#ifdef ONE_BOARD
    SubGetMessage(cmd_link.chassis_sub, &g_cmd.chassis_feed);
#else
    // CAN 接收中断会整包覆盖缓冲区，版本标记、血量和电流必须来自同一包。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    memcpy(&g_cmd.chassis_feed, CANCommGet(cmd_link.chassis_can), sizeof(g_cmd.chassis_feed));
    __set_PRIMASK(mask);
    UpdateChassisYawRate();
    ReportChassisLink();
#endif

    SubGetMessage(cmd_link.gimbal_sub, &g_cmd.gimbal_feed);
    SubGetMessage(cmd_link.referee_sub, &g_cmd.referee);

#if !RC_DATA_ACQUISITION_ONLY
    g_cmd.delayed_yaw = BUFUpdata(cmd_link.yaw_history, g_cmd.gimbal_feed.gimbal_imu_data.YawTotalAngle, 10);
#endif
}

/* ==================== 上位机数据 ==================== */

static void UpdateVisionPose(void)
{
    float yaw, pitch, roll;
    float gx, gy, gz;

    int16_t gb_speed[GIMBAL_MOTOR_COUNT], gb_cur[GIMBAL_MOTOR_COUNT];
    int32_t gb_pos[GIMBAL_MOTOR_COUNT];
    uint64_t big_yaw_us, small_yaw_us, pitch_us;

    // INS 线程优先级更高，电机数据由 CAN 中断更新。只保护取数，不在临界区内组帧。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint64_t imu_us = INS_GetSampleTimeUs();
    INS_GetAttitude(&yaw, &pitch, &roll);
    INS_GetGyro(&gx, &gy, &gz);
    float small_yaw = GimbalGetSmallYawPosition();
    float motor_pitch = GimbalGetPitchPosition();
    GimbalGetMotorFeedback(gb_speed, gb_pos, gb_cur);
    GimbalGetSampleTimes(&big_yaw_us, &small_yaw_us, &pitch_us);
    __set_PRIMASK(mask);

    VisionSetIMU(yaw, pitch, roll, gx, gy, gz);
    VisionSetSmallYawPitch(small_yaw, motor_pitch * RAD_2_DEGREE);
    VisionSetGimbalMotors(gb_speed, gb_pos, gb_cur);
    VisionSetSampleTimes(imu_us, big_yaw_us, small_yaw_us, pitch_us);

#ifdef GIMBAL_BOARD
    VisionSetChassisIMU(g_cmd.chassis_feed.chassis_yaw,
                        g_cmd.chassis_feed.chassis_pitch,
                        g_cmd.chassis_feed.chassis_roll,
                        g_cmd.chassis_feed.chassis_gyro_x,
                        g_cmd.chassis_feed.chassis_gyro_y,
                        g_cmd.chassis_feed.chassis_gyro_z);
#endif
}

static void UpdateChassisMotors(void)
{
    int16_t ch_speed[CHASSIS_MOTOR_COUNT];
    int32_t ch_pos[CHASSIS_MOTOR_COUNT];
    int16_t ch_cur[CHASSIS_MOTOR_COUNT];
    for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        ch_speed[i] = (int16_t)g_cmd.chassis_feed.motor_speed[i];
        ch_pos[i]   = g_cmd.chassis_feed.motor_position[i];
        ch_cur[i]   = (int16_t)g_cmd.chassis_feed.motor_current[i];
    }
    VisionSetChassisMotors(ch_speed, ch_pos, ch_cur);
}

// 双板裁判数据仅用于 USB 反馈，不把缺少弹量的快照接入热量控制。
static void UpdateVisionStatus(void)
{
    uint32_t current_ma = g_cmd.chassis_feed.chassis_cap_current;
#ifdef GIMBAL_BOARD
    uint8_t  progress = 0;
    uint16_t hp       = 0;
    if (!CANCommIsOnline(cmd_link.chassis_can))
        current_ma = 0;
    else if (g_cmd.chassis_feed.status_version == CHASSIS_STATUS_V1)
    {
        progress = g_cmd.chassis_feed.game_progress;
        hp       = g_cmd.chassis_feed.current_hp;
    }
    else
        current_ma *= 1000u;  // 旧底盘只传整数 A，且没有裁判状态
#else
    uint8_t  progress = g_cmd.referee.game_progress;
    uint16_t hp       = g_cmd.referee.life;
#endif
    VisionSetBattery(24000, current_ma > UINT16_MAX ? UINT16_MAX : (uint16_t)current_ma, 0);
    VisionSetStatus(progress, hp, 0);
}

static void SendVisionFeedback(void)
{
    UpdateVisionPose();
    UpdateVisionStatus();
    UpdateChassisMotors();

    // 由通信模块分周期发送，避免连续提交 DMA。
    Vision_Send_All();
}

/* ==================== 比赛状态与热量 ==================== */

static void UpdateHeat(void)
{
    // 除正式比赛阶段外，沿用原有的血量区间判断。
    if (g_cmd.referee.game_progress == 4 || (g_cmd.referee.life > 100 && g_cmd.referee.life < 390))
    {
        int16_t bullet_delta = g_cmd.last_allowance - g_cmd.referee.allowance_17mm;
        if (bullet_delta > 0)  // 复活时余量会增加，只统计消耗量。
        {
            g_cmd.heat += bullet_delta * g_cmd_heat.per_bullet;
        }

        if (g_cmd.heat > g_cmd_heat.max_heat)
        {
            g_cmd.heat = g_cmd_heat.max_heat;
        }

        float now_time = DWT_GetTimeline_s();
        if (now_time - g_cmd.last_cool_s >= 1.0f)
        {
            g_cmd.heat -= g_cmd_heat.cool_rate;
            if (g_cmd.heat < 0)
            {
                g_cmd.heat = 0;
            }
            g_cmd.last_cool_s = now_time;
        }

        if (g_cmd.heat >= g_cmd_heat.stop_threshold)
        {
            g_cmd.shoot.load_mode = LOAD_STOP;
        }
    }
    else
    {
        g_cmd.heat = 0;
    }

    g_cmd.last_allowance = g_cmd.referee.allowance_17mm;
}

/* ==================== 遥控器输入 ==================== */

#if !RC_DATA_ACQUISITION_ONLY
// 将目标角换算到离当前累计角最近的一圈，避免跨圈跳变。
static float WrapAngle(float target, float current)
{
    float error = target - current;
    while (error > 180.0f)
    {
        error -= 360.0f;
    }
    while (error < -180.0f)
    {
        error += 360.0f;
    }
    return current + error;
}

static void UpdateManualGimbal(void)
{
#ifdef SBUS
    // 天地飞沿用原来的摇杆接管条件。
    if (switch_is_down(rc_data[TEMP].rc.switch_left) ||
        !cmd_link.vision->yaw || !cmd_link.vision->pitch)
#endif
    {
        if (g_cmd.gimbal.yaw - g_cmd.delayed_yaw < 60 && g_cmd.gimbal.yaw - g_cmd.delayed_yaw > -60)
        {
            g_cmd.gimbal.yaw -= 0.005f * (float)rc_data[TEMP].rc.rocker_r_;
        }
        else if (g_cmd.gimbal.yaw - g_cmd.delayed_yaw > 60)
        {
            g_cmd.gimbal.yaw = g_cmd.delayed_yaw + 60;
        }
        else
        {
            g_cmd.gimbal.yaw = g_cmd.delayed_yaw - 60;
        }
        g_cmd.gimbal.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_r1;
    }

    g_cmd.gimbal.pitch = g_cmd.gimbal.pitch > PITCH_MIN_ANGLE ? g_cmd.gimbal.pitch : PITCH_MIN_ANGLE;
    g_cmd.gimbal.pitch = g_cmd.gimbal.pitch < PITCH_MAX_ANGLE ? g_cmd.gimbal.pitch : PITCH_MAX_ANGLE;
}

static void UpdateManualChassis(void)
{
#ifdef SBUS
    if (switch_is_down(rc_data[TEMP].rc.switch_left))
#endif
    {
        g_cmd.chassis.wz           = 0;
        g_cmd.chassis.chassis_mode = CHASSIS_NO_FOLLOW;
        g_cmd.chassis.vy           = +26 * (float)rc_data[TEMP].rc.rocker_l_;
        g_cmd.chassis.vx           = -26 * (float)rc_data[TEMP].rc.rocker_l1;
    }
}

static void ApplyVisionCommand(void)
{
    g_cmd.shoot.friction_mode = cmd_link.vision->shoot_enabled ? FRICTION_ON : FRICTION_OFF;

    if (VisionAnglesValid(cmd_link.vision->yaw, cmd_link.vision->pitch))
    {
        g_cmd.gimbal.yaw         = WrapAngle(cmd_link.vision->yaw, g_cmd.gimbal_feed.gimbal_imu_data.YawTotalAngle);
        g_cmd.gimbal.pitch       = cmd_link.vision->pitch;
        g_cmd.gimbal.gimbal_mode = GIMBAL_GYRO_MODE;

        if (cmd_link.vision->shoot == 1)
        {
            g_cmd.shoot.load_mode  = LOAD_1_BULLET;
            cmd_link.vision->shoot = 0;  // 每个脉冲只处理一次
        }
    }

    g_cmd.chassis.vy = cmd_link.vision->vy * 19500;
    g_cmd.chassis.vx = -cmd_link.vision->vx * 19500;

    if (cmd_link.vision->spin != 0)
    {
        g_cmd.chassis.wz           = 1000.0f;
        g_cmd.chassis.chassis_mode = CHASSIS_ROTATE;
    }
    else
    {
        g_cmd.chassis.wz           = cmd_link.vision->wz;
        g_cmd.chassis.chassis_mode = (cmd_link.vision->wz != 0) ? CHASSIS_ROTATE : CHASSIS_NO_FOLLOW;
    }
}

static void ReadManualDial(void)
{
    g_cmd.shoot.friction_mode = rc_data[TEMP].rc.dial < -200 ? FRICTION_ON : FRICTION_OFF;
    g_cmd.shoot.load_mode     = rc_data[TEMP].rc.dial < -500 ? LOAD_BURSTFIRE : LOAD_STOP;
}

#ifdef SBUS
static void ApplyModeSwitches(void)
{
    // 未请求自旋时，右拨杆上下档可覆盖底盘模式。
    if (cmd_link.vision->spin == 0)
    {
        if (switch_is_up(rc_data[TEMP].rc.switch_right))
        {
            g_cmd.chassis.chassis_mode = CHASSIS_ROTATE;
        }
        else if (switch_is_down(rc_data[TEMP].rc.switch_right))
        {
            g_cmd.chassis.chassis_mode = CHASSIS_NO_FOLLOW;
        }
    }

    // 两个拨杆均不在中档时才读取拨轮。
    if (!switch_is_mid(rc_data[TEMP].rc.switch_right) && !switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        ReadManualDial();
    }
}

#endif  // SBUS

static void ResetCommands(void)
{
    g_cmd.chassis.chassis_mode = CHASSIS_ZERO_FORCE;
    g_cmd.chassis.vx           = 0;
    g_cmd.chassis.vy           = 0;
    g_cmd.chassis.wz           = 0;
    g_cmd.shoot.friction_mode  = FRICTION_OFF;
    g_cmd.shoot.load_mode      = LOAD_STOP;
    g_cmd.gimbal.gimbal_mode   = GIMBAL_GYRO_MODE;
}

#ifdef DBUS
// 左中为 Pitch 积分遥控档，左下由右拨杆选档。掉线和无效拨杆值都按失能处理。
static SentryMode_e DecodeDbusMode(void)
{
    if (rc_data == NULL || !RemoteControlIsOnline())
        return SENTRY_DISABLED;

    // 两个拨杆由同一帧更新，避免两次读取之间被串口中断打断。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t left  = rc_data[TEMP].rc.switch_left;
    uint8_t right = rc_data[TEMP].rc.switch_right;
    __set_PRIMASK(mask);

    if (left == RC_SW_MID)
    {
        if (right == RC_SW_UP || right == RC_SW_MID || right == RC_SW_DOWN)
            return SENTRY_GIMBAL_TEST;
        return SENTRY_DISABLED;
    }
    if (left != RC_SW_DOWN)
        return SENTRY_DISABLED;

    switch (right)
    {
    case RC_SW_UP:   return SENTRY_VISION_DEBUG;
    case RC_SW_MID:  return SENTRY_VISION;
    case RC_SW_DOWN: return SENTRY_MANUAL;
    default:         return SENTRY_DISABLED;
    }
}

static void ReadRemoteCommands(void)
{
    SentryMode_e mode = DecodeDbusMode();
    ResetCommands();

    VisionSyncUpdate(mode);
    uint8_t waiting = VisionSyncWaiting();
    // 切档、重试或通过后丢弃旧指令；CMD 与云台共用同一份 USB 快照。
    VisionBeginCycle(mode != g_cmd.mode || waiting != g_cmd.sync_wait);
    g_cmd.mode         = mode;
    g_cmd.sync_wait    = waiting;
    g_cmd.state        = (mode == SENTRY_DISABLED) ? ROBOT_STOP : ROBOT_READY;
    g_cmd.vision_ready = !waiting && mode == SENTRY_VISION && VisionIsOnline() && cmd_link.vision->has_control;
    if (waiting)
        return;

    switch (mode)
    {
    case SENTRY_GIMBAL_TEST:
    case SENTRY_VISION_DEBUG:
    case SENTRY_MANUAL:
        // 左中由云台任务直接积分右纵杆，底盘和拨轮与遥控档共用同一套逻辑。
        if (mode != SENTRY_GIMBAL_TEST)
            UpdateManualGimbal();
        UpdateManualChassis();
        ReadManualDial();
        break;

    case SENTRY_VISION:
        // 守护进程上电宽限期和单独的心跳都不允许启动执行机构。
        if (g_cmd.vision_ready)
            ApplyVisionCommand();
        break;

    default:
        break;
    }
}
#else
static void ReadRemoteCommands(void)
{
    VisionBeginCycle(0);
    ResetCommands();
    UpdateManualGimbal();
    UpdateManualChassis();
    if (switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        ApplyVisionCommand();
    }
    ApplyModeSwitches();
}

#endif  // DBUS

// 失能覆盖本周期所有指令，视觉通信和状态回传继续运行。
static void ApplyRobotState(void)
{
#ifdef SBUS
    g_cmd.state = switch_is_up(rc_data[TEMP].rc.switch_left) ? ROBOT_STOP : ROBOT_READY;
#endif

    switch (g_cmd.state)
    {
    case ROBOT_STOP:
        g_cmd.chassis.wz           = 0;
        g_cmd.gimbal.gimbal_mode   = GIMBAL_ZERO_FORCE;
        g_cmd.chassis.chassis_mode = CHASSIS_ZERO_FORCE;
        g_cmd.shoot.shoot_mode     = SHOOT_OFF;
        g_cmd.shoot.friction_mode  = FRICTION_OFF;
        g_cmd.shoot.load_mode      = LOAD_STOP;
        g_cmd.shoot.lid_mode       = LID_OPEN;
        break;

    case ROBOT_READY:
        g_cmd.shoot.shoot_mode = SHOOT_ON;
        g_cmd.shoot.lid_mode   = LID_CLOSE;
#ifdef DBUS
        // 对时或等待有效视觉指令时，清掉旧的单发和反转状态。
        if (RobotCMDHoldGimbal() || (g_cmd.mode == SENTRY_VISION && !cmd_link.vision->shoot_enabled))
            g_cmd.shoot.shoot_mode = SHOOT_OFF;
#endif
        break;
    }
}
#endif

/* ==================== 指令生成与发布 ==================== */

#ifdef DBUS
uint8_t RobotCMDHoldGimbal(void)
{
    return g_cmd.sync_wait || (g_cmd.mode == SENTRY_VISION && !g_cmd.vision_ready);
}

SentryMode_e RobotCMDMode(void)
{
    return g_cmd.mode;
}
#endif

static void BuildCommands(void)
{
#if RC_DATA_ACQUISITION_ONLY
    g_cmd.chassis.chassis_mode = CHASSIS_ZERO_FORCE;
    g_cmd.chassis.vx           = 0;
    g_cmd.chassis.vy           = 0;
    g_cmd.chassis.wz           = 0;
    g_cmd.gimbal.gimbal_mode   = GIMBAL_ZERO_FORCE;
    g_cmd.shoot.friction_mode  = FRICTION_OFF;
    g_cmd.shoot.load_mode      = LOAD_STOP;
#else
    ReadRemoteCommands();
#endif

    // 直接读大偏航轴单圈角度，底盘据此将速度旋转到云台朝向。
    g_cmd.chassis.offset_angle = GimbalGetYawSingleRoundAngle();

#if !RC_DATA_ACQUISITION_ONLY
    ApplyRobotState();
#endif
}

static void PublishCommands(void)
{
#ifdef ONE_BOARD
    PubPushMessage(cmd_link.chassis_pub, &g_cmd.chassis);
#else
    CANCommSend(cmd_link.chassis_can, (uint8_t *)&g_cmd.chassis);
#endif
    PubPushMessage(cmd_link.shoot_pub, &g_cmd.shoot);
    PubPushMessage(cmd_link.gimbal_pub, &g_cmd.gimbal);
}

void RobotCMDTask(void)
{
    ReadFeedback();
    UpdateHeat();  // 原有顺序下，后续输入仍可能覆盖停止拨弹的请求。
    BuildCommands();
    PublishCommands();
    SendVisionFeedback();
#if ENABLE_STATUS_UART && defined(DBUS) && defined(GIMBAL_BOARD)
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint32_t tick = wheel_tick;
    if (HAL_GetTick() - tick >= 1000u) wheel_flags = 0;
    uint8_t wheels = wheel_flags;
    __set_PRIMASK(irq);
    StatusUart_Task(wheels, g_cmd.mode);
#endif
}

#endif  // ONE_BOARD || GIMBAL_BOARD
