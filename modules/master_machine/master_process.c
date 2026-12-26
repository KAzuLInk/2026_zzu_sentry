/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data (V1 协议，USB 虚拟串口 VCP)
 * @version beta
 * @date 2022-11-03
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "seasky_protocol.h"
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"
#include <math.h>
#include <stddef.h>

static Vision_Recv_s recv_data;     // USB 中断写入
static Vision_Recv_s cycle_data;    // 当前控制周期快照
static Vision_Chassis_Motors_s send_chassis_motors;
static Vision_Gimbal_Motors_s send_gimbal_motors;
static Vision_IMU_Send_s send_imu;
static Vision_Battery_Send_s send_battery;
static Vision_Status_Send_s send_status;

/**
 * @brief 设置上行 IMU 姿态数据（电控 -> 上位机）
 */
void VisionSetAltitude(float yaw, float pitch, float roll)
{
    send_imu.yaw = yaw;
    send_imu.pitch = pitch;
    send_imu.roll = roll;
}

/**
 * @brief 设置电池信息回传数据（电控 -> 上位机）
 */
void VisionSetBattery(uint16_t voltage, uint16_t current, uint8_t capacity)
{
    send_battery.voltage = voltage;
    send_battery.current = current;
    send_battery.capacity = capacity;
}

/**
 * @brief 设置机器人状态回传数据（电控 -> 上位机）
 */
void VisionSetStatus(uint8_t mode, uint16_t hp, uint8_t error)
{
    send_status.mode = mode;
    send_status.hp = hp;
    send_status.error = error;
}

/**
 * @brief 获取视觉接收数据指针（不重复初始化 USB/daemon，供云台等其它模块直接读取）
 */
Vision_Recv_s *VisionGetRecv(void)
{
    return &cycle_data;
}

#ifdef VISION_USE_VCP

#include "bsp_usb.h"
#include "sample_clock.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

#define VISION_RX_BUF_SIZE 1024u /* 跨包累计缓冲，需 ≥ USB 单包(512B) + 最大帧(6+128B) */

static void (*echo_callback)(void);

void VisionSetEchoCallback(void (*callback)(void))
{
    echo_callback = callback;
}

static uint8_t *vis_recv_buff;          /* 指向 USB CDC 每包接收缓冲（每包被覆盖） */
static uint8_t vis_rx_buf[VISION_RX_BUF_SIZE]; /* 跨 USB 包累计的接收缓冲 */
static uint16_t vis_rx_len;             /* vis_rx_buf 中有效字节数 */
static DaemonInstance *vision_daemon_instance;
static volatile uint8_t heartbeat_ack_pending; /* 收到 0x0F 心跳后置位，任务上下文回 0x1F */
static uint32_t last_control_ms;

// 心跳只续通信在线。拼接分项控制前也检查过期，避免恢复通信时继承旧速度。
static void ExpireControl(uint32_t now_ms)
{
    if (recv_data.has_control && now_ms - last_control_ms >= 1000u)
        recv_data = (Vision_Recv_s){0};
}

void VisionBeginCycle(uint8_t reset)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (reset)
        recv_data = (Vision_Recv_s){0};
    else
        ExpireControl(HAL_GetTick());
    cycle_data      = recv_data;
    recv_data.shoot = 0;  // 脉冲只交给一个周期，后续中断写入的请求留给下一拍
    __set_PRIMASK(mask);
}

/**
 * @brief 离线时撤销接收缓存中的指令，USB 栈自行处理重连。
 */
static void VisionOfflineCallback(void *id)
{
    UNUSED(id);
    /* 视觉断连：清零所有视觉来源的控制量，防止车保持最后一帧速度 / 继续开火 / 小陀螺空转 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    recv_data = (Vision_Recv_s){0};
    __set_PRIMASK(mask);
    LOGWARNING("[vision] vision offline via VCP, check USB connection.");
}

/**
 * @brief 接收解包回调，由 USB CDC 接收中断调用（CDC_Receive_HS -> usb_rx_callback）
 *        先把本包数据追加到跨包累计缓冲，再循环弹出完整帧写入 recv_data，
 *        以正确处理 USB 粘包/半包（单帧拆成多包、多帧并进一包）。
 */
static void DecodeVision(uint16_t recv_len)
{
    uint64_t rx_us = SampleClockUs();  // 完整帧最后一包到达的时刻
    static uint8_t payload[SEASKY_MAX_PAYLOAD_LEN];
    uint16_t len = 0;
    int16_t msg_id;

    /* 追加新收到的数据到累计缓冲，并做溢出保护 */
    if (recv_len > 0 && vis_recv_buff != NULL)
    {
        if (recv_len > VISION_RX_BUF_SIZE) /* 单包异常过大（理论 ≤512B）：整缓冲丢弃 */
        {
            vis_rx_len = 0;
            return;
        }
        else if (vis_rx_len + recv_len > VISION_RX_BUF_SIZE)
        {
            /* 溢出：丢弃最旧一半，保留尾部（半帧优先保留） */
            uint16_t drop = vis_rx_len / 2;
            if (vis_rx_len - drop + recv_len > VISION_RX_BUF_SIZE)
                drop = vis_rx_len + recv_len - VISION_RX_BUF_SIZE;
            memmove(vis_rx_buf, vis_rx_buf + drop, vis_rx_len - drop);
            vis_rx_len -= drop;
        }
        memcpy(&vis_rx_buf[vis_rx_len], vis_recv_buff, recv_len);
        vis_rx_len += recv_len;
    }

    /* 循环解出所有完整帧，半帧留在缓冲里等下次补数 */
    while (vis_rx_len > 0)
    {
        // 只在 V1 帧边界接收裸字节应答，不能把帧内的 0x01（例如底盘 ID）当成回包。
        if (vis_rx_buf[0] == USB_TEST_ACK && echo_callback != NULL)
        {
            echo_callback();
            vis_rx_len--;
            memmove(vis_rx_buf, vis_rx_buf + 1, vis_rx_len);
            continue;
        }

        msg_id = seasky_pop_frame(vis_rx_buf, &vis_rx_len, payload, &len);
        if (msg_id < 0)
        {
            break;  // 半帧留到下一次 USB 接收继续解析
        }

        if (msg_id == MSG_ID_SYNC_REPLY)
        {
            // 对时不喂视觉控制的看门狗，避免只有对时回包时沿用旧控制指令。
            VisionSyncReceive(payload, len, rx_us);
            continue;
        }

        uint32_t now_ms = HAL_GetTick();
        ExpireControl(now_ms);

        // 综合控制 0x05：flags + yaw + pitch + fire + vx + vy + vz（22B）
        if (msg_id == MSG_ID_FIX_CTRL && len == sizeof(Vision_Fix_Ctrl_s))
        {
            Vision_Fix_Ctrl_s fix;
            memcpy(&fix, payload, sizeof(Vision_Fix_Ctrl_s));
            recv_data.yaw   = fix.yaw;
            recv_data.pitch = fix.pitch;
            recv_data.shoot = fix.fire == 1;
            recv_data.vx    = fix.vx;
            recv_data.vy    = fix.vy;
            recv_data.wz    = fix.vz * 57.295779513f; // 协议 vz(rad/s) -> 底盘转速 wz(°/s)
            recv_data.spin  = (fix.flags & 0x02) ? 1.0f : 0.0f; // bit1 = 小陀螺开关
            recv_data.target_state = (fix.flags & 0x01) ? READY_TO_FIRE : NO_TARGET;
            // 附件的静止帧（未锁敌且无发射请求）不能让摩擦轮自行起转。
            recv_data.shoot_enabled = recv_data.target_state == READY_TO_FIRE || recv_data.shoot;
        }
        // 底盘控制 0x01：flags + vx + vy + vw（13B），vw 同为 rad/s
        else if (msg_id == MSG_ID_CHASSIS_CTRL && len == 13)
        {
            memcpy(&recv_data.vx, &payload[1], 4);
            memcpy(&recv_data.vy, &payload[5], 4);
            memcpy(&recv_data.wz, &payload[9], 4);
            recv_data.wz  *= 57.295779513f; // rad/s -> °/s
            recv_data.spin = (payload[0] & 0x02) ? 1.0f : 0.0f; // bit1 = 小陀螺开关
        }
        // 发射控制 0x03：fire_mode + fire_speed + bullet_type（6B）
        else if (msg_id == MSG_ID_SHOOT_CTRL && len == 6)
        {
            recv_data.shoot         = payload[0] != 0;
            recv_data.shoot_enabled = recv_data.shoot;
        }
        // 云台控制 0x02：flags + yaw + pitch（9B）
        else if (msg_id == MSG_ID_GIMBAL_CTRL && len == 9)
        {
            recv_data.target_state = (payload[0] & 0x01) ? READY_TO_FIRE : NO_TARGET;
            memcpy(&recv_data.yaw,   &payload[1], 4);
            memcpy(&recv_data.pitch, &payload[5], 4);
        }
        // 心跳包 0x0F：空负载，刷新在线状态并置位回包标志（回包在任务上下文发送）
        else if (msg_id == MSG_ID_HEARTBEAT && len == 0)
        {
            heartbeat_ack_pending = 1;
            DaemonReload(vision_daemon_instance);
            continue;
        }
        else
            continue;  // 未知 ID 或长度不符，不更新控制量，也不刷新在线状态

        if (!VisionAnglesValid(recv_data.yaw, recv_data.pitch))
        {
            recv_data.target_state  = NO_TARGET;
            recv_data.shoot         = 0;
            recv_data.shoot_enabled = 0;
        }
        if (!isfinite(recv_data.vx * 19500.0f) || !isfinite(recv_data.vy * 19500.0f) ||
            !isfinite(recv_data.wz))
        {
            recv_data.vx = recv_data.vy = recv_data.wz = recv_data.spin = 0.0f;
        }
        last_control_ms       = now_ms;
        recv_data.has_control = 1;
        DaemonReload(vision_daemon_instance);
    }
}
/**
 * @brief 初始化视觉 VCP 通信
 */
Vision_Recv_s *VisionInit(void)
{
    USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);

    // 为 master process 注册 daemon，用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数
        .owner_id = NULL,
        .reload_count = 100, // 离线超过 1s 超时
        .alarm_silent = 1,   // 视觉掉线暂不触发蜂鸣器报警
        .name = "vision",
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &cycle_data;
}

/**
 * @brief 视觉通信是否在线（VCP daemon 状态）
 */
uint8_t VisionIsOnline(void)
{
    return DaemonIsOnline(vision_daemon_instance);
}

/* ====================== 上行反馈设置函数（电控 -> 上位机） ====================== */

void VisionSetChassisMotors(int16_t *speed, int32_t *pos, int16_t *cur)
{
    for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        send_chassis_motors.motors[i].speed = speed[i];
        send_chassis_motors.motors[i].pos   = pos[i];
        send_chassis_motors.motors[i].cur   = cur[i];
    }
}

void VisionSetGimbalMotors(int16_t *speed, int32_t *pos, int16_t *cur)
{
    for (uint8_t i = 0; i < GIMBAL_MOTOR_COUNT; i++)
    {
        send_gimbal_motors.motors[i].speed = speed[i];
        send_gimbal_motors.motors[i].pos   = pos[i];
        send_gimbal_motors.motors[i].cur   = cur[i];
    }
}

void VisionSetIMU(float yaw, float pitch, float roll, float gx, float gy, float gz)
{
    send_imu.yaw   = yaw;
    send_imu.pitch = pitch;
    send_imu.roll  = roll;
    send_imu.gyro_x = gx;
    send_imu.gyro_y = gy;
    send_imu.gyro_z = gz;
}

void VisionSetGyro(float gx, float gy, float gz)
{
    send_imu.gyro_x = gx;
    send_imu.gyro_y = gy;
    send_imu.gyro_z = gz;
}

void VisionSetSmallYawPitch(float small_yaw, float small_pitch)
{
    send_imu.small_yaw = small_yaw;
    send_imu.small_pitch = small_pitch;
}

void VisionSetChassisIMU(float yaw, float pitch, float roll, float gx, float gy, float gz)
{
    send_imu.chassis_yaw    = yaw;
    send_imu.chassis_pitch  = pitch;
    send_imu.chassis_roll   = roll;
    send_imu.chassis_gyro_x = gx;
    send_imu.chassis_gyro_y = gy;
    send_imu.chassis_gyro_z = gz;
}

/* ====================== 上行反馈发送函数 ====================== */

static VisionTimedGimbal_s timed;

void VisionSetSampleTimes(uint64_t imu, uint64_t big_yaw, uint64_t small_yaw, uint64_t pitch)
{
    timed.imu_us       = imu;
    timed.big_yaw_us   = big_yaw;
    timed.small_yaw_us = small_yaw;
    timed.pitch_us     = pitch;
}

// 每轮保留原来的一个反馈相位。心跳、对时和 0x17 拼入同一次 CDC 提交，避免互相抢占。
static uint16_t AppendFeedback(uint8_t *dst, uint8_t phase)
{
    switch (phase)
    {
    case 0:
        return seasky_send(MSG_ID_BATTERY, (uint8_t *)&send_battery, sizeof(send_battery), dst);
    case 1:
        return seasky_send(MSG_ID_ROBOT_STATUS, (uint8_t *)&send_status, sizeof(send_status), dst);
    case 2:
        return seasky_send(MSG_ID_CHASSIS_FB, (uint8_t *)&send_chassis_motors, sizeof(send_chassis_motors), dst);
    case 3:
        return seasky_send(MSG_ID_GIMBAL_FB, (uint8_t *)&send_gimbal_motors, sizeof(send_gimbal_motors), dst);
    default:
        return seasky_send(MSG_ID_IMU, (uint8_t *)&send_imu, sizeof(send_imu), dst);
    }
}

_Static_assert(sizeof(Vision_Fix_Ctrl_s) == 22, "0x05 payload size");
_Static_assert(sizeof(Vision_Chassis_Motors_s) == 32, "0x10 payload size");
_Static_assert(sizeof(Vision_Gimbal_Motors_s) == 16, "0x11 payload size");
_Static_assert(sizeof(Vision_IMU_Send_s) == 56, "0x12 payload size");
_Static_assert(sizeof(Vision_Battery_Send_s) == 5, "0x13 payload size");
_Static_assert(sizeof(Vision_Status_Send_s) == 4, "0x14 payload size");
_Static_assert(sizeof(VisionTimedGimbal_s) == 96 && offsetof(VisionTimedGimbal_s, pose) == 48 &&
               offsetof(VisionTimedGimbal_s, motors) == 80, "0x17 payload layout");
enum { SYNC_PREFIX_SIZE = 11 + 22 };  // 0x15 和 0x16（含帧头与 CRC）
_Static_assert(VISION_SEND_SIZE >= SYNC_PREFIX_SIZE + 6 + 102 + 62, "USB batch too large");

void Vision_Send_All(void)
{
    // 端点异步持有上一份缓冲区。两个缓冲轮流使用，忙时不覆盖在途数据。
    static uint8_t frames[2][VISION_SEND_SIZE];
    static uint8_t index, phase;
    uint8_t *buf = frames[index] + SYNC_PREFIX_SIZE;
    uint16_t len = 0;
    uint8_t ack = heartbeat_ack_pending;

    VisionSyncStatus(&timed.clock);
    if (timed.clock.state != 0)
    {
        memcpy(timed.pose, &send_imu, sizeof(timed.pose));
        timed.motors = send_gimbal_motors;
        len = seasky_send(MSG_ID_TIMED_GIMBAL, (uint8_t *)&timed, sizeof(timed), buf);
    }
    if (ack)
        len += seasky_send(MSG_ID_HEARTBEAT_ACK, NULL, 0, buf + len);
    len += AppendFeedback(buf + len, phase);

    // 最后组装对时帧，放到预留的包头：上位机先收到启动帧和探测帧，再解析遥测。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc && !cdc->TxState)
    {
        uint8_t prefix[SYNC_PREFIX_SIZE];
        uint16_t sync_len = VisionSyncAppend(prefix);
        buf -= sync_len;
        if (sync_len)
            memcpy(buf, prefix, sync_len);
        if (CDC_Transmit_HS(buf, len + sync_len) == USBD_OK)
        {
            if (sync_len)
                VisionSyncSent();
            if (ack)
                heartbeat_ack_pending = 0;
            index ^= 1u;
            phase = (phase + 1u) % 10u;
        }
    }
    __set_PRIMASK(mask);
}

#endif // VISION_USE_VCP
