#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

#include "remote_control.h"

// DBUS 整车状态。每周期由指令任务统一判定，云台和发射任务只读本周期结果。
typedef enum
{
    SENTRY_DISABLED = 0,  // 左上、离线或拨杆无效
    SENTRY_MANUAL,        // 左下右下：遥控
    SENTRY_VISION,        // 左下右中：视觉独占
    SENTRY_VISION_DEBUG,  // 左下右上：视觉标定，大 Yaw 保持，小 Yaw 和 Pitch 手动
    SENTRY_GIMBAL_TEST,   // 左中：Pitch 积分控制，Yaw、底盘和发射沿用遥控档
} SentryMode_e;

#ifdef DBUS
SentryMode_e RobotCMDMode(void);
uint8_t RobotCMDHoldGimbal(void);  // 对时中或尚无新的正式视觉指令
#endif

// 由 RobotInit 调用，初始化输入、消息订阅和底盘通信。
void RobotCMDInit(void);

// 由 RobotTask 周期调用，每次完成一轮反馈读取、指令生成和发布。
void RobotCMDTask(void);

#endif  // ROBOT_CMD_H
