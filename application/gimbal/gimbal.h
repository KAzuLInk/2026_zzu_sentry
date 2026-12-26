#ifndef GIMBAL_H
#define GIMBAL_H

#include <stdint.h>

/**
 * @brief 将大 Yaw、Pitch、小 Yaw 的三行状态写入 ESP32 串口缓冲区。
 * @param dst 输出缓冲区，末字段表示电机实例是否存在，不代表电机在线。
 * @param max 缓冲区容量（字节），包含字符串结束符。
 * @return 完整写入的字符数（不含结束符）；参数无效、写入失败或截断时返回 0。
 */
int Gimbal_StatusLines(char *dst, int max);

/* ==================== 初始化与周期控制 ==================== */

/** @brief 初始化三轴电机与 PID，由 RobotInit 调用。 */
void GimbalInit();

/** @brief 执行一次云台状态机，更新 Yaw 和 Pitch 的控制目标。 */
void GimbalTask();

/** @brief 更新底盘绕 Z 轴的角速度（rad/s），供大 Yaw 速度环做前馈补偿。 */
void GimbalSetChassisYawRate(float yaw_rate_rad_s);

/* ==================== 视觉对准与电机反馈 ==================== */

/**
 * @brief 以同一角度容差判断枪口方向和 Pitch 位置是否对准视觉目标。
 * @param tolerance_deg 两轴允许的绝对误差（°）。
 * @return 视觉锁定且两轴均在容差内时返回 1，否则返回 0。
 */
uint8_t GimbalVisionTargetAligned(float tolerance_deg);

/**
 * @brief 读取视觉回传帧 0x11 的电机反馈。下标 0 为大 Yaw，下标 1 为 Pitch。
 * @param[out] speed 角速度（rad/s × 100）。
 * @param[out] pos   电机位置（mrad）。
 * @param[out] cur   电机力矩（mN·m），沿用协议字段名 cur。
 */
void GimbalGetMotorFeedback(int16_t speed[2], int32_t pos[2], int16_t cur[2]);

// 由反馈任务在同一个短临界区内读取电机数据和对应的 CAN 接收时间。
void GimbalTakeFaults(uint16_t *pitch, uint16_t *big, uint8_t *small);
void GimbalGetSampleTimes(uint64_t *big_yaw, uint64_t *small_yaw, uint64_t *pitch);

/** @brief 返回 Pitch 电机位置（rad），对应视觉回传帧 0x12 的 small_pitch。 */
float GimbalGetPitchPosition(void);

/** @brief 返回大 Yaw 相对底盘 +Vx 的单圈角度，范围为 [-180°, 180°)。 */
float GimbalGetYawSingleRoundAngle(void);

/** @brief 返回小 Yaw 相对 SMALL_YAW_ECD_CENTER 的偏角（°），对应 0x12 的 small_yaw。 */
float GimbalGetSmallYawPosition(void);
float GimbalGetImuYawDegrees(void);

#endif  // GIMBAL_H
