/**
 * @file robot_def.h
 * @brief 应用层共用的板型配置、参数、状态枚举和消息类型。
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 */

#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* ==================== 板型与通信接口 ==================== */

// 板型三选一。修改后需要重新编译。
// #define ONE_BOARD      // 单板
// #define CHASSIS_BOARD  // 底盘板
#define GIMBAL_BOARD      // 云台板

#define VISION_USE_VCP      // USB 虚拟串口
// #define VISION_USE_UART  // 硬件串口

/* ==================== 应用参数 ==================== */

// 大云台参考位置与俯仰范围
#define YAW_CHASSIS_ALIGN_POSITION_RAD (-0.818439245)  // 大偏航轴对准底盘前方时的实测位置（rad）

#define PITCH_HORIZON_ECD 3412  // 俯仰轴水平时的编码器读数
#define PITCH_MAX_ANGLE   30    // 俯仰角上限（°）
#define PITCH_MIN_ANGLE   -30   // 俯仰角下限（°）

// 小云台偏航轴（GM6020）。机械限位为左 714、右 3362，软件限位向内留有余量。
#define SMALL_YAW_ECD_CENTER 2016  // 中位编码器读数（0°）
#define SMALL_YAW_ECD_MIN    850   // 左侧软件限位
#define SMALL_YAW_ECD_MAX    3250  // 右侧软件限位

// 拨盘参数
#define ONE_BULLET_DELTA_ANGLE 36     // 拨盘单次转角（°）
#define REDUCTION_RATIO_LOADER 49.0f  // 拨盘电机减速比
#define NUM_PER_CIRCLE         10     // 拨盘每圈的装载量

// 底盘几何尺寸。偏移量以底盘几何中心为原点，单位均为 mm。
#define WHEEL_BASE             350  // 纵向轴距
#define TRACK_WIDTH            300  // 横向轮距
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心的纵向偏移
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心的横向偏移
#define RADIUS_WHEEL           60   // 车轮半径

// 底盘传动与角速度换算
#define REDUCTION_RATIO_WHEEL 19.0f  // 车轮电机减速比
#define REAL_WZ_RAT           1000   // 底盘角速度反馈的缩放系数

// 陀螺仪与云台的轴向关系。1 表示同向，-1 表示反向。
#define GYRO2GIMBAL_DIR_YAW   1   // 偏航轴
#define GYRO2GIMBAL_DIR_PITCH -1  // 俯仰轴
#define GYRO2GIMBAL_DIR_ROLL  -1  // 横滚轴

#define HUBS_NUMBER 4  // 车轮数量，同时决定下方各轮数据数组的长度

// 双板间传输 Z 轴角速度的 CAN 标识符
#define CAN_ID_CHASSIS_GYRO_Z 0x313U  // 底盘板
#define CAN_ID_GIMBAL_GYRO_Z  0x314U  // 云台板预留

// 禁止同时选择多个板型。
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

// 以下消息按 1 字节对齐。枚举顺序和字段顺序属于通信约定。
#pragma pack(1)

/* ==================== 运行状态与模式 ==================== */

// 整机状态
typedef enum
{
    ROBOT_STOP = 0,  // 停止
    ROBOT_READY,     // 就绪
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,  // 离线
    APP_ONLINE,       // 在线
    APP_ERROR,        // 异常
} App_Status_e;

// 底盘模式
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,     // 零力
    CHASSIS_ROTATE,             // 旋转
    CHASSIS_NO_FOLLOW,          // 自由平移，不跟随云台
    CHASSIS_FOLLOW_GIMBAL_YAW,  // 跟随云台偏航角
} chassis_mode_e;

// 云台模式
typedef enum
{
    GIMBAL_ZERO_FORCE = 0,  // 零力
    GIMBAL_FREE_MODE,       // 自由模式
    GIMBAL_GYRO_MODE,       // 陀螺仪反馈模式
    GIMBAL_DEBUG_MODE,      // 调试模式
    GIMBAL_NAV_MODE         // 导航模式
} gimbal_mode_e;

// 发射开关
typedef enum
{
    SHOOT_OFF = 0,  // 关闭
    SHOOT_ON,       // 开启
} shoot_mode_e;

// 摩擦轮开关
typedef enum
{
    FRICTION_OFF = 0,  // 关闭
    FRICTION_ON,       // 开启
} friction_mode_e;

// 弹舱盖状态
typedef enum
{
    LID_OPEN = 0,  // 打开
    LID_CLOSE,     // 关闭
} lid_mode_e;

// 拨盘模式
typedef enum
{
    LOAD_STOP = 0,   // 停止
    LOAD_REVERSE,    // 反转
    LOAD_1_BULLET,   // 单发
    LOAD_3_BULLET,   // 三发
    LOAD_BURSTFIRE,  // 连发
} loader_mode_e;

/* ==================== 功率分配与控制指令 ==================== */

// 底盘功率分配结果
typedef struct
{
    float chassis_power_mx;                 // 分配的总功率
    float motor_current_up[HUBS_NUMBER];    // 各轮电机电流上限
    float motor_current_down[HUBS_NUMBER];  // 各轮电机电流下限
} Chassis_Power_Data_s;

// 底盘指令
typedef struct
{
    float          vx;                   // 纵向速度
    float          vy;                   // 横向速度
    float          wz;                   // 旋转速度
    float          offset_angle;         // 相对归中位置的偏角（°）
    chassis_mode_e chassis_mode;         // 底盘模式
    uint16_t       chassis_power_limit;  // 底盘功率上限（W）

    // 界面显示字段
    int      friction_mode;  // 摩擦轮状态
    int      bullet_speed;   // 弹速档位
    uint16_t cap_power;      // 电容功率
} Chassis_Ctrl_Cmd_s;

// 云台指令
typedef struct
{
    float         yaw;                // 偏航角
    float         pitch;              // 俯仰角
    float         pitch_v;            // 俯仰速度
    float         chassis_rotate_wz;  // 底盘旋转速度
    gimbal_mode_e gimbal_mode;        // 云台模式
} Gimbal_Ctrl_Cmd_s;

// 发射指令
typedef struct
{
    shoot_mode_e    shoot_mode;     // 发射开关
    uint8_t         fair_flag;      // 发射标志
    loader_mode_e   load_mode;      // 拨盘模式
    lid_mode_e      lid_mode;       // 弹舱盖状态
    friction_mode_e friction_mode;  // 摩擦轮开关
    Bullet_Speed_e  bullet_speed;   // 弹速档位
    uint8_t         rest_heat;      // 剩余热量
    float           shoot_rate;     // 连发频率（发/秒）
} Shoot_Ctrl_Cmd_s;

/* ==================== 应用反馈 ==================== */

// 底盘反馈。双板配置在结构体开头附带 IMU 数据，单板配置不含这些字段。
typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)
    // 姿态角（°）与角速度（rad/s）
    float chassis_yaw;     // 偏航角
    float chassis_pitch;   // 俯仰角
    float chassis_roll;    // 横滚角
    float chassis_gyro_x;  // X 轴角速度
    float chassis_gyro_y;  // Y 轴角速度
    float chassis_gyro_z;  // Z 轴角速度
#endif

    float real_wz;    // 底盘旋转速度反馈
    float rest_heat;  // 剩余热量比例

    // 各数组使用相同的车轮顺序。
    float   motor_speed[HUBS_NUMBER];     // 电机转速（转/分）
    float   motor_current[HUBS_NUMBER];   // 电机电流
    int32_t motor_position[HUBS_NUMBER];  // 编码器累计位置（脉冲数）

    uint8_t  chassis_level;        // 机器人等级
    uint16_t chassis_power_limit;  // 底盘功率上限（W）
    uint16_t chassis_power;        // 底盘功率
    uint16_t chassis_cap_current;  // 电容电流

    Bullet_Speed_e bullet_speed;  // 弹速限制
    Enemy_Color_e  enemy_color;   // 对方颜色，取值见 master_process.h 中的 Enemy_Color_e
} Chassis_Upload_Data_s;

// 裁判系统反馈
typedef struct
{
    uint16_t life;            // 当前生命值
    uint8_t  color;           // 己方颜色
    uint16_t allowance_17mm;  // 17 mm 弹丸剩余允许发射量
    uint8_t  game_progress;   // 比赛阶段
} Referee_Upload_Data_s;

// 云台反馈
typedef struct
{
    attitude_t gimbal_imu_data;               // 云台 IMU 数据
    float      yaw_motor_single_round_angle;  // 偏航电机单圈角度
} Gimbal_Upload_Data_s;

// 发射反馈
typedef struct
{
    shoot_mode_e    shoot_mode;     // 发射开关
    uint8_t         fair_flag;      // 发射标志
    loader_mode_e   load_mode;      // 拨盘模式
    lid_mode_e      lid_mode;       // 弹舱盖状态
    friction_mode_e friction_mode;  // 摩擦轮开关
    Bullet_Speed_e  bullet_speed;   // 弹速档位
    uint8_t         rest_heat;      // 剩余热量
    float           shoot_rate;     // 连发频率（发/秒）
} Shoot_Upload_Data_s;

#pragma pack()  // 恢复默认字节对齐。

/* ==================== 数据表示 ==================== */

// 两个成员共用同一块存储空间，半字顺序由平台字节序决定。
typedef union float_uint16
{
    float    f[1];  // 单精度浮点数
    uint16_t u[2];  // 两个 16 位无符号整数
} float_uint16_t;

#endif  // ROBOT_DEF_H
