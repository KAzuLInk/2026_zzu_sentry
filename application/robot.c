#include "robot.h"
#include "robot_def.h"
#include "robot_task.h"

#include "main.h"
#include "bsp_init.h"
#include "SEGGER_RTT.h"

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "robot_cmd.h"
#include "gimbal.h"
#include "shoot.h"
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis.h"
#endif

#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "check if you have configured the parameters in robot_def.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif // !ROBOT_DEF_PARAM_WARNING

static void InitApplications(void)
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCMDInit();
    GimbalInit();
    ShootInit();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    ChassisInit();
#endif
}

void RobotInit(void)
{
    // 初始化期间关闭中断，不能依赖中断驱动的延时。
    __disable_irq();

    BSPInit();
    InitApplications();
    OSTaskInit();

    __enable_irq();
}

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
// 保留原有阶段编号，便于和历史记录对照。
typedef enum
{
    ROBOT_STAGE_IDLE   = 0,
    ROBOT_STAGE_CMD    = 1,
    ROBOT_STAGE_GIMBAL = 2,
    ROBOT_STAGE_SHOOT  = 3,
} RobotStage_e;

// 运行统计只用于观察。所有最大值从启动起累计，单位为毫秒。
volatile struct
{
    RobotStage_e stage;          // 当前执行阶段
    uint32_t     gap_max_ms;     // 相邻两轮开始时刻的最大间隔
    uint32_t     cmd_max_ms;     // 指令任务最大耗时
    uint32_t     gimbal_max_ms;  // 云台任务最大耗时
    uint32_t     shoot_max_ms;   // 发射任务最大耗时
} g_robot_diag;

static void RecordMax(volatile uint32_t *maximum, uint32_t value)
{
    if (value > *maximum)
    {
        *maximum = value;
    }
}

static uint32_t BeginRobotCycle(void)
{
    static uint32_t previous_ms;
    uint32_t now_ms = HAL_GetTick();

    if (previous_ms != 0)
    {
        RecordMax(&g_robot_diag.gap_max_ms, now_ms - previous_ms);
    }
    previous_ms = now_ms;

    return now_ms;
}

static void RunStage(RobotStage_e stage, void (*run)(void), uint32_t start_ms, volatile uint32_t *max_ms)
{
    g_robot_diag.stage = stage;
    run();
    RecordMax(max_ms, HAL_GetTick() - start_ms);
}

static void ReportRobotTiming(void)
{
    static uint32_t last_log_ms;

    if (HAL_GetTick() - last_log_ms < 1000U)
    {
        return;
    }

    SEGGER_RTT_printf(0, "ROBOTTIME,ms:%u,gap:%u,cmd:%u,gimbal:%u,shoot:%u\n",
                      HAL_GetTick(), g_robot_diag.gap_max_ms, g_robot_diag.cmd_max_ms,
                      g_robot_diag.gimbal_max_ms, g_robot_diag.shoot_max_ms);
    last_log_ms = HAL_GetTick();
}
#endif

void RobotTask(void)
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    uint32_t start_ms = BeginRobotCycle();

    RunStage(ROBOT_STAGE_CMD,    RobotCMDTask, start_ms,      &g_robot_diag.cmd_max_ms);
    RunStage(ROBOT_STAGE_GIMBAL, GimbalTask,   HAL_GetTick(), &g_robot_diag.gimbal_max_ms);
    RunStage(ROBOT_STAGE_SHOOT,  ShootTask,    HAL_GetTick(), &g_robot_diag.shoot_max_ms);

    g_robot_diag.stage = ROBOT_STAGE_IDLE;
    ReportRobotTiming();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    ChassisTask();
#endif
}
