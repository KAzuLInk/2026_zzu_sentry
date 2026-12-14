#include "bsp_init.h"
#include "robot.h"
#include "robot_def.h"
#include "robot_task.h"
#include "SEGGER_RTT.h"

volatile uint32_t robot_diag_stage;
volatile uint32_t robot_diag_cmd_max_ms;
volatile uint32_t robot_diag_gimbal_max_ms;
volatile uint32_t robot_diag_shoot_max_ms;
volatile uint32_t robot_diag_gap_max_ms;

// 编译warning,提醒开发者修改机器人参数
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "check if you have configured the parameters in robot_def.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif // !ROBOT_DEF_PARAM_WARNING

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis.h"
#include "chassis_power_control.h"
#endif

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "gimbal.h"
#include "shoot.h"
#include "robot_cmd.h"
#endif


void RobotInit()
{  
    // 关闭中断,防止在初始化过程中发生中断
    // 请不要在初始化过程中使用中断和延时函数！
    // 若必须,则只允许使用DWT_Delay()
    __disable_irq();
    
    BSPInit();

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCMDInit();
    GimbalInit();
    ShootInit();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    ChassisInit();
    // chassis_power_control_init(); // 初始化功率控制
    
    //balance_init();
#endif

    OSTaskInit(); // 创建基础任务

    // 初始化完成,开启中断
    __enable_irq();
}

void RobotTask()
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    static uint32_t previous, log_tick;
    uint32_t now = HAL_GetTick();
    uint32_t gap = now-previous;
    if (previous && gap > robot_diag_gap_max_ms) robot_diag_gap_max_ms=gap;
    previous=now;
    robot_diag_stage=1;
    RobotCMDTask();
    uint32_t elapsed=HAL_GetTick()-now;
    if(elapsed > robot_diag_cmd_max_ms) robot_diag_cmd_max_ms=elapsed;
    now=HAL_GetTick(); robot_diag_stage=2;
    GimbalTask();
    elapsed=HAL_GetTick()-now;
    if(elapsed > robot_diag_gimbal_max_ms) robot_diag_gimbal_max_ms=elapsed;
    now=HAL_GetTick(); robot_diag_stage=3;
    ShootTask();
    elapsed=HAL_GetTick()-now;
    if(elapsed > robot_diag_shoot_max_ms) robot_diag_shoot_max_ms=elapsed;
    robot_diag_stage=0;
    if(HAL_GetTick()-log_tick >= 1000)
    {
        SEGGER_RTT_printf(0,"ROBOTTIME,ms:%u,gap:%u,cmd:%u,gimbal:%u,shoot:%u\n",
            HAL_GetTick(),robot_diag_gap_max_ms,robot_diag_cmd_max_ms,
            robot_diag_gimbal_max_ms,robot_diag_shoot_max_ms);
        log_tick=HAL_GetTick();
    }
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    ChassisTask();
    // chassis_power_control(); // 功率控制任务,在底盘任务后调用
#endif

}
