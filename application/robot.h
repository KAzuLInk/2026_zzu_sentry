#ifndef ROBOT_H
#define ROBOT_H

// 应用层公共入口。板级配置由 robot_def.h 统一声明。

/** @brief 初始化应用层，在 RTOS 启动前调用一次。 */
void RobotInit(void);

/** @brief 周期执行当前配置下的应用任务。 */
void RobotTask(void);

#endif
