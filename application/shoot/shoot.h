#ifndef SHOOT_H
#define SHOOT_H

// 注册发射电机、弹舱舵机和 shoot_cmd 订阅。
void ShootInit(void);

// 由 RobotTask 在指令发布后调用一次。
void ShootTask(void);

#include <stdint.h>
uint16_t ShootTakeFaults(void);
void ShootGetSampleTimes(uint64_t *loader, uint64_t *right, uint64_t *left);
#endif
