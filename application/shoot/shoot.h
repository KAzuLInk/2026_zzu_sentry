#ifndef SHOOT_H
#define SHOOT_H

// 注册发射电机、弹舱舵机和 shoot_cmd 订阅。
void ShootInit(void);

// 由 RobotTask 在指令发布后调用一次。
void ShootTask(void);

// 写入 ESP32 拨盘状态行，返回值遵循 snprintf 的长度约定。
int Shoot_StatusLines(char *dst, int max);

#endif  // SHOOT_H
