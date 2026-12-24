# 发射机构

从 [ShootTask](shoot.c) 看一轮控制：读取指令 → 选择状态 → 执行输出。电机注册、PID 初值、Ozone 参数和 ESP32 状态行集中在 [shoot_motor.c](shoot_motor.c)，参数单位见 [shoot_motor.h](shoot_motor.h)。

## 状态和优先级

机器人任务先执行 `RobotCMDTask`，再执行 `ShootTask`。发射任务订阅 `shoot_cmd`，不直接读拨轮或视觉帧。以下按优先级从高到低排列：

| 主状态 | 进入条件与动作 |
| --- | --- |
| `SHOOT_DISABLED` | DBUS 本周期无新消息、整车失能或发射指令不是 `SHOOT_ON`。三台电机失能并清零，丢弃单发和反转状态。 |
| `SHOOT_WHEELS_ONLY` | 任一调试开关为 0。拨盘失能，清掉待执行的单发，只允许未禁用的摩擦轮响应指令。 |
| `SHOOT_REVERSING` | 拨盘正向扭矩严格超过阈值。反转期间保持原摩擦轮输出，单发计时不暂停。超过反转时长的这一拍仍反转，下一拍重新检查扭矩。 |
| `SHOOT_NORMAL` | 按指令更新双轮和拨盘。正常关轮给零速，已使能的轮保持闭环刹车。 |

DBUS 切档先清旧状态，再处理本周期新指令。视觉对时期间和正式视觉等待新指令时，指令任务会关闭发射。SBUS 沿用原有消息读取方式，不套用 DBUS 档位判断。

拨盘子状态为 `LOADER_IDLE`、`LOADER_SINGLE`、`LOADER_BURST`。双轮同时开启后按时间等待起转，未使用转速反馈判定就绪。单发请求最多缓存一发，后续 `LOAD_STOP` 不撤销已登记的单发；到期停一拍后才处理下一发。连发覆盖单发，正常运行时关轮会清除待发请求。

## Ozone 调试

在 Watch 中添加 `g_shoot` 和 `g_shoot_run`。前者包含开关、参数和电机实例，后者用于观察状态、待发标志和计时起点。开关和参数在任务下一次执行相应逻辑时读取，复位恢复源码初值。

| `g_shoot` 成员 | 用途 |
| --- | --- |
| `left_enable`、`right_enable`、`loader_enable` | 左轮、右轮、拨盘许可。默认均为 1，写 0 禁用。恢复许可后仍受当前指令控制。 |
| `friction_speed`、`friction_spinup_ms` | 双轮速度参考（°/s）、起转等待时间（ms） |
| `loader_fire_speed`、`single_shot_ms` | 拨盘正转参考（rad/s）、单发时间（ms） |
| `jam_torque`、`reverse_speed`、`reverse_ms` | 卡弹扭矩（N·m）、反转参考（rad/s）、反转时间（ms） |

原来的 `loader_fire_speed`、`single_shot_ms`、`friction_spinup_ms` 现在都加前缀 `g_shoot.`。原电机指针 `friction_l`、`friction_r`、`loader` 分别改为 `g_shoot.left`、`g_shoot.right`、`g_shoot.loader`。

两台 M3508 共用 `InitFrictionWheel` 中的 PID 初值。运行时分别展开 `g_shoot.left->motor_controller` 和 `g_shoot.right->motor_controller`，修改 `speed_PID` 或 `current_PID` 的增益。电机任务直接使用实例中的参数。不要改写电机指针。达妙拨盘沿用驱动的 MIT 速度模式。

## 硬件与反馈

- CAN2：左轮 M3508 ID 2 正向（`MOTOR_DIRECTION_NORMAL`），右轮 M3508 ID 1 反向（`MOTOR_DIRECTION_REVERSE`）；达妙拨盘发送 ID 0x01、接收 ID 0x11。
- 弹舱盖保留 TIM1 通道 1 初始化，当前任务没有控制舵机开合。
- ESP32 状态串口调用 `Shoot_StatusLines` 写入 `$M,3,LOADER,转速,扭矩×10,转子温度,在线标志`，转速单位为 rpm。发射任务不发布 `shoot_feed`。
