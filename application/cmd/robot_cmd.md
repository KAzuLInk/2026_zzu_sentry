# 哨兵整车模式（DBUS）

左上整车失能，左中为 Pitch 积分遥控档，左下由右拨杆选择整车模式。

| 左拨杆 | 右拨杆 | g_cmd.mode | 控制来源 |
| --- | --- | --- | --- |
| 上 | 任意 | 0 · SENTRY_DISABLED | 底盘零力，三轴、摩擦轮、拨盘失能 |
| 中 | 上、中、下 | 4 · SENTRY_GIMBAL_TEST | 右横杆控制大小 Yaw 跟随，右纵杆控制 Pitch 角速度；左摇杆控制底盘，拨轮控制摩擦轮和拨盘 |
| 下 | 上 | 3 · SENTRY_VISION_DEBUG | 视觉标定：大 Yaw 保持进档方向，小 Yaw 和 Pitch 手动，视觉仅收发和观察 |
| 下 | 中 | 2 · SENTRY_VISION | 视觉控制，摇杆和拨轮不能接管，丢锁也不回退手动 |
| 下 | 下 | 1 · SENTRY_MANUAL | 摇杆控制底盘和云台，拨轮沿用手动逻辑 |

上电尚未收到有效拨杆、遥控器被判离线、档位无效或仅采集数据时均失能。失能后 Pitch 没有主动保持力矩。恢复时先跟随当前位置，随后按所选模式控制。

进入任一视觉档（含两档互切）先[对时](../../docs/视觉对时与采样时间.md)。每轮 5 秒，期间三轴保持、底盘零力、发射停用。通过响两声，正式视觉继续等新控制帧；失败急响三声并重试。切到遥控、左中积分档或失能会退出对时。

左中积分档从 Pitch 实测位置接管。纵杆方向与遥控档一致，偏转越大速度越快，回中保持最后的目标角。积分目标限制在 −0.780～+0.022 rad，超过 20 ms 的任务间隔不补积分。左中时切换右拨杆不会重新接管。进入此档即读取当前左摇杆和拨轮位置。

标定档用大 Yaw 的 IMU 累计角保持进档方向。右摇杆横向只调小 Yaw，回中保持，目标限制在 850～3250。右摇杆纵向仍控制 Pitch，底盘和拨轮仍按手动档操作。

遥控档和标定档的 DBUS 纵杆值 −660、0、+660 分别对应 Pitch 电机目标 −0.780、−0.379、+0.022 rad。正式视觉仍按原方向换算，回传角度也保持原符号。

## 数据流

RobotCMDTask 每周期读取反馈、解码拨杆、发布控制指令并回传 USB 数据。GimbalTask 和 ShootTask 使用同一周期的模式。双板底盘通过 CAN 接收底盘指令，协议不变。

切入正式视觉档时丢弃原有视觉缓存，心跳不算控制帧。退出视觉后重新锁存当前枪口方向。遥控档与视觉调试档都不执行视觉下发的移动、自旋、云台和发射指令。

## Ozone

- g_pitch_test：speed_rad_s 是左中档 Pitch 满杆角速度（默认 0.30 rad/s），deadband 是回中死区（默认 20）。速度不在 (0, 1] 或死区达到 660 时暂停积分。观察 g_pitch_ramp.ref_rad 和 pitch_debug_out 可对比目标与实际位置。
- g_pitch_ramp：speed_rad_s 是 Pitch 开机、重连、切档和重新锁定时的就位速度，默认 0.30 rad/s，允许 (0, 1]。target_rad 为最终目标，ref_rad 为当前指令，active 表示斜坡或保持。就位结束后正常跟踪。
- g_vision_sync：state 为 0 空闲、1 对时中、2 已通过。g_cmd.sync_wait 为 1 时禁止手动标定和正式视觉控制。
- g_cmd.mode：当前整车模式；g_cmd.state：停止或就绪。
- g_vision_debug：右上档有效。active 为调试档标志，locked 为视觉锁定标志。yaw_deg、pitch_deg 是视觉原始目标，big_yaw_deg、small_yaw_deg、pitch_rad 是三轴反馈。离开调试档后数值保留，active 清零。
- g_vision_debug.big_yaw_ref_deg：标定保持角（°），big_yaw_held 为 1 时有效。small_yaw_ref_ecd：小 Yaw 目标编码值，small_yaw_ready 为 1 时有效。
- rc_data[0].rc：拨杆、摇杆和拨轮的实时输入。DBUS 上、中、下分别编码为 1、3、2。
