# 算法文件索引

<p align='right'>neozng1@hnu.edu.cn</p>

| 内容 | 接口 | 实现 |
| --- | --- | --- |
| 数值、向量和矩阵 | [user_lib.h](user_lib.h) | [user_lib.c](user_lib.c) |
| CRC-8 校验 | [crc8.h](crc8.h) | [crc8.c](crc8.c) |
| CRC-16 和 Modbus 校验 | [crc16.h](crc16.h) | [crc16.c](crc16.c) |
| 卡尔曼滤波 | [kalman_filter.h](kalman_filter.h) | [kalman_filter.c](kalman_filter.c) |
| 四元数扩展卡尔曼滤波 | [QuaternionEKF.h](QuaternionEKF.h) | [QuaternionEKF.c](QuaternionEKF.c) |
| 控制器 | [controller.h](controller.h) | [controller.c](controller.c) |

常用的换算系数见 [general_def.h](../general_def.h)。更多公共工具见[通用模块导航](../module.md)。

## 原文档待办

- 麦轮和全向轮的速度解算。
- 通用滤波器，包括指数平均、滑动平均和低通滤波等。

如需修改已有算法或增加功能，请先与组长讨论。
