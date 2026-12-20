# 通用模块导航

查接口先读头文件，核对具体行为再看同名的源文件。下表列出常用的公共工具。

| 查找内容 | 接口 | 实现或说明 |
| --- | --- | --- |
| 数值常量和单位换算 | [general_def.h](general_def.h) | 直接在头文件中定义 |
| 数值、向量和矩阵 | [user_lib.h](algorithm/user_lib.h) | [user_lib.c](algorithm/user_lib.c) |
| CRC 校验和其他算法 | [算法目录](algorithm/algorithm.md) | 按用途查找对应文件 |
| 环形缓冲区 | [buffer.h](buffer/buffer.h) | [buffer.c](buffer/buffer.c) |
| 消息发布与订阅 | [message_center.h](message_center/message_center.h) | [message_center.c](message_center/message_center.c) |
