#ifndef VISION_SYNC_H
#define VISION_SYNC_H

#include <stdint.h>

#pragma pack(push, 1)
typedef struct
{
    uint32_t session;
    uint8_t  mode;
    uint8_t  state;
    uint16_t bound_us;
    int64_t  offset_us;
} VisionClock_s;
#pragma pack(pop)

void VisionSyncStatus(VisionClock_s *clock);

// 协议以云台板单调微秒为基准，MiniPC 通过偏移量换算，不修改任一端系统时钟。
void VisionSyncInit(void);
void VisionSyncUpdate(uint8_t mode);
uint8_t VisionSyncWaiting(void);

// USB 接收中断只投递对应请求的回包。发送由机器人任务统一组帧和提交。
void VisionSyncReceive(const uint8_t *payload, uint16_t size, uint64_t t4_us);
uint16_t VisionSyncAppend(uint8_t *dst);
void VisionSyncSent(void);

#endif
