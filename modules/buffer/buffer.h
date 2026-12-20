#ifndef BUFFER_H
#define BUFFER_H

#include "stdint.h"
#include "string.h"

// 环形缓冲区，读写位置分别推进。
typedef struct
{
    float   quene[256];  // 按写入顺序保存的样本
    uint8_t id, od;      // id 为写入位置，od 为读取位置
} buf_t;

// 创建缓冲区，未写入的样本初始值为 0。
buf_t *BUFRegister();

// 写入样本 n 并返回历史样本。time 表示延迟的样本数，单位为次。
float BUFUpdata(buf_t *_buf, float n, uint8_t time);

#endif
