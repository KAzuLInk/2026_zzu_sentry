#ifndef __CRC8_H
#define __CRC8_H

#include "main.h"

#define CRC_START_8 0x00  // CRC-8 初值

// 计算 num_bytes 个字节的 CRC-8。输入为空指针或长度为零时返回初值。
uint8_t crc_8(const uint8_t *input_str, uint16_t num_bytes);

// 在已有校验值 crc 的基础上追加一个字节 val，返回更新后的校验值。
uint8_t update_crc_8(uint8_t crc, uint8_t val);

#endif
