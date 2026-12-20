#ifndef __CRC16_H
#define __CRC16_H

#include "main.h"

#define CRC_START_16     0xFFFF  // CRC-16 初值
#define CRC_START_MODBUS 0xFFFF  // Modbus CRC 初值
#define CRC_POLY_16      0xA001  // 两种计算共用的反向多项式

// 整段校验。num_bytes 的单位为字节，输入为空指针或长度为零时返回各自的初值。
uint16_t crc_16(const uint8_t *input_str, uint16_t num_bytes);
uint16_t crc_modbus(const uint8_t *input_str, uint16_t num_bytes);

// 在已有校验值 crc 的基础上追加一个字节 c，返回更新后的校验值。
uint16_t update_crc_16(uint16_t crc, uint8_t c);

// 提前生成查找表。若未主动调用，首次计算时会自动生成。
void init_crc16_tab(void);

#endif
