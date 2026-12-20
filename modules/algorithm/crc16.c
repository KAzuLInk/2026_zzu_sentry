#include "crc16.h"

// CRC-16 和 Modbus 共用一张查找表。
static uint8_t  crc_tab16_init = 0;  // 整张表生成后置 1
static uint16_t crc_tab16[256];      // 每个字节值对应一个表项

uint16_t crc_16(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t       crc;
    const uint8_t *ptr;
    uint16_t       a;

    if (!crc_tab16_init)
        init_crc16_tab();

    crc = CRC_START_16;
    ptr = input_str;

    if (ptr != NULL)
        for (a = 0; a < num_bytes; a++)
        {
            crc = (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)*ptr++) & 0x00FF];
        }

    return crc;
}

uint16_t crc_modbus(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t       crc;
    const uint8_t *ptr;
    uint16_t       a;

    if (!crc_tab16_init)
        init_crc16_tab();

    crc = CRC_START_MODBUS;
    ptr = input_str;

    if (ptr != NULL)
        for (a = 0; a < num_bytes; a++)
        {
            crc = (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)*ptr++) & 0x00FF];
        }

    return crc;
}

uint16_t update_crc_16(uint16_t crc, uint8_t c)
{
    if (!crc_tab16_init)
        init_crc16_tab();

    return (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)c) & 0x00FF];
}

void init_crc16_tab(void)
{
    uint16_t i;
    uint16_t j;
    uint16_t crc;
    uint16_t c;

    for (i = 0; i < 256; i++)
    {
        crc = 0;
        c   = i;

        // 每个表项由一个字节的 8 次逐位运算得到。
        for (j = 0; j < 8; j++)
        {
            if ((crc ^ c) & 0x0001)
                crc = (crc >> 1) ^ CRC_POLY_16;
            else
                crc = crc >> 1;

            c = c >> 1;
        }

        crc_tab16[i] = crc;
    }

    crc_tab16_init = 1;
}
