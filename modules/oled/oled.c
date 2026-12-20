#include "oled.h"
#include "oledfont.h"
#include "main.h"
#include <stdio.h>
#include <stdarg.h>

extern I2C_HandleTypeDef hi2c2;

// 先按列索引，再按页索引。每个字节保存同一列中连续的 8 个像素。
static uint8_t OLED_GRAM[128][8];

// 首字节区分命令和显示数据，第二个字节是要发送的内容。
void oled_write_byte(uint8_t dat, uint8_t cmd)
{
    static uint8_t cmd_data[2];

    if (cmd == OLED_CMD)
    {
        cmd_data[0] = 0x00;
    }
    else
    {
        cmd_data[0] = 0x40;
    }

    cmd_data[1] = dat;
    HAL_I2C_Master_Transmit(&hi2c2, OLED_I2C_ADDRESS, cmd_data, 2, 10);
}

void OLED_init(void)
{
    oled_write_byte(0xAE, OLED_CMD);  // 关闭显示
    oled_write_byte(0x20, OLED_CMD);  // 选择寻址方式
    oled_write_byte(0x10, OLED_CMD);  // 寻址参数
    oled_write_byte(0xb0, OLED_CMD);  // 起始页
    oled_write_byte(0xc8, OLED_CMD);  // 扫描方向
    oled_write_byte(0x00, OLED_CMD);                       // 列地址低位
    oled_write_byte(0x10, OLED_CMD);                       // 列地址高位
    oled_write_byte(0x40, OLED_CMD);  // 显示起始行

    oled_write_byte(0x81, OLED_CMD);  // 设置对比度
    oled_write_byte(0xff, OLED_CMD);  // 对比度值
    oled_write_byte(0xa1, OLED_CMD);  // 列映射方向
    oled_write_byte(0xa6, OLED_CMD);  // 正常显示
    oled_write_byte(0xa8, OLED_CMD);  // 设置复用比
    oled_write_byte(0x3F, OLED_CMD);  // 复用比参数
    oled_write_byte(0xa4, OLED_CMD);  // 按显存内容显示
    oled_write_byte(0xd3, OLED_CMD);  // 设置显示偏移
    oled_write_byte(0x00, OLED_CMD);  // 偏移量为零

    oled_write_byte(0xd5, OLED_CMD);  // 设置显示时钟
    oled_write_byte(0xf0, OLED_CMD);  // 时钟参数
    oled_write_byte(0xd9, OLED_CMD);  // 设置预充电周期
    oled_write_byte(0x22, OLED_CMD);  // 预充电参数
    oled_write_byte(0xda, OLED_CMD);  // 配置 COM 引脚
    oled_write_byte(0x12, OLED_CMD);  // 引脚配置参数
    oled_write_byte(0xdb, OLED_CMD);  // 设置 VCOMH
    oled_write_byte(0x20, OLED_CMD);  // VCOMH 参数

    oled_write_byte(0x8d, OLED_CMD);  // 配置电荷泵
    oled_write_byte(0x14, OLED_CMD);  // 开启电荷泵
    oled_write_byte(0xaf, OLED_CMD);  // 开启显示
}

void OLED_display_on(void)
{
    oled_write_byte(0x8d, OLED_CMD);
    oled_write_byte(0x14, OLED_CMD);
    oled_write_byte(0xaf, OLED_CMD);
}

void OLED_display_off(void)
{
    oled_write_byte(0x8d, OLED_CMD);
    oled_write_byte(0x10, OLED_CMD);
    oled_write_byte(0xae, OLED_CMD);
}

// 按页处理整块缓冲区，显示内容在刷新时更新。
void OLED_operate_gram(pen_typedef pen)
{
    uint8_t i, n;

    for (i = 0; i < 8; i++)
    {
        for (n = 0; n < 128; n++)
        {
            if (pen == PEN_WRITE)
            {
                OLED_GRAM[n][i] = 0xff;
            }
            else if (pen == PEN_CLEAR)
            {
                OLED_GRAM[n][i] = 0x00;
            }
            else
            {
                OLED_GRAM[n][i] = 0xff - OLED_GRAM[n][i];
            }
        }
    }
}

void OLED_set_pos(uint8_t x, uint8_t y)
{
    oled_write_byte((0xb0 + y), OLED_CMD);                 // 页地址
    oled_write_byte(((x & 0xf0) >> 4) | 0x10, OLED_CMD);   // 列地址高位
    oled_write_byte((x & 0x0f), OLED_CMD);                 // 列地址低位
}

void OLED_draw_point(int8_t x, int8_t y, pen_typedef pen)
{
    uint8_t page = 0, row = 0;

    if ((x < 0) || (x > (X_WIDTH - 1)) || (y < 0) || (y > (Y_WIDTH - 1)))
    {
        return;
    }

    // 像素行号决定所在页和页内的位序。
    page = y / 8;
    row  = y % 8;

    if (pen == PEN_WRITE)
    {
        OLED_GRAM[x][page] |= 1 << row;
    }
    else if (pen == PEN_INVERSION)
    {
        OLED_GRAM[x][page] ^= 1 << row;
    }
    else
    {
        OLED_GRAM[x][page] &= ~(1 << row);
    }
}

void OLED_draw_line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, pen_typedef pen)
{
    uint8_t col  = 0, row  = 0;
    uint8_t x_st = 0, x_ed = 0, y_st = 0, y_ed = 0;
    float   k    = 0.0f, b = 0.0f;

    if (y1 == y2)
    {
        (x1 <= x2) ? (x_st = x1) : (x_st = x2);
        (x1 <= x2) ? (x_ed = x2) : (x_ed = x1);

        for (col = x_st; col <= x_ed; col++)
        {
            OLED_draw_point(col, y1, pen);
        }
    }
    else if (x1 == x2)
    {
        (y1 <= y2) ? (y_st = y1) : (y_st = y2);
        (y1 <= y2) ? (y_ed = y2) : (y_ed = y1);

        for (row = y_st; row <= y_ed; row++)
        {
            OLED_draw_point(x1, row, pen);
        }
    }
    else
    {
        // 斜线按列计算对应的像素行号。
        k = ((float)(y2 - y1)) / (x2 - x1);
        b = (float)y1 - k * x1;

        (x1 <= x2) ? (x_st = x1) : (x_st = x2);
        (x1 <= x2) ? (x_ed = x2) : (x_ed = x2);

        for (col = x_st; col <= x_ed; col++)
        {
            OLED_draw_point(col, (uint8_t)(col * k + b), pen);
        }
    }
}

void OLED_show_char(uint8_t row, uint8_t col, uint8_t chr)
{
    // 将字符列和行换算为字形左上角的像素坐标。
    uint8_t x = col * 6;
    uint8_t y = row * 12;
    uint8_t temp, t, t1;
    uint8_t y0 = y;

    // 字库从空格开始，按 ASCII 编码顺序排列。
    chr = chr - ' ';

    for (t = 0; t < 12; t++)
    {
        temp = asc2_1206[chr][t];

        for (t1 = 0; t1 < 8; t1++)
        {
            if (temp & 0x80)
                OLED_draw_point(x, y, PEN_WRITE);
            else
                OLED_draw_point(x, y, PEN_CLEAR);

            temp <<= 1;
            y++;

            if ((y - y0) == 12)
            {
                y = y0;
                x++;
                break;
            }
        }
    }
}

void OLED_show_string(uint8_t row, uint8_t col, uint8_t *chr)
{
    uint8_t n = 0;

    while (chr[n] != '\0')
    {
        OLED_show_char(row, col, chr[n]);
        col++;

        // 每行能完整显示 21 个字符，列号从 0 开始。
        if (col > 20)
        {
            col = 0;
            row += 1;
        }

        n++;
    }
}

void OLED_printf(uint8_t row, uint8_t col, const char *fmt, ...)
{
    static uint8_t LCD_BUF[128] = {0};
    static va_list ap;

    uint8_t remain_size = 0;

    if ((row > 4) || (col > 20))
    {
        return;
    }

    va_start(ap, fmt);
    vsprintf((char *)LCD_BUF, fmt, ap);
    va_end(ap);

    // 格式化输出只保留当前行能显示的字符。
    remain_size = 21 - col;
    LCD_BUF[remain_size] = '\0';

    OLED_show_string(row, col, LCD_BUF);
}

void OLED_refresh_gram(void)
{
    uint8_t i, n;

    for (i = 0; i < 8; i++)
    {
        OLED_set_pos(0, i);

        for (n = 0; n < 128; n++)
        {
            oled_write_byte(OLED_GRAM[n][i], OLED_DATA);
        }
    }
}

void OLED_LOGO(void)
{
    uint8_t temp_char = 0;
    uint8_t x         = 0, y = 0;
    uint8_t i         = 0;

    OLED_operate_gram(PEN_CLEAR);

    // 每次取一列中的 8 个像素，从最高位开始绘制。
    for (; y < 64; y += 8)
    {
        for (x = 0; x < 128; x++)
        {
            temp_char = LOGO_BMP[x][y / 8];

            for (i = 0; i < 8; i++)
            {
                if (temp_char & 0x80)
                {
                    OLED_draw_point(x, y + i, PEN_WRITE);
                }
                else
                {
                    OLED_draw_point(x, y + i, PEN_CLEAR);
                }
                temp_char <<= 1;
            }
        }
    }

    OLED_refresh_gram();
}
