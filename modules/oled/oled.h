/**
 * @file oled.h
 * @brief 128 × 64 OLED 显示接口，支持像素绘图和 6 × 12 ASCII 文本。
 * @version 0.1
 * @date 2023-02-14
 * @copyright Copyright (c) 2023
 */

#ifndef OLED_H
#define OLED_H

#include <stdint.h>

// 传输地址和屏幕尺寸
#define OLED_I2C_ADDRESS 0x78  // 传给 I2C 发送函数的地址

#define MAX_COLUMN 128  // 每行的像素数
#define MAX_ROW    64   // 每列的像素数

#define X_WIDTH MAX_COLUMN
#define Y_WIDTH MAX_ROW

// oled_write_byte 的写入类型
#define OLED_CMD  0x00  // 命令
#define OLED_DATA 0x01  // 显示数据

// 单个 ASCII 字符的尺寸，单位为像素。
#define CHAR_SIZE_WIDTH 6
#define CHAR_SIZE_HIGHT 12

// 画笔操作同时适用于单点、线段和整块显示缓冲区。
typedef enum
{
    PEN_CLEAR     = 0x00,  // 清除
    PEN_WRITE     = 0x01,  // 点亮
    PEN_INVERSION = 0x02,  // 反转
} pen_typedef;

/** @brief 初始化 OLED 并开启显示。 */
extern void OLED_init(void);

/** @brief 开启显示。 */
extern void OLED_display_on(void);

/** @brief 关闭显示，保留本地缓冲区内容。 */
extern void OLED_display_off(void);

/** @brief 对整块本地缓冲区执行指定的画笔操作。 */
extern void OLED_operate_gram(pen_typedef pen);

/**
 * @brief 设置屏幕写入位置。
 * @param x 像素列号，范围为 0～127。
 * @param y 页号，范围为 0～7，每页包含 8 行像素。
 */
extern void OLED_set_pos(uint8_t x, uint8_t y);

/**
 * @brief 修改本地缓冲区中的一个像素，忽略超出屏幕范围的坐标。
 * @param x 像素列号，范围为 0～127。
 * @param y 像素行号，范围为 0～63。
 * @param pen 画笔操作。
 */
extern void OLED_draw_point(int8_t x, int8_t y, pen_typedef pen);

/** @brief 在本地缓冲区绘制线段，起点 (x1, y1) 和终点 (x2, y2) 均使用像素坐标。 */
extern void OLED_draw_line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, pen_typedef pen);

/**
 * @brief 在本地缓冲区绘制一个可打印的 ASCII 字符。
 * @param row 字符行号，范围为 0～4。
 * @param col 字符列号，范围为 0～20。
 * @param chr 字符编码，范围为 0x20～0x7E。
 */
extern void OLED_show_char(uint8_t row, uint8_t col, uint8_t chr);

/**
 * @brief 从字符位置 (row, col) 开始绘制字符串，写完第 20 列后换到下一行。
 * @param chr 以空字符结尾的可打印 ASCII 字符串。
 */
extern void OLED_show_string(uint8_t row, uint8_t col, uint8_t *chr);

/**
 * @brief 从字符位置 (row, col) 开始绘制格式化文本，只保留当前行剩余的字符。
 * @param row 字符行号，范围为 0～4。
 * @param col 字符列号，范围为 0～20。
 * @param fmt 格式字符串。
 */
extern void OLED_printf(uint8_t row, uint8_t col, const char *fmt, ...);

/** @brief 将本地缓冲区的全部 8 页内容发送到屏幕。 */
extern void OLED_refresh_gram(void);

/** @brief 清空本地缓冲区，绘制内置标志并立即刷新屏幕。 */
extern void OLED_LOGO(void);

#endif  // OLED_H
