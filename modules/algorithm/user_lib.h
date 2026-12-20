/**
 * @file    user_lib.h
 * @author  Wang Hongxi
 * @version V1.0.0
 * @date    2021/2/18
 * @brief   通用数值运算、三维向量和矩阵接口。
 */

#ifndef _USER_LIB_H
#define _USER_LIB_H

#include "stdint.h"
#include "main.h"
#include "cmsis_os.h"
#include "arm_math.h"

// 允许调用方预先指定内存分配函数。
#ifndef user_malloc
#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif
#endif

// 三角函数的输入单位为弧度。
#define msin(x) (arm_sin_f32(x))
#define mcos(x) (arm_cos_f32(x))

// 单精度矩阵及其运算别名。
typedef arm_matrix_instance_f32 mat;

#define MatAdd       arm_mat_add_f32
#define MatSubtract  arm_mat_sub_f32
#define MatMultiply  arm_mat_mult_f32
#define MatTranspose arm_mat_trans_f32
#define MatInverse   arm_mat_inverse_f32

// 初始化 row 行、col 列的矩阵，并为元素分配清零后的存储空间。
void MatInit(mat *m, uint8_t row, uint8_t col);

// 仅在其他头文件未定义时补充基础常量。
#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

#ifndef PI
#define PI 3.14159265354f
#endif

// 直接修改 val，将其限制在闭区间 [min, max] 内。
#define VAL_LIMIT(val, min, max) \
    do                           \
    {                            \
        if ((val) <= (min))      \
        {                        \
            (val) = (min);       \
        }                        \
        else if ((val) >= (max)) \
        {                        \
            (val) = (max);       \
        }                        \
    } while (0)

// 角度单位为度。对整数部分取余，保留原有小数部分。
#define ANGLE_LIMIT_360(val, angle)     \
    do                                  \
    {                                   \
        (val) = (angle) - (int)(angle); \
        (val) += (int)(angle) % 360;    \
    } while (0)

// 对 0° 到 360° 范围内大于 180° 的角度减去一圈。
#define ANGLE_LIMIT_360_TO_180(val) \
    do                              \
    {                               \
        if ((val) > 180)            \
            (val) -= 360;           \
    } while (0)

#define VAL_MIN(a, b) ((a) < (b) ? (a) : (b))
#define VAL_MAX(a, b) ((a) > (b) ? (a) : (b))

// 分配 size 字节的内存并清零，返回分配的地址。
void *zmalloc(size_t size);

// 返回近似平方根。输入小于或等于 0 时返回 0。
float Sqrt(float x);

// 将 num 限制在 [-Limit, Limit] 内，Limit 取非负值。
float abs_limit(float num, float Limit);

// 负数返回 -1，零和正数返回 1。
float sign(float value);

// 仅将开区间 (minValue, maxValue) 内的值置零，两个端点保持原值。
float float_deadband(float Value, float minValue, float maxValue);

// 超出闭区间的值取最近的端点。
float float_constrain(float Value, float minValue, float maxValue);
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue);

// 按区间宽度循环折回，要求 minValue < maxValue。
float loop_float_constrain(float Input, float minValue, float maxValue);

// 输入和返回值均以度为单位，结果范围为 [-180°, 180°]。
float theta_format(float Ang);

// 先向零截断，仅当原值减去截断值大于 0.5 时才加 1。
int float_rounding(float raw);

// 原地归一化非零三维向量，返回原指针。
float *Norm3d(float *v);

// 返回三维向量的模长，保留原向量。
float NormOf3d(float *v);

// 将叉积 v1 × v2 写入独立的三元素数组 res。
void Cross3d(float *v1, float *v2, float *res);

// 返回两个三维向量的点积。
float Dot3d(float *v1, float *v2);

// 移除最旧样本，追加 new_data，返回全部 len 个样本的均值。len 须大于 0。
float AverageFilter(float new_data, float *buf, uint8_t len);

// 输入和返回值均以弧度为单位，结果范围为 [-π, π]。
#define rad_format(Ang) loop_float_constrain((Ang), -PI, PI)

#endif
