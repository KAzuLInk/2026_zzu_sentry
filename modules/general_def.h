#ifndef GENERAL_DEF_H
#define GENERAL_DEF_H

// 部分数学库已定义 PI，保留先引入的定义。
#ifndef PI
#define PI 3.1415926535f
#endif

#define PI2 (PI * 2.0f)  // 一整圈对应的弧度数

// 角度与弧度的换算系数
#define RAD_2_DEGREE 57.2957795f     // 弧度转度，180 / π
#define DEGREE_2_RAD 0.01745329252f  // 度转弧度，π / 180

// 每分钟转数与角速度的换算系数
#define RPM_2_ANGLE_PER_SEC 6.0f          // 转/分 → 度/秒
#define RPM_2_RAD_PER_SEC   0.104719755f  // 转/分 → 弧度/秒

#endif  // GENERAL_DEF_H
