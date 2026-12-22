#ifndef _QMATH_H_
#define _QMATH_H_

#include <math.h>

/* 角度单位为弧度。无穷角和超出反三角函数定义域的输入返回 NaN。 */
float qsin(float x);           /* 正弦 */
float qcos(float x);           /* 余弦 */
float qtan(float x);           /* 正切，极点附近用原始角度计算 */
float qasin(float x);          /* 反正弦，输入 [-1, 1]，返回 [-π/2, π/2] */
float qacos(float x);          /* 反余弦，输入 [-1, 1]，返回 [0, π] */
float qatan(float x);          /* 反正切，返回 [-π/2, π/2] */
float qatan2(float y, float x); /* 向量 (x, y) 的方向角，返回 [-π, π] */

#endif
