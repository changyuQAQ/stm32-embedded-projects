/**
 * @file    foc_common.h
 * @brief   FOC 层共用的数学常量与小工具
 *
 * 三个浮点常量原来在 4 个 .c 文件里各定义一遍(F_PI / _2PI / PI ...), 名字还不同。
 * 现在只有这一份 —— 包含本文件就能用, 不许再在 .c 里定义同名常量。
 */
#ifndef FOC_COMMON_H
#define FOC_COMMON_H

#include "stm32f4xx.h"
#include <math.h>

#define FOC_PI      3.14159265359f
#define FOC_2PI     6.28318530718f
#define FOC_3PI_2   4.71238898f      /* 对齐用的固定矢量相位 */

/* 3 的平方根。Clarke/Park 里每拍要用两次, 写成常量省掉两次 sqrtf —— 输出级
 * 每轮主循环都过一遍, 那是白烧的几十个周期。值与 sqrtf(3.0f) 逐位相同。 */
#define FOC_SQRT3       1.73205081f
#define FOC_1_SQRT3     0.57735027f      /* 1/sqrt(3), 两相 -> 三相还原用 */

/* 限幅。全工程唯一的实现 */
static inline float foc_clamp(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float foc_abs(float v)
{
    return (v < 0.0f) ? -v : v;
}

/* 让 *cur 以每拍最多 step 的幅度逼近 target。
 * 输出级斜率限制与速度指令斜坡共用这一个实现 —— 两处各写一份迟早会漂。 */
static inline void foc_slew(float *cur, float target, float step)
{
    if (*cur < target)      { *cur += step; if (*cur > target) *cur = target; }
    else if (*cur > target) { *cur -= step; if (*cur < target) *cur = target; }
}

#endif /* FOC_COMMON_H */
