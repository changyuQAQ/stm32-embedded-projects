/**
 * @file    foc_filter.h
 * @brief   一阶低通(实例版)
 *
 * 本工程双轴同时有【速度反馈 / 电流 Iq / 电流 Id】三条低通并行, 用全局状态会
 * 互相污染 —— 而且不会报错, 只表现为"Id 读数跟着转矩抖"。
 */
#ifndef FOC_FILTER_H
#define FOC_FILTER_H

#include "stm32f4xx.h"

typedef struct
{
    float    tf;         /* 时间常数(秒) */
    float    y;          /* 上次输出 */
    uint32_t last_us;
} foc_lpf_t;

void  foc_lpf_init(foc_lpf_t *f, float tf, float x0);   /* 初始化, 时间戳落成"现在" */
void  foc_lpf_reset(foc_lpf_t *f, float x0);            /* 只清输出, 保留 tf */

/* 跑一拍。dt 两道兜底: dt<=0 用 1.5ms(闭环典型间隔); dt>5ms 认为中间有阻塞
 * (命令处理/对齐), 直接把输出拉向输入并重置时间基准 —— 否则一次 3.5s 的对齐
 * 之后 alpha 接近 0, 滤波器会"卡住"好几拍, 期间反馈全是假的。 */
float foc_lpf_step(foc_lpf_t *f, float x);

#endif /* FOC_FILTER_H */
