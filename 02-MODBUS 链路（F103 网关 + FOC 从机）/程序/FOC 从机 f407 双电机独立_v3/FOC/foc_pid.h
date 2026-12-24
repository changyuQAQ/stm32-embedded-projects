/**
 * @file    foc_pid.h
 * @brief   增量式 PID(实例版) + 一阶低通(实例版)
 *
 * ★ 状态必须放在实例里: 双轴各有速度环、位置环、电流环 q/d, 最多六个环在同一个
 *   1kHz 采样点上各算一次。用全局状态会互相踩 —— 而且不会报错, 只表现为
 *   "某个环的积分永远无效"。
 * ★ 调用频率必须与设计一致: 在远高于反馈更新率的频率上重复调同一个误差值,
 *   Ki 会被成倍放大。所以调用方只在【新样本】上调用。
 */
#ifndef FOC_PID_H
#define FOC_PID_H

#include "stm32f4xx.h"

typedef struct
{
    float    kp;
    float    ki;
    float    kd;
    float    iterm;      /* 积分累加值(已限幅) */
    float    last_err;   /* 上次误差(算微分用) */
    float    out;        /* 上次输出 */
    float    i_limit;    /* 积分项单独的上限; <= 0 表示沿用 limit */
    uint8_t  aw_en;      /* 1 = 输出饱和且误差同向时冻结本拍积分 */
    uint32_t last_us;
} foc_pid_t;

void  foc_pid_init(foc_pid_t *p);                        /* 全清, 时间戳落成"现在" */
void  foc_pid_reset(foc_pid_t *p);                       /* 清积分/微分, 保留增益 */
void  foc_pid_set_gains(foc_pid_t *p, float kp, float ki, float kd);
void  foc_pid_set_i_limit(foc_pid_t *p, float i_limit);
void  foc_pid_set_anti_windup(foc_pid_t *p, uint8_t en);

/* 跑一拍。limit 同时作用于积分项与输出。limit <= 0 时退回 6.3(厂家例程值) */
float foc_pid_step(foc_pid_t *p, float err, float limit);

#endif /* FOC_PID_H */
