/**
 * @file    foc_time.h
 * @brief   微秒级自由运行计时器 (TIM2, 1MHz, 32 位)
 *
 * 为什么另开 TIM2: SysTick 已被 1ms 中断占用(毫秒时基/延时), 不能改成自由计数器。
 * TIM2 在 APB1(84MHz), PSC=83 -> 1MHz, 32 位在 1MHz 下约 71 分钟回绕一次。
 * 所有 Ts 计算都走无符号相减, 天然处理回绕。
 */
#ifndef FOC_TIME_H
#define FOC_TIME_H

#include "stm32f4xx.h"

void     foc_time_init(void);
uint32_t foc_time_us(void);

/* 两次采样的间隔(秒) */
float    foc_time_dt(uint32_t now_us, uint32_t last_us);

#endif /* FOC_TIME_H */
