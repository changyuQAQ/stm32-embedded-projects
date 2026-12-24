/**
 * @file    hw_pwm.h
 * @brief   两轴三相 PWM (TIM3 = A 轴 / TIM4 = B 轴) + 电流采样触发
 *
 * 时基: APB1=42MHz, 定时器 x2 = 84MHz, PSC=0, ARR=5249 -> 16kHz。
 * 两轴共用同一个时基与同一个复位源, 所以电流纹波、控制节拍、标定口径完全一致。
 *
 * TIM3 是主, TIM4 是从(Reset 模式, ITR2), 两轴计数永久同相 —— 电流采样触发
 * 从 TIM3 出, 只有同相才能保证 M1 的开关沿相对采样点也是固定的。
 */
#ifndef HW_PWM_H
#define HW_PWM_H

#include "stm32f4xx.h"

#define HW_PWM_ARR          5249u
#define HW_PWM_PERIOD       5250.0f      /* ARR + 1, 占空比换算用 */

/* 初始化两轴 PWM。★ 会先拉高 PG10/PG12 禁用板上外部 SRAM(见 .c) */
void     hw_pwm_init(void);

/* 一次性写三相占空比(0.0~1.0)。内部按轴选 TIM3/TIM4 */
void     hw_pwm_set_duty(uint8_t axis, float da, float db, float dc);

/* 电流采样点在 PWM 周期内的位置(计数)。改完立即生效 */
void     hw_pwm_set_sample_cnt(uint16_t cnt);
uint16_t hw_pwm_sample_cnt(void);

/* 采样链路自检: TIM3/TIM4 相位关系 + ADC/DMA 是否在动 */
void     hw_pwm_print_phase_diag(void);

#endif /* HW_PWM_H */
