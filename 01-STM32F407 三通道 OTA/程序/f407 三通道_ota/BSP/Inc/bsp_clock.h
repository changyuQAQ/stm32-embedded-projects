/**
 ******************************************************************************
 * @file    bsp_clock.h
 * @brief   STM32F407 系统时钟 (HSE 168 MHz) 与 SysTick 1 ms 时基驱动
 ******************************************************************************
 */

#ifndef _BSP_CLOCK_H
#define _BSP_CLOCK_H

#include "stm32f4xx.h"

/**
 * @brief  配置外部高速晶振 HSE + PLL 作为系统时钟
 * @param  PLL_M: PLL 分频系数 M (HSE=8MHz 时填 8)
 * @param  PLL_N: PLL 倍频系数 N (168MHz 时填 336)
 * @param  PLL_P: PLL 分频系数 P (168MHz 时填 2)
 * @param  PLL_Q: PLL 分频系数 Q (USB 48MHz 时填 7)
 */
void HseClock_Init(uint32_t PLL_M, uint32_t PLL_N, uint32_t PLL_P, uint32_t PLL_Q);

/**
 * @brief  初始化 SysTick 为 1 ms 中断周期
 */
void SysTick_Init(void);

/**
 * @brief  SysTick 1 ms 中断回调 (在 stm32f4xx_it.c 的 SysTick_Handler 中调用)
 */
void bsp_SysTick_Handler(void);

/**
 * @brief  获取系统运行毫秒计数
 */
uint32_t GetTick(void);

/**
 * @brief  毫秒阻塞延时 (基于 SysTick, 内部严禁喂狗)
 */
void Delay_ms(uint32_t ms);

#endif /* _BSP_CLOCK_H */
