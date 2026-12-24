/**
 ******************************************************************************
 * @file    bsp_clock.h
 * @brief   STM32F407 系统时钟 (HSE 168 MHz) 与 SysTick 1 ms 时基驱动 (与 BL 同源)
 ******************************************************************************
 */

#ifndef _BSP_CLOCK_H
#define _BSP_CLOCK_H

#include "stm32f4xx.h"

void     HseClock_Init(uint32_t PLL_M, uint32_t PLL_N, uint32_t PLL_P, uint32_t PLL_Q);
void     SysTick_Init(void);
void     bsp_SysTick_Handler(void);
uint32_t GetTick(void);
void     Delay_ms(uint32_t ms);

#endif /* _BSP_CLOCK_H */
