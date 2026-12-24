/**
 * @file    hw_board.h
 * @brief   板级基础: 时钟 / 毫秒时基 / 驱动板使能
 *
 * 分层约定(SYSTEM/ 下所有文件都一样):
 *     hw_* 只认识外设, 不认识电机、不认识轴、不认识模式。
 *     上层的任何概念都不许出现在这里, 这样硬件层可以整块搬到别的项目。
 */
#ifndef HW_BOARD_H
#define HW_BOARD_H

#include "stm32f4xx.h"

/* 系统时钟: HSE 8MHz -> PLL -> SYSCLK 168MHz
 *   AHB = 168MHz / APB1 = 42MHz(定时器 84MHz) / APB2 = 84MHz */
void     hw_board_clock_init(void);

/* SysTick 1ms 心跳 */
void     hw_board_tick_init(void);
void     hw_board_tick_isr(void);            /* 由 SysTick_Handler 调用 */
uint32_t hw_board_ms(void);

/* 驱动板使能脚 PA8 -> H3-12 MOTOR_EN, 输出高电平 */
void     hw_board_motor_enable(void);

/* 关驱动板使能(PA8 = 0)。★ 进 BootLoader 前必须调: BL 里没人刷 PWM,
 * 使能还开着就是让驱动板带着最后一个矢量一直通着电。 */
void     hw_board_motor_disable(void);

#endif /* HW_BOARD_H */
