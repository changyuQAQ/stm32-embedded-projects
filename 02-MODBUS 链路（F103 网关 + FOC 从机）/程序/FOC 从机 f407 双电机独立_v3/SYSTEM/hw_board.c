/**
 * @file    hw_board.c
 * @brief   板级基础: 时钟 / 毫秒时基 / 驱动板使能
 */

#include "hw_board.h"

static volatile uint32_t s_ms = 0;

void hw_board_tick_isr(void)
{
    s_ms++;
}

void hw_board_clock_init(void)
{
    RCC_DeInit();
    RCC_HSEConfig(RCC_HSE_ON);
    while (RCC_WaitForHSEStartUp() != SUCCESS) { }

    /* HSE 8MHz / M=8 -> 1MHz; * N=336 -> 336MHz; / P=2 -> 168MHz; Q=7 -> 48MHz */
    RCC_PLLConfig(RCC_PLLSource_HSE, 8, 336, 2, 7);
    RCC_PLLCmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET) { }

    RCC_HCLKConfig(RCC_SYSCLK_Div1);      /* 168MHz */
    RCC_PCLK1Config(RCC_HCLK_Div4);       /*  42MHz, 定时器 x2 = 84MHz */
    RCC_PCLK2Config(RCC_HCLK_Div2);       /*  84MHz */

    RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
    SystemCoreClockUpdate();
}

void hw_board_tick_init(void)
{
    if (SysTick_Config(SystemCoreClock / 1000u))
    {
        while (1) { }                     /* 配不上就没法运行 */
    }
}

uint32_t hw_board_ms(void)
{
    return s_ms;
}

void hw_board_motor_enable(void)
{
    GPIO_InitTypeDef g;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Pin   = GPIO_Pin_8;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &g);

    GPIO_SetBits(GPIOA, GPIO_Pin_8);
}

void hw_board_motor_disable(void)
{
    /* PA8 在 motor_enable 里已配成推挽输出, 这里只改电平。
     * GPIO_ResetBits 走 BSRR, 是单次原子写, 不会被中断打断成半个动作。 */
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
}
