/**
 ******************************************************************************
 * @file    bsp_clock.c
 * @brief   STM32F407 系统时钟 (HSE 168 MHz) 与 SysTick 1 ms 时基实现
 ******************************************************************************
 */

#include "bsp_clock.h"

static volatile uint32_t s_sys_tick = 0u;

void bsp_SysTick_Handler(void)
{
    s_sys_tick++;
}

void HseClock_Init(uint32_t PLL_M, uint32_t PLL_N, uint32_t PLL_P, uint32_t PLL_Q)
{
    RCC_DeInit();

    RCC_HSEConfig(RCC_HSE_ON);
    while (RCC_WaitForHSEStartUp() != SUCCESS) {
    }

    RCC_PLLConfig(RCC_PLLSource_HSE, PLL_M, PLL_N, PLL_P, PLL_Q);
    RCC_PLLCmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET) {
    }

    /* HCLK=168MHz, PCLK1(APB1)=42MHz, PCLK2(APB2)=84MHz */
    RCC_HCLKConfig(RCC_SYSCLK_Div1);
    RCC_PCLK1Config(RCC_HCLK_Div4);
    RCC_PCLK2Config(RCC_HCLK_Div2);

    RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
    SystemCoreClockUpdate();
}

void SysTick_Init(void)
{
    if (SysTick_Config(SystemCoreClock / 1000u)) {
        while (1) {
        }
    }
}

uint32_t GetTick(void)
{
    return s_sys_tick;
}

void Delay_ms(uint32_t ms)
{
    uint32_t start = s_sys_tick;

    /* 严禁在此喂狗: 看门狗只由业务/擦写/主循环显式喂狗 */
    while ((uint32_t)(s_sys_tick - start) < ms) {
    }
}
