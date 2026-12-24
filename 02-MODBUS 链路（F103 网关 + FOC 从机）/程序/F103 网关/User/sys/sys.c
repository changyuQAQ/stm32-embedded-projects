#include "sys.h"

/* 全局毫秒计数器 */
volatile u32 sys_tick_ms = 0;

/*
 * 初始化延时：SysTick 1ms 中断
 *   SystemCoreClock = 72 MHz
 *   SysTick LOAD = 72000 -> 1ms 一次中断
 */
void delay_init(void)
{
    if (SysTick_Config(SystemCoreClock / 1000U))
    {
        while (1);  /* 配置失败 */
    }
    NVIC_SetPriority(SysTick_IRQn, 0x0F);   /* 最低优先级，不打断 CAN/485 */
}

/* SysTick 中断服务函数：1ms */
void SysTick_Handler(void)
{
    sys_tick_ms++;
}

/*
 * 微秒延时（基于 SysTick->VAL 忙等，不依赖 DWT）
 *   F103 core_cm3.h 较老没有 DWT 定义，故用 SysTick 当前计数实现
 */
void delay_us(u32 nus)
{
    u32 start, now, delta;
    u32 ticks_per_us = SystemCoreClock / 1000000U;   /* 72 */
    u32 load_val     = SystemCoreClock / 1000U;      /* 72000 */
    u32 need = nus * ticks_per_us;

    if (nus == 0) return;

    start = SysTick->VAL;
    delta = 0;
    while (delta < need)
    {
        now = SysTick->VAL;
        if (now <= start)
            delta += (start - now);
        else
            delta += (start + (load_val - now));   /* 向下数到 0 后重载绕回 */
        start = now;
    }
}

/* 毫秒延时（基于 sys_tick_ms，不阻塞中断） */
void delay_ms(u16 nms)
{
    u32 start;

    if (nms == 0) return;

    start = sys_tick_ms;
    while (SYS_TIME_PASSED(start) < nms)
    {
    }
}
