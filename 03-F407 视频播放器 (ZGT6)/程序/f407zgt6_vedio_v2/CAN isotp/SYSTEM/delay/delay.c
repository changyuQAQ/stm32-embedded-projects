#include "delay.h"
#include "sys.h"

/* ---------------- 全局毫秒计数器 ---------------- */
volatile u32 sys_tick_ms = 0;      /* 中断中修改，必须 volatile */

/* ---------------- DWT 周期计数器初始化 ---------------- */
static u8 dwt_inited = 0;

static void DWT_Init(void)
{
    if (dwt_inited) return;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* 使能跟踪单元 */
    DWT->CYCCNT = 0;                                  /* 清零周期计数 */
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;             /* 使能 CYCCNT */

    dwt_inited = 1;
}

/* ---------------- delay 初始化 ---------------- */
void delay_init(u8 SYSCLK)
{
    (void)SYSCLK;

    DWT_Init();

    /* SysTick 配置为 1ms 中断一次。
       SystemCoreClock 一般在 SystemInit() 中已更新为 168000000 */
    if (SysTick_Config(SystemCoreClock / 1000U))
    {
        /* 配置失败，死循环 */
        while (1);
    }

    /* 把 SysTick 中断优先级放到最低，避免打断其他实时中断 */
    NVIC_SetPriority(SysTick_IRQn, 0x0F);
}

/* ---------------- SysTick 中断服务函数 ---------------- */
void SysTick_Handler(void)
{
    sys_tick_ms++;
}

/* ---------------- 微秒级延时（DWT 实现，不占用 SysTick） ---------------- */
void delay_us(u32 nus)
{
    u32 start;
    u32 ticks;

    if (nus == 0) return;

    start = DWT->CYCCNT;
    /* 1us 对应 SystemCoreClock / 1000000 个内核周期 */
    ticks = nus * (SystemCoreClock / 1000000U);

    while ((DWT->CYCCNT - start) < ticks)
    {
        /* 空等待 */
    }
}

/* ---------------- 毫秒级延时（基于 sys_tick_ms） ---------------- */
void delay_ms(u16 nms)
{
    u32 start;

    if (nms == 0) return;

    start = sys_tick_ms;
    while ((sys_tick_ms - start) < nms)
    {
        /* 空等待，无符号差值自然处理回绕 */
    }
}
