#include "stm32f4xx.h"
#include "mb.h"
#include "mbport.h"
#include "port.h"

/* ==========================================================================
 *  定时器移植层 —— TIM7 提供 50us 基准
 *
 *  FreeModbus RTU 需要两件事：
 *    1. 3.5 字符静默超时（帧结束判定 / 一个字符超时）
 *    2. 一个能用 us 粒度倒计时的时基
 *
 *  TIM7 挂在 APB1。本工程 PCLK1 = 42MHz（HCLK 168 / 4），
 *  APB1 预分频 != 1 时定时器时钟是 PCLK1 的 2 倍 = 84MHz。
 *  预分频到 1MHz（1 tick = 1us），再按 usTimeOut50us * 50 换算。
 *
 *  ★ 为什么用寄存器直接算 Period 而不是写死：
 *    本工程的时钟树是 HseClock_Init(8,336,2,7) 建起来的，
 *    以后若改成 120MHz/100MHz，写死的预分频会让波特率和超时同时错。
 *    这里从 RCC 实测读 PCLK1 再算，改主频不用动本文件。
 *
 *  ★ 与 FOC 的 TIM2 完全无关：TIM2 是 1MHz 自由运行计数器（foc_time.c），
 *    TIM7 是 50us 周期中断，两者互不干扰。
 * ========================================================================== */

#define MB_TIM_US_PER_TICK   50u        /* 中断基准 = 50us */

static volatile USHORT s_downcounter  = 0;
static volatile USHORT s_timeout_50us = 0;
static volatile uint8_t s_running     = 0;

/* 实测给 FOC 侧看的统计：TIM7 累计 tick 数(单调递增)。
 * 'Q' 命令会把它报出来。
 *
 * ★★ 这里报【累计数】而不是【频率】—— 这是被现场实测纠正过的一次错误 ★★
 * 原来这里是 `g_mb_tim_irq_hz`, 算法是"攒够 20000 次中断(1s)再换算成 Hz",
 * 期望值是 20000。但它永远是 0, 而且在这块板子上【永远】是 0:
 *   FreeModbus 只在"有超时窗口"的时候才开 TIM7 ——
 *   vMBPortTimersEnable/Disable 直接 TIM_Cmd(ENABLE/DISABLE), 而 ISR 自己
 *   在倒计时归零时也会关掉它。也就是说 TIM7 每次只跑几毫秒(一帧的 t3.5),
 *   一秒内所有窗口加起来不过几十毫秒, 计数永远到不了 20000。
 * 后果比"没实现"更糟: 'Q' 每次都会打出
 *      tim7=0Hz (expect 20000)
 * 于是人在排查 485 时, 第一个看到的结论是"时基死了" —— 而总线明明好着。
 * 一个必然为 0 的诊断量不是诊断, 是误导。
 *
 * 现在报累计 tick:
 *    · 用过总线之后它必须【在涨】(开机后打几条命令再打 'Q' 就能看到);
 *    · 一直是 0 才是真故障(TIM7 没进中断 / 没使能);
 *    · 不需要 1s 窗口, 所以开机后第一笔事务之后就有意义。
 */
volatile uint32_t g_mb_tim_ticks = 0;

BOOL xMBPortTimersInit(USHORT usTim1Timerout50us)
{
    TIM_TimeBaseInitTypeDef TIM_InitStructure;
    NVIC_InitTypeDef        NVIC_InitStructure;
    uint32_t pclk1;
    uint32_t tim_clk;
    uint16_t psc;

    if (usTim1Timerout50us == 0) return FALSE;

    s_timeout_50us = usTim1Timerout50us;

    MB_TIM_RCC_ENABLE();

    /* APB1 定时器时钟：如果 APB1 预分频 != 1，定时器时钟是 PCLK1 的 2 倍 */
    {
        RCC_ClocksTypeDef clocks;
        RCC_GetClocksFreq(&clocks);
        pclk1 = clocks.PCLK1_Frequency;

        if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
            tim_clk = pclk1 * 2u;
        else
            tim_clk = pclk1;
    }

    /* 分频到 1MHz：1 tick = 1us */
    psc = (uint16_t)((tim_clk / 1000000u) - 1u);

    TIM_InitStructure.TIM_Prescaler     = psc;
    TIM_InitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_InitStructure.TIM_Period        = MB_TIM_US_PER_TICK - 1u;   /* 50us */
    TIM_InitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_InitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MB_TIM, &TIM_InitStructure);

    TIM_ClearFlag(MB_TIM, TIM_FLAG_Update);
    TIM_ITConfig(MB_TIM, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = MB_TIM_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = MB_TIM_PREEMPT_PRIO;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = MB_TIM_SUB_PRIO;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    return TRUE;
}

/* ==========================================================================
 *  vMBPortTimersEnable —— 每个收到的字节都会调用一次
 *
 *  ★ 这里是 115200 下的性能要点：每字节一次（约 11.5k 次/秒）。
 *    所以实现里【只做必要的三件事】：重装倒计时、清标志、开计数器。
 *    调用 TIM_TimeBaseInit 之类会慢一个数量级。
 * ★ TIM7 是 16 位、只能向上计数，所以用"软件倒计时 + 固定 50us 周期"
 *    的方式做任意长度的超时，而不是改 ARR。
 * ========================================================================== */
void vMBPortTimersEnable(void)
{
    s_downcounter = s_timeout_50us;

    MB_TIM->CNT = 0;
    TIM_ClearFlag(MB_TIM, TIM_FLAG_Update);
    TIM_Cmd(MB_TIM, ENABLE);
    s_running = 1;
}

void vMBPortTimersDisable(void)
{
    TIM_Cmd(MB_TIM, DISABLE);
    TIM_ClearFlag(MB_TIM, TIM_FLAG_Update);
    s_downcounter = 0;
    s_running    = 0;
}

/*
 * 阻塞延时（FreeModbus 在 ASCII 模式用；RTU 下不会走到）
 * 本工程 RTU-only，但符号必须存在。
 */
void vMBPortTimersDelay(USHORT usTimeOutMS)
{
    while (usTimeOutMS--)
    {
        volatile uint32_t i;
        for (i = 0; i < 14000u; i++)    /* 84MHz 下约 1ms，精度不重要 */
        {
            __NOP();
        }
    }
}

/* ==========================================================================
 *  TIM7 中断：每 50us 减一次倒计时，到 0 就 post 定时器到期事件
 *
 *  ★ 这个 ISR 必须极短。它在 115200 满负荷接收时每秒跑 20k 次，
 *    而且和 USART2 同抢占优先级。任何多余的操作都会直接变成
 *    FOC 侧 1kHz 控制环的抖动。
 * ========================================================================== */
void MB_TIM_IRQHandler(void)
{
    /* 时基存活计数(单调, 开销 2 条指令)。★ 不要在这里做除法/浮点:
     * 本 ISR 与 USART2 同抢占优先级, 且是 FOC 1kHz 节拍的直接抖动来源。 */
    g_mb_tim_ticks++;

    if (TIM_GetITStatus(MB_TIM, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(MB_TIM, TIM_IT_Update);

        if (!s_running) return;

        if (s_downcounter > 0)
        {
            s_downcounter--;
            if (s_downcounter == 0)
            {
                /* 先停下，等协议栈决定要不要重新装 */
                TIM_Cmd(MB_TIM, DISABLE);
                s_running = 0;
                pxMBPortCBTimerExpired();
            }
        }
    }
}
