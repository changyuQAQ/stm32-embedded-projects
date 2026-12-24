#include "Delay.h"

/* ============================================================================
 *  DWT 周期计数器
 *
 *  CoreDebug->DEMCR.TRCENA 打开跟踪与调试模块，DWT->CTRL.CYCCNTENA 启动计数，
 *  之后 DWT->CYCCNT 每来一个 CPU 时钟加 1，32 位回绕（168 MHz 下约 25.6 s）。
 * ========================================================================== */

#define DWT_CYCCNT_ENABLE   (1UL << 0)

static void delay_dwt_init(void)
{
    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0 ||
        (DWT->CTRL & DWT_CYCCNT_ENABLE) == 0) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL        |= DWT_CYCCNT_ENABLE;
        __DSB();
    }
}

void Delay_us(uint32_t us)
{
    uint32_t cycles;
    uint32_t start;
    uint32_t guard;

    if (us == 0) return;

    delay_dwt_init();

    cycles = us * (SystemCoreClock / 1000000U);
    start  = DWT->CYCCNT;
    /* 兜底计数：正常每次循环 >= 4 周期不会提前退出；若外部调试器停掉 DWT 也不死循环 */
    guard  = cycles + 64U;

    /* 无符号差值天然处理一次回绕 */
    while ((DWT->CYCCNT - start) < cycles && guard-- > 0) {}
}

void Delay_ms(uint32_t ms)
{
    /* 分段累加，避免 ms 较大时 us * 168 溢出 */
    while (ms--) {
        Delay_us(1000);
    }
}

uint32_t Delay_Cycles(void)
{
    delay_dwt_init();
    return DWT->CYCCNT;
}

uint32_t Delay_ElapsedUs(uint32_t start)
{
    return (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
}
