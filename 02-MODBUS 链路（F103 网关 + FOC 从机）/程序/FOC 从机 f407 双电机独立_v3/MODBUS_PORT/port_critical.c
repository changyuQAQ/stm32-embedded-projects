#include "stm32f4xx.h"
#include "port.h"

/* ==========================================================================
 *  临界区实现：直接关/开 PRIMASK
 *  返回进入前的 PRIMASK，退出时原样恢复 —— 嵌套调用也安全。
 *
 *  ★ 与从机工程一致（内联汇编 MRS/CPSID）。
 *  ★ 为什么不用 __disable_irq()/__enable_irq()：
 *    那对函数在嵌套场景下会把外层已经关掉的中断【打开】，
 *    而 FreeModbus 里 xMBPortEventPost 可能被 ISR 和主循环同时调用。
 *    用 PRIMASK 保存/恢复就没有这个问题。
 * ========================================================================== */

uint32_t mb_enter_critical(void)
{
    uint32_t primask;

    __asm
    {
        MRS primask, PRIMASK
        CPSID I
    }

    return primask;
}

void mb_exit_critical(uint32_t primask)
{
    if (primask == 0)
    {
        __asm
        {
            CPSIE I
        }
    }
}

#if MB_USE_ASSERT
/* 仅当调试断言打开时才需要（见 port.h）。发布配置下整个函数被编掉。 */
void mb_assert_failed(const char *file, int line)
{
    (void)file;
    (void)line;
    __asm { BKPT 0 }
    while (1) { }
}
#endif
