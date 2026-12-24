#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f4xx.h"

/* ============================================================================
 *  忙等延时
 *
 *  用 Cortex-M4 内核的 DWT 周期计数器计时，精度是 1 个 CPU 周期，
 *  不受编译器优化等级影响（旧版是"数 NOP 个数"，-O2 下容易算错）。
 *
 *  ★ 只能在开调度器之前或短延时用；任务里要等待请用 vTaskDelay()。
 *  ★ 延时基于 SystemCoreClock，若改了主频请确认 SystemCoreClock 已更新。
 * ========================================================================== */

void Delay_us(uint32_t us);
void Delay_ms(uint32_t ms);

/* 自由运行的 DWT 周期计数快照 + 差值换算，用来测一段代码的耗时。
 * 32 位计数器，168 MHz 下约 25.6 s 回绕一次，差值用无符号减法天然正确。 */
uint32_t Delay_Cycles(void);
uint32_t Delay_ElapsedUs(uint32_t start);

#endif /* __DELAY_H */
