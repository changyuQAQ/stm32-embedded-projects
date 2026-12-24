#ifndef __SYS_H
#define __SYS_H

#include "stm32f4xx.h"

/* ============================================================================
 *  系统级初始化（中断优先级分组 + 各外设中断优先级）
 *
 *  分组 4：4 位抢占优先级，0 位子优先级，数值越小越优先。
 *  ★ FreeRTOS 的 configMAX_SYSCALL_INTERRUPT_PRIORITY = 0x50，即优先级 5 及
 *    以下的 ISR 才能调用 FreeRTOS API；SDIO 相关中断（0/1）跑在它之上，
 *    所以 SD_Card.c 里只置标志，不碰任何内核对象。
 * ========================================================================== */

#define IRQ_PRIO_SDIO           0
#define IRQ_PRIO_SDIO_DMA       1

void Sys_InitInterrupts(void);

#endif /* __SYS_H */
