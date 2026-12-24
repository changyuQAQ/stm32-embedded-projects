#include "sys.h"

static void nvic_enable_irq(uint8_t irq, uint8_t preempt_priority)
{
    NVIC_InitTypeDef nvic;

    nvic.NVIC_IRQChannel                   = irq;
    nvic.NVIC_IRQChannelPreemptionPriority = preempt_priority;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

void Sys_InitInterrupts(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    nvic_enable_irq(SDIO_IRQn,         IRQ_PRIO_SDIO);      /* SD 卡命令完成 */
    nvic_enable_irq(DMA2_Stream3_IRQn, IRQ_PRIO_SDIO_DMA);  /* SDIO 数据 DMA */
}
