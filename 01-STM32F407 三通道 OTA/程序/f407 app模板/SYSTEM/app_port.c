/**
 ******************************************************************************
 * @file    app_port.c
 * @brief   APP 端口隔离层实现 (STM32F407 + 标准外设库)
 ******************************************************************************
 */

#include "app_port.h"
#include "bsp_clock.h"
#include "bsp_uart1.h"
#include "bsp_iwdg.h"

void AppPort_Init(uint32_t baud)
{
    HseClock_Init(8u, 336u, 2u, 7u);        /* SYSCLK = 168 MHz */
    SysTick_Init();                         /* 1 ms 时基 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    USART1_Init(baud);
    USART1_RxEnable();                      /* 非阻塞中断环形缓冲接收 */
    Bsp_Iwdg_Init(BSP_IWDG_TIMEOUT_MS);     /* 8 s 独立看门狗 (与 BL 衔接) */
}

int AppPort_ReadByte(uint8_t *b)
{
    return USART1_ReadByte(b);
}

uint32_t AppPort_Tick(void)
{
    return GetTick();
}

void AppPort_FeedDog(void)
{
    Bsp_Iwdg_Feed();
}

void AppPort_Poll(void)
{
    Bsp_Iwdg_Feed();
}
