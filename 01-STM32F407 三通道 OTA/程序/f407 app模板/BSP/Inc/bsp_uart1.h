/**
 ******************************************************************************
 * @file    bsp_uart1.h
 * @brief   USART1 (PA9/PA10) 调试打印与非阻塞环形缓冲接收驱动 (APP 模板)
 ******************************************************************************
 */

#ifndef _BSP_UART1_H
#define _BSP_UART1_H

#include "stm32f4xx.h"

#define DEBUG_USART         USART1

void USART1_Init(uint32_t baudrate);
void USART1_RxEnable(void);
int  USART1_ReadByte(uint8_t *b);
void USART1_FlushRx(void);

/**
 * @brief  USART1 接收中断处理 (由 stm32f4xx_it.c 的 USART1_IRQHandler 调用)
 */
void USART1_RxIrqHandler(void);

#endif /* _BSP_UART1_H */
