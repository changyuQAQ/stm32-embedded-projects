#ifndef __UART_H
#define __UART_H

#include "stm32f4xx.h"

/* ============================================================================
 *  调试串口（USART1，PA9 = TX，PA10 = RX，115200 8N1）
 *
 *  printf 已经重定向到这个口。多任务都会打印，所以 fputc 内部用互斥量串行化。
 * ========================================================================== */

#define UART_DEBUG          USART1

void Uart_Init(uint32_t baudrate);

void Uart_WriteByte(uint8_t byte);
void Uart_Write(const uint8_t *buf, uint32_t len);
void Uart_WriteString(const char *str);

/* 创建 printf 互斥量。在 Uart_Init() 之后、vTaskStartScheduler() 之前调用一次。
 * 不调用也能打印，只是多任务同时打印时输出可能互相踩。 */
void Uart_InitPrintfLock(void);

#endif /* __UART_H */
