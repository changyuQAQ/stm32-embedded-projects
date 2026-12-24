/**
 ******************************************************************************
 * @file    bsp_usart3.h
 * @brief   ESP8266 串口驱动 (USART3: PB10=TX, PB11=RX, 115200 8N1) + 退回流
 *
 *  说明: USART3_IRQHandler 由 USER/stm32f4xx_it.c 派发至 USART3_RxIrqHandler(),
 *        当 APP_USE_WIFI == 0 时链接器借助 --split_sections 自动剥离本模块, 零 RAM 占用。
 ******************************************************************************
 */

#ifndef _BSP_USART3_H
#define _BSP_USART3_H

#include "stm32f4xx.h"

#define UART3_RX_BUF_SIZE       3072u
#define UART3_FRAME_GAP_MS      50u

void USART3_Init(uint32_t baudrate);
void USART3_RxIrqHandler(void);
void UART1msTick(void);

void USART3_SendString(const char *s);
void USART3_SendRaw(const uint8_t *data, uint16_t len);

int  UART_GetFrame(char *buf, int maxlen);
int  UART_GetFrameRaw(char *buf, int maxlen);
void UART_PushBack(const char *data, int len);
void UART_FlushRx(void);
void UART_Reset(void);

#endif /* _BSP_USART3_H */
