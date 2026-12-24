/**
 ******************************************************************************
 * @file    bsp_usart3.h
 * @brief   ESP8266 串口链路层 (USART3: PB10/PB11) —— 建立在 bsp_uart 之上 + 退回流
 *
 *  双消费者语义:
 *    - bsp_esp8266.c AT 应答等待 -> UART_GetFrameRaw() + UART_PushBack()
 *    - wifi_ota.c    +IPD 数据流 -> UART_GetFrame() (先吐退回流再吐接收缓冲)
 ******************************************************************************
 */

#ifndef _BSP_USART3_H
#define _BSP_USART3_H

#include "stm32f4xx.h"
#include "bsp_uart.h"

#define UART_PB_BUF_SIZE        3072u
#define UART3_RX_BUF_SIZE       UART_ESP_BUF_SIZE
#define UART3_FRAME_GAP_MS      50u

void USART3_Init(uint32_t baudrate);
void USART3_SendString(const char *s);
void USART3_SendRaw(const uint8_t *data, uint16_t len);

int  UART_GetFrame(char *buf, int maxlen);
int  UART_GetFrameRaw(char *buf, int maxlen);
void UART_PushBack(const char *data, int len);
void UART_FlushRx(void);
void UART_Reset(void);

#endif /* _BSP_USART3_H */
