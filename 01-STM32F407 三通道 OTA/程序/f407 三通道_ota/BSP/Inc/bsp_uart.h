/**
 ******************************************************************************
 * @file    bsp_uart.h
 * @brief   参数化串口收发驱动 (USART1 / USART3 共用) 与 printf 重定向
 *
 *  两个固定实例:
 *    uart_pc  : USART1 (PA9/PA10),  1029 B 缓冲,  5 ms 帧间隔 (PC 命令行 / Xmodem-1K)
 *    uart_esp : USART3 (PB10/PB11), 3072 B 缓冲, 50 ms 帧间隔 (ESP8266 AT + +IPD)
 *
 *  控制台镜像 (R8):
 *    printf -> fputc 永远输出至 USART1; 当 console_mirror == 1 时同步回调
 *    Console_Mirror(ch) (弱符号默认空实现, 由 APP/Src/wifi_ota.c 覆盖)。
 ******************************************************************************
 */

#ifndef _BSP_UART_H
#define _BSP_UART_H

#include "stm32f4xx.h"

#define DEBUG_USART             USART1

/* Xmodem-1K 单帧长度: STX(1) + seq(1) + ~seq(1) + data(1024) + CRC16(2) = 1029 */
#define UART_XM_FRAME_SIZE      1029u

/* ESP8266 单帧上限: "+IPD,0,1039:" + 1039 B + SEND OK 合帧余量 */
#define UART_ESP_BUF_SIZE       3072u

typedef struct {
    USART_TypeDef    *reg;          /* USART1 / USART3 */
    uint8_t          *buf;          /* 接收缓冲 (静态分配) */
    uint16_t          size;         /* 缓冲容量 */
    volatile uint16_t len;          /* 本帧已收字节数 */
    volatile uint8_t  done;         /* 1 = 一帧收完, 待取走 */
    volatile uint32_t last_tick;    /* 最近收到字节的 ms 时刻 */
    uint8_t           gap_ms;       /* 静默超过该时长即判定一帧结束 */
} uart_port_t;

extern uart_port_t      uart_pc;
extern uart_port_t      uart_esp;

/* 控制台镜像开关: 仅 WiFi 交互会话期间置 1, 二进制传输期间必须清 0 */
extern volatile uint8_t console_mirror;

/**
 * @brief  控制台镜像钩子 (__weak 默认空实现, 由 wifi_ota.c 覆盖)
 */
void Console_Mirror(uint8_t ch);

void     uart_pc_init(uint32_t baud);
void     uart_esp_init(uint32_t baud);
void     uart_init(uart_port_t *p, USART_TypeDef *reg, uint8_t *buf, uint16_t size,
                   uint8_t gap_ms, uint32_t baud);

void     uart_rx_isr(uart_port_t *p);
void     uart_poll_gap(uart_port_t *p);
uint16_t uart_take(uart_port_t *p, uint8_t *out, uint16_t max);
void     uart_write(uart_port_t *p, const uint8_t *d, uint16_t n);
void     uart_flush(uart_port_t *p);

#endif /* _BSP_UART_H */
