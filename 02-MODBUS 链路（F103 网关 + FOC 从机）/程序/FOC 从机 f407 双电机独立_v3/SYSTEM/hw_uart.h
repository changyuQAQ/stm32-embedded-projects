/**
 * @file    hw_uart.h
 * @brief   USART1 (PA9=TX / PA10=RX, 115200): 非阻塞发送 + 中断接收
 *
 * 为什么发送必须非阻塞:
 *   115200 下 1 字节约 87us, 一条 30 字符回显 = 2.6ms, 而主循环一轮只有 ~12us。
 *   在主循环里阻塞打印, Ts 就从 12us 跳到 2.6ms; 电角度按 pp*target*Ts 推进,
 *   打印一次就是一次电角度跳变。所以只往环形缓冲塞字节, 由 TXE 中断搬出去,
 *   塞不下就丢弃 —— 控制环永远不会被串口拖住。
 */
#ifndef HW_UART_H
#define HW_UART_H

#include "stm32f4xx.h"
#include <stdarg.h>

#define HW_UART_DEBUG   USART1

void     hw_uart_init(uint32_t baud);

/* 主循环里调一次: 把缓冲里的字节踢给中断(本身几乎不耗时) */
void     hw_uart_flush(void);

/* 取已收到的字节, 返回字节数(0 = 无数据)。buf 总会被 '\0' 结尾 */
int      hw_uart_read(char *buf, int maxlen);

/* 还要多少字节才能再塞一整帧 —— 给必须整帧原子写入的二进制输出用 */
uint16_t hw_uart_tx_free(void);

/**
 * @brief  等发送环吐空 + 最后一个字节真正移出(TC), 最多等 timeout_ms
 * @note   ★ 只在"马上就要复位/关机"这类一次性收尾时用。正常业务路径【绝不】调它:
 *         115200 下 100 字节 = 8.7ms, 在主循环里等就是一次电角度跳变。
 */
void     hw_uart_wait_tx_done(uint32_t timeout_ms);

void     hw_uart_putc(uint8_t c);
void     hw_uart_puts(const char *s);
void     hw_uart_printf(const char *fmt, ...);

/* USART1_IRQHandler 只调这一个入口(TXE 搬字节 + RXNE 收字节) */
void     hw_uart_isr(void);

#endif /* HW_UART_H */
