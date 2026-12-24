#ifndef __USART_H
#define __USART_H

#include "sys.h"

/* ==========================================================================
 * USART1 —— 调试口 / 日志口
 *   PA9  = USART1_TX
 *   PA10 = USART1_RX
 *   115200 8-N-1
 *   板载 ST-Link 虚拟串口 = PC 侧 COM16
 *
 * printf 重定向到这里。发送走【中断 + 环形缓冲】，不阻塞主循环：
 * 网关主循环要保证 CAN 状态帧的节奏，任何 printf 都不能把循环拖住。
 * 缓冲满了直接丢字符（日志宁可丢，也不能卡住转发）。
 * ==========================================================================*/
#define DBG_TX_BUF_SIZE     512     /* 必须是 2 的幂 */
#define DBG_RX_BUF_SIZE     64

void uart_init(u32 bound);

/* --------------------- 调试口接收（PC 下发命令用） --------------------- */
/* 已收到的调试口字节数 / 取走一个字节（返回 0 表示没有数据） */
u8   dbg_rx_available(void);
u8   dbg_rx_get(void);
u32  dbg_rx_total(void);

/* 调试口上行负载统计（用于判断是否在往外喷日志） */
u32  dbg_tx_total(void);
u16  dbg_tx_pending(void);

#endif /* __USART_H */
