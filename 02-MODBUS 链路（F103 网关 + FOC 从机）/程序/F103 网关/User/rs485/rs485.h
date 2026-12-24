#ifndef __RS485_H
#define __RS485_H

#include "sys.h"

/* ==========================================================================
 * RS485 —— USART2 + DE/RE 方向控制
 *
 *   PA2 = USART2_TX  -> 收发器 DI
 *   PA3 = USART2_RX  <- 收发器 RO
 *   PB10 = DE/RE     -> 1 = 发送（驱动总线）, 0 = 接收（高阻）
 *
 *   115200 8-N-1（Modbus RTU 用 8E1 也可以，但本工程两侧都按 8N1 配，
 *   改动只需同步 RS485_PARITY 一处）
 *
 * 本模块只做"字节搬运 + 方向控制"，不做帧解析：
 *   - 发送用查询（TXE 等，长度都很短，最多 260 字节 @115200 ≈ 23ms）
 *   - 接收用中断收进环形缓冲，主循环轮询
 *   - DE 切换严格在 TC（发送完成）之后，提前拉低会截断最后一个字节
 * ==========================================================================*/

#define RS485_USE_DE        1           /* 1 = 用 PB10 做 DE/RE */
#define RS485_DE_PORT       GPIOB
#define RS485_DE_PIN        GPIO_Pin_10
#define RS485_DE_CLK        RCC_APB2Periph_GPIOB

#define RS485_RX_BUF_SIZE   512         /* 接收环，必须 2 的幂 */
#define RS485_RX_BUF_MASK   (RS485_RX_BUF_SIZE - 1)

/* 接收环形缓冲（中断写、主循环读） */
extern volatile u8  rs485_rx_buf[RS485_RX_BUF_SIZE];
extern volatile u16 rs485_rx_head;
extern volatile u16 rs485_rx_tail;

extern volatile u32 rs485_rx_total;     /* 累计收字节 */
extern volatile u32 rs485_tx_total;     /* 累计发字节 */
extern volatile u32 rs485_rx_overflow;  /* 收环溢出次数 */

void RS485_Init(u32 bound);

/* 清空接收环（发请求前调用，丢掉上一个事务的残渣） */
void RS485_FlushRx(void);

/* 当前可读字节数 */
u16  RS485_Available(void);

/* 取一个字节（调用前先确保 Available()>0） */
u8   RS485_GetByte(void);

/* 阻塞发送（短帧），返回 0 成功。内部处理 DE 时序 */
u8   RS485_Send(const u8 *buf, u16 len);

/* 立刻把 DE 拉回接收态（异常恢复用） */
void RS485_SetRxMode(void);

#endif /* __RS485_H */
