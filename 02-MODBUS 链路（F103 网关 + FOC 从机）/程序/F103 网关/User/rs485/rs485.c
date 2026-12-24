#include "rs485.h"

/* ==========================================================================
 * RS485 (USART2)：PA2=TX, PA3=RX, PB10=DE/RE
 *
 * 为什么 DE 必须在 TC 之后才拉低：
 *   TXE 只表示"数据搬进移位寄存器了"，最后一个字节的停止位可能还在线上。
 *   提前把 DE 拉低 -> 收发器立刻变高阻 -> 从机收到半个字节 -> CRC 必错。
 *   这是 485 最常见、最难查的坑，所以下面一定等 TC。
 *
 * 为什么接收要开中断：
 *   主循环要同时跑 CAN 和 485。485 应答可能在任意时刻到，
 *   靠轮询会把字节漏掉（115200 下一个字节 ~87us，主循环一圈可能更久）。
 * ==========================================================================*/

volatile u8  rs485_rx_buf[RS485_RX_BUF_SIZE];
volatile u16 rs485_rx_head = 0;
volatile u16 rs485_rx_tail = 0;

volatile u32 rs485_rx_total = 0;
volatile u32 rs485_tx_total = 0;
volatile u32 rs485_rx_overflow = 0;

#if RS485_USE_DE
#define RS485_DE_TX()   GPIO_SetBits(RS485_DE_PORT, RS485_DE_PIN)
#define RS485_DE_RX()   GPIO_ResetBits(RS485_DE_PORT, RS485_DE_PIN)
#else
#define RS485_DE_TX()   do { } while (0)
#define RS485_DE_RX()   do { } while (0)
#endif

void RS485_Init(u32 bound)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* 时钟：GPIOA(APB2) + PB10 所在 GPIOB(APB2) + USART2(APB1) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA
#if RS485_USE_DE
                           | RS485_DE_CLK
#endif
                           , ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2 = USART2_TX，复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA3 = USART2_RX，浮空输入（收发器 RO 会驱动，不要上拉抢） */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

#if RS485_USE_DE
    /* PB10 = DE/RE，推挽输出，上电默认接收态（高阻，不抢总线） */
    GPIO_InitStructure.GPIO_Pin   = RS485_DE_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RS485_DE_PORT, &GPIO_InitStructure);
    RS485_DE_RX();
#endif

    /* USART2：8 数据位 / 1 停止位 / 无校验 / 无流控 */
    USART_InitStructure.USART_BaudRate            = bound;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStructure);

    /* 接收中断：主循环轮询环形缓冲 */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);
}

/* USART2 中断：只收字节进环，绝不在这里做事务逻辑 */
void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        u8  res  = (u8)USART_ReceiveData(USART2);
        u16 next = (u16)((rs485_rx_head + 1) & RS485_RX_BUF_MASK);

        rs485_rx_total++;

        if (next == rs485_rx_tail)
        {
            rs485_rx_overflow++;        /* 环满：丢新字节，保留旧数据 */
            return;
        }

        rs485_rx_buf[rs485_rx_head] = res;
        rs485_rx_head = next;
    }

    /* 清错误标志，否则 ORE 会让 RXNE 永久失效 */
    if (USART_GetFlagStatus(USART2, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART2);
    }
}

void RS485_FlushRx(void)
{
    /* 中断里会写 head，这里只把 tail 追上去；短暂关中断保证原子 */
    USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
    rs485_rx_tail = rs485_rx_head;
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
}

u16 RS485_Available(void)
{
    return (u16)((rs485_rx_head - rs485_rx_tail) & RS485_RX_BUF_MASK);
}

u8 RS485_GetByte(void)
{
    u8 ch;

    if (rs485_rx_head == rs485_rx_tail) return 0;

    ch = rs485_rx_buf[rs485_rx_tail];
    rs485_rx_tail = (u16)((rs485_rx_tail + 1) & RS485_RX_BUF_MASK);
    return ch;
}

/*
 * 发送：DE=1 -> 逐字节等 TXE 写 DR -> 等 TC -> DE=0
 * 这段时间总线归我们独占，主循环被占住；Modbus 帧最长 260 字节，
 * 115200 下约 23ms，属于可接受范围（CAN 状态帧 1 秒一次，不会漏）。
 */
u8 RS485_Send(const u8 *buf, u16 len)
{
    u16 i;
    u32 guard;

    if (len == 0) return 0;

    RS485_DE_TX();

    for (i = 0; i < len; i++)
    {
        guard = 0;
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
        {
            if (++guard > 1000000u) { RS485_DE_RX(); return 1; }
        }
        USART_SendData(USART2, buf[i]);
    }

    guard = 0;
    while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET)
    {
        if (++guard > 1000000u) { RS485_DE_RX(); return 2; }
    }

    RS485_DE_RX();
    rs485_tx_total += len;
    return 0;
}

void RS485_SetRxMode(void)
{
    RS485_DE_RX();
}
