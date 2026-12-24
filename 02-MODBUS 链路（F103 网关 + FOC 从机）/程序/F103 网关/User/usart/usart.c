#include "usart.h"
#include <stdio.h>

/* ==========================================================================
 * microlib / 标准库：关掉半主机，printf 走 fputc
 * ==========================================================================*/
#pragma import(__use_no_semihosting)

struct __FILE
{
    int handle;
};

FILE __stdout;

void _sys_exit(int x)
{
    x = x;
}

void _ttywrch(int ch)
{
    ch = ch;
}

/* ---------------------- USART1 发送环形缓冲（中断驱动） ---------------------- */
static volatile u8  s_tx_buf[DBG_TX_BUF_SIZE];
static volatile u16 s_tx_head = 0;      /* 写入位置 */
static volatile u16 s_tx_tail = 0;      /* 读出位置 */
static volatile u32 s_tx_total = 0;

static volatile u8  s_rx_buf[DBG_RX_BUF_SIZE];
static volatile u16 s_rx_head = 0;
static volatile u16 s_rx_tail = 0;
static volatile u32 s_rx_total = 0;

#define DBG_TX_EMPTY()   (s_tx_head == s_tx_tail)
#define DBG_TX_NEXT(p)   ((u16)(((p) + 1) & (DBG_TX_BUF_SIZE - 1)))

/*
 * 重定向 fputc 到 USART1：只往环形缓冲里塞，立刻返回。
 * 缓冲满 -> 丢弃该字符（不阻塞、不死等）。
 *
 * ★ 这里有一个必须关中断才能避开的竞态：
 *   ISR 发现缓冲空了，决定关掉 TXE 中断；如果主循环正好在"决定关"
 *   和"真的关"之间塞进新字符并打开 TXE，随后 ISR 的关闭会把它盖掉，
 *   那个字符就永远留在缓冲里发不出去 —— 表现为日志被截断、后半句
 *   跑到下一次打印里。所以"入队 + 打开 TXE"必须在同一个临界区里做完。
 */
int fputc(int ch, FILE *f)
{
    u16  next;
    u8   queued = 0;

    (void)f;

    __disable_irq();

    next = DBG_TX_NEXT(s_tx_head);
    if (next != s_tx_tail)
    {
        s_tx_buf[s_tx_head] = (u8)ch;
        s_tx_head = next;
        s_tx_total++;
        USART_ITConfig(USART1, USART_IT_TXE, ENABLE);   /* 启动发送 */
        queued = 1;
    }

    __enable_irq();

    (void)queued;
    return ch;
}

/* USART1 初始化：PA9(TX) / PA10(RX)，115200 8-N-1，中断收发 */
void uart_init(u32 bound)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9: 复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10: 浮空输入 */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = bound;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    /* 接收中断常开；发送中断由 fputc 按需打开 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/*
 * USART1 中断：发送缓冲（TXE）+ 接收（RXNE）
 *   TXE: 取一个字节写 DR；缓冲空了就关掉 TXE 中断，避免中断风暴
 *   RXNE: 收进 64 字节小环，主循环轮询取（PC 下发命令用）
 */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
    {
        if (!DBG_TX_EMPTY())
        {
            USART_SendData(USART1, s_tx_buf[s_tx_tail]);
            s_tx_tail = DBG_TX_NEXT(s_tx_tail);
        }
        else
        {
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        }
    }

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        u8  res = (u8)USART_ReceiveData(USART1);
        u16 next = (u16)((s_rx_head + 1) & (DBG_RX_BUF_SIZE - 1));

        if (next != s_rx_tail)
        {
            s_rx_buf[s_rx_head] = res;
            s_rx_head = next;
            s_rx_total++;
        }
    }
}

u8 dbg_rx_available(void)
{
    return (u8)(s_rx_head != s_rx_tail);
}

u8 dbg_rx_get(void)
{
    u8 ch;

    if (s_rx_head == s_rx_tail) return 0;

    ch = s_rx_buf[s_rx_tail];
    s_rx_tail = (u16)((s_rx_tail + 1) & (DBG_RX_BUF_SIZE - 1));
    return ch;
}

u32 dbg_rx_total(void)
{
    return s_rx_total;
}

u32 dbg_tx_total(void)
{
    return s_tx_total;
}

u16 dbg_tx_pending(void)
{
    if (s_tx_head >= s_tx_tail)
        return (u16)(s_tx_head - s_tx_tail);
    return (u16)(DBG_TX_BUF_SIZE - s_tx_tail + s_tx_head);
}
