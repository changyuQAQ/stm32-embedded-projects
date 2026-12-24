/**
 * @file    hw_uart.c
 * @brief   USART1: 非阻塞发送(环形缓冲 + TXE 中断) / 中断接收
 */

#include "hw_uart.h"
#include "hw_board.h"                   /* hw_board_ms: wait_tx_done 的超时基准 */
#include <stdio.h>
#include <string.h>

/* 4096: 必须放得下一整份状态上报 + 帮助页。
 * 曾用 1024, 'H'+'G' 一起打就写满, 写满后开始静默丢字节 —— 输出被截断在中间,
 * "没看到那一行" 会被误判成 "固件没走到那一步"。 */
#define TX_RING_SIZE   4096u
#define RX_BUF_SIZE    256u
#define FMT_BUF_SIZE   192u

static volatile uint8_t  s_tx[TX_RING_SIZE];
static volatile uint16_t s_tx_head = 0;
static volatile uint16_t s_tx_tail = 0;
static volatile uint32_t s_tx_drop = 0;

static char          s_rx[RX_BUF_SIZE];
static volatile int  s_rx_len = 0;

/* --------------------------------------------------------------------------
 *  发送: 单生产者(主循环) / 单消费者(中断), 不用关中断
 *    生产者只改 head, 且先写数据再改 head; 消费者只改 tail。16 位对齐变量的
 *    单次读写是原子的。
 * -------------------------------------------------------------------------- */

static void tx_push(uint8_t c)
{
    uint16_t next = (uint16_t)((s_tx_head + 1u) % TX_RING_SIZE);

    if (next == s_tx_tail)              /* 满: 丢弃, 绝不阻塞 */
    {
        s_tx_drop++;
        return;
    }
    s_tx[s_tx_head] = c;
    s_tx_head = next;

    /* 每塞一个字节就踢一次: 代价是一条写 CR1, 换来"字符一进环就开始发" */
    if (s_tx_tail != s_tx_head)
        USART_ITConfig(HW_UART_DEBUG, USART_IT_TXE, ENABLE);
}

void hw_uart_isr(void)
{
    if (USART_GetITStatus(HW_UART_DEBUG, USART_IT_TXE) != RESET)
    {
        /* 环空就关中断源, 否则 TXE 一直置位会把自己的中断打成死循环 */
        if (s_tx_tail == s_tx_head)
        {
            USART_ITConfig(HW_UART_DEBUG, USART_IT_TXE, DISABLE);
        }
        else
        {
            USART_SendData(HW_UART_DEBUG, (uint8_t)s_tx[s_tx_tail]);
            s_tx_tail = (uint16_t)((s_tx_tail + 1u) % TX_RING_SIZE);

            if (s_tx_tail == s_tx_head)
                USART_ITConfig(HW_UART_DEBUG, USART_IT_TXE, DISABLE);
        }
    }

    if (USART_GetITStatus(HW_UART_DEBUG, USART_IT_RXNE) != RESET)
    {
        char c = (char)USART_ReceiveData(HW_UART_DEBUG);

        if (s_rx_len < (int)RX_BUF_SIZE - 1)
            s_rx[s_rx_len++] = c;       /* 满了就丢新字节, 由主循环取走后腾空间 */
    }

    /* 清 ORE: 不清的话接收会永久停住 */
    if (USART_GetFlagStatus(HW_UART_DEBUG, USART_FLAG_ORE) != RESET)
    {
        (void)HW_UART_DEBUG->SR;
        (void)HW_UART_DEBUG->DR;
    }
}

void hw_uart_flush(void)
{
    if (s_tx_tail != s_tx_head)
        USART_ITConfig(HW_UART_DEBUG, USART_IT_TXE, ENABLE);
}

uint16_t hw_uart_tx_free(void)
{
    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;
    uint16_t used = (uint16_t)((head + TX_RING_SIZE - tail) % TX_RING_SIZE);

    return (uint16_t)(TX_RING_SIZE - 1u - used);
}

void hw_uart_wait_tx_done(uint32_t timeout_ms)
{
    uint32_t t0 = hw_board_ms();

    /* 两个条件缺一不可:
     *   环空(tail == head)      —— 所有字节都已交给外设
     *   TC = 1                  —— 最后一个字节已经真正移出移位寄存器
     * 只看环空会漏掉"最后 1~2 个字节还在移位寄存器里"的情况, 此时复位就丢尾巴 ——
     * 而丢的恰恰是"接下来还要再发一次 oottaa"这句提示。 */
    while (s_tx_tail != s_tx_head ||
           USART_GetFlagStatus(HW_UART_DEBUG, USART_FLAG_TC) == RESET)
    {
        hw_uart_flush();                    /* 环里还有: 确保 TXE 中断开着 */

        if ((hw_board_ms() - t0) > timeout_ms)
        {
            break;                          /* 超时就走, 绝不死等 */
        }
    }
}

void hw_uart_putc(uint8_t c)
{
    tx_push(c);
}

void hw_uart_puts(const char *s)
{
    while (s && *s) tx_push((uint8_t)*s++);
}

void hw_uart_printf(const char *fmt, ...)
{
    /* 缓冲必须 static: 栈只有 1KB, 而调用链可能已经很深。
     * 截断时必须留痕 —— 悄悄少给数据会让排查方向整个错掉。 */
    static char s_fmt[FMT_BUF_SIZE];
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(s_fmt, sizeof(s_fmt), fmt, ap);
    va_end(ap);

    if (n < 0) return;
    if (n >= (int)sizeof(s_fmt))
    {
        s_fmt[sizeof(s_fmt) - 1] = '\0';
        hw_uart_puts(s_fmt);
        hw_uart_puts("...[TRUNCATED]");
        return;
    }
    hw_uart_puts(s_fmt);
}

/* --------------------------------------------------------------------------
 *  接收
 * -------------------------------------------------------------------------- */

int hw_uart_read(char *buf, int maxlen)
{
    int len;

    if (s_rx_len == 0 || maxlen < 2) return 0;

    __disable_irq();
    len = s_rx_len;
    if (len > maxlen - 1) len = maxlen - 1;
    memcpy(buf, s_rx, (size_t)len);
    buf[len] = '\0';

    s_rx_len -= len;                    /* 剩下的前移, 不丢字节 */
    if (s_rx_len > 0)
        memmove(s_rx, &s_rx[len], (size_t)s_rx_len);
    __enable_irq();

    return len;
}

/* 中断向量入口。★ 必须存在: RXNE/TXE 一旦使能, 少了它内核会跳到 startup 里的
 * 弱定义死循环, 表现为"收到第一个字节就卡死"。 */
void USART1_IRQHandler(void)
{
    hw_uart_isr();
}

void hw_uart_init(uint32_t baud)
{
    GPIO_InitTypeDef  g;
    USART_InitTypeDef u;
    NVIC_InitTypeDef  n;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    g.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &g);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9,  GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    u.USART_BaudRate            = baud;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(HW_UART_DEBUG, &u);
    USART_Cmd(HW_UART_DEBUG, ENABLE);

    s_rx_len = 0;
    USART_ITConfig(HW_UART_DEBUG, USART_IT_RXNE, ENABLE);

    n.NVIC_IRQChannel                   = USART1_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 2;
    n.NVIC_IRQChannelSubPriority        = 0;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);
}
