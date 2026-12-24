/**
 ******************************************************************************
 * @file    bsp_uart1.c
 * @brief   USART1 (PA9/PA10) 调试打印与 256 B 无锁环形缓冲接收实现
 ******************************************************************************
 */

#include "bsp_uart1.h"
#include <stdio.h>

#define USART1_RX_BUF_SIZE  256u                    /* 必须为 2 的幂 */
#define USART1_RX_BUF_MASK  (USART1_RX_BUF_SIZE - 1u)

static volatile uint8_t  u1_rx_buf[USART1_RX_BUF_SIZE];
static volatile uint16_t u1_rx_head = 0u;           /* 中断写 */
static volatile uint16_t u1_rx_tail = 0u;           /* 主循环读 */

void USART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9,  GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
}

void USART1_RxEnable(void)
{
    NVIC_InitTypeDef nvic;

    u1_rx_head = 0u;
    u1_rx_tail = 0u;
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

int USART1_ReadByte(uint8_t *b)
{
    if (u1_rx_head == u1_rx_tail) {
        return 0;
    }

    *b = u1_rx_buf[u1_rx_tail];
    u1_rx_tail = (uint16_t)((u1_rx_tail + 1u) & USART1_RX_BUF_MASK);
    return 1;
}

void USART1_FlushRx(void)
{
    u1_rx_tail = u1_rx_head;
}

void USART1_RxIrqHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t  c    = (uint8_t)USART_ReceiveData(USART1);
        uint16_t next = (uint16_t)((u1_rx_head + 1u) & USART1_RX_BUF_MASK);

        if (next != u1_rx_tail) {
            u1_rx_buf[u1_rx_head] = c;
            u1_rx_head = next;
        }
    }

    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET) {
        (void)USART1->SR;
        (void)USART1->DR;
    }
}

int fputc(int ch, FILE *f)
{
    (void)f;

    while (USART_GetFlagStatus(DEBUG_USART, USART_FLAG_TC) == RESET) {
    }
    USART_SendData(DEBUG_USART, (uint8_t)ch);
    while (USART_GetFlagStatus(DEBUG_USART, USART_FLAG_TXE) == RESET) {
    }
    while (USART_GetFlagStatus(DEBUG_USART, USART_FLAG_TC) == RESET) {
    }
    return ch;
}
