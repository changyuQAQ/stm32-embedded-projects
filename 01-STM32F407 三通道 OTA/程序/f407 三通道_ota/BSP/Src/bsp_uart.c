/**
 ******************************************************************************
 * @file    bsp_uart.c
 * @brief   参数化串口收发驱动 (USART1 / USART3) 与 fputc 实现
 ******************************************************************************
 */

#include "bsp_uart.h"
#include "bsp_clock.h"
#include <stdio.h>
#include <string.h>

/* 栈仅 0x400, 大接收缓冲一律放静态区 */
static uint8_t pc_buf[UART_XM_FRAME_SIZE];
static uint8_t esp_buf[UART_ESP_BUF_SIZE];

uart_port_t      uart_pc;
uart_port_t      uart_esp;
volatile uint8_t console_mirror = 0u;

__weak void Console_Mirror(uint8_t ch)
{
    (void)ch;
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

    if (console_mirror) {
        Console_Mirror((uint8_t)ch);
    }
    return ch;
}

void uart_pc_init(uint32_t baud)
{
    uart_init(&uart_pc, USART1, pc_buf, (uint16_t)UART_XM_FRAME_SIZE, 5u, baud);
}

void uart_esp_init(uint32_t baud)
{
    uart_init(&uart_esp, USART3, esp_buf, (uint16_t)UART_ESP_BUF_SIZE, 50u, baud);
}

void uart_init(uart_port_t *p, USART_TypeDef *reg, uint8_t *buf, uint16_t size,
               uint8_t gap_ms, uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    p->reg       = reg;
    p->buf       = buf;
    p->size      = size;
    p->len       = 0u;
    p->done      = 0u;
    p->last_tick = 0u;
    p->gap_ms    = gap_ms;

    if (reg == USART1) {
        /* PA9=TX, PA10=RX (APB2) */
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

        gpio.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
        gpio.GPIO_Mode  = GPIO_Mode_AF;
        gpio.GPIO_OType = GPIO_OType_PP;
        gpio.GPIO_PuPd  = GPIO_PuPd_UP;
        gpio.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(GPIOA, &gpio);
        GPIO_PinAFConfig(GPIOA, GPIO_PinSource9,  GPIO_AF_USART1);
        GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

        nvic.NVIC_IRQChannel                   = USART1_IRQn;
        nvic.NVIC_IRQChannelPreemptionPriority = 2;
    } else {
        /* PB10=TX, PB11=RX (APB1) */
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

        gpio.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
        gpio.GPIO_Mode  = GPIO_Mode_AF;
        gpio.GPIO_OType = GPIO_OType_PP;
        gpio.GPIO_PuPd  = GPIO_PuPd_UP;
        gpio.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(GPIOB, &gpio);
        GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);
        GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

        /* 抢占优先级 1: 高于 CAN RX0(2), 防止高速连发时丢字节 */
        nvic.NVIC_IRQChannel                   = USART3_IRQn;
        nvic.NVIC_IRQChannelPreemptionPriority = 1;
    }

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(reg, &usart);

    USART_ITConfig(reg, USART_IT_RXNE, ENABLE);
    USART_Cmd(reg, ENABLE);

    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd         = ENABLE;
    NVIC_Init(&nvic);
}

void uart_rx_isr(uart_port_t *p)
{
    uint8_t b = (uint8_t)USART_ReceiveData(p->reg);

    if (p->len < p->size) {
        p->buf[p->len++] = b;
        /* 收满整个缓冲立即切帧 (Xmodem-1K 正好 1029 B) */
        if (p->len >= p->size) {
            p->done = 1u;
        }
    }

    p->last_tick = GetTick();

    /* 溢出(ORE)必须显式读 SR + DR 清除, 否则 RXNE 锁死 */
    if (USART_GetFlagStatus(p->reg, USART_FLAG_ORE) != RESET) {
        (void)p->reg->SR;
        (void)p->reg->DR;
    }
}

void uart_poll_gap(uart_port_t *p)
{
    if ((p->len == 0u) || (p->done != 0u)) {
        return;
    }

    if ((uint32_t)(GetTick() - p->last_tick) >= (uint32_t)p->gap_ms) {
        p->done = 1u;
    }
}

uint16_t uart_take(uart_port_t *p, uint8_t *out, uint16_t max)
{
    uint16_t len;

    uart_poll_gap(p);

    if ((p->done == 0u) || (max == 0u)) {
        return 0u;
    }

    len = p->len;
    if (len > (uint16_t)(max - 1u)) {
        len = (uint16_t)(max - 1u);
    }

    memcpy(out, p->buf, len);
    out[len] = '\0';

    p->len  = 0u;
    p->done = 0u;

    return len;
}

void uart_write(uart_port_t *p, const uint8_t *d, uint16_t n)
{
    uint16_t i;

    for (i = 0u; i < n; i++) {
        while (USART_GetFlagStatus(p->reg, USART_FLAG_TXE) == RESET) {
        }
        USART_SendData(p->reg, d[i]);
    }
    while (USART_GetFlagStatus(p->reg, USART_FLAG_TC) == RESET) {
    }
}

void uart_flush(uart_port_t *p)
{
    p->len  = 0u;
    p->done = 0u;
}
