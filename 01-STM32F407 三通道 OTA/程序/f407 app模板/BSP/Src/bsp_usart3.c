/**
 ******************************************************************************
 * @file    bsp_usart3.c
 * @brief   ESP8266 串口驱动实现 (USART3 + 50 ms 帧间隔切帧 + 退回流)
 ******************************************************************************
 */

#include "bsp_usart3.h"
#include <string.h>

static char         rx_buf[UART3_RX_BUF_SIZE];
static volatile int rx_len   = 0;
static volatile int rx_timer = 0;
static volatile int rx_done  = 0;

static char         pb_buf[UART3_RX_BUF_SIZE];
static volatile int pb_len   = 0;

void USART3_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    rx_len   = 0;
    rx_timer = 0;
    rx_done  = 0;
    pb_len   = 0;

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

    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel                   = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART3, ENABLE);
}

void USART3_RxIrqHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) {
        char c = (char)USART_ReceiveData(USART3);

        if (rx_len < (int)(UART3_RX_BUF_SIZE - 1u)) {
            rx_buf[rx_len++] = c;
        }
        rx_timer = 0;
    }

    if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET) {
        (void)USART3->SR;
        (void)USART3->DR;
    }
}

void UART1msTick(void)
{
    if ((rx_len > 0) && (!rx_done)) {
        if (++rx_timer >= (int)UART3_FRAME_GAP_MS) {
            rx_done = 1;
        }
    }
}

int UART_GetFrame(char *buf, int maxlen)
{
    int len;

    if (maxlen <= 1) {
        return 0;
    }

    if (pb_len > 0) {
        len = pb_len;
        if (len >= maxlen) {
            len = maxlen - 1;
        }

        memcpy(buf, pb_buf, (size_t)len);
        buf[len] = '\0';

        pb_len -= len;
        if (pb_len > 0) {
            memmove(pb_buf, &pb_buf[len], (size_t)pb_len);
        }
        return len;
    }

    return UART_GetFrameRaw(buf, maxlen);
}

int UART_GetFrameRaw(char *buf, int maxlen)
{
    int len;

    if (!rx_done || (maxlen <= 1)) {
        return 0;
    }

    rx_done = 0;
    len     = rx_len;
    if (len >= maxlen) {
        len = maxlen - 1;
    }

    memcpy(buf, rx_buf, (size_t)len);
    buf[len] = '\0';

    rx_len   = 0;
    rx_timer = 0;
    return len;
}

void UART_PushBack(const char *data, int len)
{
    int room = (int)sizeof(pb_buf) - pb_len;

    if ((len <= 0) || (data == NULL)) {
        return;
    }

    if (len > room) {
        len = room;
    }
    if (len <= 0) {
        return;
    }

    memcpy(&pb_buf[pb_len], data, (size_t)len);
    pb_len += len;
}

void UART_FlushRx(void)
{
    rx_len   = 0;
    rx_timer = 0;
    rx_done  = 0;
}

void UART_Reset(void)
{
    UART_FlushRx();
    pb_len = 0;
}

static void send_char(char c)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET) {
    }
    USART_SendData(USART3, (uint16_t)c);
}

void USART3_SendString(const char *s)
{
    while (*s != '\0') {
        send_char(*s++);
    }
    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET) {
    }
}

void USART3_SendRaw(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    for (i = 0u; i < len; i++) {
        send_char((char)data[i]);
    }
    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET) {
    }
}
