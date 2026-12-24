/**
 ******************************************************************************
 * @file    bsp_usart3.c
 * @brief   ESP8266 串口链路层实现: bsp_uart 实例 + 退回流缓冲
 ******************************************************************************
 */

#include "bsp_usart3.h"
#include <string.h>

static char         pb_buf[UART_PB_BUF_SIZE];
static volatile int pb_len = 0;

void USART3_Init(uint32_t baudrate)
{
    uart_esp_init(baudrate);
    pb_len = 0;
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
    return (int)uart_take(&uart_esp, (uint8_t *)buf, (uint16_t)maxlen);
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
    uart_flush(&uart_esp);
}

void UART_Reset(void)
{
    uart_flush(&uart_esp);
    pb_len = 0;
}

void USART3_SendString(const char *s)
{
    uart_write(&uart_esp, (const uint8_t *)s, (uint16_t)strlen(s));
}

void USART3_SendRaw(const uint8_t *data, uint16_t len)
{
    uart_write(&uart_esp, data, len);
}
