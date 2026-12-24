#include "uart.h"

#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* printf 互斥量。只有调度器跑起来、且不在中断里时才用（在中断里拿信号量会拦死） */
static SemaphoreHandle_t s_tx_lock = NULL;

void Uart_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef uart;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = TX，PA10 = RX，复用推挽 + 上拉 */
    gpio.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9,  GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    uart.USART_BaudRate            = baudrate;
    uart.USART_WordLength          = USART_WordLength_8b;
    uart.USART_StopBits            = USART_StopBits_1;
    uart.USART_Parity              = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART_DEBUG, &uart);

    USART_Cmd(UART_DEBUG, ENABLE);
}

void Uart_WriteByte(uint8_t byte)
{
    USART_SendData(UART_DEBUG, byte);
    while (USART_GetFlagStatus(UART_DEBUG, USART_FLAG_TXE) == RESET) {}
}

void Uart_Write(const uint8_t *buf, uint32_t len)
{
    if (buf == NULL) return;
    while (len--) {
        Uart_WriteByte(*buf++);
    }
}

void Uart_WriteString(const char *str)
{
    if (str == NULL) return;
    while (*str != '\0') {
        Uart_WriteByte((uint8_t)*str++);
    }
}

void Uart_InitPrintfLock(void)
{
    if (s_tx_lock == NULL) {
        s_tx_lock = xSemaphoreCreateMutex();
    }
}

/* ---- printf / scanf 重定向 -------------------------------------------- */

int fputc(int ch, FILE *f)
{
    (void)f;

    /* 三个条件同时满足才加锁：锁已创建、调度器在跑、当前不在中断上下文 */
    int locked = (s_tx_lock != NULL &&
                  xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
                  __get_IPSR() == 0);

    if (locked) {
        xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    }

    Uart_WriteByte((uint8_t)ch);

    if (locked) {
        xSemaphoreGive(s_tx_lock);
    }

    return ch;
}

int fgetc(FILE *f)
{
    (void)f;
    while (USART_GetFlagStatus(UART_DEBUG, USART_FLAG_RXNE) == RESET) {}
    return (int)USART_ReceiveData(UART_DEBUG);
}
