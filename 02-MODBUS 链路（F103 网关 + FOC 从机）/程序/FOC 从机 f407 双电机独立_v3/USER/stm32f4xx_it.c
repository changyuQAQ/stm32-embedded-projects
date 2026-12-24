/**
 ******************************************************************************
 * @file    stm32f4xx_it.c
 * @brief   中断向量
 *
 *  中断入口:
 *    SysTick   1ms 毫秒时基
 *    USART1    控制台收发(在 hw_uart.c 里)
 *    USART2    Modbus RTU 收发(在 portserial.c 里)
 *    TIM7      Modbus RTU 帧超时(在 porttimer.c 里)
 *    I2C1/2    AS5600 非阻塞读事务(在 hw_i2c.c 里)
 *  ADC 由 PWM 触发 + DMA 循环写入, 不占中断。
 ******************************************************************************
 */

#include "stm32f4xx_it.h"
#include "hw_board.h"

void NMI_Handler(void)        { }
void HardFault_Handler(void)  { while (1) { } }
void MemManage_Handler(void)  { while (1) { } }
void BusFault_Handler(void)   { while (1) { } }
void UsageFault_Handler(void) { while (1) { } }
void SVC_Handler(void)        { }
void DebugMon_Handler(void)   { }
void PendSV_Handler(void)     { }

void SysTick_Handler(void)
{
    hw_board_tick_isr();
}
