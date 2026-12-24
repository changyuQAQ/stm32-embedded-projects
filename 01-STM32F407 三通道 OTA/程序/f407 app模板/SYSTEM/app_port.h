/**
 ******************************************************************************
 * @file    app_port.h
 * @brief   APP 端口隔离层 —— 换芯片 / 换 HAL / 换 RTOS 时仅需替换 app_port.c
 *
 *  契约:
 *    - AppPort_Init()     初始化系统时钟、SysTick、USART1 非阻塞接收与 IWDG
 *    - AppPort_ReadByte() 绝不阻塞: 无数据立即返回 0
 *    - AppPort_Tick()     返回毫秒时基
 *    - AppPort_Poll()     主循环每圈调用一次的后台钩子 (自动喂狗)
 *    - AppPort_FeedDog()  长业务循环显式喂狗接口
 ******************************************************************************
 */

#ifndef _APP_PORT_H
#define _APP_PORT_H

#include "stm32f4xx.h"

#define APP_UART_BAUD       115200u

void     AppPort_Init(uint32_t baud);
int      AppPort_ReadByte(uint8_t *b);
uint32_t AppPort_Tick(void);
void     AppPort_Poll(void);
void     AppPort_FeedDog(void);

#endif /* _APP_PORT_H */
