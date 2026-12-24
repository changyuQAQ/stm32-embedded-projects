#ifndef __BSP_LED_H
#define __BSP_LED_H

#include "stm32f10x.h"

/*
 * F103C8T6 最小系统核心板:
 *   LED1 = PC13 (低电平点亮)
 *   PA2/PA3 在本工程中用作 USART2(RS485)，不再当 LED 使用。
 */
#define LED1_GPIO_PORT      GPIOC
#define LED1_GPIO_CLK       RCC_APB2Periph_GPIOC
#define LED1_GPIO_PIN       GPIO_Pin_13

#define LED1_TOGGLE         { LED1_GPIO_PORT->ODR ^= LED1_GPIO_PIN; }
#define LED1_ON             { LED1_GPIO_PORT->BRR = LED1_GPIO_PIN; }   /* 低电平亮 */
#define LED1_OFF            { LED1_GPIO_PORT->BSRR = LED1_GPIO_PIN; }

void LED_GPIO_Config(void);

#endif /* __BSP_LED_H */
