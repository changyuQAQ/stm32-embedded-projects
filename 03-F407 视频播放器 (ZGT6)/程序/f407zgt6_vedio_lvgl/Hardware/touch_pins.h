#ifndef __TOUCH_PINS_H
#define __TOUCH_PINS_H

#include "stm32f4xx.h"

/* ============================================================================
 *  KF56-10 冠军板触摸排针内部引脚宏（电容 I2C 与电阻 XPT2046 复用）
 *    PB0  = SCL / T_SCK
 *    PF11 = SDA / T_MOSI
 *    PB2  = T_MISO (仅电阻屏)
 *    PC13 = RST / T_CS
 *    PB1  = INT / T_PEN (低电平有效)
 * ========================================================================== */

#define TP_SCL_H()      (GPIOB->BSRR = GPIO_Pin_0)
#define TP_SCL_L()      (GPIOB->BSRR = ((uint32_t)GPIO_Pin_0 << 16))
#define TP_SDA_H()      (GPIOF->BSRR = GPIO_Pin_11)
#define TP_SDA_L()      (GPIOF->BSRR = ((uint32_t)GPIO_Pin_11 << 16))
#define TP_SDA_IN_RD()  ((GPIOF->IDR & GPIO_Pin_11) != 0u)

#define TP_CS_H()       (GPIOC->BSRR = GPIO_Pin_13)
#define TP_CS_L()       (GPIOC->BSRR = ((uint32_t)GPIO_Pin_13 << 16))
#define TP_MISO_RD()    ((GPIOB->IDR & GPIO_Pin_2) != 0u)
#define TP_PEN_DOWN()   ((GPIOB->IDR & GPIO_Pin_1) == 0u)

static __inline void tp_sda_out(void)
{
    GPIOF->MODER = (GPIOF->MODER & ~(3u << (11u * 2u))) | (1u << (11u * 2u));
}

static __inline void tp_sda_in(void)
{
    GPIOF->MODER = (GPIOF->MODER & ~(3u << (11u * 2u)));
}

#endif /* __TOUCH_PINS_H */
