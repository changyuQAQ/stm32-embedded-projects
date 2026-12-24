/**
 * @file    foc_time.c
 * @brief   TIM2 1MHz 自由运行计数器
 */

#include "foc_time.h"

void foc_time_init(void)
{
    TIM_TimeBaseInitTypeDef t;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    t.TIM_Prescaler         = 84 - 1;        /* 84MHz / 84 = 1MHz */
    t.TIM_CounterMode       = TIM_CounterMode_Up;
    t.TIM_Period            = 0xFFFFFFFF;
    t.TIM_ClockDivision     = TIM_CKD_DIV1;
    t.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &t);

    TIM_SetCounter(TIM2, 0);
    TIM_Cmd(TIM2, ENABLE);
}

uint32_t foc_time_us(void)
{
    return TIM2->CNT;
}

float foc_time_dt(uint32_t now_us, uint32_t last_us)
{
    return (float)(uint32_t)(now_us - last_us) * 1e-6f;
}
