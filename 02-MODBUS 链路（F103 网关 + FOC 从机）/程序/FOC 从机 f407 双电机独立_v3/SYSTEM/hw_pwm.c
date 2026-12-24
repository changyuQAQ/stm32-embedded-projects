/**
 * @file    hw_pwm.c
 * @brief   两轴三相 PWM + 电流采样触发
 *
 * ── PD14 为什么要先禁外部 SRAM ────────────────────────────────────────────
 *   PD14 同时是 FSMC_D0, 板上 IS62WV51216 的数据线。SRAM 若仍处于选中态, 它会
 *   在 D0 上驱动电平, 与 PWM 推挽输出直接顶牛。选中由 NE3(PG10)/NE4(PG12)
 *   决定, 而这两位复位后是浮空输入 —— 所以必须显式配成推挽输出并拉高。
 *   本工程不用 FSMC, 这里只是把"本来就没在用"变成可验证的显式状态。
 *
 * ── CH4 为什么是 PWM2 ────────────────────────────────────────────────────
 *   电流必须在零矢量期间采。TIM3 的三个通道被 PWM 占满, CH4 空着且没引到排针,
 *   正好用来产生采样触发。PWM1 在 CNT<CCR 时输出高, OC4REF 在 CCR 处下降;
 *   而 ADC 外部触发只认上升沿 -> 必须用 PWM2 把沿翻过来。写错的表现很隐蔽:
 *   ADC 一个沿都收不到, Samp_volts 永不更新, 看起来像"电流恒为 0"。
 */
#include "hw_pwm.h"
#include "hw_adc.h"
#include "hw_uart.h"

#define PWM_TIM_NUM   2u

/* 采样点在周期里的位置(计数)。3200 的来历见 hw_adc.h 的推导, 可用 'T d' 在线改。 */
static uint16_t s_sample_cnt = HW_ADC_SAMPLE_CNT;

/* 轴 -> 定时器。全工程只有这一处做这个映射 */
static TIM_TypeDef *const s_tim[PWM_TIM_NUM] = { TIM3, TIM4 };

static void pwm_base_init(TIM_TypeDef *tim)
{
    TIM_TimeBaseInitTypeDef tb;

    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = HW_PWM_ARR;
    tb.TIM_Prescaler         = 1 - 1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(tim, &tb);
    TIM_ARRPreloadConfig(tim, ENABLE);
}

static void pwm_channels_init(TIM_TypeDef *tim)
{
    TIM_OCInitTypeDef oc;

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;

    TIM_OC1Init(tim, &oc);
    TIM_OC2Init(tim, &oc);
    TIM_OC3Init(tim, &oc);
    TIM_OC1PreloadConfig(tim, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(tim, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(tim, TIM_OCPreload_Enable);
}

void hw_pwm_init(void)
{
    GPIO_InitTypeDef g;
    TIM_OCInitTypeDef oc;

    /* ---- A 轴: TIM3_CH1/2/3 = PC6/PC7/PC8 ---- */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOG |
                           RCC_AHB1Periph_GPIOD, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOC, &g);

    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource8, GPIO_AF_TIM3);

    pwm_base_init(TIM3);
    pwm_channels_init(TIM3);

    /* CH4: 只做内部采样触发, 不驱引脚 */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM2;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_OutputState = TIM_OutputState_Disable;
    oc.TIM_Pulse       = s_sample_cnt;
    TIM_OC4Init(TIM3, &oc);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);

    TIM_SelectOutputTrigger(TIM3, TIM_TRGOSource_OC4Ref);

    /* MSM 必须开: 否则 TRGO 走的是与计数器不完全同步的影子路径, 两个定时器的
     * 相位会随预装载时机漂移 —— 那样"采样点相对 M1 开关沿"就是随机相位, 等于没修。 */
    TIM_SelectMasterSlaveMode(TIM3, TIM_MasterSlaveMode_Enable);
    TIM_Cmd(TIM3, ENABLE);

    /* ---- B 轴: TIM4_CH1/2/3 = PD12/PD13/PD14 ---- */
    /* 先禁 SRAM(必须在配 PD14 之前), 见文件头 */
    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_12;      /* NE3 / NE4 */
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOG, &g);
    GPIO_SetBits(GPIOG, GPIO_Pin_10 | GPIO_Pin_12);

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOD, &g);

    GPIO_PinAFConfig(GPIOD, GPIO_PinSource12, GPIO_AF_TIM4);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource13, GPIO_AF_TIM4);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource14, GPIO_AF_TIM4);

    pwm_base_init(TIM4);
    pwm_channels_init(TIM4);

    /* TIM3 的更新事件作 ITR2 送进 TIM4, Reset 从模式 -> 相位差恒为 0。
     * 用 Reset 而不是 Trigger: Trigger 只是"等触发再启动", 之后各跑各的会累积相位。 */
    TIM_SelectInputTrigger(TIM4, TIM_TS_ITR2);
    TIM_SelectSlaveMode(TIM4, TIM_SlaveMode_Reset);
    TIM_Cmd(TIM4, ENABLE);
}

void hw_pwm_set_duty(uint8_t axis, float da, float db, float dc)
{
    TIM_TypeDef *tim = s_tim[axis & 1u];

    TIM_SetCompare1(tim, (uint32_t)(da * HW_PWM_PERIOD));
    TIM_SetCompare2(tim, (uint32_t)(db * HW_PWM_PERIOD));
    TIM_SetCompare3(tim, (uint32_t)(dc * HW_PWM_PERIOD));
}

void hw_pwm_set_sample_cnt(uint16_t cnt)
{
    if (cnt > HW_PWM_ARR) cnt = HW_PWM_ARR;

    s_sample_cnt = cnt;
    TIM_SetCompare4(TIM3, (uint32_t)cnt);       /* 立即生效, 不等预装载 */
}

uint16_t hw_pwm_sample_cnt(void)
{
    return s_sample_cnt;
}

/* 判据是死的: TIM4->CNT 必须永远等于 (TIM3->CNT - 采样点) mod 5250。
 * 对不上 = 从模式配错了, 这时换采样点不会有任何改善, 必须先修主从同步。 */
void hw_pwm_print_phase_diag(void)
{
    uint32_t c3  = TIM3->CNT;
    uint32_t c4  = TIM4->CNT;
    uint32_t per = HW_PWM_ARR + 1u;
    uint32_t exp = (c3 + per - s_sample_cnt) % per;
    int32_t  d   = (int32_t)c4 - (int32_t)exp;

    /* 环绕到 [-ARR/2, +ARR/2], 否则跨零点会显示成一个巨大的错位 */
    if (d >  (int32_t)(HW_PWM_ARR / 2u)) d -= (int32_t)per;
    if (d < -(int32_t)(HW_PWM_ARR / 2u)) d += (int32_t)per;

    hw_uart_printf("[ADC] sample@%u cnt (%.2f us)  scan %.1f us of %.2f us\r\n",
                   (unsigned)s_sample_cnt,
                   (double)s_sample_cnt * 62.5 / (double)per,
                   (double)HW_ADC_SCAN_US,
                   (double)per / 84.0);
    hw_uart_printf("[ADC] TIM3=%-6lu TIM4=%-6lu  expected TIM4=%-6lu  "
                   "phase err=%+ld cnt (%.2f us)\r\n",
                   (unsigned long)c3, (unsigned long)c4, (unsigned long)exp,
                   (long)d, (double)d * 62.5 / (double)per);
    hw_uart_printf("[ADC] DMA2_S0 NDTR=%lu (0/%u means a full scan pending); "
                   "Samp=%u,%u,%u,%u\r\n",
                   (unsigned long)DMA_GetCurrDataCounter(DMA2_Stream0),
                   (unsigned)HW_ADC_CH_NUM,
                   (unsigned)hw_adc_raw[0], (unsigned)hw_adc_raw[1],
                   (unsigned)hw_adc_raw[2], (unsigned)hw_adc_raw[3]);

    /* 门限不能设成"完全相等": 两次读 CNT 之间隔着十几条指令(实测恒定 +7 cnt)。
     * 真正的失锁是"每次读都不一样且在满量程乱跳", 不是恒定偏移。 */
    if (d > 16 || d < -16)
        hw_uart_puts("[ADC] *** TIM4 is NOT phase-locked to TIM3 -> the M1 leg "
                     "switches at a random count, so no sample point is quiet\r\n");
    else
        hw_uart_printf("[ADC] TIM4 is phase-locked to TIM3 (residual %+ld cnt is "
                       "software read latency, not a phase error)\r\n", (long)d);
}
