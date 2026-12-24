/**
 * @file    hw_adc.c
 * @brief   ADC1 四通道 + DMA2 循环采样 + 相电流换算
 */

#include "hw_adc.h"

#define ADC_V_PER_LSB   0.00080586f                  /* 3.3V / 4096 */
#define SHUNT_OHM       0.01f
#define AMP_GAIN        50.0f
#define AMP_PER_VOLT    (1.0f / (SHUNT_OHM * AMP_GAIN))   /* 2.0 A/V */
#define CAL_SAMPLES     512u                          /* 0.5s @1kHz */
#define DMA_WAIT_GUARD  200000u

uint16_t hw_adc_raw[HW_ADC_CH_NUM];

/* 每路自己的零漂(V)。两颗 INA240 的失调不相关, 用 A 的偏置去算 B 的电流
 * 会带一个固定的假直流, 直接影响电流环稳态误差。 */
static float s_offset[HW_ADC_CH_NUM];

void hw_adc_init(void)
{
    GPIO_InitTypeDef      g;
    ADC_CommonInitTypeDef common;
    ADC_InitTypeDef       adc;
    DMA_InitTypeDef       dma;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2 | RCC_AHB1Periph_GPIOA |
                           RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);

    g.GPIO_Mode = GPIO_Mode_AN;
    g.GPIO_PuPd = GPIO_PuPd_NOPULL;
    g.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOB, &g);                       /* PB0/PB1  -> IN8/IN9  */
    g.GPIO_Pin  = GPIO_Pin_6;
    GPIO_Init(GPIOA, &g);                       /* PA6      -> IN6     */
    g.GPIO_Pin  = GPIO_Pin_3;
    GPIO_Init(GPIOC, &g);                       /* PC3      -> IN13    */

    /* DMA2 Stream0 / Channel0: F4 的 ADC1 只挂在 DMA2 上 */
    DMA_DeInit(DMA2_Stream0);
    dma.DMA_Channel            = DMA_Channel_0;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    dma.DMA_Memory0BaseAddr    = (uint32_t)hw_adc_raw;
    dma.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize         = HW_ADC_CH_NUM;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_HalfFull;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_MemoryBurst_Single;
    DMA_Init(DMA2_Stream0, &dma);

    /* PCLK2 = 84MHz, /4 = 21MHz (ADC 上限 36MHz) */
    common.ADC_Mode             = ADC_Mode_Independent;
    common.ADC_Prescaler        = ADC_Prescaler_Div4;
    common.ADC_DMAAccessMode    = ADC_DMAAccessMode_Disabled;
    common.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInit(&common);

    /* 触发源 T3_TRGO: 每个 PWM 周期在采样点扫一轮, 不再自由跑 */
    adc.ADC_Resolution           = ADC_Resolution_12b;
    adc.ADC_ScanConvMode         = ENABLE;
    adc.ADC_ContinuousConvMode   = DISABLE;
    adc.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_Rising;
    adc.ADC_ExternalTrigConv     = ADC_ExternalTrigConv_T3_TRGO;
    adc.ADC_DataAlign            = ADC_DataAlign_Right;
    adc.ADC_NbrOfConversion      = HW_ADC_CH_NUM;
    ADC_Init(ADC1, &adc);

    /* 扫描顺序必须与 hw_adc_raw[] 下标严格对应。
     * 28 周期不是"图快": 总窗口 7.6us 必须整个落在零矢量内, 而 15 周期(5.1us)
     * 对 INA240 在共模跳变后的建立来说太短, 实测残余偏大。 */
    ADC_RegularChannelConfig(ADC1, ADC_Channel_8,  1, ADC_SampleTime_28Cycles);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_9,  2, ADC_SampleTime_28Cycles);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_6,  3, ADC_SampleTime_28Cycles);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_13, 4, ADC_SampleTime_28Cycles);

    /* CR2.DDS: 每次扫描后继续发 DMA 请求。只开循环 DMA 不够 —— 实测漏这一位
     * 会让 DMA 只搬一轮就停, 而 ADC 还在转, 于是电流读数永远停在第一批样本上。 */
    ADC_DMARequestAfterLastTransferCmd(ADC1, ENABLE);

    DMA_Cmd(DMA2_Stream0, ENABLE);
    ADC_DMACmd(ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);
    /* 不调 ADC_SoftwareStartConv(): 转换由 TIM3_TRGO 触发, 软件启动会多出一个
     * 没和 PWM 对齐的样本 —— 正好是要消灭的那种。 */
}

/* 等一轮新扫描。返回 1 = 有新样本, 0 = 超时(绝不长等) */
static uint8_t adc_wait_sample(void)
{
    uint16_t c0 = (uint16_t)DMA_GetCurrDataCounter(DMA2_Stream0);
    uint32_t guard = 0;

    while ((uint16_t)DMA_GetCurrDataCounter(DMA2_Stream0) == c0)
    {
        if (++guard > DMA_WAIT_GUARD) return 0u;
    }
    return 1u;
}

/* 零漂标定: 求各通道的静态偏置。
 * 必须在【与运行期同一采样路径】上取样本 —— 紧循环连读 1000 次 Samp_volts
 * 读到的是同一个值("平均 1000 次"等于"取 1 次"), 那是第一版的老病灶。
 * 等不到新样本时降级为"取当前值", 板子必须能起来。 */
void hw_adc_calibrate(void)
{
    float    sum[HW_ADC_CH_NUM];
    uint32_t k, i;
    uint8_t  alive = 0u;

    for (k = 0u; k < HW_ADC_CH_NUM; k++) sum[k] = 0.0f;

    for (k = 0u; k < 8u; k++)
    {
        if (adc_wait_sample()) { alive = 1u; break; }
    }

    for (i = 0u; i < CAL_SAMPLES; i++)
    {
        if (alive && !adc_wait_sample()) alive = 0u;   /* 中途停了, 后面按降级处理 */

        for (k = 0u; k < HW_ADC_CH_NUM; k++)
            sum[k] += (float)hw_adc_raw[k] * ADC_V_PER_LSB;
    }

    for (k = 0u; k < HW_ADC_CH_NUM; k++)
        s_offset[k] = sum[k] / (float)CAL_SAMPLES;
}

hw_phase_t hw_adc_phase(uint8_t axis)
{
    hw_phase_t p;
    uint8_t    ia = (uint8_t)((axis & 1u) * 2u);      /* A 轴 [0][1], B 轴 [2][3] */
    float      ua = (float)hw_adc_raw[ia]     * ADC_V_PER_LSB - s_offset[ia];
    float      ub = (float)hw_adc_raw[ia + 1] * ADC_V_PER_LSB - s_offset[ia + 1];

    /* 两路采样电阻都是低端接法 + INA240 反相, 所以符号为负 */
    p.ua = ua;
    p.ub = ub;
    p.ia = ua * -AMP_PER_VOLT;
    p.ib = ub * -AMP_PER_VOLT;
    return p;
}

void hw_adc_add_offset(uint8_t axis, float da, float db)
{
    uint8_t ia = (uint8_t)((axis & 1u) * 2u);

    s_offset[ia]      += da;
    s_offset[ia + 1]  += db;
}
