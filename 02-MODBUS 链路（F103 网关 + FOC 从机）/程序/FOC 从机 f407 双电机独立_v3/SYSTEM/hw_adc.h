/**
 * @file    hw_adc.h
 * @brief   ADC1 四通道(两轴各两相) + DMA2 循环采样 + 相电流换算
 *
 * 下标约定(全工程依赖, 不要改):
 *     [0] A 相  PB0  ADC1_IN8      [1] B 相  PB1  ADC1_IN9
 *     [2] A 相  PA6  ADC12_IN6     [3] B 相  PC3  ADC123_IN13   (第二台电机)
 *
 * ── 采样时机(这是"电流波形跳变"的根因与修法) ──────────────────────────────
 *   原实现让 ADC 自由跑: 4 通道 x 18.3us = 54.7kS/s, 与 16kHz PWM(62.5us)
 *   不成整数分频, 采样点以 7.3kHz 拍频扫过整个开关周期, 把纹波混叠成"假电流"。
 *   静止时真实电流必然是 0A, 而读数峰峰值 0.34~0.66A —— 那就是纯伪影。
 *   修法: TIM3->CH4 在固定计数处触发 ADC(见 hw_pwm.c), 采样钉在零矢量期间。
 *
 *   3200 这个数是【台架实测标定】的, 不是推导出来的:
 *     零矢量区间从 max(ccr) 开始到 ARR 结束; 静止/低速三相 ccr≈2625~2840,
 *     3200 落在区间靠前处, 整轮扫描 7.6us(≈640 计数)后到 3840, 前后都有余量。
 *     占空比升高时 max(ccr) 上移, 这段区间被压缩 —— 所以它是可调参数('T d'),
 *     判据是绝对的: 静止时 ia/ib 峰峰值(工具 tools/_currentq.py)。
 */
#ifndef HW_ADC_H
#define HW_ADC_H

#include "stm32f4xx.h"

#define HW_ADC_CH_NUM        4u
#define HW_ADC_SAMPLE_CNT    3200u                                  /* TIM3->CCR4 */
#define HW_ADC_SCAN_US       (4.0f * (28.0f + 12.0f) / 21.0f)       /* 整轮扫描 7.6us */

/* 一相电流的两个表示: 电压(V, 用于零漂重标) 与 电流(A, 用于控制) */
typedef struct
{
    float ia;
    float ib;
    float ua;
    float ub;
} hw_phase_t;

extern uint16_t hw_adc_raw[HW_ADC_CH_NUM];

void        hw_adc_init(void);

/* 上电零漂标定(两轴各标一次)。必须在 PWM 开始开关之前调用 */
void        hw_adc_calibrate(void);

/* 取某一轴的相电流。axis: 0 = A 轴([0][1]), 1 = B 轴([2][3]) */
hw_phase_t  hw_adc_phase(uint8_t axis);

/* 运行态零漂重标: 把量出来的增量加进该轴的偏置(单位 V) */
void        hw_adc_add_offset(uint8_t axis, float da, float db);

#endif /* HW_ADC_H */
