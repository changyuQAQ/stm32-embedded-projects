/**
 * @file    foc_scope.h
 * @brief   VOFA+ 波形输出(JustFloat), 走 USART1
 *
 * 为什么单独一个模块, 而不是塞进 'G' 状态里:
 *   'G' 是【人读】的文本快照, 频率最多几 Hz, 一屏 20 多个字段。
 *   波形要的是【连续、等间隔、机器读】的几十~几百 Hz 采样。
 *   两件事的带宽、节奏、解析方都不一样, 混在一起两边都做不好。
 *
 * 帧格式(通道顺序不要改, 改了 VOFA+ 那边要重新配通道名):
 *   单轴: 4 x float32 + 尾 4 字节 = 20 字节   [ia ib ic w]
 *   双轴: A 的 4 个 + B 的 4 个 + 尾 = 36 字节
 * ★ 只有 ia/ib 是硬件实测; ic 是基尔霍夫重构的 —— 若 ic 看着不对, 不要去查第三相
 *   采样, 那里根本没有传感器。
 * ★ ia/ib 默认带 10ms 的【显示用】低通: 噪声底 20mA rms 而低速基波只有 11mA,
 *   不平均就只剩噪声。它不参与任何控制, 也不改变帧格式。
 */
#ifndef FOC_SCOPE_H
#define FOC_SCOPE_H

#include "stm32f4xx.h"

#define FOC_SCOPE_OFF       0u
#define FOC_SCOPE_A         1u
#define FOC_SCOPE_B         2u
#define FOC_SCOPE_AB        3u
#define FOC_SCOPE_CH        4u          /* 每轴通道数: ia ib ic w */

#define FOC_SCOPE_FILT_QUERY  0xFFFFu   /* 只剩询问当前时间常数 */

/* 主循环每轮调一次。内部按设定频率节流, 未使能时只多一次比较 */
void     foc_scope_service(void);

/* 设定模式与频率。hz = 0 保持当前频率; 返回最终采用的频率(0 = 已关闭) */
uint16_t foc_scope_set(uint8_t mode, uint16_t hz);

/* 设定 ia/ib 的显示用低通(ms), 0 = 透传 */
uint16_t foc_scope_set_filter(uint16_t ms);

/* 把当前设置与计数打到串口('O' 无参数时用) */
void     foc_scope_print(void);

/* 取状态给 'G' 用。★ skip 在涨就说明波形不代表固件发出去的序列 */
void     foc_scope_stats(uint8_t *mode, uint16_t *hz,
                         uint32_t *frames, uint32_t *skipped);

#endif /* FOC_SCOPE_H */
