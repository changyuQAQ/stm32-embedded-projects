#ifndef __LV_PORT_H
#define __LV_PORT_H

#include "stm32f4xx.h"

/* ============================================================================
 *  LVGL v8.3.11 移植层（纯内部 SRAM1 行缓冲 + CCM 堆 + 视频区防覆盖裁剪）
 * ========================================================================== */

typedef void (*lv_tap_cb_t)(uint16_t x, uint16_t y);

void    Lvgl_PortInit(void);

/* 1 ms 时基（由 SysTick_Handler 调用） */
void    Lvgl_TickInc(uint32_t ms);

/* 静默模式：纯全屏视频播放期间屏蔽 LVGL 送显，释放 100% FSMC 带宽 */
void    Lvgl_SetDisplayMuted(uint8_t muted);
uint8_t Lvgl_IsDisplayMuted(void);

/* 视频镂空区（OSD 悬浮模式）：LVGL 送显自动跳过 [y0, y1] 区间，绝不覆盖视频帧 */
void    Lvgl_SetVideoHole(uint8_t enable, uint16_t y0, uint16_t y1);

/* 静默期间屏幕点击拦截回调（用于点击唤醒 OSD，同时吞掉本次触摸防误触底层按钮） */
void    Lvgl_SetMutedTapCallback(lv_tap_cb_t cb);

#endif /* __LV_PORT_H */
