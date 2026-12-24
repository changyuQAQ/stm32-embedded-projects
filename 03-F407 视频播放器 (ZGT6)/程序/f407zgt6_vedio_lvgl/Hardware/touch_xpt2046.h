#ifndef __TOUCH_XPT2046_H
#define __TOUCH_XPT2046_H

#include "stm32f4xx.h"
#include "touch.h"

/* ============================================================================
 *  电阻触摸驱动（XPT2046 软件 SPI + 5 采样去极值滤波 + 4 点仿射校准）
 * ========================================================================== */

void    TouchXpt_Init(void);
uint8_t TouchXpt_IsPenDown(void);
uint8_t TouchXpt_IsCalibrated(void);

uint8_t TouchXpt_ReadRaw(uint16_t *rx, uint16_t *ry);
uint8_t TouchXpt_Read(uint16_t *x, uint16_t *y);

uint8_t TouchXpt_CalibrateFrom4Points(const uint16_t sx[4], const uint16_t sy[4],
                                      const uint16_t rx[4], const uint16_t ry[4]);
uint8_t TouchXpt_GetCalData(touch_cal_t *out);
uint8_t TouchXpt_SetCalData(const touch_cal_t *in);

#endif /* __TOUCH_XPT2046_H */
