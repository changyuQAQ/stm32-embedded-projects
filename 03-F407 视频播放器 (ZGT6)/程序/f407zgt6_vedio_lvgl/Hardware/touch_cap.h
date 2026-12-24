#ifndef __TOUCH_CAP_H
#define __TOUCH_CAP_H

#include "stm32f4xx.h"
#include <stddef.h>

/* ============================================================================
 *  电容触摸驱动（软件 I2C + GT9xx / FT6x36 / CST716 自动探测与读取）
 * ========================================================================== */

/* 硬件复位并按序探测 GT9xx / FT6x36 / CST716；返回 1=探测成功并写入名称，0=未检出 */
uint8_t TouchCap_Probe(char *chip_name, size_t name_sz);

/* 读取单点原始屏幕坐标；返回 1=按下，0=松开 */
uint8_t TouchCap_Read(uint16_t *x, uint16_t *y);

#endif /* __TOUCH_CAP_H */
