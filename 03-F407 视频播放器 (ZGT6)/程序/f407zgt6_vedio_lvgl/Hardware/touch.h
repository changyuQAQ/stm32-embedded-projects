#ifndef __TOUCH_H
#define __TOUCH_H

#include "stm32f4xx.h"

/* ============================================================================
 *  双模触摸驱动（上电自动探测电容屏 GT9xx/FT6x36/CST716，无应答切 XPT2046 电阻屏）
 *
 *  引脚（KF56-10 冠军板标准触摸排针，电容/电阻复用）：
 *    PB0  : SCL / T_SCK
 *    PF11 : SDA / T_MOSI (TDIN)
 *    PB2  : T_MISO (DOUT，仅电阻屏)
 *    PC13 : RST / T_CS
 *    PB1  : INT / T_PEN（低电平有效）
 *
 *  注：本层不依赖 FatFs；校准参数由上层（media_library）负责 SD 读写持久化。
 * ========================================================================== */

#define TOUCH_CAL_MAGIC     0x5443414Cu     /* "TCAL" */

typedef struct touch_cal_s {
    uint32_t magic;
    float    ax, bx, cx;    /* screen_x = ax*rx + bx*ry + cx */
    float    ay, by, cy;    /* screen_y = ay*rx + by*ry + cy */
    uint32_t checksum;      /* FNV-1a 校验和 */
} touch_cal_t;

void        Touch_Init(void);
const char *Touch_ChipName(void);
uint8_t     Touch_IsResistive(void);
uint8_t     Touch_IsCalibrated(void);
uint8_t     Touch_IsCalibrating(void);
void        Touch_SetCalibrating(uint8_t active);

/* 读取映射后的屏幕坐标（0..319, 0..479）；返回 1=按下，0=松开 */
uint8_t     Touch_Read(uint16_t *x, uint16_t *y);

/* 电阻屏 4 点校准与纯内存参数存取接口 */
uint8_t     Touch_IsPenDown(void);
uint8_t     Touch_ReadRaw(uint16_t *rx, uint16_t *ry);
uint8_t     Touch_CalibrateFrom4Points(const uint16_t sx[4], const uint16_t sy[4],
                                       const uint16_t rx[4], const uint16_t ry[4]);
uint8_t     Touch_GetCalData(touch_cal_t *out);
uint8_t     Touch_SetCalData(const touch_cal_t *in);

#endif /* __TOUCH_H */
