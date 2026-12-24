#include "touch.h"
#include "touch_pins.h"
#include "touch_cap.h"
#include "touch_xpt2046.h"
#include "lcd_ili9488.h"

#include <stdio.h>

/* ============================================================================
 *  双模触摸统一入口：GPIO 初始化 + 电容/电阻自动探测与分发
 * ========================================================================== */

typedef enum {
    TP_MODE_NONE = 0,
    TP_MODE_CAP,
    TP_MODE_RES
} tp_mode_t;

static tp_mode_t        s_mode          = TP_MODE_NONE;
static char             s_chip_name[24] = "NONE";
static volatile uint8_t s_calibrating   = 0;

static void touch_gpio_init(void)
{
    GPIO_InitTypeDef g;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOC |
                           RCC_AHB1Periph_GPIOF, ENABLE);

    /* PB0=SCL/SCK, PF11=SDA/MOSI, PC13=RST/CS: 推挽输出 */
    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Speed = GPIO_Speed_50MHz;

    g.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOB, &g);
    g.GPIO_Pin = GPIO_Pin_11;
    GPIO_Init(GPIOF, &g);
    g.GPIO_Pin = GPIO_Pin_13;
    GPIO_Init(GPIOC, &g);

    /* PB1=INT/PEN, PB2=MISO: 上拉输入 */
    g.GPIO_Mode = GPIO_Mode_IN;
    g.GPIO_PuPd = GPIO_PuPd_UP;
    g.GPIO_Pin  = GPIO_Pin_1 | GPIO_Pin_2;
    GPIO_Init(GPIOB, &g);

    TP_SCL_H();
    TP_SDA_H();
    TP_CS_H();
}

void Touch_Init(void)
{
    touch_gpio_init();

    if (TouchCap_Probe(s_chip_name, sizeof(s_chip_name))) {
        s_mode = TP_MODE_CAP;
        return;
    }

    /* 无电容屏应答 -> 自动切 XPT2046 电阻屏 */
    s_mode = TP_MODE_RES;
    snprintf(s_chip_name, sizeof(s_chip_name), "XPT2046");
    TouchXpt_Init();
}

const char *Touch_ChipName(void)
{
    return s_chip_name;
}

uint8_t Touch_IsResistive(void)
{
    return (uint8_t)(s_mode == TP_MODE_RES);
}

uint8_t Touch_IsCalibrated(void)
{
    if (s_mode == TP_MODE_CAP) return 1;
    if (s_mode == TP_MODE_RES) return TouchXpt_IsCalibrated();
    return 0;
}

uint8_t Touch_IsCalibrating(void)
{
    return s_calibrating;
}

void Touch_SetCalibrating(uint8_t active)
{
    s_calibrating = active ? 1u : 0u;
}

uint8_t Touch_IsPenDown(void)
{
    return TouchXpt_IsPenDown();
}

uint8_t Touch_ReadRaw(uint16_t *rx, uint16_t *ry)
{
    if (s_mode != TP_MODE_RES) return 0;
    return TouchXpt_ReadRaw(rx, ry);
}

uint8_t Touch_Read(uint16_t *x, uint16_t *y)
{
    uint16_t tx = 0, ty = 0;
    uint8_t  ok = 0;

    if (s_mode == TP_MODE_CAP) {
        ok = TouchCap_Read(&tx, &ty);
    } else if (s_mode == TP_MODE_RES) {
        ok = TouchXpt_Read(&tx, &ty);
    }

    if (!ok) return 0;

    if (tx >= LCD_WIDTH)  tx = LCD_WIDTH  - 1u;
    if (ty >= LCD_HEIGHT) ty = LCD_HEIGHT - 1u;
    if (x) *x = tx;
    if (y) *y = ty;
    return 1;
}

uint8_t Touch_CalibrateFrom4Points(const uint16_t sx[4], const uint16_t sy[4],
                                   const uint16_t rx[4], const uint16_t ry[4])
{
    if (s_mode != TP_MODE_RES) return 1;
    return TouchXpt_CalibrateFrom4Points(sx, sy, rx, ry);
}

uint8_t Touch_GetCalData(touch_cal_t *out)
{
    if (s_mode != TP_MODE_RES) return 1;
    return TouchXpt_GetCalData(out);
}

uint8_t Touch_SetCalData(const touch_cal_t *in)
{
    if (s_mode != TP_MODE_RES) return 1;
    return TouchXpt_SetCalData(in);
}
