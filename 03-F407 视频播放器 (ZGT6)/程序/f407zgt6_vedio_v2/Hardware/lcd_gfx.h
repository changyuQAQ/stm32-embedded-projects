#ifndef __LCD_GFX_H
#define __LCD_GFX_H

#include "stm32f4xx.h"
#include "lcd_ili9488.h"

/* ============================================================================
 *  LCD 图形层：颜色定义 + 常用绘图原语
 *
 *  只依赖 lcd_ili9488 的 Lcd_SetWindow / Lcd_WriteData / Lcd_PushPixels，
 *  不直接碰 FSMC 地址，也不重设面板参数。
 * ========================================================================== */

/* ---- 颜色（RGB565） ---------------------------------------------------- */
#define LCD_WHITE       0xFFFF
#define LCD_BLACK       0x0000
#define LCD_BLUE        0x001F
#define LCD_RED         0xF800
#define LCD_GREEN       0x07E0
#define LCD_CYAN        0x07FF
#define LCD_MAGENTA     0xF81F
#define LCD_YELLOW      0xFFE0
#define LCD_GRAY        0x8430

/* ---- 绘图 -------------------------------------------------------------- */

/* 矩形填充，宽高制：(x, y) 左上角，w/h 为像素数，超界自动裁剪 */
void Gfx_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);

/* 单点 */
void Gfx_DrawPixel(uint16_t x, uint16_t y, uint16_t color);

/* 位图输出，pixels 为 RGB565 数组，长度 = w * h */
void Gfx_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *pixels);

/* ASCII 字符/字符串。sizey 可选 12 / 16 / 24（宽度为 sizey/2）。
 * opaque = 0 时不刷背景色（叠加在已有画面上），= 1 时用 bc 填满字格 */
void Gfx_ShowChar(uint16_t x, uint16_t y, char ch, uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t opaque);
void Gfx_ShowString(uint16_t x, uint16_t y, const char *str, uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t opaque);

#endif /* __LCD_GFX_H */
