#include "lcd_gfx.h"
#include "font.h"

/* ============================================================================
 *  矩形填充
 *
 *  ★ 送显期间不能有任何别的 LCD 操作（会打断 GRAM 地址计数器的自增），
 *    所以这里一次性把窗口设成目标区域，之后只写颜色。
 * ========================================================================== */
void Gfx_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint32_t n;

    if (w == 0 || h == 0) return;
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    if (x + w > LCD_WIDTH)  w = LCD_WIDTH  - x;
    if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;

    Lcd_SetWindow(x, y, x + w - 1, y + h - 1);

    n = (uint32_t)w * h;
    while (n--) {
        Lcd_WriteData(color);
    }
}

void Gfx_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    Lcd_SetWindow(x, y, x, y);
    Lcd_WriteData(color);
}

void Gfx_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *pixels)
{
    uint16_t row, col;

    if (pixels == 0 || w == 0 || h == 0) return;

    Lcd_SetWindow(x, y, x + w - 1, y + h - 1);
    for (row = 0; row < h; row++) {
        for (col = 0; col < w; col++) {
            Lcd_WriteData(pixels[(uint32_t)row * w + col]);
        }
    }
}

/* ============================================================================
 *  点阵字体
 *
 *  font.h 里的字模"按行存储、行内低位在前"：每个像素行占 ceil(w/8) 个字节，
 *  第 i 个字节的第 b 位对应第 i*8+b 列。12 号字宽 6 像素，仍占整字节，
 *  高位补 0 —— 和字模表的排布一致。
 * ========================================================================== */
static void gfx_draw_glyph(uint16_t x, uint16_t y, const uint8_t *mask,
                           uint8_t w, uint8_t h, uint16_t fc, uint16_t bc, uint8_t opaque)
{
    uint8_t  bytes_per_row = (uint8_t)((w + 7) / 8);
    uint16_t row, col;

    Lcd_SetWindow(x, y, x + w - 1, y + h - 1);

    for (row = 0; row < h; row++) {
        for (col = 0; col < w; col++) {
            uint8_t bits = mask[(uint32_t)row * bytes_per_row + (col >> 3)];
            uint8_t on   = (uint8_t)((bits >> (col & 0x07)) & 0x01);

            if (on)          Lcd_WriteData(fc);
            else if (opaque) Lcd_WriteData(bc);
        }
    }
}

void Gfx_ShowChar(uint16_t x, uint16_t y, char ch, uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t opaque)
{
    uint8_t idx = (uint8_t)(ch - ' ');
    uint8_t w   = (uint8_t)(sizey / 2);

    switch (sizey) {
        case 12: gfx_draw_glyph(x, y, ascii_1206[idx], w, 12, fc, bc, opaque); break;
        case 16: gfx_draw_glyph(x, y, ascii_1608[idx], w, 16, fc, bc, opaque); break;
        case 24: gfx_draw_glyph(x, y, ascii_2412[idx], w, 24, fc, bc, opaque); break;
        default: break;
    }
}

void Gfx_ShowString(uint16_t x, uint16_t y, const char *str, uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t opaque)
{
    while (*str != '\0') {
        Gfx_ShowChar(x, y, *str, fc, bc, sizey, opaque);
        x += sizey / 2;
        str++;
    }
}
