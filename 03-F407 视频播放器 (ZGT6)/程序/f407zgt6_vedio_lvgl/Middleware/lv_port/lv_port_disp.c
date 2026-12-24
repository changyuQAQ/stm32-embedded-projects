#include "lv_port.h"
#include "lvgl.h"
#include "lcd_ili9488.h"

#include <stdio.h>

extern void lv_port_indev_init(void);

/* 20 行内部 SRAM1 行缓冲：320 x 20 x 2 = 12,800 B，8 字节对齐支持 DMA INC4 突发 */
#define LV_DRAW_BUF_LINES   20u
#define LV_DRAW_BUF_PIXELS  (LCD_WIDTH * LV_DRAW_BUF_LINES)

static lv_color_t s_draw_buf_mem[LV_DRAW_BUF_PIXELS]
    __attribute__((section(".dma_buf"), aligned(8)));

static lv_disp_draw_buf_t s_draw_buf;
static lv_disp_drv_t      s_disp_drv;

static volatile uint8_t   s_lv_ready   = 0;
static volatile uint8_t   s_disp_muted = 0;
static volatile uint8_t   s_hole_en    = 0;
static volatile uint16_t  s_hole_y0    = 48u;
static volatile uint16_t  s_hole_y1    = 383u;

/* 发送单段连续行 [y1..y2]（保证不与视频区重叠） */
static void flush_strip(uint16_t x1, uint16_t x2, uint16_t y1, uint16_t y2,
                        const lv_color_t *px)
{
    uint32_t w = (uint32_t)(x2 - x1 + 1u);
    uint32_t h = (uint32_t)(y2 - y1 + 1u);

    Lcd_BusLock();
    Lcd_SetWindow(x1, y1, x2, y2);
    Lcd_PushPixels((const uint16_t *)px, w * h);
    Lcd_BusUnlock();
}

static void lv_disp_flush_cb(lv_disp_drv_t *disp_drv, const lv_area_t *area, lv_color_t *color_p)
{
    uint16_t x1, x2, y1, y2;
    uint32_t w;

    if (s_disp_muted || area->x2 < area->x1 || area->y2 < area->y1) {
        lv_disp_flush_ready(disp_drv);
        return;
    }

    x1 = (uint16_t)area->x1;
    x2 = (uint16_t)area->x2;
    y1 = (uint16_t)area->y1;
    y2 = (uint16_t)area->y2;
    w  = (uint32_t)(x2 - x1 + 1u);

    if (!s_hole_en) {
        flush_strip(x1, x2, y1, y2, color_p);
    } else {
        uint16_t hy0 = s_hole_y0;
        uint16_t hy1 = s_hole_y1;

        /* 1. 镂空区上方的可见条（顶栏 OSD） */
        if (y1 < hy0) {
            uint16_t sy2 = (y2 < hy0) ? y2 : (uint16_t)(hy0 - 1u);
            flush_strip(x1, x2, y1, sy2, color_p);
        }

        /* 2. 镂空区下方的可见条（底栏 OSD） */
        if (y2 > hy1) {
            uint16_t sy1 = (y1 > hy1) ? y1 : (uint16_t)(hy1 + 1u);
            const lv_color_t *sub = color_p + (uint32_t)(sy1 - y1) * w;
            flush_strip(x1, x2, sy1, y2, sub);
        }
    }

    lv_disp_flush_ready(disp_drv);
}

void Lvgl_PortInit(void)
{
    lv_init();

    lv_disp_draw_buf_init(&s_draw_buf, s_draw_buf_mem, NULL, LV_DRAW_BUF_PIXELS);

    lv_disp_drv_init(&s_disp_drv);
    s_disp_drv.hor_res  = LCD_WIDTH;
    s_disp_drv.ver_res  = LCD_HEIGHT;
    s_disp_drv.flush_cb = lv_disp_flush_cb;
    s_disp_drv.draw_buf = &s_draw_buf;
    lv_disp_drv_register(&s_disp_drv);

    lv_port_indev_init();
    s_lv_ready = 1;

    printf("[lvgl] Internal SRAM1 buf %lu B + CCM heap %u KB\r\n",
           (unsigned long)(LV_DRAW_BUF_PIXELS * sizeof(lv_color_t)),
           (unsigned)(LV_MEM_SIZE / 1024u));
}

void Lvgl_TickInc(uint32_t ms)
{
    if (s_lv_ready) {
        lv_tick_inc(ms);
    }
}

void Lvgl_SetDisplayMuted(uint8_t muted)
{
    s_disp_muted = muted ? 1u : 0u;
}

uint8_t Lvgl_IsDisplayMuted(void)
{
    return s_disp_muted;
}

void Lvgl_SetVideoHole(uint8_t enable, uint16_t y0, uint16_t y1)
{
    s_hole_y0 = y0;
    s_hole_y1 = y1;
    s_hole_en = enable ? 1u : 0u;
}
