#ifndef __UI_THEME_H
#define __UI_THEME_H

#include "stm32f4xx.h"
#include "lvgl.h"
#include <stddef.h>

/* ============================================================================
 *  Obsidian Minimal 极简暗色主题配色、共享样式与通用控件工厂
 * ========================================================================== */

#define COL_BG              lv_color_hex(0x0B0F14)
#define COL_SURFACE         lv_color_hex(0x151B23)
#define COL_SURFACE_HI      lv_color_hex(0x222B38)
#define COL_OSD_BG          lv_color_hex(0x0F141C)
#define COL_BORDER          lv_color_hex(0x2A3544)
#define COL_ACCENT          lv_color_hex(0x38BDF8)
#define COL_ACCENT_DIM      lv_color_hex(0x102A3C)
#define COL_ACCENT_PRESSED  lv_color_hex(0x0EA5E9)
#define COL_OK              lv_color_hex(0x3FB950)
#define COL_OK_DIM          lv_color_hex(0x122D1B)
#define COL_WARN            lv_color_hex(0xE3A018)
#define COL_WARN_DIM        lv_color_hex(0x33250C)
#define COL_TEXT            lv_color_hex(0xF0F6FC)
#define COL_SUB             lv_color_hex(0x8B98A8)

/* 工具函数 */
void      ui_fmt_mmss(char *buf, size_t sz, uint32_t frames, uint16_t fps);
uint8_t   ui_vol_to_pct(uint8_t vol);
void      ui_label_set_text_if_changed(lv_obj_t *lbl, const char *txt);
void      ui_reset_display_mode(void);

/* 页面与容器工厂 */
lv_obj_t *ui_screen_create(void);
void      ui_screen_switch(lv_obj_t *new_scr);
lv_obj_t *ui_make_scroll_body(lv_obj_t *scr, lv_coord_t pad_row);
lv_obj_t *ui_make_card(lv_obj_t *parent, lv_coord_t w, lv_coord_t h);
lv_obj_t *ui_make_header_bar(lv_obj_t *scr, const char *title,
                             lv_event_cb_t back_cb,
                             const char *right_sym, lv_event_cb_t right_cb);

/* 通用控件工厂 */
lv_obj_t *ui_make_icon_btn(lv_obj_t *parent, const char *sym,
                           lv_coord_t w, lv_coord_t h,
                           lv_color_t bg, lv_color_t fg,
                           lv_event_cb_t cb, void *ud);
lv_obj_t *ui_make_slider(lv_obj_t *parent, int32_t min_v, int32_t max_v,
                         lv_coord_t w, lv_coord_t h);
lv_obj_t *ui_make_pill(lv_obj_t *parent, const char *txt,
                       lv_color_t bg, lv_color_t fg, lv_obj_t **out_lbl);
void      ui_pill_set(lv_obj_t *pill, lv_obj_t *lbl, const char *txt,
                      lv_color_t bg, lv_color_t fg);
lv_obj_t *ui_make_divider(lv_obj_t *parent, lv_coord_t w);
lv_obj_t *ui_make_kv_row(lv_obj_t *parent, const char *key,
                         const char *init_val, lv_obj_t **out_val);

#endif /* __UI_THEME_H */
