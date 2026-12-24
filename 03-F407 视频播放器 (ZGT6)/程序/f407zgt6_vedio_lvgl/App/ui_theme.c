#include "ui_theme.h"
#include "player.h"
#include "lv_port.h"
#include "touch.h"
#include "lcd_ili9488.h"

#include <stdio.h>
#include <string.h>

/* ============================================================================
 *  通用格式化、共享静态样式（节省 CCM 堆）与高易触控控件工厂
 * ========================================================================== */

static uint8_t    s_styles_ready = 0;
static lv_style_t s_st_card;
static lv_style_t s_st_bar;
static lv_style_t s_st_btn_base;
static lv_style_t s_st_pill;
static lv_style_t s_st_scrollbar;

static void ui_styles_ensure_init(void)
{
    if (s_styles_ready) return;
    s_styles_ready = 1;

    lv_style_init(&s_st_card);
    lv_style_set_bg_color(&s_st_card, COL_SURFACE);
    lv_style_set_bg_opa(&s_st_card, LV_OPA_COVER);
    lv_style_set_border_color(&s_st_card, COL_BORDER);
    lv_style_set_border_width(&s_st_card, 1);
    lv_style_set_radius(&s_st_card, 16);
    lv_style_set_shadow_width(&s_st_card, 0);
    lv_style_set_pad_all(&s_st_card, 14);

    lv_style_init(&s_st_bar);
    lv_style_set_bg_color(&s_st_bar, COL_OSD_BG);
    lv_style_set_bg_opa(&s_st_bar, LV_OPA_COVER);
    lv_style_set_border_width(&s_st_bar, 1);
    lv_style_set_border_color(&s_st_bar, COL_BORDER);
    lv_style_set_radius(&s_st_bar, 0);
    lv_style_set_shadow_width(&s_st_bar, 0);
    lv_style_set_pad_all(&s_st_bar, 0);

    lv_style_init(&s_st_btn_base);
    lv_style_set_bg_opa(&s_st_btn_base, LV_OPA_COVER);
    lv_style_set_border_width(&s_st_btn_base, 1);
    lv_style_set_radius(&s_st_btn_base, 11);
    lv_style_set_shadow_width(&s_st_btn_base, 0);
    lv_style_set_pad_all(&s_st_btn_base, 0);

    lv_style_init(&s_st_pill);
    lv_style_set_bg_opa(&s_st_pill, LV_OPA_COVER);
    lv_style_set_border_width(&s_st_pill, 0);
    lv_style_set_radius(&s_st_pill, LV_RADIUS_CIRCLE);
    lv_style_set_pad_hor(&s_st_pill, 10);
    lv_style_set_pad_ver(&s_st_pill, 3);
    lv_style_set_shadow_width(&s_st_pill, 0);

    lv_style_init(&s_st_scrollbar);
    lv_style_set_bg_color(&s_st_scrollbar, COL_BORDER);
    lv_style_set_bg_opa(&s_st_scrollbar, LV_OPA_70);
    lv_style_set_width(&s_st_scrollbar, 3);
    lv_style_set_radius(&s_st_scrollbar, 2);
}

void ui_fmt_mmss(char *buf, size_t sz, uint32_t frames, uint16_t fps)
{
    uint32_t sec = (fps > 0) ? (frames / fps) : 0u;
    snprintf(buf, sz, "%02lu:%02lu",
             (unsigned long)(sec / 60u),
             (unsigned long)(sec % 60u));
}

uint8_t ui_vol_to_pct(uint8_t vol)
{
    if (vol >= 63u) return 100u;
    return (uint8_t)((vol * 100u + 31u) / 63u);
}

void ui_label_set_text_if_changed(lv_obj_t *lbl, const char *txt)
{
    const char *cur;
    if (lbl == NULL || txt == NULL) return;
    cur = lv_label_get_text(lbl);
    if (cur != NULL && strcmp(cur, txt) == 0) return;
    lv_label_set_text(lbl, txt);
}

void ui_reset_display_mode(void)
{
    Touch_SetCalibrating(0);
    Player_SetOsdVisible(0);
    Lvgl_SetVideoHole(0, 0, 0);
    Lvgl_SetDisplayMuted(0);
}

lv_obj_t *ui_screen_create(void)
{
    lv_obj_t *scr;
    ui_styles_ensure_init();

    scr = lv_obj_create(NULL);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, COL_BG, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(scr, 0, 0);
    lv_obj_set_style_border_width(scr, 0, 0);
    return scr;
}

void ui_screen_switch(lv_obj_t *new_scr)
{
    lv_obj_t *old = lv_scr_act();
    lv_scr_load(new_scr);
    if (old != NULL && old != new_scr) {
        lv_obj_del(old);
    }
}

lv_obj_t *ui_make_scroll_body(lv_obj_t *scr, lv_coord_t pad_row)
{
    lv_obj_t *body = lv_obj_create(scr);
    ui_styles_ensure_init();

    lv_obj_set_pos(body, 0, 48);
    lv_obj_set_size(body, LCD_WIDTH, LCD_HEIGHT - 48);
    lv_obj_set_style_bg_opa(body, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(body, 0, 0);
    lv_obj_set_style_pad_hor(body, 14, 0);
    lv_obj_set_style_pad_ver(body, 12, 0);
    lv_obj_set_style_pad_row(body, pad_row, 0);
    lv_obj_set_flex_flow(body, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scroll_dir(body, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(body, LV_SCROLLBAR_MODE_AUTO);
    lv_obj_add_style(body, &s_st_scrollbar, LV_PART_SCROLLBAR);
    return body;
}

lv_obj_t *ui_make_card(lv_obj_t *parent, lv_coord_t w, lv_coord_t h)
{
    lv_obj_t *c = lv_obj_create(parent);
    ui_styles_ensure_init();

    lv_obj_set_size(c, w, h);
    lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_style(c, &s_st_card, 0);
    return c;
}

/* 图标/文字按钮：区分主色(Accent)与暗色按钮的按下态，默认带 +6 px 隐形扩边热区 */
lv_obj_t *ui_make_icon_btn(lv_obj_t *parent, const char *sym,
                           lv_coord_t w, lv_coord_t h,
                           lv_color_t bg, lv_color_t fg,
                           lv_event_cb_t cb, void *ud)
{
    lv_obj_t *btn = lv_btn_create(parent);
    lv_obj_t *lbl = lv_label_create(btn);
    uint8_t   is_accent = (uint8_t)(bg.full == COL_ACCENT.full);

    ui_styles_ensure_init();

    lv_obj_set_size(btn, w, h);
    lv_obj_set_ext_click_area(btn, 6);
    lv_obj_add_style(btn, &s_st_btn_base, 0);
    lv_obj_set_style_bg_color(btn, bg, 0);
    lv_obj_set_style_bg_color(btn, is_accent ? COL_ACCENT_PRESSED : COL_SURFACE_HI,
                              LV_STATE_PRESSED);
    lv_obj_set_style_border_color(btn, is_accent ? COL_ACCENT : COL_BORDER, 0);
    lv_obj_set_style_border_color(btn, is_accent ? COL_TEXT : COL_ACCENT,
                                  LV_STATE_PRESSED);

    lv_label_set_text(lbl, sym);
    lv_obj_set_style_text_color(lbl, fg, 0);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
    lv_obj_center(lbl);

    if (cb != NULL) {
        lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, ud);
    }
    return btn;
}

lv_obj_t *ui_make_header_bar(lv_obj_t *scr, const char *title,
                             lv_event_cb_t back_cb,
                             const char *right_sym, lv_event_cb_t right_cb)
{
    lv_obj_t *bar = lv_obj_create(scr);
    lv_obj_t *lbl;

    ui_styles_ensure_init();

    lv_obj_set_pos(bar, 0, 0);
    lv_obj_set_size(bar, LCD_WIDTH, 48);
    lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_style(bar, &s_st_bar, 0);
    lv_obj_set_style_border_side(bar, LV_BORDER_SIDE_BOTTOM, 0);

    if (back_cb != NULL) {
        lv_obj_t *b = ui_make_icon_btn(bar, LV_SYMBOL_LEFT, 42, 34,
                                       COL_SURFACE, COL_TEXT, back_cb, NULL);
        lv_obj_set_ext_click_area(b, 8);
        lv_obj_align(b, LV_ALIGN_LEFT_MID, 8, 0);
    }

    lbl = lv_label_create(bar);
    lv_label_set_text(lbl, title);
    lv_obj_set_style_text_color(lbl, COL_TEXT, 0);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_16, 0);
    lv_obj_align(lbl, LV_ALIGN_LEFT_MID, back_cb ? 60 : 16, 0);

    if (right_sym != NULL && right_cb != NULL) {
        lv_obj_t *r = ui_make_icon_btn(bar, right_sym, 42, 34,
                                       COL_SURFACE, COL_ACCENT, right_cb, NULL);
        lv_obj_set_ext_click_area(r, 8);
        lv_obj_align(r, LV_ALIGN_RIGHT_MID, -8, 0);
    }

    return bar;
}

lv_obj_t *ui_make_slider(lv_obj_t *parent, int32_t min_v, int32_t max_v,
                         lv_coord_t w, lv_coord_t h)
{
    lv_obj_t *sl = lv_slider_create(parent);
    lv_slider_set_range(sl, min_v, max_v);
    lv_obj_set_size(sl, w, h);
    lv_obj_set_ext_click_area(sl, 14);
    lv_obj_set_style_bg_color(sl, COL_SURFACE_HI, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(sl, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(sl, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(sl, COL_ACCENT, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(sl, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_radius(sl, LV_RADIUS_CIRCLE, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(sl, COL_TEXT, LV_PART_KNOB);
    lv_obj_set_style_border_color(sl, COL_ACCENT, LV_PART_KNOB);
    lv_obj_set_style_border_width(sl, 2, LV_PART_KNOB);
    lv_obj_set_style_pad_all(sl, 5, LV_PART_KNOB);
    return sl;
}

lv_obj_t *ui_make_pill(lv_obj_t *parent, const char *txt,
                       lv_color_t bg, lv_color_t fg, lv_obj_t **out_lbl)
{
    lv_obj_t *pill = lv_obj_create(parent);
    lv_obj_t *lbl  = lv_label_create(pill);

    ui_styles_ensure_init();

    lv_obj_set_size(pill, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_clear_flag(pill, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_style(pill, &s_st_pill, 0);
    lv_obj_set_style_bg_color(pill, bg, 0);

    lv_label_set_text(lbl, txt);
    lv_obj_set_style_text_color(lbl, fg, 0);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, 0);
    lv_obj_center(lbl);

    if (out_lbl != NULL) *out_lbl = lbl;
    return pill;
}

void ui_pill_set(lv_obj_t *pill, lv_obj_t *lbl, const char *txt,
                 lv_color_t bg, lv_color_t fg)
{
    if (pill != NULL) {
        if (lv_obj_get_style_bg_color(pill, 0).full != bg.full) {
            lv_obj_set_style_bg_color(pill, bg, 0);
        }
    }
    if (lbl != NULL) {
        if (lv_obj_get_style_text_color(lbl, 0).full != fg.full) {
            lv_obj_set_style_text_color(lbl, fg, 0);
        }
        ui_label_set_text_if_changed(lbl, txt);
    }
}

lv_obj_t *ui_make_divider(lv_obj_t *parent, lv_coord_t w)
{
    lv_obj_t *d = lv_obj_create(parent);
    lv_obj_set_size(d, w, 1);
    lv_obj_clear_flag(d, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(d, COL_BORDER, 0);
    lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(d, 0, 0);
    lv_obj_set_style_radius(d, 0, 0);
    lv_obj_set_style_pad_all(d, 0, 0);
    return d;
}

lv_obj_t *ui_make_kv_row(lv_obj_t *parent, const char *key,
                         const char *init_val, lv_obj_t **out_val)
{
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_t *k, *v;

    lv_obj_set_size(row, lv_pct(100), LV_SIZE_CONTENT);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN,
                          LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    k = lv_label_create(row);
    lv_label_set_text(k, key);
    lv_obj_set_style_text_color(k, COL_SUB, 0);
    lv_obj_set_style_text_font(k, &lv_font_montserrat_12, 0);

    v = lv_label_create(row);
    lv_label_set_text(v, init_val);
    lv_obj_set_style_text_color(v, COL_TEXT, 0);
    lv_obj_set_style_text_font(v, &lv_font_montserrat_12, 0);

    if (out_val != NULL) *out_val = v;
    return row;
}
