#include "ui_internal.h"
#include "ui_theme.h"
#include "touch.h"

/* ============================================================================
 *  页面一：极简主桌面 (Home) —— 仅展示「Videos」与「Settings」双子菜单卡片
 *  保持原有通栏大卡片尺寸 (288 x 98 px)，从顶栏下方自上而下紧致排列 (y=64 / 178)
 * ========================================================================== */

static void on_open_videos(lv_event_t *e)   { (void)e; Ui_ShowVideos(); }
static void on_open_settings(lv_event_t *e) { (void)e; Ui_ShowSettings(); }

/* 通栏极简入口大卡片 (288 x 98 px)，与原排布一致 */
static lv_obj_t *make_home_menu_card(lv_obj_t *parent, lv_coord_t y,
                                     const char *sym,
                                     lv_color_t badge_bg, lv_color_t badge_border,
                                     lv_color_t badge_fg,
                                     const char *title, const char *sub,
                                     lv_event_cb_t cb)
{
    lv_obj_t *btn = lv_btn_create(parent);
    lv_obj_t *badge, *ic, *t, *s, *chev;

    lv_obj_set_pos(btn, 16, y);
    lv_obj_set_size(btn, 288, 98);
    lv_obj_set_style_bg_color(btn, COL_SURFACE, 0);
    lv_obj_set_style_bg_color(btn, COL_SURFACE_HI, LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(btn, COL_BORDER, 0);
    lv_obj_set_style_border_color(btn, COL_ACCENT, LV_STATE_PRESSED);
    lv_obj_set_style_border_width(btn, 1, 0);
    lv_obj_set_style_radius(btn, 16, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, NULL);

    badge = lv_obj_create(btn);
    lv_obj_set_size(badge, 52, 52);
    lv_obj_clear_flag(badge, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(badge, badge_bg, 0);
    lv_obj_set_style_bg_opa(badge, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(badge, badge_border, 0);
    lv_obj_set_style_border_width(badge, 1, 0);
    lv_obj_set_style_radius(badge, 26, 0);
    lv_obj_set_style_pad_all(badge, 0, 0);
    lv_obj_align(badge, LV_ALIGN_LEFT_MID, 18, 0);

    ic = lv_label_create(badge);
    lv_label_set_text(ic, sym);
    lv_obj_set_style_text_color(ic, badge_fg, 0);
    lv_obj_set_style_text_font(ic, &lv_font_montserrat_20, 0);
    lv_obj_center(ic);

    t = lv_label_create(btn);
    lv_label_set_text(t, title);
    lv_obj_set_style_text_color(t, COL_TEXT, 0);
    lv_obj_set_style_text_font(t, &lv_font_montserrat_16, 0);
    lv_obj_set_pos(t, 86, 26);

    s = lv_label_create(btn);
    lv_label_set_text(s, sub);
    lv_obj_set_style_text_color(s, COL_SUB, 0);
    lv_obj_set_style_text_font(s, &lv_font_montserrat_12, 0);
    lv_obj_set_pos(s, 86, 54);

    chev = lv_label_create(btn);
    lv_label_set_text(chev, LV_SYMBOL_RIGHT);
    lv_obj_set_style_text_color(chev, COL_SUB, 0);
    lv_obj_set_style_text_font(chev, &lv_font_montserrat_14, 0);
    lv_obj_align(chev, LV_ALIGN_RIGHT_MID, -18, 0);

    return btn;
}

void UiPageHome_Refresh(void)
{
    /* 主页为纯静态双入口，无周期性重绘开销 */
}

void UiPageHome_Enter(void)
{
    lv_obj_t *scr;

    ui_reset_display_mode();
    scr = ui_screen_create();

    /* 顶部极简标题栏（不显示音量等状态，相关状态均收拢至 Settings） */
    ui_make_header_bar(scr, "MEDIA", NULL, NULL, NULL);

    /* 主菜单双大卡：沿用原 288 x 98 px 尺寸，从顶栏下方自上而下均匀排列（16 px 统一边距） */
    make_home_menu_card(scr, 64,
                        LV_SYMBOL_VIDEO,
                        COL_ACCENT_DIM, COL_ACCENT, COL_ACCENT,
                        "Videos", "Play & Browse",
                        on_open_videos);

    make_home_menu_card(scr, 178,
                        LV_SYMBOL_SETTINGS,
                        COL_SURFACE_HI, COL_BORDER, COL_TEXT,
                        "Settings", "Audio, Storage & Touch",
                        on_open_settings);

    ui_screen_switch(scr);
}

void UiPageHome_Leave(void)
{
    /* 本页无持久化子控件指针 */
}

void UiPageHome_OnKey(key_event_t ev)
{
    if (ev == KEY_EVENT_PAUSE_TOGGLE) {
        Ui_ShowVideos();
    } else if (ev == KEY_EVENT_REPLAY) {
        Ui_ShowSettings();
    } else if (ev == KEY_EVENT_NEXT && Touch_IsResistive()) {
        /* 保留硬件按键应急校准入口，不占用主页视觉空间 */
        Ui_ShowCalibrate();
    }
}
