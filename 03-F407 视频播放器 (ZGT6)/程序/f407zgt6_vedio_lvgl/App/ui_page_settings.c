#include "ui_internal.h"
#include "ui_theme.h"
#include "player.h"
#include "touch.h"

#include "FreeRTOS.h"

#include <stdio.h>

/* ============================================================================
 *  页面四：系统设置与状态中心 (Settings)
 *  承接原主页的全部状态信息（音频、SD 存储与重扫、触控与校准、系统监控）
 * ========================================================================== */

static lv_obj_t *s_pill_vol      = NULL;
static lv_obj_t *s_lbl_vol       = NULL;
static lv_obj_t *s_slider_vol    = NULL;
static lv_obj_t *s_sw_mute       = NULL;

static lv_obj_t *s_pill_sd       = NULL;
static lv_obj_t *s_lbl_sd_state  = NULL;
static lv_obj_t *s_lbl_sd_cap    = NULL;
static lv_obj_t *s_lbl_sd_files  = NULL;
static lv_obj_t *s_lbl_rescan    = NULL;

static lv_obj_t *s_pill_tp       = NULL;
static lv_obj_t *s_lbl_tp_state  = NULL;
static lv_obj_t *s_lbl_tp_chip   = NULL;

static lv_obj_t *s_lbl_rtos_mem  = NULL;
static lv_obj_t *s_lbl_lvgl_mem  = NULL;
static lv_obj_t *s_lbl_playback  = NULL;

static uint8_t   s_rescanning    = 0;
static uint8_t   s_rescan_ticks  = 0;
static uint32_t  s_rescan_gen    = 0;

static void on_settings_back(lv_event_t *e)      { (void)e; Ui_ShowHome(); }
static void on_settings_calibrate(lv_event_t *e) { (void)e; Ui_ShowCalibrate(); }

/* 创建卡片内的自适应 Flex 布局与标题行（左标题 + 可选右状态徽章） */
static lv_obj_t *make_settings_card(lv_obj_t *body, const char *title,
                                    const char *pill_txt, lv_color_t pill_bg, lv_color_t pill_fg,
                                    lv_obj_t **out_pill, lv_obj_t **out_pill_lbl)
{
    lv_obj_t *card = ui_make_card(body, 292, LV_SIZE_CONTENT);
    lv_obj_t *hdr, *lbl;

    lv_obj_set_flex_flow(card, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(card, 10, 0);

    hdr = lv_obj_create(card);
    lv_obj_set_size(hdr, lv_pct(100), LV_SIZE_CONTENT);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(hdr, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(hdr, 0, 0);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_set_flex_flow(hdr, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(hdr, LV_FLEX_ALIGN_SPACE_BETWEEN,
                          LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lbl = lv_label_create(hdr);
    lv_label_set_text(lbl, title);
    lv_obj_set_style_text_color(lbl, COL_TEXT, 0);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);

    if (pill_txt != NULL) {
        lv_obj_t *p = ui_make_pill(hdr, pill_txt, pill_bg, pill_fg, out_pill_lbl);
        if (out_pill != NULL) *out_pill = p;
    }

    return card;
}

void UiPageSettings_Refresh(void)
{
    player_status_t  st;
    lv_mem_monitor_t mon;
    char buf[48];

    Player_GetStatus(&st);

    /* 1. 音频状态 */
    if (s_pill_vol != NULL && s_lbl_vol != NULL) {
        if (st.muted || st.volume == 0) {
            ui_pill_set(s_pill_vol, s_lbl_vol, "MUTED", COL_WARN_DIM, COL_WARN);
        } else {
            snprintf(buf, sizeof(buf), "%u%%  (%u/63)",
                     (unsigned)ui_vol_to_pct(st.volume), (unsigned)st.volume);
            ui_pill_set(s_pill_vol, s_lbl_vol, buf, COL_ACCENT_DIM, COL_ACCENT);
        }
    }
    if (s_slider_vol != NULL && !lv_obj_has_state(s_slider_vol, LV_STATE_PRESSED)) {
        if (lv_slider_get_value(s_slider_vol) != (int32_t)st.volume) {
            lv_slider_set_value(s_slider_vol, st.volume, LV_ANIM_OFF);
        }
    }
    if (s_sw_mute != NULL) {
        uint8_t checked = lv_obj_has_state(s_sw_mute, LV_STATE_CHECKED) ? 1u : 0u;
        if (checked != st.muted) {
            if (st.muted) lv_obj_add_state(s_sw_mute, LV_STATE_CHECKED);
            else          lv_obj_clear_state(s_sw_mute, LV_STATE_CHECKED);
        }
    }

    /* 2. SD 存储与重扫状态 */
    if (s_pill_sd != NULL && s_lbl_sd_state != NULL) {
        if (st.sd_ok) {
            ui_pill_set(s_pill_sd, s_lbl_sd_state, "MOUNTED", COL_OK_DIM, COL_OK);
        } else {
            ui_pill_set(s_pill_sd, s_lbl_sd_state, "NO CARD", COL_WARN_DIM, COL_WARN);
        }
    }
    if (s_lbl_sd_cap != NULL) {
        if (st.sd_ok) {
            snprintf(buf, sizeof(buf), "%lu MB", (unsigned long)st.sd_mb);
        } else {
            snprintf(buf, sizeof(buf), "Not detected");
        }
        ui_label_set_text_if_changed(s_lbl_sd_cap, buf);
    }
    if (s_lbl_sd_files != NULL) {
        snprintf(buf, sizeof(buf), "%u .vid file%s",
                 (unsigned)st.file_count, (st.file_count == 1u) ? "" : "s");
        ui_label_set_text_if_changed(s_lbl_sd_files, buf);
    }
    if (s_rescanning) {
        if (st.list_gen != s_rescan_gen || ++s_rescan_ticks >= 6u) {
            s_rescanning   = 0;
            s_rescan_ticks = 0;
            if (s_lbl_rescan != NULL) {
                ui_label_set_text_if_changed(s_lbl_rescan,
                                             LV_SYMBOL_REFRESH "  Rescan SD Card");
            }
        }
    }

    /* 3. 触摸屏状态 */
    if (s_pill_tp != NULL && s_lbl_tp_state != NULL) {
        if (Touch_IsCalibrated()) {
            ui_pill_set(s_pill_tp, s_lbl_tp_state, "CALIBRATED", COL_OK_DIM, COL_OK);
        } else {
            ui_pill_set(s_pill_tp, s_lbl_tp_state, "DEFAULT", COL_WARN_DIM, COL_WARN);
        }
    }
    if (s_lbl_tp_chip != NULL) {
        ui_label_set_text_if_changed(s_lbl_tp_chip, Touch_ChipName());
    }

    /* 4. 系统与性能监控 */
    if (s_lbl_rtos_mem != NULL) {
        snprintf(buf, sizeof(buf), "%u B", (unsigned)xPortGetFreeHeapSize());
        ui_label_set_text_if_changed(s_lbl_rtos_mem, buf);
    }
    if (s_lbl_lvgl_mem != NULL) {
        lv_mem_monitor(&mon);
        snprintf(buf, sizeof(buf), "%lu B (%u%% used)",
                 (unsigned long)mon.free_size, (unsigned)mon.used_pct);
        ui_label_set_text_if_changed(s_lbl_lvgl_mem, buf);
    }
    if (s_lbl_playback != NULL) {
        if (st.real_fps > 0u) {
            snprintf(buf, sizeof(buf), "%lu fps  |  %lu underrun",
                     (unsigned long)st.real_fps, (unsigned long)st.audio_underruns);
        } else {
            snprintf(buf, sizeof(buf), "Idle");
        }
        ui_label_set_text_if_changed(s_lbl_playback, buf);
    }
}

static void apply_volume(uint8_t v)
{
    if (v > 63u) v = 63u;
    Player_CmdSetVolume(v);
    if (v > 0u) {
        Player_CmdSetMuted(0);
    }
    if (s_slider_vol != NULL) {
        lv_slider_set_value(s_slider_vol, v, LV_ANIM_OFF);
    }
    UiPageSettings_Refresh();
}

static void on_vol_slider(lv_event_t *e)
{
    int32_t v = lv_slider_get_value(lv_event_get_target(e));
    if (v < 0)  v = 0;
    if (v > 63) v = 63;
    apply_volume((uint8_t)v);
}

static void on_vol_dn(lv_event_t *e)
{
    player_status_t st;
    (void)e;
    Player_GetStatus(&st);
    apply_volume((st.volume >= 4u) ? (uint8_t)(st.volume - 4u) : 0u);
}

static void on_vol_up(lv_event_t *e)
{
    player_status_t st;
    (void)e;
    Player_GetStatus(&st);
    apply_volume((st.volume <= 59u) ? (uint8_t)(st.volume + 4u) : 63u);
}

static void on_mute_sw(lv_event_t *e)
{
    uint8_t on = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED) ? 1u : 0u;
    Player_CmdSetMuted(on);
    UiPageSettings_Refresh();
}

static void on_rescan_sd(lv_event_t *e)
{
    player_status_t st;
    (void)e;
    if (s_rescanning) return;

    Player_GetStatus(&st);
    s_rescan_gen   = st.list_gen;
    s_rescanning   = 1;
    s_rescan_ticks = 0;
    if (s_lbl_rescan != NULL) {
        ui_label_set_text_if_changed(s_lbl_rescan, "Scanning SD...");
    }
    Player_CmdRescanSD();
}

void UiPageSettings_Enter(void)
{
    lv_obj_t       *scr, *body, *c_aud, *c_sd, *c_tp, *c_sys;
    lv_obj_t       *row, *lbl, *btn;
    player_status_t st;

    s_rescanning   = 0;
    s_rescan_ticks = 0;

    ui_reset_display_mode();
    Player_GetStatus(&st);

    scr = ui_screen_create();
    ui_make_header_bar(scr, "Settings", on_settings_back, NULL, NULL);
    body = ui_make_scroll_body(scr, 12);

    /* ---- 卡片 1：音频设置（含步进按键 + 滑条 + 静音开关） ---- */
    c_aud = make_settings_card(body, LV_SYMBOL_VOLUME_MAX "  Audio",
                               "0%", COL_ACCENT_DIM, COL_ACCENT,
                               &s_pill_vol, &s_lbl_vol);

    row = lv_obj_create(c_aud);
    lv_obj_set_size(row, lv_pct(100), 34);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN,
                          LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    btn = ui_make_icon_btn(row, "-", 34, 32, COL_SURFACE_HI, COL_TEXT, on_vol_dn, NULL);
    lv_obj_set_ext_click_area(btn, 4);

    s_slider_vol = ui_make_slider(row, 0, 63, 174, 10);
    lv_slider_set_value(s_slider_vol, st.volume, LV_ANIM_OFF);
    lv_obj_add_event_cb(s_slider_vol, on_vol_slider, LV_EVENT_VALUE_CHANGED, NULL);

    btn = ui_make_icon_btn(row, "+", 34, 32, COL_SURFACE_HI, COL_TEXT, on_vol_up, NULL);
    lv_obj_set_ext_click_area(btn, 4);

    ui_make_divider(c_aud, lv_pct(100));

    row = lv_obj_create(c_aud);
    lv_obj_set_size(row, lv_pct(100), 28);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN,
                          LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lbl = lv_label_create(row);
    lv_label_set_text(lbl, "Mute Output");
    lv_obj_set_style_text_color(lbl, COL_SUB, 0);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);

    s_sw_mute = lv_switch_create(row);
    lv_obj_set_size(s_sw_mute, 48, 26);
    lv_obj_set_ext_click_area(s_sw_mute, 10);
    lv_obj_set_style_bg_color(s_sw_mute, COL_SURFACE_HI, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_sw_mute, COL_ACCENT,
                              LV_PART_INDICATOR | LV_STATE_CHECKED);
    lv_obj_set_style_bg_color(s_sw_mute, COL_TEXT, LV_PART_KNOB);
    if (st.muted) lv_obj_add_state(s_sw_mute, LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_sw_mute, on_mute_sw, LV_EVENT_VALUE_CHANGED, NULL);

    /* ---- 卡片 2：SD 存储与媒体库（原主页存储信息统一收拢于此） ---- */
    c_sd = make_settings_card(body, LV_SYMBOL_SD_CARD "  Storage",
                              "MOUNTED", COL_OK_DIM, COL_OK,
                              &s_pill_sd, &s_lbl_sd_state);

    ui_make_kv_row(c_sd, "SD Capacity", "--", &s_lbl_sd_cap);
    ui_make_kv_row(c_sd, "Video Library", "0 .vid files", &s_lbl_sd_files);

    btn = ui_make_icon_btn(c_sd, LV_SYMBOL_REFRESH "  Rescan SD Card", 262, 36,
                           COL_SURFACE_HI, COL_ACCENT, on_rescan_sd, NULL);
    lv_obj_set_ext_click_area(btn, 4);
    s_lbl_rescan = lv_obj_get_child(btn, 0);

    /* ---- 卡片 3：触摸屏与 4 点校准 ---- */
    c_tp = make_settings_card(body, "Touchscreen",
                              "CALIBRATED", COL_OK_DIM, COL_OK,
                              &s_pill_tp, &s_lbl_tp_state);

    ui_make_kv_row(c_tp, "Controller", Touch_ChipName(), &s_lbl_tp_chip);

    if (Touch_IsResistive()) {
        btn = ui_make_icon_btn(c_tp, "Calibrate Touch (4-Pt)", 262, 38,
                               COL_ACCENT, COL_BG, on_settings_calibrate, NULL);
        lv_obj_set_ext_click_area(btn, 4);
    } else {
        ui_make_kv_row(c_tp, "Calibration", "Auto (Capacitive)", NULL);
    }

    /* ---- 卡片 4：系统硬件与运行监控 ---- */
    c_sys = make_settings_card(body, "System",
                               "STM32F407", COL_SURFACE_HI, COL_SUB,
                               NULL, NULL);

    ui_make_kv_row(c_sys, "Display", "ILI9488  320x480", NULL);
    ui_make_kv_row(c_sys, "RTOS CCM Free", "--", &s_lbl_rtos_mem);
    ui_make_kv_row(c_sys, "LVGL Heap", "--", &s_lbl_lvgl_mem);
    ui_make_kv_row(c_sys, "Last Playback", "Idle", &s_lbl_playback);

    ui_screen_switch(scr);
    UiPageSettings_Refresh();
}

void UiPageSettings_Leave(void)
{
    s_pill_vol     = NULL;
    s_lbl_vol      = NULL;
    s_slider_vol   = NULL;
    s_sw_mute      = NULL;
    s_pill_sd      = NULL;
    s_lbl_sd_state = NULL;
    s_lbl_sd_cap   = NULL;
    s_lbl_sd_files = NULL;
    s_lbl_rescan   = NULL;
    s_pill_tp      = NULL;
    s_lbl_tp_state = NULL;
    s_lbl_tp_chip  = NULL;
    s_lbl_rtos_mem = NULL;
    s_lbl_lvgl_mem = NULL;
    s_lbl_playback = NULL;
    s_rescanning   = 0;
}

void UiPageSettings_OnKey(key_event_t ev)
{
    if (ev == KEY_EVENT_REPLAY) {
        Ui_ShowHome();
    } else if (ev == KEY_EVENT_NEXT && Touch_IsResistive()) {
        Ui_ShowCalibrate();
    }
}
