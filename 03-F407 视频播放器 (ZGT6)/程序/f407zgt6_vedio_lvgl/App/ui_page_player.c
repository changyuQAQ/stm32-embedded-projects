#include "ui_internal.h"
#include "ui_theme.h"
#include "media_library.h"
#include "player.h"
#include "lv_port.h"
#include "lcd_ili9488.h"

#include <stdio.h>

/* ============================================================================
 *  页面三：全屏视频播放器 + 零重叠悬浮播放条 (Player + OSD)
 *
 *  零重叠协议（Video ∩ LVGL = ∅）：
 *    - 顶栏 y = 0..47    (PLAYER_OSD_TOP_H = 48)
 *    - 镂空 y = 48..383  (PLAYER_OSD_HOLE_Y0..Y1，仅视频推帧)
 *    - 底栏 y = 384..479 (PLAYER_OSD_BOT_H = 96)
 * ========================================================================== */

#define OSD_AUTO_HIDE_MS    4000u
#define OSD_INITIAL_PEEK_MS 2500u

static lv_obj_t *s_top_bar           = NULL;
static lv_obj_t *s_bot_bar           = NULL;
static lv_obj_t *s_lbl_title         = NULL;
static lv_obj_t *s_lbl_meta          = NULL;
static lv_obj_t *s_slider_seek       = NULL;
static lv_obj_t *s_lbl_cur           = NULL;
static lv_obj_t *s_lbl_tot           = NULL;
static lv_obj_t *s_lbl_play          = NULL;
static lv_obj_t *s_btn_vol           = NULL;
static lv_obj_t *s_lbl_vol           = NULL;

static uint8_t   s_osd_visible       = 0;
static uint8_t   s_dragging_seek     = 0;
static uint32_t  s_osd_hide_deadline = 0;
static volatile uint8_t s_osd_wake_req = 0;

/* ============================================================================
 *  1. OSD 刷新与显隐切换（增量刷新，未变化控件不触发重绘）
 * ========================================================================== */

static void osd_kick_timer(uint32_t ms)
{
    s_osd_hide_deadline = lv_tick_get() + ms;
}

static void player_refresh_osd(void)
{
    player_status_t   st;
    media_file_info_t fi;
    char tbuf[16], mbuf[24];
    const char *play_sym;

    if (!s_osd_visible) return;

    Player_GetStatus(&st);
    if (st.file_count > 0u && st.cur_index < st.file_count) {
        Ui_SetLastPlayedIndex(st.cur_index);
    }

    if (Media_GetFileInfo(st.cur_index, &fi) == 0 && s_lbl_title != NULL) {
        ui_label_set_text_if_changed(s_lbl_title, fi.name);
        if (st.file_count > 0u) {
            snprintf(mbuf, sizeof(mbuf), "%u/%u",
                     (unsigned)(st.cur_index + 1u), (unsigned)st.file_count);
        } else {
            snprintf(mbuf, sizeof(mbuf), "%ux%u",
                     (unsigned)fi.width, (unsigned)fi.height);
        }
        ui_label_set_text_if_changed(s_lbl_meta, mbuf);
    }

    if (s_lbl_play != NULL) {
        if (st.state == PLAYER_PLAYING) {
            play_sym = LV_SYMBOL_PAUSE;
        } else if (st.state == PLAYER_FINISHED) {
            play_sym = LV_SYMBOL_REFRESH;
        } else {
            play_sym = LV_SYMBOL_PLAY;
        }
        ui_label_set_text_if_changed(s_lbl_play, play_sym);
    }

    if (s_lbl_vol != NULL && s_btn_vol != NULL) {
        uint8_t    is_muted = (uint8_t)(st.muted || st.volume == 0u);
        lv_color_t want_bg  = is_muted ? COL_WARN_DIM : COL_SURFACE_HI;
        lv_color_t want_fg  = is_muted ? COL_WARN     : COL_ACCENT;

        if (lv_obj_get_style_bg_color(s_btn_vol, 0).full != want_bg.full) {
            lv_obj_set_style_bg_color(s_btn_vol, want_bg, 0);
            lv_obj_set_style_border_color(s_btn_vol, is_muted ? COL_WARN : COL_BORDER, 0);
        }
        if (lv_obj_get_style_text_color(s_lbl_vol, 0).full != want_fg.full) {
            lv_obj_set_style_text_color(s_lbl_vol, want_fg, 0);
        }

        if (is_muted) {
            ui_label_set_text_if_changed(s_lbl_vol, LV_SYMBOL_MUTE);
        } else {
            snprintf(mbuf, sizeof(mbuf), "%u%%", (unsigned)ui_vol_to_pct(st.volume));
            ui_label_set_text_if_changed(s_lbl_vol, mbuf);
        }
    }

    if (!s_dragging_seek) {
        uint16_t fps = st.target_fps ? st.target_fps : MEDIA_DEFAULT_FPS;
        ui_fmt_mmss(tbuf, sizeof(tbuf), st.cur_frame, fps);
        ui_label_set_text_if_changed(s_lbl_cur, tbuf);

        ui_fmt_mmss(tbuf, sizeof(tbuf), st.total_frames, fps);
        ui_label_set_text_if_changed(s_lbl_tot, tbuf);

        if (s_slider_seek != NULL) {
            int32_t pos = 0;
            if (st.total_frames > 1u) {
                pos = (int32_t)((st.cur_frame * 1000u) / (st.total_frames - 1u));
                if (pos > 1000) pos = 1000;
            }
            if (lv_slider_get_value(s_slider_seek) != pos) {
                lv_slider_set_value(s_slider_seek, pos, LV_ANIM_OFF);
            }
        }
    }
}

static void player_set_osd(uint8_t visible, uint32_t timeout_ms)
{
    if (visible) {
        s_osd_visible = 1;
        osd_kick_timer(timeout_ms);

        /* 严格顺序：先通知视频让出顶/底栏 -> 设 LVGL 镂空 -> 解除 LVGL 静默 */
        Player_SetOsdVisible(1);
        Lvgl_SetVideoHole(1, PLAYER_OSD_HOLE_Y0, PLAYER_OSD_HOLE_Y1);
        Lvgl_SetDisplayMuted(0);

        player_refresh_osd();
        if (s_top_bar != NULL) lv_obj_invalidate(s_top_bar);
        if (s_bot_bar != NULL) lv_obj_invalidate(s_bot_bar);
    } else {
        s_osd_visible   = 0;
        s_dragging_seek = 0;

        /* 严格逆序：先静默 LVGL -> 清镂空 -> 通知视频恢复全屏推帧 */
        Lvgl_SetDisplayMuted(1);
        Lvgl_SetVideoHole(0, 0, 0);
        Player_SetOsdVisible(0);
    }
}

/* ============================================================================
 *  2. 控件事件回调
 * ========================================================================== */

static void on_hole_click(lv_event_t *e)
{
    (void)e;
    if (s_osd_visible) {
        player_set_osd(0, 0);
    }
}

static void on_back(lv_event_t *e)
{
    (void)e;
    Player_CmdStop();
    Ui_ShowVideos();
}

static void on_prev(lv_event_t *e)
{
    (void)e;
    osd_kick_timer(OSD_AUTO_HIDE_MS);
    Player_CmdPrev();
}

static void on_playpause(lv_event_t *e)
{
    (void)e;
    osd_kick_timer(OSD_AUTO_HIDE_MS);
    Player_CmdPlayPause();
    player_refresh_osd();
}

static void on_next(lv_event_t *e)
{
    (void)e;
    osd_kick_timer(OSD_AUTO_HIDE_MS);
    Player_CmdNext();
}

static void on_vol_dn(lv_event_t *e)
{
    player_status_t st;
    (void)e;
    osd_kick_timer(OSD_AUTO_HIDE_MS);
    Player_GetStatus(&st);
    Player_CmdSetVolume((st.volume >= 4u) ? (uint8_t)(st.volume - 4u) : 0u);
    player_refresh_osd();
}

static void on_vol_up(lv_event_t *e)
{
    player_status_t st;
    uint8_t         next_v;
    (void)e;
    osd_kick_timer(OSD_AUTO_HIDE_MS);
    Player_GetStatus(&st);
    next_v = (st.volume <= 59u) ? (uint8_t)(st.volume + 4u) : 63u;
    Player_CmdSetVolume(next_v);
    if (next_v > 0u) {
        Player_CmdSetMuted(0);
    }
    player_refresh_osd();
}

static void on_vol_mute(lv_event_t *e)
{
    player_status_t st;
    (void)e;
    osd_kick_timer(OSD_AUTO_HIDE_MS);
    Player_GetStatus(&st);
    Player_CmdSetMuted((uint8_t)!st.muted);
    player_refresh_osd();
}

static void on_seek(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    player_status_t st;
    int32_t         val;

    Player_GetStatus(&st);
    if (st.total_frames <= 1u || s_slider_seek == NULL) return;

    osd_kick_timer(OSD_AUTO_HIDE_MS);
    val = lv_slider_get_value(s_slider_seek);
    if (val < 0)    val = 0;
    if (val > 1000) val = 1000;

    if (code == LV_EVENT_PRESSED || code == LV_EVENT_VALUE_CHANGED) {
        char     tbuf[12];
        uint32_t target = ((uint32_t)val * (st.total_frames - 1u)) / 1000u;
        s_dragging_seek = 1;
        ui_fmt_mmss(tbuf, sizeof(tbuf), target, st.target_fps ? st.target_fps : MEDIA_DEFAULT_FPS);
        ui_label_set_text_if_changed(s_lbl_cur, tbuf);
    } else if (code == LV_EVENT_RELEASED) {
        uint32_t target = ((uint32_t)val * (st.total_frames - 1u)) / 1000u;
        s_dragging_seek = 0;
        Player_CmdSeekFrame(target);
    } else if (code == LV_EVENT_PRESS_LOST) {
        s_dragging_seek = 0;
    }
}

/* ============================================================================
 *  3. 页面生命周期与按键分发
 * ========================================================================== */

void UiPagePlayer_Enter(uint8_t index)
{
    lv_obj_t *scr, *top, *hole, *bot, *sep;
    lv_obj_t *btn_back, *btn_prev, *btn_play, *btn_next, *btn_vdn, *btn_vup;

    s_dragging_seek = 0;
    s_osd_visible   = 0;
    s_osd_wake_req  = 0;

    scr = ui_screen_create();
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);

    /* ---- 顶栏 OSD (y = 0 .. 47) ---- */
    top = lv_obj_create(scr);
    lv_obj_set_pos(top, 0, 0);
    lv_obj_set_size(top, LCD_WIDTH, PLAYER_OSD_TOP_H);
    lv_obj_clear_flag(top, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(top, COL_OSD_BG, 0);
    lv_obj_set_style_bg_opa(top, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(top, 1, 0);
    lv_obj_set_style_border_side(top, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(top, COL_BORDER, 0);
    lv_obj_set_style_radius(top, 0, 0);
    lv_obj_set_style_pad_all(top, 0, 0);
    s_top_bar = top;

    btn_back = ui_make_icon_btn(top, LV_SYMBOL_LEFT, 42, 34,
                                COL_SURFACE, COL_TEXT, on_back, NULL);
    lv_obj_set_ext_click_area(btn_back, 8);
    lv_obj_align(btn_back, LV_ALIGN_LEFT_MID, 8, 0);

    s_lbl_title = lv_label_create(top);
    lv_label_set_text(s_lbl_title, "Loading...");
    lv_label_set_long_mode(s_lbl_title, LV_LABEL_LONG_DOT);
    lv_obj_set_width(s_lbl_title, 198);
    lv_obj_set_style_text_color(s_lbl_title, COL_TEXT, 0);
    lv_obj_set_style_text_font(s_lbl_title, &lv_font_montserrat_14, 0);
    lv_obj_align(s_lbl_title, LV_ALIGN_LEFT_MID, 58, 0);

    s_lbl_meta = lv_label_create(top);
    lv_label_set_text(s_lbl_meta, "");
    lv_obj_set_style_text_color(s_lbl_meta, COL_SUB, 0);
    lv_obj_set_style_text_font(s_lbl_meta, &lv_font_montserrat_12, 0);
    lv_obj_align(s_lbl_meta, LV_ALIGN_RIGHT_MID, -12, 0);

    /* ---- 中间视频触控区 (y = 48 .. 383，LVGL 镂空永不送显，点击收起 OSD) ---- */
    hole = lv_obj_create(scr);
    lv_obj_set_pos(hole, 0, PLAYER_OSD_HOLE_Y0);
    lv_obj_set_size(hole, LCD_WIDTH, (lv_coord_t)(PLAYER_OSD_HOLE_Y1 - PLAYER_OSD_HOLE_Y0 + 1u));
    lv_obj_clear_flag(hole, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_opa(hole, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(hole, 0, 0);
    lv_obj_set_style_pad_all(hole, 0, 0);
    lv_obj_add_event_cb(hole, on_hole_click, LV_EVENT_CLICKED, NULL);

    /* ---- 底栏 OSD (y = 384 .. 479，高度 96 px) ---- */
    bot = lv_obj_create(scr);
    lv_obj_set_pos(bot, 0, (lv_coord_t)(LCD_HEIGHT - PLAYER_OSD_BOT_H));
    lv_obj_set_size(bot, LCD_WIDTH, PLAYER_OSD_BOT_H);
    lv_obj_clear_flag(bot, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(bot, COL_OSD_BG, 0);
    lv_obj_set_style_bg_opa(bot, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(bot, 1, 0);
    lv_obj_set_style_border_side(bot, LV_BORDER_SIDE_TOP, 0);
    lv_obj_set_style_border_color(bot, COL_BORDER, 0);
    lv_obj_set_style_radius(bot, 0, 0);
    lv_obj_set_style_pad_all(bot, 0, 0);
    s_bot_bar = bot;

    /* Row 1: 时间 + 易拖拽 Seek 进度条（与 Row 2 热区严格零重叠） */
    s_lbl_cur = lv_label_create(bot);
    lv_label_set_text(s_lbl_cur, "00:00");
    lv_obj_set_style_text_color(s_lbl_cur, COL_TEXT, 0);
    lv_obj_set_style_text_font(s_lbl_cur, &lv_font_montserrat_12, 0);
    lv_obj_set_pos(s_lbl_cur, 10, 12);

    s_slider_seek = ui_make_slider(bot, 0, 1000, 200, 10);
    lv_obj_set_ext_click_area(s_slider_seek, 12);
    lv_obj_set_pos(s_slider_seek, 60, 14);
    lv_obj_add_event_cb(s_slider_seek, on_seek, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(s_slider_seek, on_seek, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(s_slider_seek, on_seek, LV_EVENT_RELEASED, NULL);
    lv_obj_add_event_cb(s_slider_seek, on_seek, LV_EVENT_PRESS_LOST, NULL);

    s_lbl_tot = lv_label_create(bot);
    lv_label_set_text(s_lbl_tot, "00:00");
    lv_obj_set_style_text_color(s_lbl_tot, COL_SUB, 0);
    lv_obj_set_style_text_font(s_lbl_tot, &lv_font_montserrat_12, 0);
    lv_obj_align(s_lbl_tot, LV_ALIGN_TOP_RIGHT, -10, 12);

    /* Row 2: 播控组 | 竖分割线 | 音量组（左右对称 10 px 边距，独立 +3 px 热区防误触邻键） */
    btn_prev = ui_make_icon_btn(bot, LV_SYMBOL_PREV, 40, 38,
                                COL_SURFACE, COL_TEXT, on_prev, NULL);
    lv_obj_set_ext_click_area(btn_prev, 3);
    lv_obj_set_pos(btn_prev, 10, 46);

    btn_play = ui_make_icon_btn(bot, LV_SYMBOL_PAUSE, 56, 38,
                                COL_ACCENT, COL_BG, on_playpause, NULL);
    lv_obj_set_ext_click_area(btn_play, 3);
    lv_obj_set_pos(btn_play, 56, 46);
    s_lbl_play = lv_obj_get_child(btn_play, 0);

    btn_next = ui_make_icon_btn(bot, LV_SYMBOL_NEXT, 40, 38,
                                COL_SURFACE, COL_TEXT, on_next, NULL);
    lv_obj_set_ext_click_area(btn_next, 3);
    lv_obj_set_pos(btn_next, 118, 46);

    sep = lv_obj_create(bot);
    lv_obj_set_pos(sep, 166, 54);
    lv_obj_set_size(sep, 1, 22);
    lv_obj_clear_flag(sep, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(sep, COL_BORDER, 0);
    lv_obj_set_style_bg_opa(sep, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(sep, 0, 0);
    lv_obj_set_style_radius(sep, 0, 0);

    btn_vdn = ui_make_icon_btn(bot, "-", 36, 38,
                               COL_SURFACE, COL_TEXT, on_vol_dn, NULL);
    lv_obj_set_ext_click_area(btn_vdn, 3);
    lv_obj_set_pos(btn_vdn, 176, 46);

    s_btn_vol = ui_make_icon_btn(bot, "79%", 52, 38,
                                 COL_SURFACE_HI, COL_ACCENT, on_vol_mute, NULL);
    lv_obj_set_ext_click_area(s_btn_vol, 3);
    lv_obj_set_pos(s_btn_vol, 217, 46);
    s_lbl_vol = lv_obj_get_child(s_btn_vol, 0);

    btn_vup = ui_make_icon_btn(bot, "+", 36, 38,
                               COL_SURFACE, COL_TEXT, on_vol_up, NULL);
    lv_obj_set_ext_click_area(btn_vup, 3);
    lv_obj_set_pos(btn_vup, 274, 46);

    Lvgl_SetVideoHole(1, PLAYER_OSD_HOLE_Y0, PLAYER_OSD_HOLE_Y1);
    Lvgl_SetDisplayMuted(0);
    ui_screen_switch(scr);

    player_set_osd(1, OSD_INITIAL_PEEK_MS);
    Player_CmdPlay(index);
}

void UiPagePlayer_Leave(void)
{
    s_top_bar       = NULL;
    s_bot_bar       = NULL;
    s_lbl_title     = NULL;
    s_lbl_meta      = NULL;
    s_slider_seek   = NULL;
    s_lbl_cur       = NULL;
    s_lbl_tot       = NULL;
    s_lbl_play      = NULL;
    s_btn_vol       = NULL;
    s_lbl_vol       = NULL;
    s_osd_visible   = 0;
    s_dragging_seek = 0;
    s_osd_wake_req  = 0;
}

void UiPagePlayer_OnMutedTap(void)
{
    s_osd_wake_req = 1;
}

void UiPagePlayer_OnPlaybackFinished(void)
{
    player_set_osd(1, OSD_AUTO_HIDE_MS);
}

void UiPagePlayer_Poll(void)
{
    if (s_osd_wake_req) {
        s_osd_wake_req = 0;
        if (!s_osd_visible) {
            player_set_osd(1, OSD_AUTO_HIDE_MS);
        }
    }
}

void UiPagePlayer_Tick500ms(uint32_t now_ms)
{
    player_status_t st;

    if (!s_osd_visible) return;

    Player_GetStatus(&st);
    player_refresh_osd();

    if (st.state == PLAYER_PLAYING && !s_dragging_seek) {
        if ((int32_t)(now_ms - s_osd_hide_deadline) >= 0) {
            player_set_osd(0, 0);
        }
    } else {
        osd_kick_timer(OSD_AUTO_HIDE_MS);
    }
}

uint8_t UiPagePlayer_IsOsdVisible(void)
{
    return s_osd_visible;
}

void UiPagePlayer_OnKey(key_event_t ev)
{
    switch (ev) {
        case KEY_EVENT_PAUSE_TOGGLE:
            Player_CmdPlayPause();
            player_set_osd(1, OSD_AUTO_HIDE_MS);
            break;
        case KEY_EVENT_REPLAY:
            if (!s_osd_visible) {
                player_set_osd(1, OSD_AUTO_HIDE_MS);
            } else {
                Player_CmdStop();
                Ui_ShowVideos();
            }
            break;
        case KEY_EVENT_NEXT:
            Player_CmdNext();
            player_set_osd(1, OSD_INITIAL_PEEK_MS);
            break;
        default:
            break;
    }
}
