#include "ui_internal.h"
#include "ui_theme.h"
#include "media_library.h"
#include "player.h"

#include <stdio.h>
#include <stdint.h>

/* ============================================================================
 *  页面二：视频选片子菜单 (Videos)
 * ========================================================================== */

static uint32_t s_last_list_gen = 0;

static void on_videos_back(lv_event_t *e)   { (void)e; Ui_ShowHome(); }
static void on_videos_rescan(lv_event_t *e) { (void)e; Player_CmdRescanSD(); }

static void on_video_card_click(lv_event_t *e)
{
    uint32_t idx = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    Ui_SetLastPlayedIndex((uint8_t)idx);
    Ui_ShowPlayer((uint8_t)idx);
}

void UiPageVideos_Enter(void)
{
    lv_obj_t       *scr, *list;
    lv_obj_t       *last_item = NULL;
    player_status_t st;
    uint8_t         i;
    uint8_t         last_idx = Ui_GetLastPlayedIndex();
    char            hbuf[24];

    ui_reset_display_mode();
    Player_GetStatus(&st);
    s_last_list_gen = st.list_gen;

    if (st.file_count > 0u) {
        snprintf(hbuf, sizeof(hbuf), "Videos (%u)", (unsigned)st.file_count);
    } else {
        snprintf(hbuf, sizeof(hbuf), "Videos");
    }

    scr = ui_screen_create();
    ui_make_header_bar(scr, hbuf, on_videos_back, LV_SYMBOL_REFRESH, on_videos_rescan);
    list = ui_make_scroll_body(scr, 10);

    if (st.file_count == 0u) {
        lv_obj_t *empty = ui_make_card(list, 292, 192);
        lv_obj_t *badge, *ic, *title, *sub, *btn;

        badge = lv_obj_create(empty);
        lv_obj_set_size(badge, 52, 52);
        lv_obj_clear_flag(badge, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_bg_color(badge, st.sd_ok ? COL_ACCENT_DIM : COL_WARN_DIM, 0);
        lv_obj_set_style_bg_opa(badge, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(badge, 0, 0);
        lv_obj_set_style_radius(badge, 26, 0);
        lv_obj_align(badge, LV_ALIGN_TOP_MID, 0, 4);

        ic = lv_label_create(badge);
        lv_label_set_text(ic, st.sd_ok ? LV_SYMBOL_VIDEO : LV_SYMBOL_SD_CARD);
        lv_obj_set_style_text_color(ic, st.sd_ok ? COL_ACCENT : COL_WARN, 0);
        lv_obj_set_style_text_font(ic, &lv_font_montserrat_20, 0);
        lv_obj_center(ic);

        title = lv_label_create(empty);
        lv_label_set_text(title, st.sd_ok ? "No Videos Found" : "SD Card Not Mounted");
        lv_obj_set_style_text_color(title, COL_TEXT, 0);
        lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
        lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 68);

        sub = lv_label_create(empty);
        lv_label_set_text(sub, st.sd_ok ? "Copy .vid files to SD root"
                                        : "Insert SD card and tap Rescan");
        lv_obj_set_style_text_color(sub, COL_SUB, 0);
        lv_obj_set_style_text_font(sub, &lv_font_montserrat_12, 0);
        lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 94);

        btn = ui_make_icon_btn(empty, LV_SYMBOL_REFRESH "  Rescan", 142, 40,
                               COL_ACCENT, COL_BG, on_videos_rescan, NULL);
        lv_obj_align(btn, LV_ALIGN_BOTTOM_MID, 0, 0);
    } else {
        for (i = 0; i < st.file_count; i++) {
            media_file_info_t fi;
            lv_obj_t *item, *dot, *ic, *name, *dur, *meta;
            char mbuf[40], tbuf[12];
            uint8_t is_last = (uint8_t)(i == last_idx);

            if (Media_GetFileInfo(i, &fi) != 0) continue;

            item = lv_btn_create(list);
            lv_obj_set_size(item, 292, 72);
            lv_obj_set_style_bg_color(item, COL_SURFACE, 0);
            lv_obj_set_style_bg_color(item, COL_SURFACE_HI, LV_STATE_PRESSED);
            lv_obj_set_style_bg_opa(item, LV_OPA_COVER, 0);
            lv_obj_set_style_border_color(item, is_last ? COL_ACCENT : COL_BORDER, 0);
            lv_obj_set_style_border_color(item, COL_ACCENT, LV_STATE_PRESSED);
            lv_obj_set_style_border_width(item, 1, 0);
            lv_obj_set_style_radius(item, 14, 0);
            lv_obj_set_style_shadow_width(item, 0, 0);
            lv_obj_set_style_pad_all(item, 0, 0);
            lv_obj_add_event_cb(item, on_video_card_click, LV_EVENT_CLICKED,
                                (void *)(uintptr_t)i);

            if (is_last) last_item = item;

            dot = lv_obj_create(item);
            lv_obj_set_size(dot, 40, 40);
            lv_obj_clear_flag(dot, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
            lv_obj_set_style_bg_color(dot, is_last ? COL_ACCENT : COL_ACCENT_DIM, 0);
            lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(dot, 0, 0);
            lv_obj_set_style_radius(dot, 20, 0);
            lv_obj_align(dot, LV_ALIGN_LEFT_MID, 12, 0);

            ic = lv_label_create(dot);
            lv_label_set_text(ic, LV_SYMBOL_PLAY);
            lv_obj_set_style_text_color(ic, is_last ? COL_BG : COL_ACCENT, 0);
            lv_obj_set_style_text_font(ic, &lv_font_montserrat_12, 0);
            lv_obj_center(ic);

            name = lv_label_create(item);
            lv_label_set_text(name, fi.name);
            lv_label_set_long_mode(name, LV_LABEL_LONG_DOT);
            lv_obj_set_width(name, 166);
            lv_obj_set_style_text_color(name, COL_TEXT, 0);
            lv_obj_set_style_text_font(name, &lv_font_montserrat_16, 0);
            lv_obj_set_pos(name, 62, 13);

            ui_fmt_mmss(tbuf, sizeof(tbuf), fi.total_frames, fi.fps);
            dur = lv_label_create(item);
            lv_label_set_text(dur, tbuf);
            lv_obj_set_style_text_color(dur, is_last ? COL_ACCENT : COL_SUB, 0);
            lv_obj_set_style_text_font(dur, &lv_font_montserrat_12, 0);
            lv_obj_align(dur, LV_ALIGN_TOP_RIGHT, -14, 16);

            snprintf(mbuf, sizeof(mbuf), "%ux%u  |  %u fps",
                     (unsigned)fi.width, (unsigned)fi.height, (unsigned)fi.fps);
            meta = lv_label_create(item);
            lv_label_set_text(meta, mbuf);
            lv_obj_set_style_text_color(meta, COL_SUB, 0);
            lv_obj_set_style_text_font(meta, &lv_font_montserrat_12, 0);
            lv_obj_set_pos(meta, 62, 43);

            if (fi.has_audio) {
                lv_obj_t *aud = lv_label_create(item);
                lv_label_set_text(aud, LV_SYMBOL_AUDIO);
                lv_obj_set_style_text_color(aud, is_last ? COL_ACCENT : COL_SUB, 0);
                lv_obj_set_style_text_font(aud, &lv_font_montserrat_12, 0);
                lv_obj_align(aud, LV_ALIGN_BOTTOM_RIGHT, -14, -14);
            }
        }
    }

    ui_screen_switch(scr);
    if (last_item != NULL) {
        lv_obj_scroll_to_view(last_item, LV_ANIM_OFF);
    }
}

void UiPageVideos_Leave(void)
{
    /* 本页无持久化子控件指针 */
}

void UiPageVideos_Refresh(void)
{
    player_status_t st;
    Player_GetStatus(&st);
    if (st.list_gen != s_last_list_gen) {
        Ui_ShowVideos();
    }
}

void UiPageVideos_OnKey(key_event_t ev)
{
    uint8_t cnt = Media_GetFileCount();

    if (ev == KEY_EVENT_REPLAY) {
        Ui_ShowHome();
    } else if (ev == KEY_EVENT_PAUSE_TOGGLE && cnt > 0u) {
        uint8_t idx = Ui_GetLastPlayedIndex();
        if (idx >= cnt) idx = 0u;
        Ui_SetLastPlayedIndex(idx);
        Ui_ShowPlayer(idx);
    } else if (ev == KEY_EVENT_NEXT) {
        Player_CmdRescanSD();
    }
}
