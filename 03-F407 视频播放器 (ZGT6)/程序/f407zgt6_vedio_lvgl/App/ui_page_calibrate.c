#include "ui_internal.h"
#include "ui_theme.h"
#include "media_library.h"
#include "touch.h"

#include <stdio.h>

/* ============================================================================
 *  页面五：电阻屏 4 点高精度校准向导 (Calibrate)
 *  每点连续采集 4 次稳定原始样本取均值，且强制物理 PEN 连续释放 >= 8 次防连跳
 * ========================================================================== */

#define CAL_AVG_SAMPLES     4u
#define CAL_RELEASE_TICKS   8u

/* 4 点校准十字靶屏幕坐标（距边距 36 px） */
static const uint16_t s_cal_sx[4] = { 36u, 284u,  36u, 284u };
static const uint16_t s_cal_sy[4] = { 36u,  36u, 444u, 444u };

static lv_obj_t *s_target       = NULL;
static lv_obj_t *s_target_h     = NULL;
static lv_obj_t *s_target_v     = NULL;
static lv_obj_t *s_target_dot   = NULL;
static lv_obj_t *s_dots[4]      = { NULL, NULL, NULL, NULL };
static lv_obj_t *s_lbl_hint     = NULL;
static lv_obj_t *s_lbl_sub      = NULL;
static uint8_t   s_step         = 0;
static uint8_t   s_wait_release = 1;
static uint8_t   s_rel_cnt      = 0;
static uint8_t   s_sample_cnt   = 0;
static uint8_t   s_visual_state = 0;   /* 0=ready, 1=sampling, 2=release */
static uint32_t  s_sum_x        = 0;
static uint32_t  s_sum_y        = 0;
static uint16_t  s_rx[4];
static uint16_t  s_ry[4];

static void cal_set_target_color(lv_color_t col)
{
    if (s_target != NULL)     lv_obj_set_style_border_color(s_target, col, 0);
    if (s_target_h != NULL)   lv_obj_set_style_bg_color(s_target_h, col, 0);
    if (s_target_v != NULL)   lv_obj_set_style_bg_color(s_target_v, col, 0);
    if (s_target_dot != NULL) lv_obj_set_style_bg_color(s_target_dot, col, 0);
}

static void cal_update_dots(uint8_t step)
{
    uint8_t i;
    for (i = 0; i < 4u; i++) {
        lv_color_t c;
        if (s_dots[i] == NULL) continue;
        if (i < step)       c = COL_OK;
        else if (i == step) c = COL_ACCENT;
        else                c = COL_SURFACE_HI;
        lv_obj_set_style_bg_color(s_dots[i], c, 0);
    }
}

static void cal_place_target(uint8_t step)
{
    char buf[48];

    if (s_target == NULL || step >= 4u) return;

    lv_obj_set_pos(s_target,
                   (lv_coord_t)(s_cal_sx[step] - 16),
                   (lv_coord_t)(s_cal_sy[step] - 16));
    cal_update_dots(step);

    if (s_wait_release && step > 0u) {
        s_visual_state = 2;
        cal_set_target_color(COL_SUB);
        ui_label_set_text_if_changed(s_lbl_hint, "Release screen...");
    } else {
        s_visual_state = 0;
        cal_set_target_color(COL_ACCENT);
        snprintf(buf, sizeof(buf), "Touch & hold target (%u / 4)",
                 (unsigned)(step + 1u));
        ui_label_set_text_if_changed(s_lbl_hint, buf);
    }
}

void UiPageCalibrate_Enter(void)
{
    lv_obj_t *scr, *row;
    uint8_t   i;

    ui_reset_display_mode();
    Touch_SetCalibrating(1);

    s_step         = 0;
    s_wait_release = 1;
    s_rel_cnt      = 0;
    s_sample_cnt   = 0;
    s_visual_state = 0;
    s_sum_x        = 0;
    s_sum_y        = 0;

    scr = ui_screen_create();

    /* 4 点进度指示圆点 */
    row = lv_obj_create(scr);
    lv_obj_set_size(row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_style_pad_column(row, 12, 0);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_align(row, LV_ALIGN_CENTER, 0, -40);

    for (i = 0; i < 4u; i++) {
        lv_obj_t *d = lv_obj_create(row);
        lv_obj_set_size(d, 10, 10);
        lv_obj_clear_flag(d, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_bg_color(d, COL_SURFACE_HI, 0);
        lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(d, 0, 0);
        lv_obj_set_style_radius(d, 5, 0);
        s_dots[i] = d;
    }

    s_lbl_hint = lv_label_create(scr);
    lv_obj_set_style_text_color(s_lbl_hint, COL_TEXT, 0);
    lv_obj_set_style_text_font(s_lbl_hint, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_align(s_lbl_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_lbl_hint, LV_ALIGN_CENTER, 0, -8);

    s_lbl_sub = lv_label_create(scr);
    lv_label_set_text(s_lbl_sub, "Press KEY1 to cancel");
    lv_obj_set_style_text_color(s_lbl_sub, COL_SUB, 0);
    lv_obj_set_style_text_font(s_lbl_sub, &lv_font_montserrat_12, 0);
    lv_obj_align(s_lbl_sub, LV_ALIGN_CENTER, 0, 22);

    /* 十字靶标（外环 + 十字线 + 中心锚点） */
    s_target = lv_obj_create(scr);
    lv_obj_set_size(s_target, 32, 32);
    lv_obj_clear_flag(s_target, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(s_target, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_color(s_target, COL_ACCENT, 0);
    lv_obj_set_style_border_width(s_target, 2, 0);
    lv_obj_set_style_radius(s_target, 16, 0);
    lv_obj_set_style_pad_all(s_target, 0, 0);

    s_target_h = lv_obj_create(s_target);
    lv_obj_set_size(s_target_h, 24, 2);
    lv_obj_set_style_bg_color(s_target_h, COL_ACCENT, 0);
    lv_obj_set_style_bg_opa(s_target_h, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_target_h, 0, 0);
    lv_obj_center(s_target_h);

    s_target_v = lv_obj_create(s_target);
    lv_obj_set_size(s_target_v, 2, 24);
    lv_obj_set_style_bg_color(s_target_v, COL_ACCENT, 0);
    lv_obj_set_style_bg_opa(s_target_v, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_target_v, 0, 0);
    lv_obj_center(s_target_v);

    s_target_dot = lv_obj_create(s_target);
    lv_obj_set_size(s_target_dot, 4, 4);
    lv_obj_set_style_bg_color(s_target_dot, COL_ACCENT, 0);
    lv_obj_set_style_bg_opa(s_target_dot, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_target_dot, 0, 0);
    lv_obj_set_style_radius(s_target_dot, 2, 0);
    lv_obj_center(s_target_dot);

    cal_place_target(0);
    ui_screen_switch(scr);
}

void UiPageCalibrate_Leave(void)
{
    uint8_t i;
    Touch_SetCalibrating(0);
    s_target     = NULL;
    s_target_h   = NULL;
    s_target_v   = NULL;
    s_target_dot = NULL;
    s_lbl_hint   = NULL;
    s_lbl_sub    = NULL;
    for (i = 0; i < 4u; i++) {
        s_dots[i] = NULL;
    }
}

void UiPageCalibrate_Poll(void)
{
    uint16_t rx = 0, ry = 0;
    uint8_t  pen_down = Touch_IsPenDown();

    /* 确认物理 PEN 引脚连续释放 >= 8 次 (~40 ms)，防止采样抖动误判抬手导致连跳下一点 */
    if (s_wait_release) {
        if (!pen_down) {
            if (++s_rel_cnt >= CAL_RELEASE_TICKS) {
                s_wait_release = 0;
                s_rel_cnt      = 0;
                s_sample_cnt   = 0;
                s_sum_x        = 0;
                s_sum_y        = 0;
                if (s_visual_state != 0 && s_step < 4u) {
                    char buf[48];
                    s_visual_state = 0;
                    cal_set_target_color(COL_ACCENT);
                    snprintf(buf, sizeof(buf), "Touch & hold target (%u / 4)",
                             (unsigned)(s_step + 1u));
                    ui_label_set_text_if_changed(s_lbl_hint, buf);
                }
            }
        } else {
            s_rel_cnt = 0;
        }
        return;
    }

    if (!pen_down) {
        s_sample_cnt = 0;
        s_sum_x      = 0;
        s_sum_y      = 0;
        if (s_visual_state != 0) {
            s_visual_state = 0;
            cal_set_target_color(COL_ACCENT);
        }
        return;
    }

    if (!Touch_ReadRaw(&rx, &ry)) {
        return;
    }

    if (s_visual_state != 1) {
        s_visual_state = 1;
        cal_set_target_color(COL_OK);
    }

    /* 连续采集 4 次稳定原始 ADC 样本再取均值，消除刚落笔瞬态偏移 */
    s_sum_x += rx;
    s_sum_y += ry;
    if (++s_sample_cnt < CAL_AVG_SAMPLES) {
        return;
    }

    s_rx[s_step] = (uint16_t)(s_sum_x / CAL_AVG_SAMPLES);
    s_ry[s_step] = (uint16_t)(s_sum_y / CAL_AVG_SAMPLES);
    printf("[cal] pt %u/%u screen=(%u,%u) raw=(%u,%u)\r\n",
           (unsigned)(s_step + 1u), 4u,
           (unsigned)s_cal_sx[s_step], (unsigned)s_cal_sy[s_step],
           (unsigned)s_rx[s_step], (unsigned)s_ry[s_step]);

    s_step++;
    s_wait_release = 1;
    s_rel_cnt      = 0;
    s_sample_cnt   = 0;
    s_sum_x        = 0;
    s_sum_y        = 0;

    if (s_step < 4u) {
        cal_place_target(s_step);
    } else if (Touch_CalibrateFrom4Points(s_cal_sx, s_cal_sy, s_rx, s_ry) == 0) {
        touch_cal_t cal;
        if (Touch_GetCalData(&cal) == 0) {
            if (Media_SaveTouchCal(&cal) != 0) {
                printf("[cal] saved in RAM only (SD unavailable)\r\n");
            }
        }
        Touch_SetCalibrating(0);
        Ui_ShowSettings();
    } else {
        printf("[cal] invalid 4-point data, retrying\r\n");
        s_step = 0;
        cal_place_target(0);
        ui_label_set_text_if_changed(s_lbl_hint, "Invalid points, retry (1 / 4)");
    }
}

void UiPageCalibrate_OnKey(key_event_t ev)
{
    if (ev == KEY_EVENT_REPLAY) {
        Ui_ShowSettings();
    }
}
