#include "lv_port.h"
#include "lvgl.h"
#include "touch.h"

static lv_indev_drv_t s_indev_drv;
static lv_tap_cb_t    s_muted_tap_cb = NULL;
static uint8_t        s_swallow_until_release = 0;

void Lvgl_SetMutedTapCallback(lv_tap_cb_t cb)
{
    s_muted_tap_cb = cb;
}

static void lv_touch_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    static uint16_t last_x = 0;
    static uint16_t last_y = 0;
    uint16_t x = 0, y = 0;
    uint8_t  pressed;

    (void)drv;

    /* 4 点校准期间由校准向导独占原始 ADC 采样，避免与 LVGL 重复读 SPI */
    if (Touch_IsCalibrating()) {
        s_swallow_until_release = 0;
        data->point.x = (lv_coord_t)last_x;
        data->point.y = (lv_coord_t)last_y;
        data->state   = LV_INDEV_STATE_REL;
        return;
    }

    pressed = Touch_Read(&x, &y);

    if (pressed) {
        last_x = x;
        last_y = y;

        /* 全屏无 OSD 静默播放时：捕获按下沿唤醒 OSD，并吞掉本次按压直到松手，
         * 避免唤醒瞬间顺手误触到刚弹出来的底栏/顶栏按钮 */
        if (Lvgl_IsDisplayMuted()) {
            if (!s_swallow_until_release) {
                s_swallow_until_release = 1;
                if (s_muted_tap_cb != NULL) {
                    s_muted_tap_cb(x, y);
                }
            }
            data->point.x = (lv_coord_t)last_x;
            data->point.y = (lv_coord_t)last_y;
            data->state   = LV_INDEV_STATE_REL;
            return;
        }

        if (s_swallow_until_release) {
            data->point.x = (lv_coord_t)last_x;
            data->point.y = (lv_coord_t)last_y;
            data->state   = LV_INDEV_STATE_REL;
            return;
        }

        data->point.x = (lv_coord_t)x;
        data->point.y = (lv_coord_t)y;
        data->state   = LV_INDEV_STATE_PR;
    } else {
        s_swallow_until_release = 0;
        data->point.x = (lv_coord_t)last_x;
        data->point.y = (lv_coord_t)last_y;
        data->state   = LV_INDEV_STATE_REL;
    }
}

void lv_port_indev_init(void)
{
    lv_indev_drv_init(&s_indev_drv);
    s_indev_drv.type         = LV_INDEV_TYPE_POINTER;
    s_indev_drv.read_cb      = lv_touch_read_cb;
    /* 提高滚动触发阈值(默认10px→22px)：防止手指点选列表卡片时微小抖动被误判成滚动而吞掉点击 */
    s_indev_drv.scroll_limit = 22;
    s_indev_drv.scroll_throw = 18;
    lv_indev_drv_register(&s_indev_drv);
}
