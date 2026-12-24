#include "ui_app.h"
#include "ui_internal.h"
#include "player.h"
#include "lv_port.h"
#include "lvgl.h"
#include "touch.h"
#include "keys.h"

#include "FreeRTOS.h"
#include "task.h"

/* ============================================================================
 *  UI 路由层与 LVGL 主任务（页面切换、按键直采分发、播完回调响应）
 * ========================================================================== */

#define UI_TASK_STACK       1024u   /* 字 = 4 B，位于 CCM ucHeap */
#define UI_TASK_PRIO        5u      /* keys(7) > reader(6) > lvgl_ui(5) > display(4) */

static ui_page_t        s_page            = UI_PAGE_NONE;
static uint8_t          s_last_played_idx = 0;
static volatile uint8_t s_finished_notify = 0;

static void leave_current_page(void)
{
    switch (s_page) {
        case UI_PAGE_HOME:      UiPageHome_Leave();      break;
        case UI_PAGE_VIDEOS:    UiPageVideos_Leave();    break;
        case UI_PAGE_PLAYER:    UiPagePlayer_Leave();    break;
        case UI_PAGE_SETTINGS:  UiPageSettings_Leave();  break;
        case UI_PAGE_CALIBRATE: UiPageCalibrate_Leave(); break;
        default: break;
    }
}

ui_page_t Ui_GetCurrentPage(void)             { return s_page; }
uint8_t   Ui_GetLastPlayedIndex(void)         { return s_last_played_idx; }
void      Ui_SetLastPlayedIndex(uint8_t idx)  { s_last_played_idx = idx; }

void Ui_ShowHome(void)
{
    leave_current_page();
    s_page = UI_PAGE_HOME;
    UiPageHome_Enter();
}

void Ui_ShowVideos(void)
{
    leave_current_page();
    s_page = UI_PAGE_VIDEOS;
    UiPageVideos_Enter();
}

void Ui_ShowPlayer(uint8_t index)
{
    leave_current_page();
    s_page = UI_PAGE_PLAYER;
    UiPagePlayer_Enter(index);
}

void Ui_ShowSettings(void)
{
    leave_current_page();
    s_page = UI_PAGE_SETTINGS;
    UiPageSettings_Enter();
}

void Ui_ShowCalibrate(void)
{
    if (!Touch_IsResistive()) {
        return;
    }
    leave_current_page();
    s_page = UI_PAGE_CALIBRATE;
    UiPageCalibrate_Enter();
}

/* ============================================================================
 *  跨模块回调与物理按键分发
 * ========================================================================== */

static void on_muted_screen_tap(uint16_t x, uint16_t y)
{
    (void)x;
    (void)y;
    UiPagePlayer_OnMutedTap();
}

static void on_playback_finished(void)
{
    s_finished_notify = 1;
}

static void dispatch_key(key_event_t ev)
{
    switch (s_page) {
        case UI_PAGE_HOME:      UiPageHome_OnKey(ev);      break;
        case UI_PAGE_VIDEOS:    UiPageVideos_OnKey(ev);    break;
        case UI_PAGE_PLAYER:    UiPagePlayer_OnKey(ev);    break;
        case UI_PAGE_SETTINGS:  UiPageSettings_OnKey(ev);  break;
        case UI_PAGE_CALIBRATE: UiPageCalibrate_OnKey(ev); break;
        default: break;
    }
}

/* ============================================================================
 *  LVGL 主任务循环（菜单/OSD 可见时 5 ms 节拍，纯全屏播片时 12 ms 省 CPU）
 * ========================================================================== */

void Ui_Task(void *arg)
{
    uint32_t last_refresh_ms = 0;

    (void)arg;

    Player_SetFinishedCallback(on_playback_finished);
    Lvgl_SetMutedTapCallback(on_muted_screen_tap);
    Ui_ShowHome();

    for (;;) {
        uint32_t    now = lv_tick_get();
        key_event_t ev  = Keys_Poll();

        if (ev != KEY_EVENT_NONE) {
            dispatch_key(ev);
        }

        if (s_finished_notify) {
            s_finished_notify = 0;
            if (s_page == UI_PAGE_PLAYER) {
                UiPagePlayer_OnPlaybackFinished();
            }
        }

        if (s_page == UI_PAGE_PLAYER) {
            UiPagePlayer_Poll();
        } else if (s_page == UI_PAGE_CALIBRATE) {
            UiPageCalibrate_Poll();
        }

        if ((now - last_refresh_ms) >= 500u) {
            last_refresh_ms = now;
            switch (s_page) {
                case UI_PAGE_HOME:     UiPageHome_Refresh();           break;
                case UI_PAGE_VIDEOS:   UiPageVideos_Refresh();         break;
                case UI_PAGE_PLAYER:   UiPagePlayer_Tick500ms(now);    break;
                case UI_PAGE_SETTINGS: UiPageSettings_Refresh();       break;
                default: break;
            }
        }

        lv_timer_handler();

        if (s_page == UI_PAGE_PLAYER && !UiPagePlayer_IsOsdVisible()) {
            vTaskDelay(pdMS_TO_TICKS(12));
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}

uint8_t Ui_StartTask(void)
{
    if (xTaskCreate(Ui_Task, "lvgl_ui", UI_TASK_STACK, NULL,
                    UI_TASK_PRIO, NULL) != pdPASS) {
        return 1;
    }
    return 0;
}
