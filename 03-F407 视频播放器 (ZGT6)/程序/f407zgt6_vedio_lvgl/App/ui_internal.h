#ifndef __UI_INTERNAL_H
#define __UI_INTERNAL_H

#include "stm32f4xx.h"
#include "keys.h"

/* ============================================================================
 *  UI 内部页面路由与生命周期接口（仅限 App/ui_*.c 之间共享）
 * ========================================================================== */

typedef enum {
    UI_PAGE_NONE = 0,
    UI_PAGE_HOME,
    UI_PAGE_VIDEOS,
    UI_PAGE_PLAYER,
    UI_PAGE_SETTINGS,
    UI_PAGE_CALIBRATE
} ui_page_t;

/* 路由与公共状态（实现于 ui_app.c） */
ui_page_t Ui_GetCurrentPage(void);
uint8_t   Ui_GetLastPlayedIndex(void);
void      Ui_SetLastPlayedIndex(uint8_t idx);

void      Ui_ShowHome(void);
void      Ui_ShowVideos(void);
void      Ui_ShowPlayer(uint8_t index);
void      Ui_ShowSettings(void);
void      Ui_ShowCalibrate(void);

/* Home 页（ui_page_home.c） */
void      UiPageHome_Enter(void);
void      UiPageHome_Leave(void);
void      UiPageHome_Refresh(void);
void      UiPageHome_OnKey(key_event_t ev);

/* Videos 页（ui_page_videos.c） */
void      UiPageVideos_Enter(void);
void      UiPageVideos_Leave(void);
void      UiPageVideos_Refresh(void);
void      UiPageVideos_OnKey(key_event_t ev);

/* Player 页（ui_page_player.c） */
void      UiPagePlayer_Enter(uint8_t index);
void      UiPagePlayer_Leave(void);
void      UiPagePlayer_Poll(void);
void      UiPagePlayer_Tick500ms(uint32_t now_ms);
void      UiPagePlayer_OnKey(key_event_t ev);
void      UiPagePlayer_OnMutedTap(void);
void      UiPagePlayer_OnPlaybackFinished(void);
uint8_t   UiPagePlayer_IsOsdVisible(void);

/* Settings 页（ui_page_settings.c） */
void      UiPageSettings_Enter(void);
void      UiPageSettings_Leave(void);
void      UiPageSettings_Refresh(void);
void      UiPageSettings_OnKey(key_event_t ev);

/* Calibrate 页（ui_page_calibrate.c） */
void      UiPageCalibrate_Enter(void);
void      UiPageCalibrate_Leave(void);
void      UiPageCalibrate_Poll(void);
void      UiPageCalibrate_OnKey(key_event_t ev);

#endif /* __UI_INTERNAL_H */
