#ifndef __UI_APP_H
#define __UI_APP_H

#include "stm32f4xx.h"

/* ============================================================================
 *  Obsidian Minimal LVGL 界面层对外接口
 * ========================================================================== */

/* 创建 LVGL 界面主任务（调度器启动前调用）；0=成功 */
uint8_t Ui_StartTask(void);

/* LVGL 界面主任务入口 */
void    Ui_Task(void *arg);

#endif /* __UI_APP_H */
