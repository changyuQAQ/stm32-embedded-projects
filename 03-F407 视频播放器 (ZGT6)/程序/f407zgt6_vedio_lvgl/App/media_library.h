#ifndef __MEDIA_LIBRARY_H
#define __MEDIA_LIBRARY_H

#include "stm32f4xx.h"

struct touch_cal_s;

/* ============================================================================
 *  媒体库与 SD 存储层（FATFS 挂载、SD 根目录 .vid 扫描排序、1:/touch.cal 读写）
 *
 *  说明：本模块独占 FATFS 卷对象与单份扫描/配置 FIL（全部位于 .dma_buf SRAM1），
 *        彻底解耦 Hardware/touch 与 FatFs，同时消除重复 FIL 的 SRAM1 浪费。
 * ========================================================================== */

#define MEDIA_MAX_FILES         24u
#define MEDIA_NAME_MAX          40u
#define MEDIA_PATH_MAX          48u
#define MEDIA_DEFAULT_FPS       25u
#define MEDIA_BLOCK_MAX_BYTES   30720u      /* 320x48 RGB565 单块上限 */

typedef struct {
    char     name[MEDIA_NAME_MAX];          /* 如 "1.vid" */
    char     path[MEDIA_PATH_MAX];          /* 如 "1:/1.vid" */
    uint16_t width;
    uint16_t height;
    uint16_t fps;
    uint32_t total_frames;
    uint8_t  has_audio;
    uint8_t  valid;
} media_file_info_t;

/* SD 卷挂载（含重试）与按需重挂 */
uint8_t Media_Mount(void);
uint8_t Media_Remount(void);

/* 扫描 1:/ 根目录全部合法 *.vid 并按文件名排序 */
void    Media_Scan(void);

/* 文件列表与 SD 状态查询 */
uint8_t Media_GetFileCount(void);
uint8_t Media_GetFileInfo(uint8_t index, media_file_info_t *out);
void    Media_GetSdInfo(uint8_t *sd_ok, uint32_t *sd_mb, uint32_t *list_gen);

/* 电阻屏校准参数 SD 持久化（1:/touch.cal，复用单一 .dma_buf FIL） */
uint8_t Media_LoadTouchCal(struct touch_cal_s *out);
uint8_t Media_SaveTouchCal(const struct touch_cal_s *in);

#endif /* __MEDIA_LIBRARY_H */
