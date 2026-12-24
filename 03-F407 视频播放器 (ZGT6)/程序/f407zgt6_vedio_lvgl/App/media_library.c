#include "media_library.h"
#include "touch.h"

#include <string.h>
#include <stdio.h>
#include <ctype.h>

#include "ff.h"
#include "SD_Card.h"
#include "video_format.h"
#include "Delay.h"

/* ============================================================================
 *  1. 常量与 SRAM1 DMA 安全对象（单份 FIL 复用扫描与校准文件存取）
 * ========================================================================== */

#define MEDIA_SD_RETRY      5u
#define MEDIA_CAL_FILE      "1:/touch.cal"
#define MEDIA_DMA_SECTION   __attribute__((section(".dma_buf"), aligned(32)))

static FATFS        s_fs        MEDIA_DMA_SECTION;
static DIR          s_scan_dir  MEDIA_DMA_SECTION;
static FILINFO      s_scan_fno  MEDIA_DMA_SECTION;
static FIL          s_io_fil    MEDIA_DMA_SECTION;
static VideoHeader  s_scan_hdr  MEDIA_DMA_SECTION;
static touch_cal_t  s_cal_buf   MEDIA_DMA_SECTION;

static media_file_info_t s_files[MEDIA_MAX_FILES];
static uint8_t           s_file_count = 0;
static volatile uint32_t s_list_gen   = 0;
static uint8_t           s_sd_ok      = 0;
static uint32_t          s_sd_mb      = 0;

/* ============================================================================
 *  2. 内部辅助
 * ========================================================================== */

static uint8_t has_vid_ext(const char *name)
{
    size_t len = strlen(name);
    if (len < 4u) return 0;
    return (uint8_t)(name[len - 4u] == '.' &&
                     tolower((unsigned char)name[len - 3u]) == 'v' &&
                     tolower((unsigned char)name[len - 2u]) == 'i' &&
                     tolower((unsigned char)name[len - 1u]) == 'd');
}

static int cmp_file_info(const media_file_info_t *a, const media_file_info_t *b)
{
    return strcmp(a->name, b->name);
}

/* ============================================================================
 *  3. SD 挂载与 *.vid 动态扫描
 * ========================================================================== */

uint8_t Media_Mount(void)
{
    uint8_t i;
    SD_CardInfo info;

    for (i = 0; i < MEDIA_SD_RETRY; i++) {
        FRESULT res = f_mount(&s_fs, "1:", 1);
        if (res == FR_OK) {
            s_sd_ok = 1;
            if (SD_GetCardInfo(&info) == SD_OK) {
                s_sd_mb = (uint32_t)(info.CardCapacity >> 20);
                printf("[sd] card %lu MB\r\n", (unsigned long)s_sd_mb);
            }
            return 0;
        }
        printf("[sd] mount fail (%d), retry %u/%u\r\n", res, i + 1u, MEDIA_SD_RETRY);
        Delay_ms(250);
    }

    s_sd_ok = 0;
    s_sd_mb = 0;
    return 1;
}

uint8_t Media_Remount(void)
{
    if (f_mount(&s_fs, "1:", 1) == FR_OK) {
        s_sd_ok = 1;
        return 0;
    }
    return 1;
}

void Media_Scan(void)
{
    uint8_t cnt = 0;
    uint8_t i, j;
    FRESULT res;

    if (!s_sd_ok) {
        if (Media_Mount() != 0) {
            s_file_count = 0;
            s_list_gen++;
            return;
        }
    }

    res = f_opendir(&s_scan_dir, "1:/");
    if (res != FR_OK) {
        if (Media_Remount() == 0) {
            res = f_opendir(&s_scan_dir, "1:/");
        }
    }
    if (res != FR_OK) {
        printf("[scan] opendir fail (%d)\r\n", res);
        s_file_count = 0;
        s_list_gen++;
        return;
    }

    while (cnt < MEDIA_MAX_FILES) {
        res = f_readdir(&s_scan_dir, &s_scan_fno);
        if (res != FR_OK || s_scan_fno.fname[0] == '\0') break;
        if (s_scan_fno.fattrib & AM_DIR) continue;
        if (!has_vid_ext(s_scan_fno.fname)) continue;

        {
            media_file_info_t *fi = &s_files[cnt];
            UINT br = 0;

            memset(fi, 0, sizeof(*fi));
            snprintf(fi->name, sizeof(fi->name), "%s", s_scan_fno.fname);
            snprintf(fi->path, sizeof(fi->path), "1:/%s", s_scan_fno.fname);

            if (f_open(&s_io_fil, fi->path, FA_READ) == FR_OK) {
                if (f_read(&s_io_fil, &s_scan_hdr, sizeof(s_scan_hdr), &br) == FR_OK &&
                    br == sizeof(s_scan_hdr) &&
                    VideoHeader_Check(&s_scan_hdr, MEDIA_BLOCK_MAX_BYTES) == VIDEO_OK) {
                    fi->width        = s_scan_hdr.width;
                    fi->height       = s_scan_hdr.height;
                    fi->fps          = s_scan_hdr.fps ? s_scan_hdr.fps : MEDIA_DEFAULT_FPS;
                    fi->total_frames = s_scan_hdr.total_frames;
                    fi->has_audio    = (uint8_t)(s_scan_hdr.audio_bytes != 0);
                    fi->valid        = 1;
                    cnt++;
                }
                f_close(&s_io_fil);
            }
        }
    }
    f_closedir(&s_scan_dir);

    /* 按文件名升序排列 */
    for (i = 0; i + 1u < cnt; i++) {
        for (j = (uint8_t)(i + 1u); j < cnt; j++) {
            if (cmp_file_info(&s_files[i], &s_files[j]) > 0) {
                media_file_info_t tmp = s_files[i];
                s_files[i] = s_files[j];
                s_files[j] = tmp;
            }
        }
    }

    s_file_count = cnt;
    s_list_gen++;
    printf("[scan] found %u valid .vid file(s)\r\n", (unsigned)cnt);
}

/* ============================================================================
 *  4. 列表与 SD 信息查询
 * ========================================================================== */

uint8_t Media_GetFileCount(void)
{
    return s_file_count;
}

uint8_t Media_GetFileInfo(uint8_t index, media_file_info_t *out)
{
    if (out == NULL || index >= s_file_count) return 1;
    *out = s_files[index];
    return 0;
}

void Media_GetSdInfo(uint8_t *sd_ok, uint32_t *sd_mb, uint32_t *list_gen)
{
    if (sd_ok)    *sd_ok    = s_sd_ok;
    if (sd_mb)    *sd_mb    = s_sd_mb;
    if (list_gen) *list_gen = s_list_gen;
}

/* ============================================================================
 *  5. 电阻屏校准文件持久化（1:/touch.cal）
 * ========================================================================== */

uint8_t Media_LoadTouchCal(touch_cal_t *out)
{
    UINT br = 0;

    if (out == NULL) return 1;
    if (f_open(&s_io_fil, MEDIA_CAL_FILE, FA_READ) != FR_OK) {
        return 1;
    }
    if (f_read(&s_io_fil, &s_cal_buf, sizeof(s_cal_buf), &br) != FR_OK ||
        br != sizeof(s_cal_buf)) {
        f_close(&s_io_fil);
        return 1;
    }
    f_close(&s_io_fil);

    *out = s_cal_buf;
    return 0;
}

uint8_t Media_SaveTouchCal(const touch_cal_t *in)
{
    UINT bw = 0;

    if (in == NULL) return 1;
    s_cal_buf = *in;
    if (f_open(&s_io_fil, MEDIA_CAL_FILE, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) {
        return 1;
    }
    if (f_write(&s_io_fil, &s_cal_buf, sizeof(s_cal_buf), &bw) != FR_OK ||
        bw != sizeof(s_cal_buf)) {
        f_close(&s_io_fil);
        return 1;
    }
    f_close(&s_io_fil);

    printf("[touch] cal saved to %s\r\n", MEDIA_CAL_FILE);
    return 0;
}
