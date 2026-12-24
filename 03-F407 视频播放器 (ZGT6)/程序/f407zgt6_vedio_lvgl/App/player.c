#include "player.h"
#include "media_library.h"
#include "video_stream.h"

#include <string.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "video_format.h"
#include "audio.h"
#include "lcd_ili9488.h"
#include "Delay.h"

/* ============================================================================
 *  1. 常量与任务配置
 * ========================================================================== */

#define PLAYER_BLOCK_MAX_BYTES   MEDIA_BLOCK_MAX_BYTES  /* 320x48 RGB565 */
#define PLAYER_BLOCK_SLOTS       2u
#define PLAYER_DEFAULT_FPS       MEDIA_DEFAULT_FPS
#define PLAYER_READ_RETRY        3u
#define PLAYER_DRAIN_TIMEOUT_MS  400u

/* FreeRTOS 栈（字 = 4 B），位于零等待 CCM (20 KB ucHeap) */
#define PLAYER_STACK_READER      384u
#define PLAYER_STACK_DISPLAY     320u

/* 优先级：keys(7) > reader(6) > lvgl_ui(5) > display(4) */
#define PLAYER_PRIO_READER       6u
#define PLAYER_PRIO_DISPLAY      4u

/* ============================================================================
 *  2. 双块视频 DMA 缓冲区（显式放内部 SRAM1 .dma_buf，杜绝 DMA 访问 CCM）
 * ========================================================================== */

#define DMA_SECTION     __attribute__((section(".dma_buf"), aligned(32)))

typedef struct {
    uint16_t          data[PLAYER_BLOCK_MAX_BYTES / 2];
    volatile uint32_t len;
} __attribute__((aligned(8))) video_block_t;

static video_block_t s_blocks[PLAYER_BLOCK_SLOTS] DMA_SECTION;

/* ============================================================================
 *  3. 播放状态、命令标志与双块环形队列
 * ========================================================================== */

static volatile player_state_t  s_state           = PLAYER_STOPPED;
static volatile uint8_t         s_want_index      = 0;
static volatile uint8_t         s_eof             = 0;
static volatile uint8_t         s_osd_vis         = 0;
static volatile uint8_t         s_need_clear_bars = 0;

/* 异步请求（由 reader 消费，保证 FatFs 仅由 reader 单线程访问） */
static volatile uint8_t         s_seek_req        = 0;
static volatile uint32_t        s_seek_frame      = 0;
static volatile uint8_t         s_rescan_req      = 0;
static volatile uint8_t         s_stop_req        = 0;

static uint8_t                  s_cur_index       = 0;
static player_finished_cb_t     s_finished_cb     = NULL;

static SemaphoreHandle_t        s_state_lock      = NULL;
static TaskHandle_t             s_reader_task     = NULL;
static TaskHandle_t             s_display_task    = NULL;

static volatile uint32_t        s_q_head          = 0;
static volatile uint32_t        s_q_tail          = 0;

static struct {
    uint32_t         chunk_in_frame;
    uint32_t         frame;
    uint32_t         fps_count;
    uint32_t         real_fps;
    uint32_t         t_frame;
    uint32_t         push_us;
    uint32_t         push_us_max;
    uint32_t         win_gen;
    uint16_t         next_y;
    uint8_t          win_valid;
    uint8_t          first_frame;
    volatile uint8_t busy;
    TickType_t       wake;
    TickType_t       stat_tick;
} s_disp;

/* ============================================================================
 *  4. 内部辅助
 * ========================================================================== */

static inline uint32_t queue_level(void) { return s_q_head - s_q_tail; }
static inline uint8_t  queue_empty(void) { return (uint8_t)(queue_level() == 0); }
static inline uint8_t  queue_full(void)  { return (uint8_t)(queue_level() >= PLAYER_BLOCK_SLOTS); }

static inline uint32_t frame_interval_ms(void)
{
    const VideoHeader *hdr = VideoStream_GetHeader();
    uint16_t fps = hdr->fps ? hdr->fps : PLAYER_DEFAULT_FPS;
    return 1000u / fps;
}

static void audio_apply_header(void)
{
    const VideoHeader *hdr = VideoStream_GetHeader();
    AudioStream st;

    st.rate            = hdr->audio_rate ? hdr->audio_rate : AUDIO_SAMPLE_RATE;
    st.channels        = hdr->audio_ch   ? hdr->audio_ch   : AUDIO_CHANNELS;
    st.bits            = hdr->audio_bits ? hdr->audio_bits : AUDIO_BITS;
    st.bytes_per_frame = (uint16_t)hdr->audio_bytes;
    st.frames          = (uint16_t)hdr->total_frames;
    st.has_audio       = (uint8_t)(hdr->audio_bytes != 0);

    Audio_Switch(&st);
}

/* 清空视频区域（如果 OSD 可见，只清视频镂空区；否则整屏清黑） */
static void clear_video_background(void)
{
    Lcd_BusLock();
    if (s_osd_vis) {
        Lcd_FillRect(0, PLAYER_OSD_HOLE_Y0, LCD_WIDTH - 1, PLAYER_OSD_HOLE_Y1, 0x0000);
    } else {
        Lcd_FillScreen(0x0000);
    }
    Lcd_BusUnlock();
}

static uint8_t open_video_by_index(uint8_t index)
{
    media_file_info_t fi;

    if (Media_GetFileInfo(index, &fi) != 0) return 1;
    if (VideoStream_Open(fi.path, fi.name, PLAYER_BLOCK_MAX_BYTES) != 0) {
        return 1;
    }
    s_cur_index = index;
    s_eof       = 0;
    return 0;
}

/* ============================================================================
 *  5. 读卡任务（唯一操作 VideoStream / FatFs 的运行期任务）
 * ========================================================================== */

static void player_task_reader(void *arg)
{
    uint32_t blocks_in_frame = 0;
    uint8_t  io_fail = 0;

    (void)arg;

    for (;;) {
        /* ---- 5.1 停止播放请求 ---- */
        if (s_stop_req) {
            if (xSemaphoreTake(s_state_lock, portMAX_DELAY) == pdTRUE) {
                s_stop_req = 0;
                s_seek_req = 0;
                Audio_Stop();
                VideoStream_Close();
                s_q_head = s_q_tail = 0;
                s_eof    = 0;
                s_state  = PLAYER_STOPPED;
                xSemaphoreGive(s_state_lock);
            }
            continue;
        }

        /* ---- 5.2 重扫 SD 卡请求（仅在停播态执行） ---- */
        if (s_rescan_req) {
            if (xSemaphoreTake(s_state_lock, portMAX_DELAY) == pdTRUE) {
                s_rescan_req = 0;
                if (s_state == PLAYER_STOPPED) {
                    VideoStream_Close();
                    Media_Scan();
                }
                xSemaphoreGive(s_state_lock);
            }
            continue;
        }

        /* ---- 5.3 切集 / 起播请求 ---- */
        if (s_state == PLAYER_SWITCHING) {
            if (xSemaphoreTake(s_state_lock, portMAX_DELAY) == pdTRUE) {
                if (open_video_by_index(s_want_index) == 0) {
                    uint8_t  eof_flag = 0;
                    uint32_t start_fr;

                    io_fail         = 0;
                    blocks_in_frame = 0;
                    s_seek_req      = 0;
                    s_q_head = s_q_tail = 0;

                    clear_video_background();
                    audio_apply_header();
                    start_fr = VideoStream_PrerollFrom(0, &eof_flag);
                    if (eof_flag) s_eof = 1;

                    memset(&s_disp, 0, sizeof(s_disp));
                    s_disp.frame       = start_fr;
                    s_disp.first_frame = 1;
                    s_disp.wake        = xTaskGetTickCount();
                    s_disp.stat_tick   = s_disp.wake;
                    s_state            = PLAYER_PLAYING;
                } else {
                    Audio_Stop();
                    s_state = PLAYER_STOPPED;
                    printf("[err] open video failed, back to stopped\r\n");
                }
                xSemaphoreGive(s_state_lock);
            }
            continue;
        }

        /* ---- 5.4 O(1) CLMT Fast-Seek 请求 ---- */
        if (s_seek_req && VideoStream_IsOpen() &&
            (s_state == PLAYER_PLAYING || s_state == PLAYER_PAUSED || s_state == PLAYER_FINISHED)) {
            if (xSemaphoreTake(s_state_lock, portMAX_DELAY) == pdTRUE) {
                const VideoHeader *hdr = VideoStream_GetHeader();
                uint32_t target = s_seek_frame;
                player_state_t prev_st = s_state;
                uint8_t eof_flag = 0;
                uint32_t actual;

                s_seek_req = 0;
                if (hdr->total_frames > 0 && target >= hdr->total_frames) {
                    target = hdr->total_frames - 1u;
                }

                s_q_head = s_q_tail = 0;
                blocks_in_frame     = 0;
                s_eof               = 0;
                io_fail             = 0;

                audio_apply_header();
                actual = VideoStream_PrerollFrom(target, &eof_flag);
                if (eof_flag) s_eof = 1;
                if (prev_st == PLAYER_PAUSED) {
                    Audio_Pause();
                }

                s_disp.chunk_in_frame = 0;
                s_disp.frame          = actual;
                s_disp.win_valid      = 0;
                s_disp.first_frame    = 1;
                s_disp.wake           = xTaskGetTickCount();
                if (prev_st == PLAYER_FINISHED) {
                    s_state = PLAYER_PLAYING;
                }
                xSemaphoreGive(s_state_lock);
            }
            continue;
        }

        /* ---- 5.5 非播放态或文件尾：休眠 ---- */
        if (s_state != PLAYER_PLAYING || s_eof || !VideoStream_IsOpen()) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* ---- 5.6 块队列满则让出 CPU ---- */
        if (queue_full()) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        /* ---- 5.7 读取一个视频块 ---- */
        {
            const VideoHeader *hdr = VideoStream_GetHeader();
            video_block_t *blk = &s_blocks[s_q_head % PLAYER_BLOCK_SLOTS];
            uint32_t pos = VideoStream_Tell();
            uint32_t br  = 0;
            vstream_res_t r = VideoStream_ReadChunk(blk->data, hdr->chunk_bytes, &br);

            if (r == VSTREAM_IO_ERR) {
                if (++io_fail >= PLAYER_READ_RETRY) {
                    printf("[err] read fail, eof\r\n");
                    s_eof   = 1;
                    io_fail = 0;
                } else if (VideoStream_Recover(pos) != 0) {
                    s_eof = 1;
                }
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            io_fail = 0;

            if (r == VSTREAM_EOF || br == 0) {
                s_eof = 1;
                continue;
            }
            if (br < hdr->chunk_bytes) {
                s_eof = 1;
            }

            blk->len = br;
            s_q_head++;

            /* ---- 5.8 帧尾读交错音频 ---- */
            if (++blocks_in_frame >= hdr->blocks) {
                uint8_t audio_eof = 0;
                blocks_in_frame = 0;
                VideoStream_ReadAudio(&audio_eof);
                if (audio_eof) {
                    s_eof = 1;
                }
            }
        }
    }
}

/* ============================================================================
 *  6. 显示任务（零重叠 OSD 块级裁剪 + DMA 推帧 + EOF 音频排空）
 * ========================================================================== */

static void push_video_block_clipped(const video_block_t *blk, uint32_t chunk_idx)
{
    const VideoHeader *hdr = VideoStream_GetHeader();
    uint16_t W = hdr->width;
    uint16_t H = hdr->height;
    int      vx0 = ((int)LCD_WIDTH  - (int)W) / 2;
    int      vy0 = ((int)LCD_HEIGHT - (int)H) / 2;
    uint32_t px_per_chunk = hdr->chunk_bytes >> 1;
    uint32_t blk_px       = blk->len >> 1;
    uint8_t  osd_vis      = s_osd_vis;
    uint16_t cy0          = osd_vis ? PLAYER_OSD_HOLE_Y0 : 0u;
    uint16_t cy1          = osd_vis ? PLAYER_OSD_HOLE_Y1 : (uint16_t)(LCD_HEIGHT - 1u);

    if (vx0 < 0) vx0 = 0;
    if (vy0 < 0) vy0 = 0;

    /* 标准行对齐块（所有 320x480 / 320x240 / 320x288 / 240x320 视频均满足） */
    if (W > 0 && (px_per_chunk % W) == 0 && (blk_px % W) == 0) {
        uint16_t blk_y0   = (uint16_t)((uint32_t)vy0 + (chunk_idx * px_per_chunk) / W);
        uint16_t blk_rows = (uint16_t)(blk_px / W);
        uint16_t blk_y1   = (uint16_t)(blk_y0 + blk_rows - 1u);
        uint16_t vis_y0   = (blk_y0 > cy0) ? blk_y0 : cy0;
        uint16_t vis_y1   = (blk_y1 < cy1) ? blk_y1 : cy1;
        uint16_t frame_y1 = (uint16_t)(vy0 + H - 1u);
        uint16_t win_y1   = (frame_y1 < cy1) ? frame_y1 : cy1;

        /* 完全落在顶栏或底栏 OSD 后方：直接跳过，绝不覆盖 UI */
        if (vis_y0 > vis_y1) {
            return;
        }

        {
            uint16_t skip_rows = (uint16_t)(vis_y0 - blk_y0);
            uint16_t vis_rows  = (uint16_t)(vis_y1 - vis_y0 + 1u);
            const uint16_t *src = blk->data + (uint32_t)skip_rows * W;
            uint32_t count      = (uint32_t)vis_rows * W;

            Lcd_BusLock();
            if (!s_disp.win_valid ||
                Lcd_GetWindowGen() != s_disp.win_gen ||
                vis_y0 != s_disp.next_y) {
                Lcd_SetWindow((uint16_t)vx0, vis_y0,
                              (uint16_t)(vx0 + W - 1u), win_y1);
                s_disp.win_gen   = Lcd_GetWindowGen();
                s_disp.win_valid = 1;
            }
            Lcd_PushPixels(src, count);
            s_disp.next_y = (uint16_t)(vis_y1 + 1u);
            Lcd_BusUnlock();
        }
        return;
    }

    /* 兜底：非整行块仅在 OSD 隐藏时整帧推写 */
    if (!osd_vis) {
        Lcd_BusLock();
        if (chunk_idx == 0 || !s_disp.win_valid || Lcd_GetWindowGen() != s_disp.win_gen) {
            Lcd_SetWindow((uint16_t)vx0, (uint16_t)vy0,
                          (uint16_t)(vx0 + W - 1u), (uint16_t)(vy0 + H - 1u));
            s_disp.win_gen   = Lcd_GetWindowGen();
            s_disp.win_valid = 1;
        }
        Lcd_PushPixels(blk->data, blk_px);
        Lcd_BusUnlock();
    }
}

static void clear_osd_bar_strips_if_needed(void)
{
    const VideoHeader *hdr = VideoStream_GetHeader();

    if (!s_need_clear_bars) return;
    s_need_clear_bars = 0;

    /* 当视频高度 < 480（如 320x240 居中）且 OSD 隐藏时，把顶/底条位置清黑 */
    if (!s_osd_vis && s_state != PLAYER_STOPPED && hdr->height < LCD_HEIGHT) {
        Lcd_BusLock();
        Lcd_FillRect(0, 0, LCD_WIDTH - 1, PLAYER_OSD_TOP_H - 1, 0x0000);
        Lcd_FillRect(0, LCD_HEIGHT - PLAYER_OSD_BOT_H, LCD_WIDTH - 1, LCD_HEIGHT - 1, 0x0000);
        Lcd_BusUnlock();
        s_disp.win_valid = 0;
    }
}

static void player_report_status(void)
{
    const VideoHeader *hdr = VideoStream_GetHeader();
    TickType_t now = xTaskGetTickCount();

    if ((now - s_disp.stat_tick) < pdMS_TO_TICKS(1000)) return;

    s_disp.real_fps = s_disp.fps_count;
    printf("[stat] fps=%lu un=%lu push=%lu/%luus fr=%lu/%lu stk(r=%u d=%u)\r\n",
           (unsigned long)s_disp.real_fps,
           (unsigned long)Audio_Underruns(),
           (unsigned long)s_disp.push_us,
           (unsigned long)s_disp.push_us_max,
           (unsigned long)s_disp.frame,
           (unsigned long)hdr->total_frames,
           (unsigned)uxTaskGetStackHighWaterMark(s_reader_task),
           (unsigned)uxTaskGetStackHighWaterMark(s_display_task));

    s_disp.fps_count   = 0;
    s_disp.push_us_max = 0;
    s_disp.stat_tick   = now;
}

static void player_task_display(void *arg)
{
    (void)arg;

    s_disp.wake = s_disp.stat_tick = xTaskGetTickCount();

    for (;;) {
        clear_osd_bar_strips_if_needed();

        /* 播放结束收尾：等待 FIFO 与 DMA 双缓冲尾音排空后再停音频，避免切掉末尾 ~140ms */
        if (s_state == PLAYER_PLAYING && s_eof && queue_empty()) {
            uint32_t waited = 0;

            Audio_BeginDrain();
            while (!Audio_IsDrained() &&
                   s_state == PLAYER_PLAYING &&
                   !s_stop_req && !s_seek_req &&
                   waited < PLAYER_DRAIN_TIMEOUT_MS) {
                vTaskDelay(pdMS_TO_TICKS(5));
                waited += 5u;
            }
            if (s_state != PLAYER_PLAYING || s_stop_req || s_seek_req) {
                continue;
            }
            printf("[done] %lu frames\r\n", (unsigned long)s_disp.frame);
            Audio_Stop();
            s_eof   = 0;
            s_state = PLAYER_FINISHED;
            if (s_finished_cb != NULL) {
                s_finished_cb();
            }
            continue;
        }

        if (s_state != PLAYER_PLAYING) {
            s_disp.wake = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (queue_empty()) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        /* 帧首攒满双块再开画，避免帧内断供撕裂 */
        if (s_disp.chunk_in_frame == 0 && !s_eof &&
            queue_level() < PLAYER_BLOCK_SLOTS) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        /* 帧首节拍对齐 */
        if (s_disp.chunk_in_frame == 0) {
            if (s_disp.first_frame) {
                s_disp.first_frame = 0;
                s_disp.wake = xTaskGetTickCount();
            } else {
                vTaskDelayUntil(&s_disp.wake, pdMS_TO_TICKS(frame_interval_ms()));
            }
            s_disp.t_frame   = Delay_Cycles();
            s_disp.win_valid = 0;
        }

        if (s_state != PLAYER_PLAYING) {
            continue;
        }

        {
            const video_block_t *blk = &s_blocks[s_q_tail % PLAYER_BLOCK_SLOTS];
            s_disp.busy = 1;
            push_video_block_clipped(blk, s_disp.chunk_in_frame);
            s_disp.busy = 0;
            s_q_tail++;
        }

        if (++s_disp.chunk_in_frame >= VideoStream_GetHeader()->blocks) {
            s_disp.chunk_in_frame = 0;
            s_disp.frame++;
            s_disp.fps_count++;
            s_disp.push_us = Delay_ElapsedUs(s_disp.t_frame);
            if (s_disp.push_us > s_disp.push_us_max) {
                s_disp.push_us_max = s_disp.push_us;
            }
        }

        player_report_status();
    }
}

/* ============================================================================
 *  7. 线程安全对外控制 API
 * ========================================================================== */

void Player_SetFinishedCallback(player_finished_cb_t cb)
{
    s_finished_cb = cb;
}

void Player_CmdPlay(uint8_t index)
{
    if (index >= Media_GetFileCount()) return;
    if (xSemaphoreTake(s_state_lock, pdMS_TO_TICKS(200)) != pdTRUE) return;

    Audio_Pause();
    s_stop_req   = 0;
    s_seek_req   = 0;
    s_eof        = 0;
    s_want_index = index;
    s_state      = PLAYER_SWITCHING;

    xSemaphoreGive(s_state_lock);
}

void Player_CmdStop(void)
{
    uint32_t wait = 40u;

    Audio_Stop();
    s_state    = PLAYER_STOPPED;
    s_seek_req = 0;
    s_eof      = 0;
    s_stop_req = 1;

    /* 等显示任务完成当前这一块的 DMA 搬运，确保返回菜单后视频绝不会覆盖 UI */
    while (s_disp.busy && wait-- > 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void Player_CmdPlayPause(void)
{
    if (xSemaphoreTake(s_state_lock, pdMS_TO_TICKS(100)) != pdTRUE) return;

    if (s_state == PLAYER_PLAYING) {
        Audio_Pause();
        s_state = PLAYER_PAUSED;
    } else if (s_state == PLAYER_PAUSED) {
        Audio_Resume();
        s_disp.wake = xTaskGetTickCount();
        s_state = PLAYER_PLAYING;
    } else if (s_state == PLAYER_FINISHED && Media_GetFileCount() > 0) {
        s_eof        = 0;
        s_want_index = s_cur_index;
        s_state      = PLAYER_SWITCHING;
    }

    xSemaphoreGive(s_state_lock);
}

void Player_CmdNext(void)
{
    uint8_t cnt = Media_GetFileCount();
    if (cnt == 0) return;
    Player_CmdPlay((uint8_t)((s_cur_index + 1u) % cnt));
}

void Player_CmdPrev(void)
{
    uint8_t cnt = Media_GetFileCount();
    if (cnt == 0) return;
    Player_CmdPlay((uint8_t)((s_cur_index + cnt - 1u) % cnt));
}

void Player_CmdReplay(void)
{
    if (Media_GetFileCount() == 0) return;
    Player_CmdPlay(s_cur_index);
}

void Player_CmdSeekFrame(uint32_t frame)
{
    s_seek_frame = frame;
    s_seek_req   = 1;
}

void Player_CmdSetVolume(uint8_t vol)
{
    Audio_SetVolume(vol);
}

void Player_CmdSetMuted(uint8_t muted)
{
    Audio_SetMuted(muted);
}

void Player_CmdRescanSD(void)
{
    s_rescan_req = 1;
}

void Player_SetOsdVisible(uint8_t visible)
{
    uint8_t v = visible ? 1u : 0u;
    if (s_osd_vis && !v) {
        s_need_clear_bars = 1;
    }
    s_osd_vis = v;
}

void Player_GetStatus(player_status_t *out)
{
    const VideoHeader *hdr = VideoStream_GetHeader();

    if (out == NULL) return;
    out->state           = s_state;
    out->cur_index       = s_cur_index;
    out->file_count      = Media_GetFileCount();
    Media_GetSdInfo(&out->sd_ok, &out->sd_mb, &out->list_gen);
    out->volume          = Audio_GetVolume();
    out->muted           = Audio_IsMuted();
    out->width           = hdr->width;
    out->height          = hdr->height;
    out->target_fps      = hdr->fps ? hdr->fps : PLAYER_DEFAULT_FPS;
    out->cur_frame       = s_disp.frame;
    out->total_frames    = hdr->total_frames;
    out->real_fps        = s_disp.real_fps;
    out->push_us         = s_disp.push_us;
    out->audio_underruns = Audio_Underruns();
}

/* ============================================================================
 *  8. 初始化与任务创建
 * ========================================================================== */

uint8_t Player_Init(uint8_t volume)
{
    uint8_t rc = 0;

    s_state_lock = xSemaphoreCreateMutex();
    if (s_state_lock == NULL) {
        return 1;
    }

    if (Audio_Init(volume) != 0) {
        printf("[init] audio init failed\r\n");
        rc |= 0x04u;
    }

    s_state = PLAYER_STOPPED;
    return rc;
}

uint8_t Player_StartTasks(void)
{
    if (s_state_lock == NULL) return 1;

    if (xTaskCreate(player_task_reader, "reader", PLAYER_STACK_READER, NULL,
                    PLAYER_PRIO_READER, &s_reader_task) != pdPASS) {
        return 2;
    }
    if (xTaskCreate(player_task_display, "display", PLAYER_STACK_DISPLAY, NULL,
                    PLAYER_PRIO_DISPLAY, &s_display_task) != pdPASS) {
        return 3;
    }
    return 0;
}
