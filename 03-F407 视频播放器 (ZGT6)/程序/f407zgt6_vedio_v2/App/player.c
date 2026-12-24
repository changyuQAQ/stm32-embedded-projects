#include "player.h"

#include <string.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "ff.h"
#include "SD_Card.h"

#include "video_format.h"
#include "audio.h"
#include "keys.h"
#include "lcd_ili9488.h"
#include "lcd_gfx.h"
#include "Delay.h"

/* ============================================================================
 *  1. 可调参数
 * ========================================================================== */

#define PLAYER_BLOCK_MAX_BYTES   30720u     /* 单块缓冲上限（字节），约 160x96 */
#define PLAYER_BLOCK_SLOTS       2u         /* 双块乒乓：一块送显、一块预读     */
#define PLAYER_DEFAULT_FPS       25u        /* 文件头 fps 异常时的兜底          */

#define PLAYER_SD_RETRY          5u         /* SD 挂载重试次数                  */
#define PLAYER_READ_RETRY        3u         /* 读失败的容错次数                 */

/* 任务栈（字）与优先级。
 *
 * 优先级要跟送显方式配对，否则两头都吃亏：
 *   - DMA 送显（LCD_PUSH_USE_DMA=1）：搬运靠硬件，CPU 应该让给读卡任务，
 *     让 SD 读和 DMA 搬屏重叠起来 —— 所以 reader 高于 display。
 *   - CPU 直写（=0）：写屏期间被打断就是"上半个块新、下半个块旧"，
 *     必须让 display 高于 reader。
 * 按键任务始终最高，但它 10 ms 一次、每次几十微秒，不会拖累谁。 */
#define PLAYER_STACK_KEYS        256
#define PLAYER_STACK_READER      256
#define PLAYER_STACK_DISPLAY     256

#if LCD_PUSH_USE_DMA
  #define PLAYER_PRIO_KEYS       6
  #define PLAYER_PRIO_READER     5
  #define PLAYER_PRIO_DISPLAY    4
#else
  #define PLAYER_PRIO_KEYS       5
  #define PLAYER_PRIO_DISPLAY    4
  #define PLAYER_PRIO_READER     3
#endif

/* ============================================================================
 *  2. 内存布局
 *
 *  SRAM1（128 KB，DMA 可达）            CCM（64 KB，仅 CPU）
 *      s_blocks   2 x 30720 = 61440       音频 FIFO      32768
 *      s_pcm_frame          8192          其余 RW/ZI      少量
 *      audio_buf/pre_buf   24576
 *      FreeRTOS 堆         20480
 *      其余（FATFS/FIL…）   约 2000
 *      ------------------------------
 *      约 117 KB / 128 KB
 *
 *  ★ 三个 section 属性不是装饰：Project/project.sct 里把它们钉死在对应区域。
 *    - .dma_buf  必须落在 SRAM1，DMA 访问不到 CCM；
 *    - .ccm_buf  只给 CPU 用，放 CCM 省下 SRAM1。
 * ========================================================================== */

#define DMA_SECTION     __attribute__((section(".dma_buf"), aligned(32)))

#define PLAYER_SRAM1_NEEDED  (PLAYER_BLOCK_SLOTS * PLAYER_BLOCK_MAX_BYTES + \
                              AUDIO_FRAME_MAX_BYTES + \
                              2 * AUDIO_BYTES_PER_CHUNK + \
                              AUDIO_CHUNK_HALFWORDS * 2 + \
                              configTOTAL_HEAP_SIZE + 4096u)
#define PLAYER_SRAM1_BYTES   (128u * 1024u)
#define PLAYER_CCM_NEEDED    (AUDIO_FIFO_BYTES + 8192u)
#define PLAYER_CCM_BYTES     (64u * 1024u)

#if PLAYER_SRAM1_NEEDED > PLAYER_SRAM1_BYTES
#error "SRAM1 放不下：减小 PLAYER_BLOCK_MAX_BYTES 或 PLAYER_BLOCK_SLOTS"
#endif
#if PLAYER_CCM_NEEDED > PLAYER_CCM_BYTES
#error "CCM 放不下：减小 AUDIO_FIFO_BYTES"
#endif

/* ★ aligned(8)：DMA 的 INC4 突发要求源地址 8 字节对齐，
 *   而 video_block_t 里 data[] 是 30720 字节、后面跟一个 uint32_t，
 *   sizeof 会停在 30724（4 的倍数但不是 8 的倍数）→ 第二块就落到
 *   非 8 对齐地址上，突发失效。这里把类型对齐提到 8，sizeof 变成 30728。 */
typedef struct {
    uint16_t          data[PLAYER_BLOCK_MAX_BYTES / 2];
    volatile uint32_t len;                  /* 本次有效字节数 */
} __attribute__((aligned(8))) video_block_t;

/* FATFS / FIL 内部有扇区窗口，会被 SDIO 的 DMA 直接搬运，同样必须在 SRAM1 */
static video_block_t s_blocks[PLAYER_BLOCK_SLOTS]   DMA_SECTION;
static uint8_t       s_pcm_frame[AUDIO_FRAME_MAX_BYTES] DMA_SECTION;
static FATFS         s_fs                           DMA_SECTION;
static FIL           s_file                         DMA_SECTION;

/* ============================================================================
 *  3. 播放列表与状态
 * ========================================================================== */

static const char *const s_playlist[] = {
    "1:/1.vid", "1:/2.vid", "1:/3.vid", "1:/4.vid", "1:/5.vid"
};
#define PLAYLIST_COUNT      (sizeof(s_playlist) / sizeof(s_playlist[0]))

/* 上电从第几部开始（0 = 1.vid，1 = 2.vid ...）。调试用，正常交付设 0 */
#define PLAYER_START_INDEX  0

typedef enum {
    PLAYER_STOPPED = 0,     /* 播完了，等按键     */
    PLAYER_PLAYING,
    PLAYER_PAUSED,
    PLAYER_SWITCHING        /* 正在打开下一个文件 */
} player_state_t;

static volatile player_state_t  s_state = PLAYER_SWITCHING;
static volatile uint8_t         s_want_index;    /* 想播第几个（读卡任务消费） */
static volatile uint8_t         s_eof;           /* 文件读完了               */
static uint8_t                  s_cur_index;     /* 正在播第几个             */
static uint8_t                  s_file_opened;
static VideoHeader              s_header;

static SemaphoreHandle_t        s_state_lock;
static TaskHandle_t             s_reader_task;
static TaskHandle_t             s_display_task;

/* 块队列：读写指针用无符号递增，level = head - tail，天然处理回绕 */
static volatile uint32_t        s_q_head;
static volatile uint32_t        s_q_tail;

/* 显示侧的帧节拍与统计 */
static struct {
    uint32_t   chunk_in_frame;
    uint32_t   frame;
    uint32_t   fps_count;
    uint32_t   t_frame;         /* 帧首的 DWT 快照（测送显耗时用） */
    uint32_t   push_us;         /* 上一帧：设窗口 → 最后一块推完的实际耗时 */
    uint32_t   push_us_max;     /* 本统计周期内最慢的一帧 */
    uint32_t   lcd_us;          /* 其中真正花在 Lcd_PushPixels 上的时间 */
    uint32_t   lcd_us_last;     /* 上一帧的纯送显时间 */
    uint32_t   gaps;            /* 本帧内"写了一半没数据"的次数 */
    uint32_t   gaps_last;       /* 上一帧的帧内断供次数 */
    TickType_t wake;
    TickType_t stat_tick;
} s_disp;

/* ============================================================================
 *  4. 小工具
 * ========================================================================== */

static inline uint32_t queue_level(void) { return s_q_head - s_q_tail; }
static inline uint8_t  queue_empty(void) { return (uint8_t)(queue_level() == 0); }
static inline uint8_t  queue_full(void)  { return (uint8_t)(queue_level() >= PLAYER_BLOCK_SLOTS); }

static inline uint32_t frame_interval_ms(void)
{
    uint16_t fps = s_header.fps ? s_header.fps : PLAYER_DEFAULT_FPS;
    return 1000u / fps;
}

static const char *state_name(player_state_t st)
{
    switch (st) {
        case PLAYER_PLAYING:   return "play";
        case PLAYER_PAUSED:    return "pause";
        case PLAYER_SWITCHING: return "switch";
        default:               return "stop";
    }
}

static void player_fatal(const char *msg)
{
    printf("[fatal] %s\r\n", msg);
    taskDISABLE_INTERRUPTS();
    for (;;) {}
}

/* ============================================================================
 *  5. 打开文件 / 应用音频参数
 * ========================================================================== */

/* 返回 0 = 成功 */
static uint8_t sd_mount(void)
{
    uint8_t i;

    for (i = 0; i < PLAYER_SD_RETRY; i++) {
        FRESULT res = f_mount(&s_fs, "1:", 1);
        if (res == FR_OK) return 0;
        printf("[sd] mount fail (%d), retry %u/%u\r\n", res, i + 1, PLAYER_SD_RETRY);
        Delay_ms(300);
    }
    return 1;
}

static void sd_report_capacity(void)
{
    SD_CardInfo info;

    if (SD_GetCardInfo(&info) == SD_OK) {
        printf("[sd] card %lu MB\r\n", (unsigned long)(info.CardCapacity >> 20));
    }
}

static uint8_t video_open(uint8_t index)
{
    uint8_t  raw[sizeof(VideoHeader)];
    uint32_t br = 0;
    FRESULT  res;
    video_err_t err;

    if (s_file_opened) {
        f_close(&s_file);
        s_file_opened = 0;
    }

    res = f_open(&s_file, s_playlist[index], FA_READ);
    if (res == FR_NOT_READY || res == FR_DISK_ERR) {
        if (f_mount(&s_fs, "1:", 1) == FR_OK) {
            res = f_open(&s_file, s_playlist[index], FA_READ);
        }
    }
    if (res != FR_OK) {
        printf("[open] %s fail (%d)\r\n", s_playlist[index], res);
        return 1;
    }
    s_file_opened = 1;

    /* 按字节读入再 memcpy，避免结构体填充字节影响布局 */
    if (f_read(&s_file, raw, sizeof(raw), &br) != FR_OK || br != sizeof(raw)) {
        printf("[open] header read fail\r\n");
        f_close(&s_file);
        s_file_opened = 0;
        return 2;
    }
    memcpy(&s_header, raw, sizeof(s_header));

    err = VideoHeader_Check(&s_header, PLAYER_BLOCK_MAX_BYTES);
    if (err != VIDEO_OK) {
        printf("[open] bad header (err=%d)\r\n", err);
        f_close(&s_file);
        s_file_opened = 0;
        return 3;
    }

    /* 头里声明有音频，但文件长度不够 → 当静音播，别让后半段读穿 */
    if (s_header.audio_bytes != 0) {
        uint32_t need = VIDEO_HEADER_SIZE +
                        (uint32_t)s_header.total_frames * (s_header.frame_bytes + s_header.audio_bytes);
        if ((uint32_t)f_size(&s_file) < need) {
            printf("[warn] audio data missing, play muted\r\n");
            s_header.audio_bytes = 0;
        }
    }

    s_cur_index = index;
    s_eof       = 0;

    printf("[vid] %s %ux%u %ufps %ublk/f %luB/f %lufr%s\r\n",
           s_playlist[index], s_header.width, s_header.height, s_header.fps,
           s_header.blocks, (unsigned long)s_header.chunk_bytes,
           (unsigned long)s_header.total_frames,
           s_header.audio_bytes ? " +audio" : "");
    return 0;
}

/* 按文件头把音频参数交给音频模块 */
static void audio_apply_header(void)
{
    AudioStream st;

    st.rate            = s_header.audio_rate ? s_header.audio_rate : AUDIO_SAMPLE_RATE;
    st.channels        = s_header.audio_ch   ? s_header.audio_ch   : AUDIO_CHANNELS;
    st.bits            = s_header.audio_bits ? s_header.audio_bits : AUDIO_BITS;
    st.bytes_per_frame = (uint16_t)s_header.audio_bytes;
    st.frames          = (uint16_t)s_header.total_frames;
    st.has_audio       = (uint8_t)(s_header.audio_bytes != 0);

    Audio_Switch(&st);
}

/* 开播前跳过前几帧视频、只喂音频直到 I2S DMA 起播（约 4 帧），
 * 避免开播前 ~140 ms 静音，也不引入双块队列死锁。返回丢弃帧数。 */
static uint32_t audio_preroll_drop_video(void)
{
    uint32_t skipped  = 0;
    uint32_t max_skip = 8u;
    uint32_t stride;

    if (s_header.audio_bytes == 0 || !s_file_opened) return 0;

    stride = s_header.frame_bytes + s_header.audio_bytes;

    while (!Audio_IsPlaying() &&
           skipped < max_skip &&
           skipped < s_header.total_frames) {
        FSIZE_t  aoff = (FSIZE_t)VIDEO_HEADER_SIZE +
                        (FSIZE_t)skipped * (FSIZE_t)stride +
                        (FSIZE_t)s_header.frame_bytes;
        uint32_t abr  = 0;

        if (f_lseek(&s_file, aoff) != FR_OK) {
            s_eof = 1;
            break;
        }
        if (f_read(&s_file, s_pcm_frame, s_header.audio_bytes, &abr) != FR_OK || abr == 0) {
            s_eof = 1;
            break;
        }
        Audio_FeedFrame(s_pcm_frame, (uint16_t)abr);
        skipped++;
        if (abr < s_header.audio_bytes) {
            s_eof = 1;
            break;
        }
    }

    return skipped;
}

/* ============================================================================
 *  6. 切集与按键
 * ========================================================================== */

/* 调用方持有 s_state_lock */
static void video_request_switch(uint8_t index)
{
    Audio_Pause();                      /* 先让音频闭嘴，避免切集时爆音 */
    Lcd_FillScreen(LCD_BLACK);          /* 清掉上一部片子的残留画面       */

    s_want_index = index;
    s_eof        = 0;
    s_state      = PLAYER_SWITCHING;

    memset(&s_disp, 0, sizeof(s_disp));
    s_disp.wake = s_disp.stat_tick = xTaskGetTickCount();
}

static void player_handle_key(key_event_t ev)
{
    if (xSemaphoreTake(s_state_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        return;                         /* 读卡任务正在开文件，这一下按键丢掉即可 */
    }

    switch (ev) {
        case KEY_EVENT_PAUSE_TOGGLE:
            if (s_state == PLAYER_PLAYING) {
                Audio_Pause();
                s_state = PLAYER_PAUSED;
                printf("[key] pause\r\n");
            } else if (s_state == PLAYER_PAUSED) {
                Audio_Resume();
                s_state = PLAYER_PLAYING;
                s_disp.wake = xTaskGetTickCount();  /* 拉平节拍基准，防止补帧快进 */
                printf("[key] resume\r\n");
            }
            break;

        case KEY_EVENT_NEXT:
            video_request_switch((uint8_t)((s_cur_index + 1) % PLAYLIST_COUNT));
            break;

        case KEY_EVENT_REPLAY:
            video_request_switch(s_cur_index);
            break;

        default:
            break;
    }

    xSemaphoreGive(s_state_lock);
}

/* ============================================================================
 *  7. 读卡任务
 *
 *  把 .vid 拆成"视频块"塞进双块队列；每读满一帧的块数，再读该帧尾部那段 PCM。
 *  队列满了就等，绝不阻塞在 SD 读上把显示饿死。
 * ========================================================================== */

static void player_task_reader(void *arg)
{
    uint32_t blocks_in_frame = 0;
    uint8_t  open_fail = 0;
    uint8_t  io_fail   = 0;

    (void)arg;

    for (;;) {
        /* ---- 7.1 处理切集请求 ---- */
        if (s_state == PLAYER_SWITCHING) {
            if (xSemaphoreTake(s_state_lock, portMAX_DELAY) == pdTRUE) {
                if (video_open(s_want_index) == 0) {
                    open_fail       = 0;
                    io_fail         = 0;
                    blocks_in_frame = 0;
                    s_q_head = s_q_tail = 0;
                    audio_apply_header();
                    {
                        uint32_t dropped = audio_preroll_drop_video();
                        s_state = PLAYER_PLAYING;
                        if (dropped > 0) {
                            printf("[play] %s (drop %lu head video frames for audio)\r\n",
                                   s_playlist[s_cur_index], (unsigned long)dropped);
                        } else {
                            printf("[play] %s\r\n", s_playlist[s_cur_index]);
                        }
                    }
                } else {
                    /* 这个文件打不开就试下一个，全都不行就停下来等人按键 */
                    s_want_index = (uint8_t)((s_want_index + 1) % PLAYLIST_COUNT);
                    if (++open_fail >= PLAYLIST_COUNT) {
                        open_fail = 0;
                        s_state   = PLAYER_PAUSED;
                        printf("[err] no playable video, paused\r\n");
                    }
                }
                xSemaphoreGive(s_state_lock);
            } else {
                vTaskDelay(pdMS_TO_TICKS(1));
            }
            continue;
        }

        /* ---- 7.2 非播放态 / 已到文件尾：不读 ---- */
        if (s_state != PLAYER_PLAYING || s_eof) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* ---- 7.3 队列满则等显示任务腾位置 ---- */
        if (queue_full()) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        /* ---- 7.4 读一个视频块 ---- */
        {
            video_block_t *blk = &s_blocks[s_q_head % PLAYER_BLOCK_SLOTS];
            FSIZE_t  pos = f_tell(&s_file);
            uint32_t br  = 0;
            FRESULT  res = f_read(&s_file, blk->data, s_header.chunk_bytes, &br);

            if (res != FR_OK) {
                /* FatFs 在 FR_DISK_ERR 后会置位 s_file.err，不重开直接重试必败 */
                if (++io_fail >= PLAYER_READ_RETRY) {
                    printf("[err] read fail (%d), treat as eof\r\n", res);
                    s_eof   = 1;
                    io_fail = 0;
                } else {
                    f_close(&s_file);
                    s_file_opened = 0;
                    if (f_open(&s_file, s_playlist[s_cur_index], FA_READ) == FR_OK &&
                        f_lseek(&s_file, pos) == FR_OK) {
                        s_file_opened = 1;
                    } else {
                        printf("[err] reopen fail after read err (%d), treat as eof\r\n", res);
                        s_eof   = 1;
                        io_fail = 0;
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            io_fail = 0;

            if (br == 0) {
                s_eof = 1;
                continue;
            }
            if (br < s_header.chunk_bytes) {
                s_eof = 1;                  /* 尾块数据不足，播完这块就结束 */
            }

            blk->len = br;
            s_q_head++;
        }

        /* ---- 7.5 帧尾读交错音频 ---- */
        if (++blocks_in_frame >= s_header.blocks) {
            blocks_in_frame = 0;

            if (s_header.audio_bytes != 0) {
                uint32_t abr = 0;
                if (f_read(&s_file, s_pcm_frame, s_header.audio_bytes, &abr) == FR_OK && abr > 0) {
                    Audio_FeedFrame(s_pcm_frame, (uint16_t)abr);
                }
                if (abr < s_header.audio_bytes) {
                    s_eof = 1;
                }
            }
        }
    }
}

/* ============================================================================
 *  8. 显示任务
 *
 *  帧首按 fps 对齐节拍并重设一次 GRAM 窗口，之后每块只推像素。
 *  按键事件也在这里消费 —— 它本来就有 40 ms 的空闲，不必再开一个任务。
 * ========================================================================== */

/* 把视频画面居中，并重设一次窗口（一帧只做一次） */
static void video_window_set(void)
{
    int x0 = ((int)LCD_WIDTH  - (int)s_header.width)  / 2;
    int y0 = ((int)LCD_HEIGHT - (int)s_header.height) / 2;

    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;

    Lcd_SetWindow((uint16_t)x0, (uint16_t)y0,
                  (uint16_t)(x0 + s_header.width  - 1),
                  (uint16_t)(y0 + s_header.height - 1));
}

static void player_report_status(void)
{
    if ((xTaskGetTickCount() - s_disp.stat_tick) < pdMS_TO_TICKS(1000)) return;

    printf("[stat] fps=%lu un=%lu push=%lu/%luus lcd=%luus gap=%lu stk(r=%u d=%u) st=%s\r\n",
           (unsigned long)s_disp.fps_count,
           (unsigned long)Audio_Underruns(),
           (unsigned long)s_disp.push_us,
           (unsigned long)s_disp.push_us_max,
           (unsigned long)s_disp.lcd_us_last,
           (unsigned long)s_disp.gaps_last,
           (unsigned)uxTaskGetStackHighWaterMark(s_reader_task),
           (unsigned)uxTaskGetStackHighWaterMark(s_display_task),
           state_name(s_state));

    s_disp.fps_count    = 0;
    s_disp.push_us_max  = 0;
    s_disp.stat_tick    = xTaskGetTickCount();
}

static void player_task_display(void *arg)
{
    (void)arg;

    s_disp.wake = s_disp.stat_tick = xTaskGetTickCount();

    for (;;) {
        key_event_t ev = Keys_Poll();
        if (ev != KEY_EVENT_NONE) {
            player_handle_key(ev);
            continue;
        }

        /* 文件读完 + 队列放完 = 这一部播完了。
         * ★ 必须等这一帧的块推完再收尾，否则最后一帧会停在半截：
         *   画面下半部分保留上一帧/黑屏，看起来像"结尾有错误"。 */
        if (s_eof && queue_empty()) {
            if (s_disp.chunk_in_frame != 0) {
                printf("[warn] eof mid-frame: %lu/%u blocks\r\n",
                       (unsigned long)s_disp.chunk_in_frame, (unsigned)s_header.blocks);
            }
            printf("[done] %lu frames\r\n", (unsigned long)s_disp.frame);
            Audio_Stop();
            s_eof   = 0;
            s_state = PLAYER_STOPPED;
            continue;
        }

        if (s_state != PLAYER_PLAYING) {
            s_disp.wake = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (queue_empty()) {
            /* 一帧写到一半没数据了：屏上就是"上半新、下半旧" */
            if (s_disp.chunk_in_frame != 0) s_disp.gaps++;
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        /* ---- 开播音画同步说明 ----
         * 不能在第 1 帧阻塞等 Audio_IsPlaying()：音频需累计约 4 帧才起播，
         * 而双块队列只有 2 槽，队列满后 reader 无法继续读帧尾音频会导致死锁。
         * 若需零相位启动，应在开播前空跑音频预滚（详见 f407zgt6_vedio_v3）。 */

        /* ---- 帧首要求双槽都满 ----
         * 双块队列只有 2 槽，一帧却有 5~10 块。若只拿到 1 块就开写，
         * 开头那几帧必然"写两条就断"，屏上下半部分就是黑的/上一帧的。
         * 这里等两个槽都填上再起笔，把最差情况挡掉。 */
        if (s_disp.chunk_in_frame == 0 && !s_eof &&
            queue_level() < PLAYER_BLOCK_SLOTS) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        /* 帧首：对齐节拍 + 设窗口 */
        if (s_disp.chunk_in_frame == 0) {
            if (s_disp.frame == 0) {
                s_disp.wake = xTaskGetTickCount();
            } else {
                vTaskDelayUntil(&s_disp.wake, pdMS_TO_TICKS(frame_interval_ms()));
            }
            video_window_set();
            s_disp.t_frame = Delay_Cycles();    /* 送显计时起点 */
            s_disp.lcd_us  = 0;
            s_disp.gaps    = 0;
        }

        {
            const video_block_t *blk = &s_blocks[s_q_tail % PLAYER_BLOCK_SLOTS];
            uint32_t t0 = Delay_Cycles();
            Lcd_PushPixels(blk->data, blk->len >> 1);
            s_disp.lcd_us += Delay_ElapsedUs(t0);
            s_q_tail++;
        }

        if (++s_disp.chunk_in_frame >= s_header.blocks) {
            s_disp.chunk_in_frame = 0;
            s_disp.frame++;
            s_disp.fps_count++;

            /* 一帧真正"铺满屏幕"花了多久 —— 和面板刷新周期比较，
             * 比值 > 1 就意味着一帧会被扫描切成两块以上 */
            s_disp.push_us = Delay_ElapsedUs(s_disp.t_frame);
            s_disp.lcd_us_last = s_disp.lcd_us;
            s_disp.gaps_last   = s_disp.gaps;
            if (s_disp.push_us > s_disp.push_us_max) {
                s_disp.push_us_max = s_disp.push_us;
            }
        }

        player_report_status();
    }
}

/* ============================================================================
 *  9. 对外入口
 * ========================================================================== */

uint8_t Player_Init(uint8_t volume)
{
    s_state_lock = xSemaphoreCreateMutex();
    if (s_state_lock == NULL) {
        printf("[init] mutex create fail\r\n");
        return 1;
    }

    if (sd_mount() != 0) {
        printf("[init] sd mount failed\r\n");
        return 2;
    }
    sd_report_capacity();

    if (Audio_Init(volume) != 0) {
        printf("[init] audio init failed\r\n");
        return 3;
    }

    s_want_index = PLAYER_START_INDEX;
    s_state      = PLAYER_SWITCHING;
    return 0;
}

void Player_Run(void)
{
    /* 状态锁是所有任务的前提，没建起来就别往下走了 */
    if (s_state_lock == NULL) {
        player_fatal("player not initialized");
    }

    xTaskCreate(Keys_Task, "keys", PLAYER_STACK_KEYS, NULL, PLAYER_PRIO_KEYS, NULL);

    if (xTaskCreate(player_task_reader, "reader", PLAYER_STACK_READER, NULL,
                    PLAYER_PRIO_READER, &s_reader_task) != pdPASS) {
        player_fatal("create reader task failed");
    }
    if (xTaskCreate(player_task_display, "display", PLAYER_STACK_DISPLAY, NULL,
                    PLAYER_PRIO_DISPLAY, &s_display_task) != pdPASS) {
        player_fatal("create display task failed");
    }

    vTaskStartScheduler();
    player_fatal("scheduler returned unexpectedly");
}
