#include "video_stream.h"
#include "media_library.h"
#include "audio.h"

#include <stdio.h>
#include <string.h>

#include "ff.h"

/* ============================================================================
 *  1. DMA 安全流缓冲（全部显式置于 SRAM1 .dma_buf）
 * ========================================================================== */

#define VSTREAM_CLMT_WORDS      64u
#define VSTREAM_PREROLL_MAX     6u
#define VSTREAM_DMA_SECTION     __attribute__((section(".dma_buf"), aligned(32)))

static FIL         s_file                                VSTREAM_DMA_SECTION;
static DWORD       s_clmt[VSTREAM_CLMT_WORDS]            VSTREAM_DMA_SECTION;
static VideoHeader s_header                              VSTREAM_DMA_SECTION;
static uint8_t     s_pcm_frame[AUDIO_FRAME_MAX_BYTES]    VSTREAM_DMA_SECTION;

static uint8_t     s_opened = 0;
static char        s_cur_path[MEDIA_PATH_MAX];

/* ============================================================================
 *  2. 打开 / 关闭 / CLMT Fast-Seek
 * ========================================================================== */

void VideoStream_Close(void)
{
    if (s_opened) {
        s_file.cltbl = NULL;
        f_close(&s_file);
        s_opened = 0;
    }
}

void VideoStream_BuildClmt(void)
{
#if FF_USE_FASTSEEK
    s_file.cltbl = s_clmt;
    s_clmt[0]    = VSTREAM_CLMT_WORDS;
    if (f_lseek(&s_file, CREATE_LINKMAP) != FR_OK) {
        /* 碎片过多时退回普通顺序 Seek，不影响播放 */
        s_file.cltbl = NULL;
    }
#endif
}

uint8_t VideoStream_Open(const char *path, const char *display_name, uint32_t max_chunk_bytes)
{
    UINT        br = 0;
    FRESULT     res;
    video_err_t err;

    VideoStream_Close();
    if (path == NULL) return 1;

    res = f_open(&s_file, path, FA_READ);
    if (res == FR_NOT_READY || res == FR_DISK_ERR) {
        if (Media_Remount() == 0) {
            res = f_open(&s_file, path, FA_READ);
        }
    }
    if (res != FR_OK) {
        printf("[open] %s fail (%d)\r\n", path, res);
        return 1;
    }
    s_opened = 1;
    snprintf(s_cur_path, sizeof(s_cur_path), "%s", path);

    if (f_read(&s_file, &s_header, sizeof(s_header), &br) != FR_OK || br != sizeof(s_header)) {
        VideoStream_Close();
        return 2;
    }

    err = VideoHeader_Check(&s_header, max_chunk_bytes);
    if (err != VIDEO_OK) {
        printf("[open] bad header (err=%d)\r\n", err);
        VideoStream_Close();
        return 3;
    }

    if (s_header.audio_bytes != 0) {
        uint32_t need = VIDEO_HEADER_SIZE +
                        (uint32_t)s_header.total_frames * (s_header.frame_bytes + s_header.audio_bytes);
        if ((uint32_t)f_size(&s_file) < need) {
            s_header.audio_bytes = 0;
        }
    }

    VideoStream_BuildClmt();
    f_lseek(&s_file, VIDEO_HEADER_SIZE);

    printf("[vid] %s %ux%u %ufps %ublk/f %lufr%s\r\n",
           display_name ? display_name : path,
           s_header.width, s_header.height, s_header.fps,
           s_header.blocks, (unsigned long)s_header.total_frames,
           s_header.audio_bytes ? " +audio" : "");
    return 0;
}

/* ============================================================================
 *  3. 访问器与定位 / 恢复
 * ========================================================================== */

uint8_t VideoStream_IsOpen(void)
{
    return s_opened;
}

const VideoHeader *VideoStream_GetHeader(void)
{
    return &s_header;
}

uint32_t VideoStream_Tell(void)
{
    if (!s_opened) return 0;
    return (uint32_t)f_tell(&s_file);
}

uint8_t VideoStream_Seek(uint32_t frame)
{
    FSIZE_t off;

    if (!s_opened) return 1;
    off = (FSIZE_t)VIDEO_HEADER_SIZE +
          (FSIZE_t)frame * (FSIZE_t)(s_header.frame_bytes + s_header.audio_bytes);
    return (f_lseek(&s_file, off) == FR_OK) ? 0u : 1u;
}

uint8_t VideoStream_Recover(uint32_t byte_pos)
{
    VideoStream_Close();
    if (f_open(&s_file, s_cur_path, FA_READ) != FR_OK) {
        return 1;
    }
    s_opened = 1;
    VideoStream_BuildClmt();
    if (f_lseek(&s_file, (FSIZE_t)byte_pos) != FR_OK) {
        return 1;
    }
    return 0;
}

/* ============================================================================
 *  4. 视频块读取、交错音频读取与音频预滚
 * ========================================================================== */

vstream_res_t VideoStream_ReadChunk(void *dst, uint32_t bytes, uint32_t *out_read)
{
    UINT    br = 0;
    FRESULT res;

    if (out_read) *out_read = 0;
    if (!s_opened || dst == NULL) return VSTREAM_EOF;

    res = f_read(&s_file, dst, (UINT)bytes, &br);
    if (res != FR_OK) {
        return VSTREAM_IO_ERR;
    }
    if (br == 0) {
        return VSTREAM_EOF;
    }
    if (out_read) *out_read = (uint32_t)br;
    return VSTREAM_OK;
}

vstream_res_t VideoStream_ReadAudio(uint8_t *out_eof)
{
    UINT abr = 0;

    if (s_header.audio_bytes == 0 || !s_opened) {
        return VSTREAM_OK;
    }
    if (f_read(&s_file, s_pcm_frame, s_header.audio_bytes, &abr) == FR_OK && abr > 0) {
        Audio_FeedFrame(s_pcm_frame, (uint16_t)abr);
    }
    if (abr < s_header.audio_bytes) {
        if (out_eof) *out_eof = 1;
        return VSTREAM_EOF;
    }
    return VSTREAM_OK;
}

uint32_t VideoStream_PrerollFrom(uint32_t start_frame, uint8_t *out_eof)
{
    uint32_t cur = start_frame;
    uint32_t stride;

    if (s_header.audio_bytes == 0 || !s_opened) {
        VideoStream_Seek(start_frame);
        return start_frame;
    }

    stride = s_header.frame_bytes + s_header.audio_bytes;

    while (!Audio_IsPlaying() &&
           (cur - start_frame) < VSTREAM_PREROLL_MAX &&
           cur < s_header.total_frames) {
        FSIZE_t aoff = (FSIZE_t)VIDEO_HEADER_SIZE +
                       (FSIZE_t)cur * (FSIZE_t)stride +
                       (FSIZE_t)s_header.frame_bytes;
        UINT abr = 0;

        if (f_lseek(&s_file, aoff) != FR_OK) {
            if (out_eof) *out_eof = 1;
            break;
        }
        if (f_read(&s_file, s_pcm_frame, s_header.audio_bytes, &abr) != FR_OK || abr == 0) {
            if (out_eof) *out_eof = 1;
            break;
        }
        Audio_FeedFrame(s_pcm_frame, (uint16_t)abr);
        cur++;
        if (abr < s_header.audio_bytes) {
            if (out_eof) *out_eof = 1;
            break;
        }
    }

    if (cur >= s_header.total_frames) {
        if (out_eof) *out_eof = 1;
    } else {
        VideoStream_Seek(cur);
    }
    return cur;
}
