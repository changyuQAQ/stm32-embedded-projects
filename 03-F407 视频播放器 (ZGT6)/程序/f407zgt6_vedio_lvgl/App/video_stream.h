#ifndef __VIDEO_STREAM_H
#define __VIDEO_STREAM_H

#include "stm32f4xx.h"
#include "video_format.h"

/* ============================================================================
 *  视频流读取层（FatFs 文件句柄 + CLMT Fast-Seek + 交错音频帧读取与预滚）
 *
 *  说明：本模块独占播放中的 FIL / CLMT / VideoHeader / PCM 帧缓冲（全放 .dma_buf），
 *        严格仅由 reader 任务单线程调用，保证 FatFs 线程安全。
 * ========================================================================== */

typedef enum {
    VSTREAM_OK = 0,
    VSTREAM_EOF,
    VSTREAM_IO_ERR
} vstream_res_t;

uint8_t            VideoStream_Open(const char *path, const char *display_name,
                                    uint32_t max_chunk_bytes);
void               VideoStream_Close(void);
void               VideoStream_BuildClmt(void);

uint8_t            VideoStream_IsOpen(void);
const VideoHeader *VideoStream_GetHeader(void);
uint32_t           VideoStream_Tell(void);

/* 跳转到指定帧起始位置；返回 0=成功，非 0=失败 */
uint8_t            VideoStream_Seek(uint32_t frame);

/* IO 错误后尝试重开文件、重建 CLMT 并回到指定字节偏移；返回 0=成功 */
uint8_t            VideoStream_Recover(uint32_t byte_pos);

/* 读取一个视频像素块（dst 必须位于 DMA 可达 SRAM1） */
vstream_res_t      VideoStream_ReadChunk(void *dst, uint32_t bytes, uint32_t *out_read);

/* 读取当前帧尾部交错音频并送入 Audio FIFO；若遇到短读/文件尾置 *out_eof = 1 */
vstream_res_t      VideoStream_ReadAudio(uint8_t *out_eof);

/* 从 start_frame 起预滚音频（跳过开头至多 6 帧视频直到 I2S DMA 起播），返回实际起始帧 */
uint32_t           VideoStream_PrerollFrom(uint32_t start_frame, uint8_t *out_eof);

#endif /* __VIDEO_STREAM_H */
