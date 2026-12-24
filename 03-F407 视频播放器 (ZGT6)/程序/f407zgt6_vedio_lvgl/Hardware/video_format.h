#ifndef __VIDEO_FORMAT_H
#define __VIDEO_FORMAT_H

#include "stm32f4xx.h"

/* ============================================================================
 *  .vid 文件格式（PC 端 工具/转码.py 生成，MCU 端按头播放）
 *
 *  布局（★ 音视频帧【交错】存储）：
 *      [ 40 字节文件头 ]
 *      [ 视频帧 1 ][ 音频帧 1 ]
 *      [ 视频帧 2 ][ 音频帧 2 ]
 *      ...
 *      [ 视频帧 N ][ 音频帧 N ]
 *
 *  设计目标：一份固件能播任意尺寸的视频。分辨率、每帧块数、每块字节数、
 *  采样率全部由文件头携带，固件里只留一个"块缓冲上限"。
 *
 *  ★ 所有多字节字段都是【小端】，PC 端用 struct.pack('<...') 打包，
 *    STM32 也是小端，所以按字节读进来 memcpy 到结构体即可。
 *
 *  ★ 音频字段语义（v3 交错格式）：
 *    audio_offset 已废弃，固定为 0（音频紧跟每帧视频数据之后）；
 *    audio_bytes  = 【每帧音频字节数】= audio_rate*audio_ch*2 / fps，
 *                   不再表示音频总字节数；0 = 该文件无音频。
 * ========================================================================== */

#define VIDEO_MAGIC         0x31504D56UL    /* "VMP1" 的小端写法 */

/* 文件头 40 字节，字段都自然对齐，不需要 pack */
typedef struct {
    uint32_t magic;         /*  0  VIDEO_MAGIC                          */
    uint16_t width;         /*  4  视频宽（像素）                        */
    uint16_t height;        /*  6  视频高                               */
    uint16_t fps;           /*  8  目标播放帧率（音视频同步用）           */
    uint16_t blocks;        /* 10  每帧拆成几块                          */
    uint32_t chunk_bytes;   /* 12  每块字节数 = frame_bytes / blocks      */
    uint32_t frame_bytes;   /* 16  每帧字节数 = width * height * 2        */
    uint32_t total_frames;  /* 20  总帧数                               */
    uint32_t audio_offset;  /* 24  废弃（v3 交错格式恒为 0）              */
    uint32_t audio_bytes;   /* 28  ★每帧音频字节数（交错格式），0 = 无音频 */
    uint32_t audio_rate;    /* 32  音频采样率（如 44100）                 */
    uint8_t  audio_ch;      /* 36  声道数（如 2）                        */
    uint8_t  audio_bits;    /* 37  位深（如 16）                         */
    uint16_t reserved;      /* 38  保留，PC 端填 0                       */
} VideoHeader;

#define VIDEO_HEADER_SIZE   ((uint32_t)sizeof(VideoHeader))   /* 应为 40 */

/* 每帧音频缓冲上限（字节）。播放器的 pcm_frame 就开这么大，
 * 文件头里的每帧音频字节数超过它会被拒播。25fps@44.1k/立体声 = 7056B */
#define VIDEO_MAX_AUDIO_FRAME_BYTES     8192

/* 文件头校验结果 */
typedef enum {
    VIDEO_OK = 0,
    VIDEO_ERR_MAGIC,            /* 不是 .vid                          */
    VIDEO_ERR_GEOMETRY,         /* 宽或高为 0                          */
    VIDEO_ERR_TIMING,           /* fps 或 blocks 为 0                  */
    VIDEO_ERR_CHUNK_RANGE,      /* 块大小越界，缓冲装不下               */
    VIDEO_ERR_CHUNK_ALIGN,      /* 块大小不是 512 的整数倍，FatFs 会走慢路径 */
    VIDEO_ERR_FRAME_SIZE,       /* frame_bytes 与宽高不符               */
    VIDEO_ERR_FRAME_LAYOUT,     /* frame_bytes 不能被 blocks 整除        */
    VIDEO_ERR_AUDIO             /* 每帧音频字节数越界或未 4 字节对齐      */
} video_err_t;

/* 校验一个头是否合法：返回 VIDEO_OK 表示可以播 */
static __inline video_err_t VideoHeader_Check(const VideoHeader *h, uint32_t chunk_max)
{
    if (h->magic != VIDEO_MAGIC)                                 return VIDEO_ERR_MAGIC;
    if (h->width == 0 || h->height == 0)                         return VIDEO_ERR_GEOMETRY;
    if (h->fps == 0 || h->blocks == 0)                           return VIDEO_ERR_TIMING;
    if (h->chunk_bytes == 0 || h->chunk_bytes > chunk_max)       return VIDEO_ERR_CHUNK_RANGE;
    if (h->chunk_bytes % 512 != 0)                               return VIDEO_ERR_CHUNK_ALIGN;
    if (h->frame_bytes != (uint32_t)h->width * h->height * 2)    return VIDEO_ERR_FRAME_SIZE;
    if (h->frame_bytes != h->chunk_bytes * h->blocks)            return VIDEO_ERR_FRAME_LAYOUT;
    if (h->audio_bytes != 0 &&
        (h->audio_bytes > VIDEO_MAX_AUDIO_FRAME_BYTES ||
         h->audio_bytes % 4 != 0))                               return VIDEO_ERR_AUDIO;
    return VIDEO_OK;
}

#endif /* __VIDEO_FORMAT_H */
