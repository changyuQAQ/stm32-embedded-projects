#ifndef __AUDIO_H
#define __AUDIO_H

#include "stm32f4xx.h"
#include "video_format.h"

/* ============================================================================
 *  I2S2 + DMA 音频输出（WM8978 耳机口）
 *
 *  数据流：
 *      .vid 里的交错音频帧 --Audio_FeedFrame()--> 软件 FIFO（CCM）
 *                                              --DMA 半满中断--> DMA 双缓冲 --I2S2--> WM8978
 *
 *  为什么要有软件 FIFO：SD 卡读文件是"一次一块、忽快忽慢"，I2S 却是严格等时。
 *  16 KB FIFO ≈ 93 ms（加上 DMA 双缓冲共 186 ms），把读卡的抖动吃掉；FIFO 里的
 *  数据由 DMA 中断按半缓冲（2048 采样）定量取走，既不会爆音也不会欠载。
 * ========================================================================== */

/* ---- 音频格式 ---------------------------------------------------------- */
#define AUDIO_SAMPLE_RATE       44100
#define AUDIO_BITS              16
#define AUDIO_CHANNELS          2                       /* 立体声 */

/* ---- DMA 双缓冲 --------------------------------------------------------
 * 每次半缓冲中断搬运 AUDIO_CHUNK_HALFWORDS 个 int16，约 23 ms */
#define AUDIO_CHUNK_SAMPLES     2048
#define AUDIO_CHUNK_HALFWORDS   (AUDIO_CHUNK_SAMPLES * AUDIO_CHANNELS)
#define AUDIO_BYTES_PER_CHUNK   (AUDIO_CHUNK_HALFWORDS * 2)

/* ---- 软件 FIFO（放 CCM，必须 2 的幂，环形寻址用 & (N-1)）-------------- */
#define AUDIO_FIFO_BYTES        16384                   /* ≈ 93 ms (+DMA 93 ms = 186 ms) */
#define AUDIO_FIFO_WORDS        (AUDIO_FIFO_BYTES / 2)

/* ---- 预滚阈值 ----------------------------------------------------------
 * 开 DMA 之前先把 A/B 两个半缓冲填满真数据，FIFO 再攒够这么多字才使能 DMA，
 * 否则开播头 46 ms 是 memset 出来的静音，听起来"嘴型晚半拍"。 */
#define AUDIO_PRE_ROLL_WORDS    AUDIO_CHUNK_HALFWORDS

/* ---- 每帧 PCM 上限（= video_format.h 的头校验上限，两者必须一致）------ */
#define AUDIO_FRAME_MAX_BYTES   VIDEO_MAX_AUDIO_FRAME_BYTES

/* ---- DMA1_Stream4 / Channel0 = SPI2(I2S2)_TX ---- */
#define AUDIO_DMA_STREAM        DMA1_Stream4
#define AUDIO_DMA_CHANNEL       DMA_Channel_0
#define AUDIO_DMA_IRQn          DMA1_Stream4_IRQn

/* 手动清标志位用（HIFCR），标准库的 DMA_ClearFlag 可能误操作低地址组 */
#define AUDIO_DMA_FLAGS         (DMA_FLAG_TCIF4 | DMA_FLAG_HTIF4 | DMA_FLAG_TEIF4 | \
                                 DMA_FLAG_DMEIF4 | DMA_FLAG_FEIF4)
#define AUDIO_DMA_TCIF          DMA_FLAG_TCIF4
#define AUDIO_DMA_HTIF          DMA_FLAG_HTIF4
#define AUDIO_DMA_IRQ_PRIORITY  6       /* >= configMAX_SYSCALL_INTERRUPT_PRIORITY */

/* ---- 播放器按文件头填这张表，交给 Audio_Switch() ---------------------- */
typedef struct {
    uint32_t rate;              /* 采样率，如 44100                        */
    uint8_t  channels;          /* 声道数，2 = 立体声                      */
    uint8_t  bits;              /* 位深，16                                */
    uint16_t bytes_per_frame;   /* 每帧音频字节数（交错格式），0 = 无音频    */
    uint16_t frames;            /* 音频帧数（= 视频总帧数）                 */
    uint8_t  has_audio;         /* 1 = 有音频，0 = 纯视频                   */
} AudioStream;

/* ---- 接口 -------------------------------------------------------------- */

/* 0 = 成功。main() 里、开调度器之前调用 */
uint8_t Audio_Init(uint8_t volume);

void    Audio_Pause(void);      /* 软静音 + 停 DMA，缓冲与指针原地保留 */
void    Audio_Resume(void);     /* 从暂停位置继续，一个采样都不丢       */
void    Audio_Stop(void);       /* 静音 + 停 DMA + 流水线回到初始态     */
void    Audio_BeginDrain(void); /* 播完收尾：补静音排空 FIFO 与双缓冲，不计欠载 */
uint8_t Audio_IsDrained(void);  /* 1 = 尾音已全部送出 I2S，可安全调用 Audio_Stop */

/* 耳机音量与静音控制（0..63） */
void    Audio_SetVolume(uint8_t volume);
uint8_t Audio_GetVolume(void);
void    Audio_SetMuted(uint8_t muted);
uint8_t Audio_IsMuted(void);

/* 切到新流：0 = 成功 */
uint8_t Audio_Switch(const AudioStream *stream);

/* 1 = DMA 正在出声 */
uint8_t Audio_IsPlaying(void);

/* 欠载次数（FIFO 没喂饱的次数），串口状态行里的 un */
uint32_t Audio_Underruns(void);

/* 播放任务在每帧末尾调用：把一帧 PCM 写进 FIFO */
void    Audio_FeedFrame(const uint8_t *pcm, uint16_t nbytes);

/* DMA1_Stream4 中断服务（User/stm32f4xx_it.c 转发进来） */
void    Audio_DMA_IRQHandler(void);

#endif /* __AUDIO_H */
