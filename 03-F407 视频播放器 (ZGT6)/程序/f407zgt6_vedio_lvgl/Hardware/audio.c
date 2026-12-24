#include "audio.h"
#include "wm8978.h"

#include <string.h>
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"

/* ============================================================================
 *  DMA 缓冲区放 SRAM1（DMA 访问不到 CCM）
 *  FIFO 放 CCM（只给 CPU 用，省 SRAM1 给视频块）
 *  这两个 section 名在 Project/project.sct 里被显式指定了区域。
 * ========================================================================== */
#define AUDIO_BUF_SECTION   __attribute__((section(".dma_buf"), aligned(4)))
#define AUDIO_CCM_SECTION   __attribute__((section(".ccm_buf"), aligned(4)))

#define HALF_WORDS          AUDIO_CHUNK_HALFWORDS
#define BUF_WORDS           (AUDIO_CHUNK_HALFWORDS * 2)
#define FIFO_MASK           (AUDIO_FIFO_WORDS - 1)

#if (AUDIO_FIFO_WORDS & (AUDIO_FIFO_WORDS - 1)) != 0
#error "AUDIO_FIFO_WORDS 必须是 2 的幂"
#endif

/* ============================================================================
 *  1. 缓冲区与状态
 * ========================================================================== */

static uint16_t s_dma_buf[BUF_WORDS]              AUDIO_BUF_SECTION;  /* A/B 双半缓冲 */
static uint16_t s_fifo[AUDIO_FIFO_WORDS]          AUDIO_CCM_SECTION;  /* 软件 FIFO */
static uint16_t s_pre_buf[HALF_WORDS]             AUDIO_BUF_SECTION;  /* 预填充暂存 */

typedef struct {
    volatile uint32_t rd;       /* 读指针，ISR 更新 */
    volatile uint32_t wr;       /* 写指针，任务更新 */
    volatile uint32_t count;    /* 有效数据字数     */
} fifo_ctrl_t;

static fifo_ctrl_t      s_fifo_ctrl;
static uint8_t          s_has_audio;        /* 当前流是否带音轨        */
static uint8_t          s_volume = 50;      /* 当前耳机音量 0..63      */
static uint8_t          s_user_muted = 0;   /* 用户手动静音开关        */
static volatile uint8_t s_dma_running;      /* DMA 已使能            */
static volatile uint8_t s_paused;           /* 用户暂停              */
static volatile uint8_t s_draining;         /* EOF 尾音排空中        */
static volatile uint8_t s_drain_halfs;      /* 排空剩余半缓冲拍数    */
static volatile uint32_t s_underruns;       /* 欠载计数              */

/* 预填充状态机：先把 A、B 两个半缓冲填满真数据，再攒 FIFO */
typedef enum {
    PRE_FILL_A = 0,
    PRE_FILL_B,
    PRE_FILL_DONE
} pre_state_t;

static pre_state_t s_pre_state;
static uint32_t    s_pre_wr;

/* ============================================================================
 *  2. 软件 FIFO
 * ========================================================================== */

static inline uint32_t fifo_level(void) { return s_fifo_ctrl.count; }
static inline uint32_t fifo_space(void) { return AUDIO_FIFO_WORDS - s_fifo_ctrl.count; }

/* 写入 FIFO（调用方保证空间足够，需在临界区内） */
static void fifo_write(const uint16_t *src, uint32_t n)
{
    uint32_t w    = s_fifo_ctrl.wr;
    uint32_t tail = AUDIO_FIFO_WORDS - w;

    if (n <= tail) {
        memcpy(&s_fifo[w], src, n * sizeof(uint16_t));
    } else {
        memcpy(&s_fifo[w], src, tail * sizeof(uint16_t));
        memcpy(&s_fifo[0], src + tail, (n - tail) * sizeof(uint16_t));
    }

    s_fifo_ctrl.wr = (w + n) & FIFO_MASK;
    s_fifo_ctrl.count += n;
}

/* 从 FIFO 取出（只在 ISR 里调用） */
static void fifo_read(uint16_t *dst, uint32_t n)
{
    uint32_t r    = s_fifo_ctrl.rd;
    uint32_t tail = AUDIO_FIFO_WORDS - r;

    if (n <= tail) {
        memcpy(dst, &s_fifo[r], n * sizeof(uint16_t));
    } else {
        memcpy(dst, &s_fifo[r], tail * sizeof(uint16_t));
        memcpy(dst + tail, &s_fifo[0], (n - tail) * sizeof(uint16_t));
    }

    s_fifo_ctrl.rd = (r + n) & FIFO_MASK;
    s_fifo_ctrl.count -= n;
}

/* ============================================================================
 *  3. DMA 控制与中断
 * ========================================================================== */

/* 清 DMA1_Stream4 的高地址组标志位（HIFCR） */
static void dma_clear_flags(void)
{
    DMA1->HIFCR = AUDIO_DMA_FLAGS;
}

/* 停 DMA 并关中断，防止关流过程中被本流中断打断 */
static void dma_stop(void)
{
    NVIC_DisableIRQ(AUDIO_DMA_IRQn);
    DMA_Cmd(AUDIO_DMA_STREAM, DISABLE);
    dma_clear_flags();
    NVIC_EnableIRQ(AUDIO_DMA_IRQn);
}

/* 启动 DMA（重设 NDTR 让指针回到缓冲开头，相位对齐） */
static void dma_start(void)
{
    dma_clear_flags();
    AUDIO_DMA_STREAM->NDTR = BUF_WORDS;
    DMA_Cmd(AUDIO_DMA_STREAM, ENABLE);
    s_dma_running = 1;
}

/* 填充半个 DMA 缓冲。正常播时 FIFO 不够用末采样保持并记欠载；
 * 尾音排空期（s_draining）FIFO 耗尽后补静音并倒数剩余 2 个半缓冲，不计欠载。 */
static void dma_fill_half(uint8_t half)
{
    uint16_t *dst = &s_dma_buf[(uint32_t)half * HALF_WORDS];
    uint32_t  n   = fifo_level();

    if (n > HALF_WORDS) n = HALF_WORDS;
    if (n > 0) fifo_read(dst, n);

    if (n < HALF_WORDS) {
        if (s_draining) {
            memset(&dst[n], 0, (HALF_WORDS - n) * sizeof(uint16_t));
            if (n == 0) {
                if (s_drain_halfs > 0) s_drain_halfs--;
            } else {
                s_drain_halfs = 2;
            }
        } else {
            uint16_t hold = (n > 0) ? dst[n - 1] : 0;
            uint32_t i;
            for (i = n; i < HALF_WORDS; i++) dst[i] = hold;
            s_underruns++;
        }
    }
}

/* DMA1_Stream4 中断：HT 回填 A 区，TC 回填 B 区（之后 DMA 自动回卷到 A） */
void Audio_DMA_IRQHandler(void)
{
    if (DMA1->HISR & AUDIO_DMA_HTIF) {
        DMA1->HIFCR = AUDIO_DMA_HTIF;
        dma_fill_half(0);
    }
    if (DMA1->HISR & AUDIO_DMA_TCIF) {
        DMA1->HIFCR = AUDIO_DMA_TCIF;
        dma_fill_half(1);
    }
}

/* ============================================================================
 *  4. 硬件初始化
 * ========================================================================== */

static void audio_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOC, ENABLE);

    /* PB12=WS, PB13=CK, PC3=SD, PC6=MCK */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource12, GPIO_AF_SPI2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource13, GPIO_AF_SPI2);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource3,  GPIO_AF_SPI2);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6,  GPIO_AF_SPI2);

    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_High_Speed;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    gpio.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_6;
    GPIO_Init(GPIOC, &gpio);
}

static void audio_i2s_init(void)
{
    I2S_InitTypeDef i2s;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);

    i2s.I2S_Mode       = I2S_Mode_MasterTx;
    i2s.I2S_Standard   = I2S_Standard_Phillips;
    i2s.I2S_DataFormat = I2S_DataFormat_16b;
    i2s.I2S_MCLKOutput = I2S_MCLKOutput_Enable;
    i2s.I2S_AudioFreq  = AUDIO_SAMPLE_RATE;
    i2s.I2S_CPOL       = I2S_CPOL_Low;

    I2S_Init(SPI2, &i2s);
    SPI_I2S_DMACmd(SPI2, SPI_I2S_DMAReq_Tx, ENABLE);
    I2S_Cmd(SPI2, ENABLE);
}

static void audio_dma_init(void)
{
    DMA_InitTypeDef  dma;
    NVIC_InitTypeDef nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);
    DMA_DeInit(AUDIO_DMA_STREAM);

    DMA_StructInit(&dma);
    dma.DMA_Channel            = AUDIO_DMA_CHANNEL;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&SPI2->DR;
    dma.DMA_Memory0BaseAddr    = (uint32_t)s_dma_buf;
    dma.DMA_DIR                = DMA_DIR_MemoryToPeripheral;
    dma.DMA_BufferSize         = BUF_WORDS;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_HalfFull;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(AUDIO_DMA_STREAM, &dma);

    DMA_ITConfig(AUDIO_DMA_STREAM, DMA_IT_TC | DMA_IT_HT, ENABLE);

    nvic.NVIC_IRQChannel                   = AUDIO_DMA_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = AUDIO_DMA_IRQ_PRIORITY;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    dma_clear_flags();
}

/* 清零流水线状态（不动缓冲区内容） */
static void pipeline_reset(void)
{
    s_dma_running  = 0;
    s_paused       = 0;
    s_draining     = 0;
    s_drain_halfs  = 0;
    s_underruns    = 0;
    s_fifo_ctrl.rd = 0;
    s_fifo_ctrl.wr = 0;
    s_fifo_ctrl.count = 0;
    s_pre_state    = PRE_FILL_A;
    s_pre_wr       = 0;
}

uint8_t Audio_Init(uint8_t volume)
{
    audio_gpio_init();
    audio_i2s_init();
    audio_dma_init();

    /* WM8978 依赖外部 MCLK，必须在 I2S 起来之后初始化 */
    if (volume > 63u) volume = 63u;
    s_volume     = volume;
    s_user_muted = 0;
    if (WM8978_HeadphoneInit(volume) != 0) return 1;

    memset(s_dma_buf, 0, sizeof(s_dma_buf));
    memset(s_fifo,    0, sizeof(s_fifo));

    pipeline_reset();
    s_has_audio = 0;

    DMA_Cmd(AUDIO_DMA_STREAM, DISABLE);
    return 0;
}

/* ============================================================================
 *  5. 预填充与喂数据
 * ========================================================================== */

/* 先填满 A/B 双缓冲，剩余进 FIFO；两者都够了才开 DMA */
static void audio_pre_fill(const uint16_t *src, uint32_t words)
{
    while (words > 0 && s_pre_state < PRE_FILL_DONE) {
        uint32_t take = HALF_WORDS - s_pre_wr;
        if (take > words) take = words;

        memcpy(&s_pre_buf[s_pre_wr], src, take * sizeof(uint16_t));
        src     += take;
        words   -= take;
        s_pre_wr += take;

        if (s_pre_wr >= HALF_WORDS) {
            memcpy(&s_dma_buf[(uint32_t)s_pre_state * HALF_WORDS], s_pre_buf,
                   HALF_WORDS * sizeof(uint16_t));
            s_pre_wr = 0;
            s_pre_state++;
        }
    }

    if (words > 0 && fifo_space() >= words) {
        fifo_write(src, words);
    }

    if (s_pre_state == PRE_FILL_DONE && fifo_level() >= AUDIO_PRE_ROLL_WORDS) {
        dma_start();
    }
}

void Audio_FeedFrame(const uint8_t *pcm, uint16_t nbytes)
{
    uint32_t        words;
    const uint16_t *src;

    if (pcm == NULL || nbytes < 2) return;

    words = nbytes >> 1;
    src   = (const uint16_t *)pcm;

    taskENTER_CRITICAL();       /* 保护 FIFO 指针与 DMA 状态 */

    if (s_paused) {
        /* 暂停时整帧丢弃，恢复后由播放位置继续 */
    } else if (s_dma_running) {
        s_draining = 0;
        /* 播放中：空间够就写，不够整帧丢弃（记在欠载里由 ISR 统计） */
        if (fifo_space() >= words) fifo_write(src, words);
    } else {
        s_draining = 0;
        audio_pre_fill(src, words);
    }

    taskEXIT_CRITICAL();
}

/* ============================================================================
 *  6. 对外控制
 * ========================================================================== */

void Audio_Pause(void)
{
    if (!s_dma_running || s_paused) return;

    WM8978_Mute(1);             /* 先软静音，避免停 DMA 的"咔"声 */

    taskENTER_CRITICAL();
    s_paused = 1;
    dma_stop();
    taskEXIT_CRITICAL();
}

void Audio_Resume(void)
{
    if (!s_dma_running || !s_paused) return;

    taskENTER_CRITICAL();
    dma_clear_flags();
    DMA_Cmd(AUDIO_DMA_STREAM, ENABLE);
    s_paused = 0;
    taskEXIT_CRITICAL();

    WM8978_Mute(s_user_muted ? 1 : 0);
}

void Audio_Stop(void)
{
    WM8978_Mute(1);

    if (!s_dma_running) return;

    taskENTER_CRITICAL();
    dma_stop();
    pipeline_reset();
    taskEXIT_CRITICAL();
}

void Audio_BeginDrain(void)
{
    taskENTER_CRITICAL();
    if (!s_dma_running || s_paused || !s_has_audio) {
        s_draining    = 1;
        s_drain_halfs = 0;
    } else {
        s_draining    = 1;
        s_drain_halfs = 2;
    }
    taskEXIT_CRITICAL();
}

uint8_t Audio_IsDrained(void)
{
    uint8_t done;

    taskENTER_CRITICAL();
    done = (uint8_t)(!s_dma_running || s_paused || !s_has_audio ||
                     (s_draining && fifo_level() == 0 && s_drain_halfs == 0));
    taskEXIT_CRITICAL();
    return done;
}

uint8_t Audio_Switch(const AudioStream *stream)
{
    if (stream == NULL) return 1;

    /* I2S 采样率是编译期定死的，头里的采样率不一致会变成慢放/快放。
     * 这里只提醒，不重配 —— 重配会连带改 PLLI2S，改动面太大。 */
    if (stream->has_audio && stream->rate != 0 && stream->rate != AUDIO_SAMPLE_RATE) {
        printf("[audio] warn: %lu Hz in header, I2S runs at %u Hz\r\n",
               (unsigned long)stream->rate, (unsigned)AUDIO_SAMPLE_RATE);
    }

    taskENTER_CRITICAL();
    if (s_dma_running && !s_paused) {
        dma_stop();
    }
    s_has_audio = stream->has_audio;
    pipeline_reset();
    taskEXIT_CRITICAL();

    /* 大缓冲区放到临界区外面清，缩短关中断时间 */
    memset(s_dma_buf, 0, sizeof(s_dma_buf));
    memset(s_fifo,    0, sizeof(s_fifo));

    WM8978_Mute((!s_has_audio || s_user_muted) ? 1 : 0);
    return 0;
}

void Audio_SetVolume(uint8_t volume)
{
    if (volume > 63u) volume = 63u;
    s_volume = volume;
    /* 两路输出都要调：板上实际出声的是喇叭口 LOUT2/ROUT2（R54/R55），
     * 只写耳机口 R52/R53 时默认 0dB 不变，听起来就是"调音量没用" */
    WM8978_SetHeadphoneVolume(volume, volume);
    WM8978_SetSpeakerVolume(volume);
    if (volume > 0 && s_user_muted) {
        s_user_muted = 0;
        if (s_has_audio && s_dma_running && !s_paused) {
            WM8978_Mute(0);
        }
    }
}

uint8_t Audio_GetVolume(void)
{
    return s_volume;
}

void Audio_SetMuted(uint8_t muted)
{
    s_user_muted = muted ? 1u : 0u;
    if (s_user_muted) {
        WM8978_Mute(1);
    } else if (s_has_audio && s_dma_running && !s_paused) {
        WM8978_Mute(0);
    }
}

uint8_t Audio_IsMuted(void)
{
    return s_user_muted;
}

uint8_t Audio_IsPlaying(void)
{
    return (uint8_t)(s_dma_running && !s_paused);
}

uint32_t Audio_Underruns(void)
{
    return s_underruns;
}
