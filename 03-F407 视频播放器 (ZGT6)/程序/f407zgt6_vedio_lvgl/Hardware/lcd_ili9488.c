#include "lcd_ili9488.h"
#include "Delay.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "stm32f4xx_fsmc.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_dma.h"

static SemaphoreHandle_t s_lcd_bus_mutex = NULL;
static volatile uint32_t s_lcd_win_gen   = 0;

/* ============================================================================
 *  1. 像素搬运用的 DMA
 *
 *  FSMC 在 F4 上没有 DMA 请求线，只能用 DMA2 的"存储器→存储器"模式软件触发；
 *  M2M 只有 DMA2 支持，且要避开 SDIO 占用的 DMA2_Stream3 → 这里用 Stream0。
 * ========================================================================== */

/* 送显方式见 lcd_ili9488.h 的 LCD_PUSH_USE_DMA */

#define LCD_DMA_STREAM      DMA2_Stream0

/* 这套 StdPeriph 的 dma 头文件里没有 PBURST 的寄存器位宏（只有
 * DMA_PeripheralBurst_xxx 的取值），这里按 RM0090 补上：
 * SxCR[22:21] = PBURST，00=单次 01=INC4 10=INC8 11=INC16 */
#ifndef DMA_SxCR_PBURST
#define DMA_SxCR_PBURST     ((uint32_t)0x00600000)
#endif
#ifndef DMA_SxCR_PBURST_0
#define DMA_SxCR_PBURST_0   ((uint32_t)0x00200000)
#endif
#define LCD_DMA_FLAGS       (DMA_FLAG_TCIF0 | DMA_FLAG_HTIF0 | DMA_FLAG_TEIF0 | \
                             DMA_FLAG_DMEIF0 | DMA_FLAG_FEIF0)

/* NDTR 是 16 位寄存器，单次最多搬 65535 个半字 */
#define LCD_DMA_MAX_NDTR    65535UL

static void lcd_dma_init(void)
{
    DMA_InitTypeDef dma;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

    /* MEM2MEM 位只能在 EN=0 时改，所以先关流再配 */
    DMA_Cmd(LCD_DMA_STREAM, DISABLE);
    while (DMA_GetCmdStatus(LCD_DMA_STREAM) != DISABLE) {}
    DMA_DeInit(LCD_DMA_STREAM);
    DMA_ClearFlag(LCD_DMA_STREAM, LCD_DMA_FLAGS);

    DMA_StructInit(&dma);
    dma.DMA_Channel            = DMA_Channel_0;         /* M2M 下无意义 */

    /* M2M 模式角色互换：PAR = 源（帧缓冲，递增），M0AR = 目标（LCD，固定） */
    dma.DMA_PeripheralBaseAddr = 0;                     /* 每次传输前填源 */
    dma.DMA_Memory0BaseAddr    = LCD_DATA_ADDR_VAL;     /* 固定目标：数据口 */
    dma.DMA_DIR                = DMA_DIR_MemoryToMemory;
    dma.DMA_BufferSize         = 1;                     /* 每次传输前重填 */
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Enable;   /* 源递增 */
    dma.DMA_MemoryInc          = DMA_MemoryInc_Disable;      /* 目标固定 */
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_High;     /* 低于 SDIO 的 VeryHigh */

    /* FIFO + 源端突发：M2M 模式下 PAR 是"源"，所以突发位配在 PeripheralBurst。
     * 不开突发时每个半字都要一次 AHB 读 + 一次 AHB 写，实测只有 8.5 MB/s；
     * INC4 让 4 个半字合并成一次 8 字节读进 FIFO，写侧仍按 FSMC 节拍一个个吐。
     * ★ 代价：源地址必须 8 字节对齐、长度必须是 4 个半字的整数倍，
     *   不满足时 Lcd_PushPixels() 会自动退回单次传输。 */
    dma.DMA_FIFOMode           = DMA_FIFOMode_Enable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_HalfFull;  /* 8 字节，正好等于 INC4 一次突发 */
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;   /* 目标：LCD 数据口，地址固定 */
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_INC4; /* 源：帧缓冲，4 半字突发 */

    DMA_Init(LCD_DMA_STREAM, &dma);
    DMA_ClearFlag(LCD_DMA_STREAM, LCD_DMA_FLAGS);
}

/* ============================================================================
 *  2. 引脚与 FSMC 时序
 * ========================================================================== */

static void lcd_gpio_fsmc_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB3PeriphClockCmd(RCC_AHB3Periph_FSMC, ENABLE);
    RCC_AHB1PeriphClockCmd(LCD_RST_CLK | LCD_BL_CLK |
                           RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD |
                           RCC_AHB1Periph_GPIOE | RCC_AHB1Periph_GPIOF |
                           RCC_AHB1Periph_GPIOG,
                           ENABLE);

    /* ---- 数据总线 D0..D15：用 2 MHz 压摆率抑制 16 位满摆幅跳变（如黑白二维码）
     *      对 PD5(NWE) 的串扰/地弹，避免误触发额外写沿导致画面右斜 ---- */
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    /* D0 PD14, D1 PD15, D2 PD0, D3 PD1, D13 PD8, D14 PD9, D15 PD10 */
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_8 |
                    GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &gpio);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource0,  GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource1,  GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource8,  GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource9,  GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource10, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource14, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource15, GPIO_AF_FSMC);

    /* D4..D12 = PE7..PE15 */
    gpio.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |
                    GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOE, &gpio);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource7,  GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource8,  GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource9,  GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource10, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource12, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource13, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource14, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource15, GPIO_AF_FSMC);

    /* ---- 控制信号：NOE PD4, NWE PD5, NE4 PG12, A6(RS) PF12 ---- */
    gpio.GPIO_Speed = GPIO_Speed_25MHz;
    gpio.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_Init(GPIOD, &gpio);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource4, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource5, GPIO_AF_FSMC);

    gpio.GPIO_Pin = GPIO_Pin_12;
    GPIO_Init(GPIOG, &gpio);
    GPIO_PinAFConfig(GPIOG, GPIO_PinSource12, GPIO_AF_FSMC);

    gpio.GPIO_Pin = GPIO_Pin_12;
    GPIO_Init(GPIOF, &gpio);
    GPIO_PinAFConfig(GPIOF, GPIO_PinSource12, GPIO_AF_FSMC);

    /* ---- 复位 / 背光：普通推挽输出 ---- */
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    gpio.GPIO_Pin = LCD_RST_PIN;
    GPIO_Init(LCD_RST_PORT, &gpio);
    GPIO_SetBits(LCD_RST_PORT, LCD_RST_PIN);        /* RST 默认高 */

    gpio.GPIO_Pin = LCD_BL_PIN;
    GPIO_Init(LCD_BL_PORT, &gpio);
    GPIO_ResetBits(LCD_BL_PORT, LCD_BL_PIN);        /* 背光默认关 */
}

static void lcd_fsmc_init(void)
{
    FSMC_NORSRAMTimingInitTypeDef read_timing;
    FSMC_NORSRAMTimingInitTypeDef write_timing;
    FSMC_NORSRAMInitTypeDef       nor;

    /* 读时序 */
    read_timing.FSMC_AddressSetupTime      = 0x02;
    read_timing.FSMC_AddressHoldTime       = 0x00;
    read_timing.FSMC_DataSetupTime         = 0x0A;
    read_timing.FSMC_BusTurnAroundDuration = 0x01;
    read_timing.FSMC_CLKDivision           = 0x00;
    read_timing.FSMC_DataLatency           = 0x00;
    read_timing.FSMC_AccessMode            = FSMC_AccessMode_A;

    /* 写时序（Mode A 实际周期 = ADDSET + DATAST + 1）：
     * 配合 D0..D15 2 MHz 缓边沿抑制串扰，ADDSET=2 / DATAST=9 → 12 HCLK ≈ 71.4 ns
     * （高于 ILI9488 66 ns 下限，且 320x480 整帧推屏 < 30 ms，稳保 25 fps / un=0）。 */
    write_timing.FSMC_AddressSetupTime      = 0x02;
    write_timing.FSMC_AddressHoldTime       = 0x00;
    write_timing.FSMC_DataSetupTime         = 0x09;
    write_timing.FSMC_BusTurnAroundDuration = 0x00;
    write_timing.FSMC_CLKDivision           = 0x00;
    write_timing.FSMC_DataLatency           = 0x00;
    write_timing.FSMC_AccessMode            = FSMC_AccessMode_A;

    nor.FSMC_Bank                  = FSMC_Bank1_NORSRAM4;
    nor.FSMC_DataAddressMux        = FSMC_DataAddressMux_Disable;
    nor.FSMC_MemoryType            = FSMC_MemoryType_SRAM;
    nor.FSMC_MemoryDataWidth       = FSMC_MemoryDataWidth_16b;
    nor.FSMC_BurstAccessMode       = FSMC_BurstAccessMode_Disable;
    nor.FSMC_WaitSignalPolarity    = FSMC_WaitSignalPolarity_Low;
    nor.FSMC_AsynchronousWait      = FSMC_AsynchronousWait_Disable;
    nor.FSMC_WrapMode              = FSMC_WrapMode_Disable;
    nor.FSMC_WaitSignalActive      = FSMC_WaitSignalActive_BeforeWaitState;
    nor.FSMC_WriteOperation        = FSMC_WriteOperation_Enable;
    nor.FSMC_WaitSignal            = FSMC_WaitSignal_Disable;
    nor.FSMC_ExtendedMode          = FSMC_ExtendedMode_Enable;   /* 读写时序分离 */
    nor.FSMC_WriteBurst            = FSMC_WriteBurst_Disable;
    nor.FSMC_ReadWriteTimingStruct = &read_timing;
    nor.FSMC_WriteTimingStruct     = &write_timing;

    FSMC_NORSRAMInit(&nor);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM4, ENABLE);
}

/* ============================================================================
 *  3. 命令 / 数据 / 窗口 / 像素搬运
 * ========================================================================== */

void Lcd_BusLock(void)
{
    if (s_lcd_bus_mutex != NULL &&
        xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
        __get_IPSR() == 0) {
        xSemaphoreTake(s_lcd_bus_mutex, portMAX_DELAY);
    }
}

void Lcd_BusUnlock(void)
{
    if (s_lcd_bus_mutex != NULL &&
        xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
        __get_IPSR() == 0) {
        xSemaphoreGive(s_lcd_bus_mutex);
    }
}

uint32_t Lcd_GetWindowGen(void)
{
    return s_lcd_win_gen;
}

void Lcd_WriteCmd(uint8_t cmd)
{
    LCD_CMD_ADDR = cmd;
}

void Lcd_WriteData(uint16_t data)
{
    LCD_DATA_ADDR = data;
}

void Lcd_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    s_lcd_win_gen++;

    Lcd_WriteCmd(0x2A);                 /* Column Address Set */
    Lcd_WriteData(x0 >> 8);
    Lcd_WriteData(x0 & 0xFF);
    Lcd_WriteData(x1 >> 8);
    Lcd_WriteData(x1 & 0xFF);

    Lcd_WriteCmd(0x2B);                 /* Page Address Set */
    Lcd_WriteData(y0 >> 8);
    Lcd_WriteData(y0 & 0xFF);
    Lcd_WriteData(y1 >> 8);
    Lcd_WriteData(y1 & 0xFF);

    Lcd_WriteCmd(0x2C);                 /* Memory Write */
    __DSB();
    Delay_us(20);                       /* 等面板吸收 0x2C，避免首像素丢失 */
}

#if LCD_PUSH_USE_DMA
/* 按需切换源端突发。必须在流关闭时改（CR 的 PBURST 位不可热改） */
static void lcd_dma_set_burst(uint8_t on)
{
    uint32_t cr = LCD_DMA_STREAM->CR;

    cr &= ~DMA_SxCR_PBURST;
    if (on) cr |= DMA_SxCR_PBURST_0;            /* INC4 = 4 个半字 */
    LCD_DMA_STREAM->CR = cr;
}
#endif

void Lcd_PushPixels(const uint16_t *pixels, uint32_t count)
{
#if !LCD_PUSH_USE_DMA
    /* CPU 直写：见 lcd_ili9488.h 里两种方式的说明 */
    while (count--) {
        LCD_DATA_ADDR = *pixels++;
    }
#else
    uint32_t src   = (uint32_t)pixels;
    /* INC4 要求源地址 8 字节对齐且长度是 4 个半字的整数倍；
     * 视频块是 30720 字节（30720/2=15360 个半字，能被 4 整除），
     * 只有文件尾的残块可能不满足，这时退回单次传输。 */
    uint8_t  burst = (uint8_t)(((count & 3u) == 0) && ((src & 7u) == 0));

    while (count > 0) {
        uint32_t chunk = (count > LCD_DMA_MAX_NDTR) ? LCD_DMA_MAX_NDTR : count;
        uint32_t guard;

        /* 1. 关流并等待真正关闭 */
        DMA_Cmd(LCD_DMA_STREAM, DISABLE);
        guard = 0x00100000UL;
        while (DMA_GetCmdStatus(LCD_DMA_STREAM) != DISABLE && guard-- > 0) {}

        /* 2. 清标志 + 配置本次传输 */
        DMA_ClearFlag(LCD_DMA_STREAM, LCD_DMA_FLAGS);
        lcd_dma_set_burst(burst);
        LCD_DMA_STREAM->PAR = src;
        DMA_SetCurrDataCounter(LCD_DMA_STREAM, (uint16_t)chunk);

        /* 3. 确保之前发出的 0x2C 写命令已经落到总线上，
         *    否则第一个像素可能被当成命令吃掉 */
        __DSB();

        /* 4. 启动并阻塞等待完成（检测 TEIF 与超时兜底，防止异常时死循环）。
         *    这里故意用忙等而不是信号量：display 的优先级低于 reader，
         *    等待期间 reader 会抢占去读卡，正好和 DMA 搬运重叠。 */
        DMA_Cmd(LCD_DMA_STREAM, ENABLE);
        guard = 0x00800000UL;
        while (DMA_GetFlagStatus(LCD_DMA_STREAM, DMA_FLAG_TCIF0) == RESET &&
               DMA_GetFlagStatus(LCD_DMA_STREAM, DMA_FLAG_TEIF0) == RESET &&
               guard-- > 0) {}

        src   += chunk * 2;             /* RGB565 = 2 字节/像素 */
        count -= chunk;
    }

    DMA_ClearFlag(LCD_DMA_STREAM, LCD_DMA_FLAGS);
#endif /* LCD_PUSH_USE_DMA */
}

void Lcd_FillRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    uint32_t n;

    if (x0 > x1 || y0 > y1) return;
    if (x1 >= LCD_WIDTH)  x1 = LCD_WIDTH  - 1;
    if (y1 >= LCD_HEIGHT) y1 = LCD_HEIGHT - 1;

    n = (uint32_t)(x1 - x0 + 1u) * (uint32_t)(y1 - y0 + 1u);
    Lcd_SetWindow(x0, y0, x1, y1);
    while (n--) {
        LCD_DATA_ADDR = color;
    }
}

void Lcd_FillScreen(uint16_t color)
{
    Lcd_FillRect(0, 0, LCD_WIDTH - 1, LCD_HEIGHT - 1, color);
}

void Lcd_Backlight(uint8_t on)
{
    if (on) GPIO_SetBits(LCD_BL_PORT, LCD_BL_PIN);
    else    GPIO_ResetBits(LCD_BL_PORT, LCD_BL_PIN);
}

/* ============================================================================
 *  4. 面板初始化序列（ILI9488 数据手册 + 屏幕模组实测值）
 * ========================================================================== */

static void lcd_panel_init(void)
{
    /* 硬件复位：低 20 ms → 高 120 ms */
    GPIO_ResetBits(LCD_RST_PORT, LCD_RST_PIN);
    Delay_ms(20);
    GPIO_SetBits(LCD_RST_PORT, LCD_RST_PIN);
    Delay_ms(120);

    Lcd_WriteCmd(0xE0);                 /* Positive Gamma Control */
    Lcd_WriteData(0x00); Lcd_WriteData(0x03); Lcd_WriteData(0x09); Lcd_WriteData(0x08);
    Lcd_WriteData(0x16); Lcd_WriteData(0x0A); Lcd_WriteData(0x3F); Lcd_WriteData(0x78);
    Lcd_WriteData(0x4C); Lcd_WriteData(0x09); Lcd_WriteData(0x0A); Lcd_WriteData(0x08);
    Lcd_WriteData(0x16); Lcd_WriteData(0x1A); Lcd_WriteData(0x0F);

    Lcd_WriteCmd(0xE1);                 /* Negative Gamma Control */
    Lcd_WriteData(0x00); Lcd_WriteData(0x16); Lcd_WriteData(0x19); Lcd_WriteData(0x03);
    Lcd_WriteData(0x0F); Lcd_WriteData(0x05); Lcd_WriteData(0x32); Lcd_WriteData(0x45);
    Lcd_WriteData(0x46); Lcd_WriteData(0x04); Lcd_WriteData(0x0E); Lcd_WriteData(0x0D);
    Lcd_WriteData(0x35); Lcd_WriteData(0x37); Lcd_WriteData(0x0F);

    Lcd_WriteCmd(0xC0);                 /* Power Control 1 */
    Lcd_WriteData(0x17); Lcd_WriteData(0x15);

    Lcd_WriteCmd(0xC1);                 /* Power Control 2 */
    Lcd_WriteData(0x41);

    Lcd_WriteCmd(0xC5);                 /* VCOM Control */
    Lcd_WriteData(0x00); Lcd_WriteData(0x12); Lcd_WriteData(0x80);

    /* Memory Access Control：0x48 = 竖屏 320x480 + BGR
     * 其它常用值：0x28 横屏 / 0x88 竖屏翻转 / 0xE8 横屏翻转 */
    Lcd_WriteCmd(0x36);
    Lcd_WriteData(0x48);

    Lcd_WriteCmd(0x3A);                 /* Interface Pixel Format */
    Lcd_WriteData(0x55);                /* 16 bit/pixel，RGB565 */

    Lcd_WriteCmd(0xB0);                 /* Interface Mode Control */
    Lcd_WriteData(0x00);

    Lcd_WriteCmd(0xB1);                 /* Frame Rate Control */
    Lcd_WriteData(0xA0);

    Lcd_WriteCmd(0xB4);                 /* Display Inversion Control */
    Lcd_WriteData(0x02);

    Lcd_WriteCmd(0xB6);                 /* Display Function Control */
    Lcd_WriteData(0x02); Lcd_WriteData(0x02); Lcd_WriteData(0x3B);

    Lcd_WriteCmd(0xB7);                 /* Entry Mode Set */
    Lcd_WriteData(0xC6);

    Lcd_WriteCmd(0xF7);                 /* Adjust Control 3 */
    Lcd_WriteData(0xA9); Lcd_WriteData(0x51); Lcd_WriteData(0x2C); Lcd_WriteData(0x82);

    Lcd_WriteCmd(0x11);                 /* Sleep Out */
    Delay_ms(120);                      /* 手册要求 >= 120 ms */

    Lcd_WriteCmd(0x29);                 /* Display ON */
    Delay_ms(50);
}

void Lcd_Init(void)
{
    if (s_lcd_bus_mutex == NULL) {
        s_lcd_bus_mutex = xSemaphoreCreateMutex();
    }

    lcd_gpio_fsmc_init();
    lcd_fsmc_init();
    lcd_dma_init();
    lcd_panel_init();

    Lcd_FillScreen(0x0000);             /* 先清成黑，避免上电花屏 */
    Lcd_Backlight(1);
}
