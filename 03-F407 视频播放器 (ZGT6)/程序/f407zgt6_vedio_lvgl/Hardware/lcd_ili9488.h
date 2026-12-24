#ifndef __LCD_ILI9488_H
#define __LCD_ILI9488_H

#include "stm32f4xx.h"

/* ============================================================================
 *  ILI9488 面板驱动（FSMC 8080 16 位并口 + DMA2 MEM2MEM 像素搬运）
 *
 *  这一层只管"总线和面板"：引脚/FSMC 时序、命令与数据、GRAM 窗口、
 *  初始化序列、把一段像素灌进当前窗口。所有图形与文字都在 lcd_gfx.c。
 *
 *  硬件接法：
 *      CS      = FSMC_NE4 = PG12              基地址 0x6C000000
 *      RS/DC   = FSMC_A6  = PF12              数据口偏移 1 << (6+1) = 0x80
 *      D0..D15 = PD14 PD15 PD0 PD1 PE7..PE15 PD8 PD9 PD10
 *      NOE/WE  = PD4 / PD5
 *      RST     = PG15                         BL = PB15
 * ========================================================================== */

/* ---- 复位 / 背光 -------------------------------------------------------- */
#define LCD_RST_PORT        GPIOG
#define LCD_RST_PIN         GPIO_Pin_15
#define LCD_RST_CLK         RCC_AHB1Periph_GPIOG

#define LCD_BL_PORT         GPIOB
#define LCD_BL_PIN          GPIO_Pin_15
#define LCD_BL_CLK          RCC_AHB1Periph_GPIOB

/* ---- FSMC 地址 ----------------------------------------------------------
 * Bank1 NOR/SRAM4 基地址 0x6C000000，RS 接 A6：
 * 16 位总线时外部地址线 An 对应字节偏移 1 << (n + 1)，A6 → 0x80 */
#define LCD_BASE_ADDR       ((uint32_t)0x6C000000UL)
#define LCD_DATA_OFFSET     0x80UL
#define LCD_CMD_ADDR        (*(volatile uint16_t *)(LCD_BASE_ADDR))
#define LCD_DATA_ADDR_VAL   (LCD_BASE_ADDR + LCD_DATA_OFFSET)
#define LCD_DATA_ADDR       (*(volatile uint16_t *)(LCD_DATA_ADDR_VAL))

/* ---- 屏幕分辨率 -------------------------------------------------------- */
#define LCD_WIDTH           320
#define LCD_HEIGHT          480

/* ---- 接口 -------------------------------------------------------------- */

/* 送显方式：
 *   1 = DMA2 MEM2MEM 送显 —— 搬运靠硬件，CPU 让给读卡任务去喂 SD
 *   0 = CPU 逐像素写 FSMC —— 单块更快（1.28 ms vs 2.2 ms），但整块期间
 *       CPU 全被占着，SD 读只能排队等，帧内断供更严重
 * 两种方式的实测数据见 player.c 的 [stat] 行。 */
#define LCD_PUSH_USE_DMA    1

/* 引脚 + FSMC + DMA 初始化，并跑完面板初始化序列（清屏为黑、开背光） */
void     Lcd_Init(void);

/* 多任务总线互斥锁（FreeRTOS Mutex，含优先级继承；调度器未启动前自动透传） */
void     Lcd_BusLock(void);
void     Lcd_BusUnlock(void);

/* GRAM 窗口变更版本号：每次 Lcd_SetWindow() 递增，供视频任务检测 LVGL 是否改写过窗口 */
uint32_t Lcd_GetWindowGen(void);

void     Lcd_WriteCmd(uint8_t cmd);
void     Lcd_WriteData(uint16_t data);

/* 设置 GRAM 窗口并自动发出 0x2C（写显存）命令，坐标为闭区间 */
void     Lcd_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

/* 矩形 / 整屏填充（调用方如在多任务环境下须已持锁，或直接用于纯清屏） */
void     Lcd_FillRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
void     Lcd_FillScreen(uint16_t color);

/* 把 count 个像素推进【当前已设好的窗口】，阻塞到 DMA 传完。
 * 不碰窗口设置 —— 一帧可以由任意多块拼成：帧首设一次窗口，之后每块只推数据。
 * 前提：从帧首到帧尾之间不能有任何别的 LCD 访问（Fill / SetWindow 都会毁掉它），
 *       且一帧累计像素数必须正好等于窗口的 宽 x 高。 */
void Lcd_PushPixels(const uint16_t *pixels, uint32_t count);

void Lcd_Backlight(uint8_t on);

#endif /* __LCD_ILI9488_H */
