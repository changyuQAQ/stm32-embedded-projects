/* ============================================================================
 *  03 · F407 简约多媒体终端（基于 v2 稳定播放内核 + LVGL v8.3.11）
 *
 *  硬件：STM32F407ZGT6 + ILI9488(FSMC Bank4 2MHz 防串扰) + 自动识别触摸屏
 *        (电容 GT9xx/FT6x36/CST716 或 电阻 XPT2046) + WM8978(I2S2) + SD(SDIO)
 *  内存：100% 内部 RAM（零外部 SRAM 依赖，彻底消除 FSMC Bank3/Bank4 总线竞争）
 *        - SRAM1 (128 KB): 视频双块 + 音频 DMA + LVGL 20 行缓冲 (12.5 KB)
 *        - CCM   ( 64 KB): 音频 FIFO (16 KB) + FreeRTOS 堆 (20 KB) + LVGL 堆 (24 KB)
 *  启动：默认 0x08000000 直接烧录运行（不依赖 OTA Bootloader）
 * ========================================================================== */

#include "stm32f4xx.h"
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"

#include "sys.h"
#include "uart.h"
#include "lcd_ili9488.h"
#include "touch.h"
#include "keys.h"
#include "lv_port.h"
#include "media_library.h"
#include "player.h"
#include "ui_app.h"

#define PLAYER_VOLUME       50      /* WM8978 耳机默认音量 (0=静音..63=最大) */
#define KEYS_TASK_STACK     192u    /* 字 = 4 B */
#define KEYS_TASK_PRIO      7u      /* keys(7) > reader(6) > lvgl_ui(5) > display(4) */

extern void debug_puts(const char *s);

static void boot_fatal(const char *msg)
{
    printf("[fatal] %s\r\n", msg);
    taskDISABLE_INTERRUPTS();
    for (;;) {}
}

int main(void)
{
    uint8_t rc;

    Sys_InitInterrupts();           /* NVIC 分组 4 + SDIO / SDIO-DMA 优先级 */
    Uart_Init(115200);
    Uart_InitPrintfLock();

    printf("\r\n================================================\r\n");
    printf("[boot] F407 Minimal Media Terminal (%s %s)\r\n", __DATE__, __TIME__);
    printf("================================================\r\n");

    Keys_Init();
    Lcd_Init();                     /* v2 稳定 FSMC 时序 + 2 MHz 数据线防串扰 */

    Touch_Init();
    printf("[touch] IC = %s\r\n", Touch_ChipName());

    Lvgl_PortInit();                /* 纯内部 SRAM1 行缓冲 + CCM 24 KB 堆 */

    /* 挂 SD、扫描 *.vid、加载电阻屏校准参数（纯数据交互，touch 层不碰 FatFs） */
    if (Media_Mount() != 0) {
        printf("[init] sd mount failed (UI still starts)\r\n");
    } else {
        Media_Scan();
        if (Touch_IsResistive()) {
            touch_cal_t cal;
            if (Media_LoadTouchCal(&cal) == 0 && Touch_SetCalData(&cal) == 0) {
                printf("[touch] cal loaded from 1:/touch.cal\r\n");
            }
        }
    }

    rc = Player_Init(PLAYER_VOLUME);
    if (rc != 0) {
        printf("[boot] player init warn (rc=0x%02X), entering UI\r\n", rc);
    }

    /* 创建全部运行任务并启动调度器 */
    if (xTaskCreate(Keys_Task, "keys", KEYS_TASK_STACK, NULL, KEYS_TASK_PRIO, NULL) != pdPASS) {
        boot_fatal("create keys failed");
    }
    if (Player_StartTasks() != 0) {
        boot_fatal("create player tasks failed");
    }
    if (Ui_StartTask() != 0) {
        boot_fatal("create lvgl_ui failed");
    }

    vTaskStartScheduler();
    boot_fatal("scheduler returned");
    return 0;
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    debug_puts("\r\n*** STACK OVERFLOW *** ");
    debug_puts(task_name ? task_name : "(null)");
    debug_puts("\r\n");
    taskDISABLE_INTERRUPTS();
    for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
    debug_puts("\r\n*** FREERTOS CCM HEAP MALLOC FAILED ***\r\n");
    taskDISABLE_INTERRUPTS();
    for (;;) {}
}
