/* ============================================================================
 *  03 · F407 视频播放器 —— 主程序
 *
 *  main() 只做三件事：拉起系统外设 → 初始化播放器 → 启动调度器。
 *  播放本身的逻辑（状态机、块队列、任务）都在 App/player.c。
 *
 *  硬件：STM32F407ZGT6 + ILI9488(FSMC) + WM8978(I2S) + SD 卡(SDIO)
 *  系统：FreeRTOS，三个任务 —— keys / reader / display
 * ========================================================================== */

#include "stm32f4xx.h"
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"

#include "sys.h"
#include "uart.h"
#include "lcd_ili9488.h"
#include "lcd_gfx.h"
#include "keys.h"
#include "player.h"

#define PLAYER_VOLUME   50          /* 耳机音量 0~63：0=静音，63=最大（+6 dB） */

/* 实现在 User/stm32f4xx_it.c —— 直接写 USART1 寄存器，
 * 崩溃时不能用 printf（它要拿互斥量、依赖任务上下文） */
extern void debug_puts(const char *s);

int main(void)
{
    uint8_t rc;

    Sys_InitInterrupts();           /* 中断分组 + SDIO / SDIO-DMA 优先级 */
    Uart_Init(115200);
    Uart_InitPrintfLock();          /* 多任务 printf 串行化 */

    printf("\r\n[boot] .vid player, build %s %s\r\n", __DATE__, __TIME__);

    Keys_Init();                    /* 按键 GPIO + 事件队列 */
    Lcd_Init();                     /* FSMC + 面板初始化，结束后背光已开 */

    rc = Player_Init(PLAYER_VOLUME);/* SD 挂载 + 音频流水线 */
    if (rc != 0) {
        printf("[boot] player init failed (rc=%u), starting anyway\r\n", rc);
    }

    Player_Run();                   /* 建任务并启动调度器，正常不回 */
    return 0;
}

/* FreeRTOS 栈溢出钩子：只报任务名，别用 printf */
void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;

    debug_puts("\r\n*** STACK OVERFLOW *** ");
    debug_puts(task_name ? task_name : "(null)");
    debug_puts("\r\n");

    taskDISABLE_INTERRUPTS();
    for (;;) {}
}
