#ifndef __KEYS_H
#define __KEYS_H

#include "stm32f4xx.h"

/* ============================================================================
 *  三个按键 —— 暂停 / 重播 / 下一个视频
 *
 *  引脚（上拉输入，低有效）：
 *      KEY0 = PE4  → 暂停 / 继续
 *      KEY1 = PE3  → 当前视频从头再来
 *      KEY2 = PE2  → 切到下一个视频
 *
 *  ★ 引脚冲突已核对：PE2/PE3/PE4 在 F407 上也是 FSMC_A23/A19/A20，但本工程
 *    LCD 走 FSMC NE4 + A6(PF12)，数据线只占 PE7~PE15，PE2~PE4 没被占用。
 *
 *  ★ 与播放器的耦合方式：按键任务只把"事件"塞进队列，具体干什么由播放器决定。
 *    比共享一堆 volatile 标志位干净 —— 少一类竞态，也少一处跨文件 extern。
 * ========================================================================== */

#define KEY_PORT            GPIOE
#define KEY_GPIO_CLK        RCC_AHB1Periph_GPIOE

#define KEY0_PIN            GPIO_Pin_4      /* 暂停 / 继续 */
#define KEY1_PIN            GPIO_Pin_3      /* 重播        */
#define KEY2_PIN            GPIO_Pin_2      /* 下一个      */

/* 上拉输入 → 按下时读到 0 */
#define KEY0_DOWN()         (GPIO_ReadInputDataBit(KEY_PORT, KEY0_PIN) == Bit_RESET)
#define KEY1_DOWN()         (GPIO_ReadInputDataBit(KEY_PORT, KEY1_PIN) == Bit_RESET)
#define KEY2_DOWN()         (GPIO_ReadInputDataBit(KEY_PORT, KEY2_PIN) == Bit_RESET)

/* 按键事件 */
typedef enum {
    KEY_EVENT_NONE = 0,
    KEY_EVENT_PAUSE_TOGGLE,
    KEY_EVENT_REPLAY,
    KEY_EVENT_NEXT
} key_event_t;

void        Keys_Init(void);        /* 配 GPIO + 建事件队列，开调度器前调用 */
void        Keys_Task(void *arg);   /* FreeRTOS 任务入口：10 ms 扫描一次     */
key_event_t Keys_Poll(void);        /* 非阻塞取一个事件，没有就返回 NONE     */

#endif /* __KEYS_H */
