#include "keys.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* ============================================================================
 *  扫描参数
 *     每 10 ms 扫一次，连续 3 次读到同一电平才认账（≈ 30 ms 消抖）。
 * ========================================================================== */
#define KEY_SCAN_PERIOD_MS      10
#define KEY_DEBOUNCE_COUNT      3
#define KEY_COUNT               3
#define KEY_EVENT_QUEUE_LEN     4

static QueueHandle_t s_event_queue = NULL;

static uint8_t s_stable[KEY_COUNT];     /* 消抖后的状态，1 = 按下 */
static uint8_t s_counter[KEY_COUNT];    /* 连续不一致次数          */

static uint8_t key_is_down(uint8_t idx)
{
    switch (idx) {
        case 0:  return KEY0_DOWN() ? 1 : 0;
        case 1:  return KEY1_DOWN() ? 1 : 0;
        default: return KEY2_DOWN() ? 1 : 0;
    }
}

static key_event_t key_event_of(uint8_t idx)
{
    switch (idx) {
        case 0:  return KEY_EVENT_PAUSE_TOGGLE;
        case 1:  return KEY_EVENT_REPLAY;
        default: return KEY_EVENT_NEXT;
    }
}

void Keys_Init(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t i;

    RCC_AHB1PeriphClockCmd(KEY_GPIO_CLK, ENABLE);

    gpio.GPIO_Pin  = KEY0_PIN | KEY1_PIN | KEY2_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(KEY_PORT, &gpio);

    if (s_event_queue == NULL) {
        s_event_queue = xQueueCreate(KEY_EVENT_QUEUE_LEN, sizeof(key_event_t));
    }

    for (i = 0; i < KEY_COUNT; i++) {
        s_stable[i]  = key_is_down(i);
        s_counter[i] = 0;
    }
}

key_event_t Keys_Poll(void)
{
    key_event_t ev = KEY_EVENT_NONE;

    if (s_event_queue == NULL) return KEY_EVENT_NONE;

    /* 队列空就是"这轮没按键"，不需要等待 */
    if (xQueueReceive(s_event_queue, &ev, 0) != pdTRUE) {
        ev = KEY_EVENT_NONE;
    }
    return ev;
}

void Keys_Task(void *arg)
{
    uint8_t i, raw;
    (void)arg;

    Keys_Init();

    for (;;) {
        for (i = 0; i < KEY_COUNT; i++) {
            raw = key_is_down(i);

            if (raw == s_stable[i]) {
                s_counter[i] = 0;
                continue;
            }

            if (++s_counter[i] < KEY_DEBOUNCE_COUNT) continue;

            s_counter[i] = 0;
            s_stable[i]  = raw;

            /* 只上报"按下"的边沿，松开不产生事件 */
            if (raw) {
                key_event_t ev = key_event_of(i);
                (void)xQueueSend(s_event_queue, &ev, 0);   /* 队列满就丢，按键是幂等的 */
            }
        }

        vTaskDelay(pdMS_TO_TICKS(KEY_SCAN_PERIOD_MS));
    }
}
