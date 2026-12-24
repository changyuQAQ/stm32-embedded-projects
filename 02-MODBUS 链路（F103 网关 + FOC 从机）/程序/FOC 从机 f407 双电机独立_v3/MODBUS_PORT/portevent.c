#include "mb.h"
#include "mbport.h"

/* ==========================================================================
 *  事件队列 —— FreeModbus 的状态机靠它驱动
 *
 *  只有两个事件源：
 *    - 串口中断（收到字节 / 发送空）   -> EV_FRAME_RECEIVED / EV_FRAME_SENT
 *    - 定时器中断（3.5 字符静默到了）  -> EV_READY / EV_EXECUTE
 *
 *  队列深度很小（RTU 一次事务最多几个事件），但必须保证中断里 post
 *  不会和主循环 get 打架，所以进出都走临界区。
 *
 *  ★ 与从机工程一致。这里没有改动，因为它是纯逻辑、与硬件无关，
 *    而在 FOC 工程里它多了一层意义：本工程的主循环是 1kHz 控制节拍，
 *    eMBPoll() 每圈只跑一次，所以队列【绝对不能被填满】——
 *    填满会静默丢事件，表现成"偶尔不回帧"。
 *    8 深足够：一次事务最多 EV_FRAME_RECEIVED + EV_EXECUTE + EV_FRAME_SENT。
 * ========================================================================== */

#define EV_QUEUE_SIZE   8       /* 必须是 2 的幂 */
#define EV_QUEUE_MASK   (EV_QUEUE_SIZE - 1)

static volatile eMBEventType s_q[EV_QUEUE_SIZE];
static volatile USHORT       s_head = 0;
static volatile USHORT       s_tail = 0;

/* 丢事件计数：非 0 说明主循环太久没跑 eMBPoll()。'Q' 命令会报出来。 */
volatile uint32_t g_mb_ev_dropped = 0;

BOOL xMBPortEventInit(void)
{
    s_head = 0;
    s_tail = 0;
    g_mb_ev_dropped = 0;
    return TRUE;
}

BOOL xMBPortEventPost(eMBEventType eEvent)
{
    USHORT next;
    uint32_t primask = mb_enter_critical();

    next = (USHORT)((s_head + 1) & EV_QUEUE_MASK);
    if (next == s_tail)
    {
        /* 队列满：丢掉这个事件。
         * ★ 不要以为"正常不会发生" —— 主循环里若有任何一处阻塞
         *   （例如 FOC 的对齐、调试录波吐出），这里就会丢。所以计数。 */
        g_mb_ev_dropped++;
        mb_exit_critical(primask);
        return FALSE;
    }

    s_q[s_head] = eEvent;
    s_head = next;

    mb_exit_critical(primask);
    return TRUE;
}

BOOL xMBPortEventGet(eMBEventType *eEvent)
{
    BOOL got = FALSE;
    uint32_t primask = mb_enter_critical();

    if (s_head != s_tail)
    {
        *eEvent = s_q[s_tail];
        s_tail = (USHORT)((s_tail + 1) & EV_QUEUE_MASK);
        got = TRUE;
    }

    mb_exit_critical(primask);
    return got;
}
