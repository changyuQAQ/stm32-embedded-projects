/**
 * @file    mb_foc_bridge.c
 * @brief   Modbus 从机 <-> FOC 主循环 的桥接实现
 */

#include "mb_foc_bridge.h"
#include "mb_app.h"
#include "mb.h"
#include "mbport.h"
#include "foc_axis.h"
#include "foc_system.h"
#include "hw_uart.h"

static uint8_t s_started = 0;

/* 每圈调 eMBPoll 的次数, 用来在 'Q' 里核对"主循环真的在喂它"。
 * ★ 这个数应该和 g_loop_hz 同量级。明显小 = 有东西在阻塞主循环 */
static uint32_t s_poll_calls = 0;

uint8_t mb_foc_start(void)
{
    eMBErrorCode eStatus;

    mb_app_init();          /* 应用层先就绪(寄存器表 + 命令槽 + 时基基准) */

    /* ★ 8N1 而不是 Modbus 标准推荐的 8E1: F103 网关与 PC 模拟器都按 8N1 配,
     *   两侧必须一致。要改 8E1 只需同时改 MB_PARITY 与网关侧, 别的代码不用动
     *   (portserial.c 已支持三种校验)。 */
    eStatus = eMBInit(MB_RTU, MB_SLAVE_ADDRESS, 0, MB_BAUDRATE, MB_PARITY, 1);
    if (eStatus != MB_ENOERR)
    {
        hw_uart_printf("[MB] eMBInit FAILED code=%d\r\n", (int)eStatus);
        return (uint8_t)eStatus;
    }

    /* eMBInit 只配好硬件, 接收还是关的, 必须再 eMBEnable 才会应答 */
    eStatus = eMBEnable();
    if (eStatus != MB_ENOERR)
    {
        hw_uart_printf("[MB] eMBEnable FAILED code=%d\r\n", (int)eStatus);
        return (uint8_t)eStatus;
    }

    s_started    = 1;
    s_poll_calls = 0;

    hw_uart_printf("[MB] RTU slave up: addr=%u %u 8N1 | USART2 PA2/PA3 DE=PG8\r\n",
                   (unsigned)MB_SLAVE_ADDRESS, (unsigned)MB_BAUDRATE);
    hw_uart_printf("[MB] holding 0x0000-0x%04X, input 0x1000-0x%04X\r\n",
                   (unsigned)(MB_HOLDING_BASE + MB_HOLDING_COUNT - 1u),
                   (unsigned)(MB_INPUT_BASE   + MB_INPUT_COUNT   - 1u));
    hw_uart_printf("[MB] pattern=0x%04X (anchor) | write 0x0016/0x001E to commit\r\n",
                   (unsigned)MB_PATTERN_VALUE);

    return 0;
}

/* 主循环每圈一次。★ 就三件事, 都很短:
 *     eMBPoll()      推进协议栈状态机(非阻塞, 收到完整帧才执行)
 *     mb_app_poll()  刷遥测影子 + 执行 commit 过的命令
 *     统计
 * ★ 这里【不要】加任何日志打印: 本函数每秒跑 ~100k 次, 一次 printf 就是几十
 *   微秒, 直接吃掉 1kHz 节拍 */
void mb_foc_service(void)
{
    if (!s_started) return;

    eMBPoll();
    mb_app_poll();

    s_poll_calls++;
}

/* 'Q' 命令: 报的是"能判据的量", 不是"信息越多越好"。三类:
 *   1) 协议层在不在跑   -> req / err / poll 次数
 *   2) 硬件时序对不对   -> TIM7 tick / 事件队列丢事件
 *   3) 电机状态对不对   -> 两轴 mode / armed / pos / vel
 * 少了 2), "偶尔不回帧"就只能猜; 少了 3), "能通但不动"也查不下去。
 * ★ 为什么是 'Q' 而不是 'M': 'M' 已经是极对数。这个入口原来在注释里一直写成
 *   'M', 于是"照注释去找 Modbus 状态"的人会敲到极对数上 —— 注释与命令表必须
 *   指的是同一个字母。 */
void mb_foc_print_status(void)
{
    int i;

    if (!s_started)
    {
        hw_uart_puts("[MB] slave NOT started\r\n");
        return;
    }

    hw_uart_printf("[MB] req=%lu err=%lu seq=%u st=%u poll=%lu\r\n",
                   (unsigned long)mb_app_req_count,
                   (unsigned long)mb_app_err_count,
                   (unsigned)mb_app_cmd_seq,
                   (unsigned)mb_app_last_status,
                   (unsigned long)s_poll_calls);

    /* ★ tick 是【累计数】而不是频率 —— TIM7 只在超时窗口内被使能, "每秒 20000 次"
     *   永远不会成立。原来那个字段在每块板上都恒为 0, 于是 'Q' 的头一行永远在喊
     *   "时基死了"。现在判据是: 打过几条 Modbus 命令之后 tick 必须 > 0 且在涨。
     *   evdrop > 0 才说明主循环曾被长时间阻塞(事件队列溢出)。 */
    hw_uart_printf("[MB] tim7 tick=%lu (must grow; 0 = timebase dead)"
                   " | evdrop=%lu | loop=%luHz\r\n",
                   (unsigned long)g_mb_tim_ticks,
                   (unsigned long)g_mb_ev_dropped,
                   (unsigned long)g_loop_hz);

    /* ★ 485 方向控制的三段计数。读法:
     *   enter 涨而 tc 不涨  -> TC 中断没进来, DE 卡在发送态(总线被霸占)
     *   enter 涨而 txe 不涨 -> TXE 中断没进来, 一个字节都没发出去
     *   enter == tc == 涨   -> 发送路径完整, 若仍没应答则是外部接线/收发器
     *   最后一个数字是 DE 电平: 稳态必须是 0(接收态) */
    hw_uart_printf("[MB] 485 tx: enter=%lu txe=%lu tc=%lu leave=%lu de=%u\r\n",
                   (unsigned long)g_mb_tx_enter,
                   (unsigned long)g_mb_tx_txe_irq,
                   (unsigned long)g_mb_tx_tc_irq,
                   (unsigned long)g_mb_tx_leave,
                   (unsigned)g_mb_de_level);

    /* ★ 接收侧: ore 非 0 = 硬件层丢过字节(中断被压), 这会让整帧错位。
     *   若 ore==0 而主站报 CRC 错, 责任在主站侧 */
    hw_uart_printf("[MB] 485 rx: byte=%lu ore=%lu fe=%lu ne=%lu\r\n",
                   (unsigned long)g_mb_rx_byte,
                   (unsigned long)g_mb_rx_ore,
                   (unsigned long)g_mb_rx_fe,
                   (unsigned long)g_mb_rx_ne);

    for (i = 0; i < (int)FOC_AXIS_NUM; i++)
    {
        hw_uart_printf("[MB] %c mode=%-4s arm=%c pos=%8.3f vel=%7.3f uq=%5.2f\r\n",
                       (i == 0) ? 'A' : 'B',
                       foc_axis_mode_name(g_axis[i].mode),
                       g_axis[i].armed ? 'Y' : 'n',
                       (double)foc_axis_position((uint8_t)i),
                       (double)foc_axis_velocity((uint8_t)i),
                       (double)g_axis[i].uq_out);
    }
}
