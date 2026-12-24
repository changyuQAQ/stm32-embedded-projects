#include "mb_master.h"
#include "rs485.h"

/* ==========================================================================
 * Modbus RTU 主站状态机
 *
 * 状态流转：
 *   IDLE --(队列有事务)--> WAIT_GAP（帧间静默，避免和上一次应答粘连）
 *        --> SENDING（把请求整帧丢给 RS485_Send，短帧阻塞可接受）
 *        --> RX（等应答字节，带超时）
 *        --> 判定 CRC/异常/成功 --> 回调 --> IDLE
 *
 * 超时判定用 sys_tick_ms，不用死等循环。
 *
 * ★ 一个坑：请求帧和接收缓冲不能共用同一块内存。
 *   第一版就是共用 s_rx，写多寄存器时"发的还没发完，收的已经把请求盖掉"。
 *   现在请求帧走独立的 s_tx，接收走 s_rx。
 * ==========================================================================*/

/* ---------------------------- 内部状态 ---------------------------- */
typedef enum {
    MB_ST_IDLE = 0,
    MB_ST_WAIT_GAP,
    MB_ST_RX
} mb_state_t;

mb_stats_t mb_stats;

static mb_state_t s_state = MB_ST_IDLE;
static u8         s_slave = MB_SLAVE_ADDR_DEFAULT;

/* 事务队列（环形） */
static mb_txn_t s_q[MB_TXN_QUEUE_SIZE];
static u8       s_q_head = 0;
static u8       s_q_tail = 0;

/* 当前事务（从队列里拷出来，避免回调时队列已被改） */
static mb_txn_t s_cur;
static u8       s_have_cur = 0;
static u32      s_t0 = 0;               /* 事务起点时间戳 */

/* 发送缓冲（独立于接收缓冲！） */
static u8       s_tx[MB_PDU_MAX];

/* 接收组帧缓冲 */
static u8       s_rx[MB_PDU_MAX];
static u16      s_rx_len = 0;

#if MB_RX_ECHO_CANCEL
/* 自动流向 485 模块的回显丢弃：s_tx[0..s_tx_len-1] 是刚发出去的请求，
 * s_echo_left 是还剩多少个回显字节没丢（从 s_tx 尾部往前比对）。 */
static u16      s_tx_len = 0;
static u16      s_echo_left = 0;
#endif

static mb_done_cb_t s_done_cb = 0;

#define MB_Q_EMPTY()   (s_q_head == s_q_tail)
#define MB_Q_NEXT(p)   ((u8)(((p) + 1) % MB_TXN_QUEUE_SIZE))

/* ============================ CRC16/MODBUS ============================
 * 多项式 0xA001（0x8005 反射），初值 0xFFFF。
 * PC 侧 pc_485_slave.py 用的是完全一样的算法。
 * ====================================================================*/
u16 mb_crc16(const u8 *buf, u16 len)
{
    u16 crc = 0xFFFF;
    u16 i;
    u8  j;

    for (i = 0; i < len; i++)
    {
        crc ^= buf[i];
        for (j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
                crc = (u16)((crc >> 1) ^ 0xA001);
            else
                crc >>= 1;
        }
    }
    return crc;
}

void mb_set_done_callback(mb_done_cb_t cb)
{
    s_done_cb = cb;
}

void mb_master_init(u32 bound, u8 slave)
{
    s_state    = MB_ST_IDLE;
    s_slave    = slave;
    s_q_head   = 0;
    s_q_tail   = 0;
    s_have_cur = 0;
    s_rx_len   = 0;
#if MB_RX_ECHO_CANCEL
    s_tx_len    = 0;
    s_echo_left = 0;
#endif

    RS485_Init(bound);
    RS485_FlushRx();
}

mb_result_t mb_submit(const mb_txn_t *txn)
{
    u8 next;

    if (txn == 0) return MB_RES_NO_QUEUE;

    next = MB_Q_NEXT(s_q_head);
    if (next == s_q_tail) return MB_RES_NO_QUEUE;

    s_q[s_q_head] = *txn;
    s_q_head = next;
    return MB_RES_PENDING;
}

/*
 * 从 s_rx 里判断一帧是否完整。
 * 返回：1=完整, 0=还需要字节, -1=明显是坏帧（长度不合理）
 *
 * Modbus RTU 没有长度字段，只能按功能码推：
 *   03/04 应答: [addr][fc][count][data 2*count][crc 2]  -> 5 + 2*count
 *   06/10 应答: [addr][fc][reg hi][reg lo][val hi][val lo][crc 2] = 8
 *   异常应答  : [addr][fc|0x80][code][crc 2] = 5
 */
static int mb_frame_complete(void)
{
    u8  fc;
    u16 need;

    if (s_rx_len < 2) return 0;

    fc = s_rx[1];

    if (fc & 0x80u)                     /* 异常应答：固定 5 字节 */
    {
        need = 5;
    }
    else if (fc == MB_FC_READ_HOLDING || fc == MB_FC_READ_INPUT)
    {
        if (s_rx_len < 3) return 0;
        if (s_rx[2] > 250) return -1;
        need = (u16)(3 + s_rx[2] + 2);  /* addr+fc+count+data+crc */
    }
    else if (fc == MB_FC_WRITE_SINGLE || fc == MB_FC_WRITE_MULTIPLE)
    {
        need = 8;
    }
    else
    {
        need = 5;                       /* 不认识的功能码，按最短异常帧判 */
    }

    if (s_rx_len >= need) return 1;
    return 0;
}

/* 结束当前事务：回调 + 复位状态 */
static void mb_finish(mb_result_t res)
{
    if (s_done_cb)
    {
        const u8 *payload = 0;
        u16       plen    = 0;

        if (res == MB_RES_OK && s_rx_len >= 5)
        {
            u8 fc = s_rx[1];

            if (fc & 0x80u)
            {
                payload = &s_rx[2];     /* 异常码本身 */
                plen    = 1;
            }
            else if (fc == MB_FC_READ_HOLDING || fc == MB_FC_READ_INPUT)
            {
                u8 bc = s_rx[2];
                if ((u16)(3 + bc) <= s_rx_len)
                {
                    payload = &s_rx[3];
                    plen    = bc;
                }
            }
            else
            {
                payload = &s_rx[2];     /* 回显的 6 字节 */
                plen    = 6;
            }
        }
        else if (res == MB_RES_EXCEPTION && s_rx_len >= 3)
        {
            payload = &s_rx[2];
            plen    = 1;
        }

        mb_stats.last_rx_len = s_rx_len;
        s_done_cb(&s_cur, res, payload, plen);
    }

    /* 统计 */
    switch (res)
    {
    case MB_RES_OK:        mb_stats.txn_ok++;          mb_stats.last_ok_ms  = sys_tick_ms; break;
    case MB_RES_TIMEOUT:   mb_stats.txn_timeout++;     mb_stats.last_err_ms = sys_tick_ms; break;
    case MB_RES_CRC:       mb_stats.txn_crc++;         mb_stats.last_err_ms = sys_tick_ms; break;
    case MB_RES_EXCEPTION: mb_stats.txn_exception++;   mb_stats.last_err_ms = sys_tick_ms; break;
    default:               mb_stats.txn_badframe++;    mb_stats.last_err_ms = sys_tick_ms; break;
    }

    s_have_cur = 0;
    s_state    = MB_ST_IDLE;
    s_rx_len   = 0;
#if MB_RX_ECHO_CANCEL
    s_echo_left = 0;
#endif
    RS485_SetRxMode();
}

/* 组请求帧到 s_tx */
static u16 mb_build_request(const mb_txn_t *t)
{
    u16 n = 0;
    u16 crc;
    u8  slave = t->slave ? t->slave : s_slave;

    s_tx[n++] = slave;
    s_tx[n++] = t->fc;

    switch (t->fc)
    {
    case MB_FC_READ_HOLDING:
    case MB_FC_READ_INPUT:
        s_tx[n++] = (u8)(t->reg >> 8);
        s_tx[n++] = (u8)(t->reg & 0xFF);
        s_tx[n++] = (u8)(t->cnt >> 8);
        s_tx[n++] = (u8)(t->cnt & 0xFF);
        break;

    case MB_FC_WRITE_SINGLE:
        s_tx[n++] = (u8)(t->reg >> 8);
        s_tx[n++] = (u8)(t->reg & 0xFF);
        s_tx[n++] = (u8)(t->value >> 8);
        s_tx[n++] = (u8)(t->value & 0xFF);
        break;

    case MB_FC_WRITE_MULTIPLE:
    {
        u8 i;
        if (t->dlen == 0 || (t->dlen & 1u) || t->dlen > MB_WRITE_MAX_BYTES)
            return 0;
        s_tx[n++] = (u8)(t->reg >> 8);
        s_tx[n++] = (u8)(t->reg & 0xFF);
        s_tx[n++] = (u8)(t->cnt >> 8);
        s_tx[n++] = (u8)(t->cnt & 0xFF);
        s_tx[n++] = t->dlen;                    /* 字节数 */
        for (i = 0; i < t->dlen; i++) s_tx[n++] = t->data[i];
        break;
    }

    default:
        return 0;
    }

    crc = mb_crc16(s_tx, n);
    s_tx[n++] = (u8)(crc & 0xFF);
    s_tx[n++] = (u8)(crc >> 8);
    return n;
}

/*
 * 主循环每圈调用一次。绝不阻塞等待。
 */
void mb_poll(void)
{
    u16 avail;
    u16 req_len;

    mb_stats.poll_calls++;

    switch (s_state)
    {
    /* ---------------------------------------------------------------- */
    case MB_ST_IDLE:
        if (MB_Q_EMPTY()) return;

        s_cur      = s_q[s_q_tail];
        s_q_tail   = MB_Q_NEXT(s_q_tail);
        s_have_cur = 1;
        s_rx_len   = 0;
        s_t0       = sys_tick_ms;

        mb_stats.txn_started++;
        s_state = MB_ST_WAIT_GAP;       /* 先让总线静默 2ms */
        break;

    /* ---------------------------------------------------------------- */
    case MB_ST_WAIT_GAP:
        if ((sys_tick_ms - s_t0) < MB_GAP_MS) return;

        /* 静默够了，清掉残渣，发请求 */
        RS485_FlushRx();

        req_len = mb_build_request(&s_cur);
        if (req_len == 0)
        {
            mb_finish(MB_RES_BADFRAME);
            return;
        }

        if (RS485_Send(s_tx, req_len) != 0)
        {
            mb_finish(MB_RES_BADFRAME);
            return;
        }

        mb_stats.tx_bytes += req_len;
        s_rx_len       = 0;
#if MB_RX_ECHO_CANCEL
        s_tx_len       = req_len;
        s_echo_left    = req_len;
#endif
        s_t0           = sys_tick_ms;
        s_state        = MB_ST_RX;
        break;

    /* ---------------------------------------------------------------- */
    case MB_ST_RX:
        /* 收字节 */
        avail = RS485_Available();
        while (avail > 0 && s_rx_len < MB_PDU_MAX)
        {
            u8 b = RS485_GetByte();
            avail--;

#if MB_RX_ECHO_CANCEL
            /* 自动流向模块把请求帧原样回显进 RX：先逐字节比对丢弃。
             * 以前这里会把 8 字节回显当成合法应答（CRC 自洽、字节数 0），
             * 表现就是 [MB] ok 在涨、bg_ok=0、CACHE 永远无效。 */
            if (s_echo_left > 0)
            {
                if (b == s_tx[s_tx_len - s_echo_left])
                {
                    s_echo_left--;
                    continue;
                }
                s_echo_left = 0;    /* 对不上：不是回显字节，按正常应答收 */
            }
#endif

            s_rx[s_rx_len++] = b;
        }

        /* 判断帧完整性 */
        {
            int c = mb_frame_complete();

            if (c == 1)
            {
                u16 crc_rx, crc_calc;
                u8  want_slave = s_cur.slave ? s_cur.slave : s_slave;

                crc_rx   = (u16)(s_rx[s_rx_len - 2] | ((u16)s_rx[s_rx_len - 1] << 8));
                crc_calc = mb_crc16(s_rx, (u16)(s_rx_len - 2));

                /* 地址不对 -> 总线上有别的从机抢答 */
                if (s_rx[0] != want_slave)
                {
                    mb_finish(MB_RES_BADFRAME);
                    return;
                }
                /* 功能码对不上（异常码要抹掉 bit7 再比） */
                if ((s_rx[1] & 0x7Fu) != (s_cur.fc & 0x7Fu))
                {
                    mb_finish(MB_RES_BADFRAME);
                    return;
                }
                if (crc_rx != crc_calc)
                {
                    mb_finish(MB_RES_CRC);
                    return;
                }

                if (s_rx[1] & 0x80u)
                    mb_finish(MB_RES_EXCEPTION);
                else
                    mb_finish(MB_RES_OK);
                return;
            }
            else if (c == -1)
            {
                mb_finish(MB_RES_BADFRAME);
                return;
            }
        }

        /* 超时：既没凑够一帧，也超过时限 */
        if ((sys_tick_ms - s_t0) > MB_TIMEOUT_MS)
        {
            mb_finish(s_rx_len ? MB_RES_BADFRAME : MB_RES_TIMEOUT);
            return;
        }
        break;

    default:
        s_state = MB_ST_IDLE;
        break;
    }
}

u8 mb_is_idle(void)
{
    return (u8)(s_state == MB_ST_IDLE && !s_have_cur);
}
