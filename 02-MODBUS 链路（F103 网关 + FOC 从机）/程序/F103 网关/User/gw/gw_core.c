#include "gw_core.h"
#include "gw_internal.h"
#include "gw_proto.h"
#include "can.h"
#include "iso_tp.h"
#include "mb_master.h"
#include <string.h>

/* ==========================================================================
 * 网关核心实现（生产数据面）
 *   负责：CAN/ISO-TP 请求解析 -> 485/Modbus 事务提交 -> 4 槽应答队列 ->
 *         后台镜像轮询 + 0x180 状态帧周期上报。
 *   自检、CAN 环回测试与串口统计打印见 gw_diag.c。
 * ==========================================================================*/

gw_cache_t gw_cache;
gw_stats_t gw_stats;

static u8  s_slave          = MB_SLAVE_ADDR_DEFAULT;
static u32 s_last_status_ms = 0;
static u32 s_last_print_ms  = 0;
static u32 s_boot_ms        = 0;

/* 后台轮询节拍 */
static u32 s_last_bg_ms = 0;

/* ========================= 应答数据与 4 槽环形发送队列 =========================
 * s_data_buf      : 仅装 485 回来的原始字节（gw_mb_done 内暂存并转交）
 * s_rsp_q[4]      : 4 槽响应队列，消除连续事务并发时单槽覆盖导致的 can_tx_evict
 * s_tx_active_buf : 正在由 ISO-TP 多帧发送的独立快照，队列写入绝不会污染在途连续帧
 * ============================================================================ */
#define GW_RSP_QUEUE_SIZE   4u

typedef struct {
    u16 len;
    u8  buf[GW_RSP_HDR_LEN + MB_PDU_MAX];
} gw_rsp_slot_t;

static u8            s_data_buf[MB_PDU_MAX];
static gw_rsp_slot_t s_rsp_q[GW_RSP_QUEUE_SIZE];
static u8            s_rsp_q_head = 0u;
static u8            s_rsp_q_tail = 0u;
static u8            s_tx_active_buf[GW_RSP_HDR_LEN + MB_PDU_MAX];

/* ISO-TP 通道：收 0x181 请求，发 0x182 应答。
 * 0x180 状态帧是裸帧，不经过它，所以不会互相干扰。 */
static isotp_ctx_t s_isotp;

/* 请求缓冲：必须能装下最长的请求 —— WRITE_BLOCK 是 7 字节头 + 最多 32 字节数据。
 * ★ 原来只开了 GW_REQ_LEN(7) 字节，短请求够用，但 WRITE_BLOCK 一来
 *   isotp_get_rx_data() 的 max_len 就把它截成 7，长度校验必然判 BADLEN。 */
static u8  s_req_buf[GW_REQ_LEN + MB_WRITE_MAX_BYTES];

/* ------------------------- 后台轮询在途标记 -------------------------
 * 单独存一份正在飞的后台事务标记，防止前一轮未结束时重复提交。
 * 回调分派以 txn->origin 为准，绝不与 PC 的 seq 撞车。
 * ------------------------------------------------------------------*/
static u8  s_bg_inflight = 0;

isotp_ctx_t *gw_isotp_ctx(void)
{
    return &s_isotp;
}

/* ============================ 应答投递 ============================
 * 应用层把 [seq][status][cmd][len][data...] 拼成一整包放进 4 槽应答队列，
 * 交给 ISO-TP 决定发单帧还是首帧+连续帧。网关不再自己管分片。
 *
 * ★ 为什么必须在这里就组好整包：
 *   调用方传进来的可能是栈上的局部数组（PING / INFO 就是），也可能是 NULL。
 *   ISO-TP 多帧发送要跨很多拍，那时局部数组早出栈了 —— 直接引用会读到垃圾。
 * =================================================================*/
static void gw_post_response(u8 seq, u8 status, u8 cmd,
                             const u8 *data, u16 len)
{
    u16 n = 0;
    u8  next = (u8)((s_rsp_q_head + 1u) % GW_RSP_QUEUE_SIZE);
    gw_rsp_slot_t *slot;

    /* 4 槽队列满（最多允许 3 条排队 + 1 条正在 ISO-TP 发送）才计 evict */
    if (next == s_rsp_q_tail)
    {
        gw_stats.can_tx_evict++;
        return;
    }

    if (data && len > 0)
    {
        n = (u16)((len > MB_PDU_MAX) ? MB_PDU_MAX : len);
    }

    slot = &s_rsp_q[s_rsp_q_head];
    /* 组包：[seq][status][cmd][len][data...] */
    slot->buf[0] = seq;
    slot->buf[1] = status;
    slot->buf[2] = cmd;
    slot->buf[3] = (u8)n;
    if (n > 0u) memcpy(&slot->buf[GW_RSP_HDR_LEN], data, n);
    slot->len = (u16)(GW_RSP_HDR_LEN + n);

    s_rsp_q_head = next;
}

/*
 * 把队首整包拷到 s_tx_active_buf 后推给 ISO-TP。发送环满就等下一拍。
 * 由 gw_poll() 每拍调用一次，必须排在 CAN1_TxPoll() 之前。
 */
void gw_rsp_kick(void)
{
    gw_rsp_slot_t *slot;

    if (s_rsp_q_head == s_rsp_q_tail) return;

    /* 上一条还在 ISO-TP 手上（等流控或正在发连续帧），先让它发完 */
    if (s_isotp.tx_state != ISOTP_IDLE) return;

    slot = &s_rsp_q[s_rsp_q_tail];
    memcpy(s_tx_active_buf, slot->buf, slot->len);

    if (isotp_send(&s_isotp, s_tx_active_buf, slot->len) == ISOTP_OK)
    {
        s_rsp_q_tail = (u8)((s_rsp_q_tail + 1u) % GW_RSP_QUEUE_SIZE);
        gw_stats.can_rsp_tx++;
    }
    /* 返回 ISOTP_BUSY 表示发送环满：保留队首，下一拍再试 */
}

/* ============================ 485 完成回调 ============================ */

/*
 * 注意：这个函数在 mb_poll() 里被调用，也就是在主循环上下文。
 * 不能在里面做任何阻塞操作。
 */
static void gw_mb_done(const mb_txn_t *txn, mb_result_t res,
                       const u8 *data, u16 len)
{
    u8  rsp_seq;
    u8  rsp_status;
    u16 rsp_len;

    /* ---------------- 后台轮询的结果：按 origin 严格区分，绝不与 PC seq=0xF0 撞车 ---------------- */
    if (txn->origin == MB_ORIG_BG)
    {
        s_bg_inflight = 0;

        if (res == MB_RES_OK && data && len >= 2)
        {
            u8 i;
            u16 n = (u16)(len / 2);

            for (i = 0; i < n && i < GW_CACHE_REGS; i++)
            {
                gw_cache.val[i] = (u16)((data[i * 2] << 8) | data[i * 2 + 1]);
            }
            gw_cache.valid      = 1;
            gw_cache.last_ok_ms = sys_tick_ms;
            gw_cache.poll_ok++;
        }
        else
        {
            gw_cache.poll_err++;
        }
        return;
    }

    /* ---------------- 整理本次事务结果（PC 请求与板内自检共用编码） ---------------- */
    rsp_seq = txn->seq;
    rsp_len = 0;

    switch (res)
    {
    case MB_RES_OK:
        rsp_status = GW_ST_OK;
        if (data && len > 0)
        {
            u16 n = (len > MB_PDU_MAX) ? MB_PDU_MAX : len;
            memcpy(s_data_buf, data, n);
            rsp_len = n;
        }
        break;

    case MB_RES_TIMEOUT:
        rsp_status = GW_ST_485_TIMEOUT;
        break;

    case MB_RES_CRC:
        rsp_status = GW_ST_485_CRC;
        break;

    case MB_RES_EXCEPTION:
        rsp_status = GW_ST_MB_EXCEPTION;
        /* 异常码放在应答第一个字节，PC 能直接看到 01/02/03/04 */
        if (data && len >= 1)
        {
            s_data_buf[0] = data[0];
            rsp_len = 1;
        }
        break;

    default:
        rsp_status = GW_ST_485_ERROR;
        break;
    }

    /* ---------------- 自检事务：按 origin 严格区分，交由 gw_diag.c 判据校验 ---------------- */
    if (txn->origin == MB_ORIG_SELFTEST)
    {
        gw_selftest_on_done(rsp_status, s_data_buf, rsp_len);
        return;
    }

    /* 命令字直接取随事务绑定的 txn->gw_cmd，并发排队绝不互相覆盖 */
    gw_post_response(rsp_seq, rsp_status, txn->gw_cmd, s_data_buf, rsp_len);
}

/* ============================ 请求解析 ============================ */

/*
 * 处理一条来自 0x181（或板内自检）的请求。
 * 时间敏感的东西（PING / INFO）就地应答，不占 485 总线。
 */
void gw_handle_request_ex(const u8 *d, u8 len, u8 origin)
{
    gw_req_t req;
    mb_txn_t t;
    mb_result_t r;

    if (len < GW_REQ_LEN)
    {
        gw_stats.can_bad_frame++;
        return;
    }

    if (origin == MB_ORIG_PC)
    {
        gw_stats.can_req_rx++;
    }

    /* [0]seq [1]cmd [2][3]reg(小端) [4][5]arg(小端) [6]slave */
    req.seq   = d[0];
    req.cmd   = d[1];
    req.reg   = (u16)(d[2] | (d[3] << 8));
    req.arg   = (u16)(d[4] | (d[5] << 8));
    req.slave = d[6];

    memset(&t, 0, sizeof(t));
    t.slave  = (req.slave != 0u) ? req.slave : s_slave;
    t.seq    = req.seq;
    t.gw_cmd = req.cmd;
    t.origin = origin;

    switch (req.cmd)
    {
    /* ---------------- PING：完全不动 485，纯 CAN 通道自检 ---------------- */
    case GW_CMD_PING:
        gw_post_response(req.seq, GW_ST_OK, GW_CMD_PING, 0, 0);
        return;

    /* ---------------- INFO：网关自身的版本和计数 ---------------- */
    case GW_CMD_INFO:
        {
            u8 info[8];
            u8 i = 0;

            /* u16 大端，和寄存器值保持同一种字节序，PC 侧好解析 */
            info[i++] = (u8)((1u)   >> 8); info[i++] = (u8)(1u);        /* 固件主版本 */
            info[i++] = (u8)((1u)   >> 8); info[i++] = (u8)(1u);        /* 次版本 v1.1 */
            info[i++] = (u8)((u16)(mb_stats.txn_ok) >> 8);
            info[i++] = (u8)((u16)(mb_stats.txn_ok));
            info[i++] = (u8)((u16)(mb_stats.txn_timeout) >> 8);
            info[i++] = (u8)((u16)(mb_stats.txn_timeout));

            gw_post_response(req.seq, GW_ST_OK, GW_CMD_INFO, info, i);
        }
        return;

    /* ---------------- 读保持寄存器 03 ---------------- */
    case GW_CMD_READ:
        if (req.arg == 0 || req.arg > 125)
        {
            gw_post_response(req.seq, GW_ST_BADLEN, GW_CMD_READ, 0, 0);
            return;
        }
        t.fc  = MB_FC_READ_HOLDING;
        t.reg = req.reg;
        t.cnt = req.arg;
        break;

    /* ---------------- 读输入寄存器 04 ---------------- */
    case GW_CMD_READ_INPUT:
        if (req.arg == 0 || req.arg > 125)
        {
            gw_post_response(req.seq, GW_ST_BADLEN, GW_CMD_READ_INPUT, 0, 0);
            return;
        }
        t.fc  = MB_FC_READ_INPUT;
        t.reg = req.reg;
        t.cnt = req.arg;
        break;

    /* ---------------- 写单个寄存器 06 ---------------- */
    case GW_CMD_WRITE_ONE:
        t.fc    = MB_FC_WRITE_SINGLE;
        t.reg   = req.reg;
        t.cnt   = 1;
        t.value = req.arg;
        /* 从机地址已由 [6] 给出（0 = 用默认），不用再覆盖 */
        break;

    /* ---------------- 写多个寄存器 16，值全 0 ----------------
     * 7 字节装不下"起始地址 + 数量 + N 个数据"，所以短命令只做"清零"，
     * 覆盖 A 轴停止、命令区清空这类场景。
     * 要写任意数据请用 GW_CMD_WRITE_BLOCK —— 那个请求可以变长。
     */
    case GW_CMD_WRITE_MULTI:
        if (req.arg == 0 || req.arg > MB_WRITE_MAX_REGS)
        {
            gw_post_response(req.seq, GW_ST_BADLEN, GW_CMD_WRITE_MULTI, 0, 0);
            return;
        }
        t.fc   = MB_FC_WRITE_MULTIPLE;
        t.reg  = req.reg;
        t.cnt  = req.arg;
        t.dlen = (u8)(req.arg * 2);
        memset(t.data, 0, t.dlen);
        break;

    /* ---------------- 写多个寄存器，带真实数据（变长请求） ----------------
     * 请求格式：[0..6] 与短请求相同，[7 起] 跟 cnt 个大端 16 位值。
     * 总长必须严格等于 GW_REQ_LEN + cnt*2 —— 多一字节少一字节都拒，
     * 因为长度对不上通常是 ISO-TP 那边收错了帧，不能猜。
     *
     * 这一条是引入 ISO-TP 的主要理由：改造前 CAN 单帧只能装 8 字节，
     * 写不了 A 轴命令块（mode/速度/位置/commit 各不相同的 7 个寄存器）。
     */
    case GW_CMD_WRITE_BLOCK:
        if (req.arg == 0 || req.arg > MB_WRITE_MAX_REGS)
        {
            gw_post_response(req.seq, GW_ST_BADLEN, GW_CMD_WRITE_BLOCK, 0, 0);
            return;
        }
        if ((u16)len != (u16)(GW_REQ_LEN + req.arg * 2u))
        {
            gw_post_response(req.seq, GW_ST_BADLEN, GW_CMD_WRITE_BLOCK, 0, 0);
            return;
        }
        t.fc   = MB_FC_WRITE_MULTIPLE;
        t.reg  = req.reg;
        t.cnt  = req.arg;
        t.dlen = (u8)(req.arg * 2);
        memcpy(t.data, &d[GW_REQ_LEN], t.dlen);     /* 大端，原样上线 */
        break;

    default:
        gw_stats.can_unknown_cmd++;
        gw_post_response(req.seq, GW_ST_BADCMD, req.cmd, 0, 0);
        return;
    }

    /* 走到这里说明要真正占用 485 总线 */
    r = mb_submit(&t);
    if (r != MB_RES_PENDING)
    {
        if (origin == MB_ORIG_PC)
        {
            gw_stats.can_busy_drop++;
            gw_post_response(req.seq, GW_ST_BUSY, req.cmd, 0, 0);
        }
        else if (origin == MB_ORIG_SELFTEST)
        {
            gw_selftest_stage = 2;
            gw_stats.loop_fail++;
        }
    }
}

/* ============================ 后台轮询 ============================ */

/*
 * 每 500ms 读一次保持寄存器 0..GW_CACHE_REGS-1 做镜像。
 * 只在总线空闲时提交，否则跳过 —— 绝不和 PC 请求抢。
 */
static void gw_background_poll(void)
{
    mb_txn_t t;

    if (!mb_is_idle()) return;              /* 总线忙，跳过这一轮 */
    if (s_bg_inflight) return;

    memset(&t, 0, sizeof(t));
    t.slave  = s_slave;
    t.fc     = MB_FC_READ_HOLDING;
    t.reg    = 0;
    t.cnt    = GW_CACHE_REGS;
    t.seq    = 0xF0;
    t.gw_cmd = GW_CMD_READ;
    t.origin = MB_ORIG_BG;

    if (mb_submit(&t) == MB_RES_PENDING)
    {
        s_bg_inflight = 1;
    }
}

/* ============================ 状态帧 ============================ */

static void gw_send_status(void)
{
    u8 st[8];
    u8 flags = 0;
    u8 lec, tec, rec, boff;
    u8 err_rate;

    CAN1_GetBusStatus(&lec, &tec, &rec, &boff);

    if (gw_cache.valid)         flags |= GW_FLAG_CACHE_VALID;
    if (mb_stats.last_ok_ms &&
        (mb_stats.last_ok_ms >= mb_stats.last_err_ms)) flags |= GW_FLAG_485_OK;
    if (mb_stats.last_err_ms &&
        (mb_stats.last_err_ms > mb_stats.last_ok_ms))  flags |= GW_FLAG_485_TIMEOUT;
    if (boff)                   flags |= GW_FLAG_CAN_BUSOFF;

    /*
     * err 用一个"失败率"表示，0~255：
     *   分母是总事务数，分子是失败数。PC 侧一眼看出链路健康度。
     */
    {
        u32 total = mb_stats.txn_ok + mb_stats.txn_timeout +
                    mb_stats.txn_crc + mb_stats.txn_exception + mb_stats.txn_badframe;
        u32 bad   = total - mb_stats.txn_ok;
        err_rate  = (total == 0) ? 0 : (u8)((bad * 255u) / total);
    }

    gw_stats.uptime_s = (sys_tick_ms - s_boot_ms) / 1000u;

    st[0] = flags;
    st[1] = (u8)(gw_stats.uptime_s & 0xFF);
    st[2] = (u8)((gw_stats.uptime_s >> 8) & 0xFF);
    st[3] = (u8)(gw_cache.val[0] >> 8);
    st[4] = (u8)(gw_cache.val[0] & 0xFF);
    st[5] = (u8)(gw_cache.val[1] >> 8);
    st[6] = (u8)(gw_cache.val[1] & 0xFF);
    st[7] = err_rate;

    CAN1_Post(GW_ID_STATUS, CAN_Id_Extended, st, 8);
}

/* ============================ 对外接口 ============================ */

void gw_init(u32 rs485_baud, u8 slave_addr)
{
    s_slave   = slave_addr;
    s_boot_ms = sys_tick_ms;

    memset(&gw_cache, 0, sizeof(gw_cache));
    memset(&gw_stats, 0, sizeof(gw_stats));
    s_rsp_q_head = 0u;
    s_rsp_q_tail = 0u;

    mb_master_init(rs485_baud, slave_addr);
    mb_set_done_callback(gw_mb_done);

    /* ISO-TP 通道：收 0x181 请求，发 0x182 应答。
     * 0x180 状态帧是裸帧、单向周期上报，不经过 ISO-TP，两者互不干扰。 */
    isotp_init(&s_isotp, GW_ID_RESPONSE, GW_ID_REQUEST, CAN_Id_Extended);

    s_last_status_ms = sys_tick_ms;
    s_last_bg_ms     = sys_tick_ms;
    s_last_print_ms  = sys_tick_ms;
}

void gw_poll(void)
{
    /* 1. 消化 CAN 接收环：全部喂给 ISO-TP，由它按 PCI 自己拼包。
     *    ★ 不再按 ID 直接调 gw_handle_request —— 请求现在可能是
     *      FF + CF 好几帧，单帧拿到只是片段。 */
    while (!CAN_RX_QUEUE_EMPTY())
    {
        volatile can_msg_t *m = &can_rx_queue[can_rx_tail];

        /* 不是本通道的 ID 会被 isotp_feed_can_frame 内部过滤，这里不用判 */
        isotp_feed_can_frame(&s_isotp, m->id, m->ide,
                             (u8 *)m->data, m->len);

        can_rx_tail = CAN_RX_QUEUE_NEXT(can_rx_tail);
    }

    /* 1b. 收齐一整包 -> 交给应用层解析 */
    if (isotp_is_rx_complete(&s_isotp))
    {
        u32 n = isotp_get_rx_data(&s_isotp, s_req_buf, sizeof(s_req_buf));

        if (n > 0u) gw_handle_request_ex(s_req_buf, (u8)n, MB_ORIG_PC);
    }

    /* 2. 推进 485 状态机（这一步内部不会阻塞） */
    mb_poll();

    /*
     * 3. 把待发的应答交给 ISO-TP（数据超 7 字节它自己会发首帧）。
     * ★ 必须排在 CAN1_TxPoll() 之前（main 里的顺序已经是这样）：
     *   先把环喂上，TxPoll 才有东西往硬件搬。
     */
    gw_rsp_kick();

    /* 4. 推进 ISO-TP：接收超时检查 + 连续帧发送 */
    isotp_poll(&s_isotp);

    /* 5. 后台轮询：500ms 一轮，只在总线空闲时做 */
    if ((sys_tick_ms - s_last_bg_ms) >= 500)
    {
        s_last_bg_ms = sys_tick_ms;
        gw_background_poll();
    }

    /* 6. 状态帧：1 秒一帧 */
    if ((sys_tick_ms - s_last_status_ms) >= 1000)
    {
        s_last_status_ms = sys_tick_ms;
        gw_send_status();
    }

    /* 7. 调试口统计：5 秒一次（走中断发送，不阻塞） */
    if ((sys_tick_ms - s_last_print_ms) >= 5000)
    {
        s_last_print_ms = sys_tick_ms;
        gw_print_stats();
    }
}
