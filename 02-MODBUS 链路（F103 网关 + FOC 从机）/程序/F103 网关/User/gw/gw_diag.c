#include "gw_core.h"
#include "gw_internal.h"
#include "gw_proto.h"
#include "can.h"
#include "iso_tp.h"
#include "mb_master.h"
#include "rs485.h"
#include <stdio.h>
#include <string.h>

/* ==========================================================================
 * 网关诊断与自检模块
 *   1. 板内 485 自检（gw_selftest / gw_selftest_trigger / gw_selftest_on_done）
 *   2. CAN 环回全链路自检（gw_can_loopback_test）
 *   3. 调试串口（USART1）周期统计打印（gw_print_stats）
 * ==========================================================================*/

/* ------------------------------ 自检状态 ------------------------------ */
u8         gw_selftest_stage = 0;   /* 0=未开始 1=请求在飞 2=已完成 */
static u8  s_st_seq          = 0x5A;
static u8  s_st_input        = 0;   /* ★ 1 = 本轮读的是输入寄存器（A 轴遥测） */
static u32 s_st_t0           = 0;

/* ============================ 内部自检 ============================
 * 没有 CAN 收发器时，无法从 PC 侧验证网关。
 * 这个自检把一条请求直接喂给 gw_handle_request_ex()，走完整的 485 事务，
 * 并在回调里校验返回的数据。除了"最后一步发到 CAN 总线"之外，
 * 和真实链路完全一致 —— 它验证的正是网关最容易写错的那部分。
 * ================================================================*/
static void gw_selftest_inject(void)
{
    u8 req[GW_REQ_LEN];

    s_st_t0    = sys_tick_ms;
    s_st_seq   = (u8)(s_st_seq + 1);
    s_st_input = (u8)(!s_st_input);

    req[0] = s_st_seq;

    if (!s_st_input)
    {
        req[1] = GW_CMD_READ;
        req[2] = 0;    req[3] = 0;      /* reg = 0x0000 */
    }
    else
    {
        req[1] = GW_CMD_READ_INPUT;
        req[2] = 0x10; req[3] = 0x10;   /* reg = 0x1010 (A 轴遥测) */
    }

    req[4] = 8;  req[5] = 0;            /* arg = 8 个寄存器 -> 16 字节数据 */
    req[6] = 0;                         /* slave = 0 -> 用默认从机地址 */

    gw_stats.loop_req++;
    gw_selftest_stage = 1;

    printf("[SELFTEST] inject %s x8 (20B -> FF+2CF) seq=%02X\r\n",
           s_st_input ? "READ_INPUT 0x1010" : "READ reg0x0000",
           (unsigned)s_st_seq);

    gw_handle_request_ex(req, GW_REQ_LEN, MB_ORIG_SELFTEST);
}

void gw_selftest_on_done(u8 status, const u8 *data, u16 len)
{
    u16 r[8];
    u8  i;

    gw_selftest_stage = 2;

    if (status != GW_ST_OK || len != 16 || !data)
    {
        printf("[SELFTEST] FAIL status=%u len=%u\r\n",
               (unsigned)status, (unsigned)len);
        gw_stats.loop_fail++;
        return;
    }

    for (i = 0; i < 8; i++)
        r[i] = (u16)((data[i * 2] << 8) | data[i * 2 + 1]);

    /*
     * 判据分两条路径，因为两张表的语义完全不同：
     *
     * 【保持寄存器 0x0000 x8】
     *   r[0] = pattern，必须是 0xF0C0（FOC）或 0xA5A5（老从机/模拟器）
     *   r[1] = fw_version，必须非 0
     *   r[2..3] = uptime（会变）
     *   r[4] = req_count，必须非 0（从机被问了这么多次，不可能还是 0）
     *   -> 若分片被吞，r[4] 起会全 0，正好抓到 bug
     *
     * 【输入寄存器 0x1010 x8 —— A 轴遥测】
     *   r[0] = mode  (0..3)
     *   r[1..2] = vel (int32 低高字)
     *   r[3..4] = pos (int32 低高字)
     *   r[5] = uq
     *   r[6] = flags，bit2(ENC_LIVE) 应该置位
     *   r[7] = enc_ok，必须非 0（编码器读成功次数）
     *   -> 若分片被吞，r[3..4]（pos）和 r[7] 会变成 0，
     *      这正是之前"A 轴位置恒为 0"的现场形态
     */
    if (!s_st_input)
    {
        /* ---- 保持寄存器 ---- */
        u8 pat_ok  = (u8)((r[0] == 0xF0C0u) || (r[0] == 0xA5A5u));
        u8 cnt_ok  = (u8)(r[4] != 0u);      /* req_count 不可能为 0 */
        u8 half_ok = (u8)((r[4] | r[5] | r[6]) != 0u);

        if (pat_ok && cnt_ok && half_ok)
        {
            printf("[SELFTEST] PASS HOLD  [%u,%u,%u,%u,%u,%u,%u,%u]\r\n",
                   (unsigned)r[0], (unsigned)r[1], (unsigned)r[2],
                   (unsigned)r[3], (unsigned)r[4], (unsigned)r[5],
                   (unsigned)r[6], (unsigned)r[7]);
            gw_stats.loop_ok++;
        }
        else
        {
            printf("[SELFTEST] FAIL HOLD pat=0x%04X cnt=%u "
                   "[%u,%u,%u,%u,%u,%u,%u,%u]\r\n",
                   (unsigned)r[0], (unsigned)r[4],
                   (unsigned)r[0], (unsigned)r[1], (unsigned)r[2],
                   (unsigned)r[3], (unsigned)r[4], (unsigned)r[5],
                   (unsigned)r[6], (unsigned)r[7]);
            gw_stats.loop_fail++;
        }
    }
    else
    {
        /* ---- 输入寄存器 A 轴 ---- */
        u8 mode_ok = (u8)(r[0] <= 3u);
        u8 enc_ok  = (u8)(r[7] != 0u);              /* 编码器计数不可能 0 */
        u8 live_ok = (u8)((r[6] & 0x04u) != 0u);    /* ENC_LIVE 位 */

        if (mode_ok && enc_ok && live_ok)
        {
            printf("[SELFTEST] PASS INPUT mode=%u vel=%d pos=%d "
                   "uq=%d fl=0x%02X enc=%u\r\n",
                   (unsigned)r[0],
                   (int)(int16_t)r[1], (int)(int16_t)r[3],
                   (int)(int16_t)r[5], (unsigned)r[6], (unsigned)r[7]);
            gw_stats.loop_ok++;
        }
        else
        {
            printf("[SELFTEST] FAIL INPUT mode=%u enc=%u fl=0x%02X "
                   "[%u,%u,%u,%u,%u,%u,%u,%u]\r\n",
                   (unsigned)r[0], (unsigned)r[7], (unsigned)r[6],
                   (unsigned)r[0], (unsigned)r[1], (unsigned)r[2],
                   (unsigned)r[3], (unsigned)r[4], (unsigned)r[5],
                   (unsigned)r[6], (unsigned)r[7]);
            gw_stats.loop_fail++;
        }
    }
}

void gw_selftest_trigger(void)
{
    if (gw_selftest_stage == 1)
    {
        printf("[SELFTEST] busy, wait for previous txn\r\n");
        return;
    }
    gw_selftest_inject();
}

void gw_selftest(void)
{
    /* 每 10 秒跑一轮；上一轮还没回来就跳过 */
    if (gw_selftest_stage == 1)
    {
        if ((sys_tick_ms - s_st_t0) > 1500)
        {
            printf("[SELFTEST] TIMEOUT (no reply from slave, 485 ok?)\r\n");
            gw_stats.loop_fail++;
            gw_selftest_stage = 2;
        }
        return;
    }

    if ((sys_tick_ms - s_st_t0) < 10000 && gw_selftest_stage != 0) return;

    gw_selftest_inject();
}

/* ======================= CAN 环回全链路自检 ======================= */

u8 gw_can_loopback_test(void)
{
    static isotp_ctx_t loop_rx;     /* 只为收应答：rx=0x182 / tx=0x181 */
    isotp_ctx_t *gw_isotp = gw_isotp_ctx();
    u8  req[GW_REQ_LEN];
    u8  req_rx[GW_REQ_LEN + MB_WRITE_MAX_BYTES];
    u8  rsp[GW_RSP_HDR_LEN + 32];
    u32 rsp_len;
    u8  seq = 0xC0;
    u32 t0;
    u8  got_req = 0;
    u8  got_rsp = 0;
    u8  lec, tec, rec, boff;

    printf("\r\n--- CAN loopback end-to-end test (ISO-TP) ---\r\n");

    /* 清空两个队列，避免把正在跑的流量算进来 */
    CAN1_ResetQueues();
    CAN1_SetLoopback(1);

    /*
     * 读 16 个寄存器 = 32 字节数据，加 4 字节应答头共 36 字节。
     * 36 > 7 一定走"首帧 + 连续帧"，正好压到多帧路径；
     * 请求侧 7 字节是单帧 —— 两条路径都覆盖到了。
     *
     * ★ 为什么必须测 16 个而不是 4 个：
     *   4 个寄存器只有 8+4=12 字节，也超过 7、也要多帧，但帧数少，
     *   压不到发送环边界附近。16 个能复现"发送环被灌满"的形态。
     */
    req[0] = seq;
    req[1] = GW_CMD_READ;
    req[2] = 0;  req[3] = 0;        /* reg = 0x0000 */
    req[4] = 16; req[5] = 0;        /* arg = 16 个寄存器 */
    req[6] = 0;                     /* 用默认从机地址 */

    isotp_init(&loop_rx, GW_ID_REQUEST, GW_ID_RESPONSE, CAN_Id_Extended);

    /* ★ 必须自己加 ISO-TP 的单帧头再发出去。
     *   如果直接把 7 字节裸数据塞进 CAN 帧，首字节会被 gw_isotp 当成 PCI
     *   （seq=0xC0 -> 类型 0xC，不认识），整帧被静默丢弃，
     *   表现成"板子听不到自己发的帧" —— 实际上收到了，是格式不对。 */
    {
        u8 sf[8];

        sf[0] = (u8)GW_REQ_LEN;                 /* PCI: SF，长度 7 */
        memcpy(&sf[1], req, GW_REQ_LEN);        /* 7 + 1 = 8 字节整帧 */
        CAN1_Post(GW_ID_REQUEST, CAN_Id_Extended, sf, 8);
    }

    t0 = sys_tick_ms;
    while ((sys_tick_ms - t0) < 600)
    {
        CAN1_TxPoll();

        while (!CAN_RX_QUEUE_EMPTY())
        {
            volatile can_msg_t *m = &can_rx_queue[can_rx_tail];

            /* 同一批帧同时喂两个上下文：
             *   gw_isotp 收请求（rx=0x181），loop_rx 收应答（rx=0x182）。
             *   两者 rx_id 不同，feed 内部会过滤，不会互相干扰。
             *   ★ loop_rx 收到首帧后会自动回一个流控帧到 0x181，
             *     正好被 gw_isotp 当成"可以继续发"，形成完整握手。 */
            isotp_feed_can_frame(gw_isotp, m->id, m->ide,
                                 (u8 *)m->data, m->len);
            isotp_feed_can_frame(&loop_rx, m->id, m->ide,
                                 (u8 *)m->data, m->len);

            can_rx_tail = CAN_RX_QUEUE_NEXT(can_rx_tail);
        }

        /* 请求收齐 -> 交给应用层（这一层会真的占用 485 总线） */
        if (isotp_is_rx_complete(gw_isotp))
        {
            u32 n = isotp_get_rx_data(gw_isotp, req_rx, sizeof(req_rx));

            got_req = 1;
            if (n > 0u) gw_handle_request_ex(req_rx, (u8)n, MB_ORIG_PC);
        }

        mb_poll();

        /* 应答投递：ISO-TP 自己决定发单帧还是首帧+连续帧 */
        gw_rsp_kick();
        isotp_poll(gw_isotp);
        isotp_poll(&loop_rx);

        /* 应答收齐就收工，不用等满 600ms */
        if (isotp_is_rx_complete(&loop_rx))
        {
            rsp_len = isotp_get_rx_data(&loop_rx, rsp, sizeof(rsp));
            got_rsp = 1;

            if (rsp_len >= GW_RSP_HDR_LEN)
            {
                printf("  rsp: seq=%u status=%u cmd=%u len=%u (iso-tp %luB)\r\n",
                       (unsigned)rsp[0], (unsigned)rsp[1],
                       (unsigned)rsp[2], (unsigned)rsp[3],
                       (unsigned long)rsp_len);
            }
            break;
        }
    }

    CAN1_SetLoopback(0);

    CAN1_GetBusStatus(&lec, &tec, &rec, &boff);

    printf("  request  (ISO-TP)   : %s\r\n", got_req ? "YES" : "NO");
    printf("  response (ISO-TP)   : %s\r\n", got_rsp ? "YES" : "NO");
    printf("  TEC=%u LEC=%u\r\n", (unsigned)tec, (unsigned)lec);

    if (got_req && got_rsp)
    {
        printf("  VERDICT: CAN TX/RX path + ISO-TP + gateway logic OK\r\n");
        printf("           (only the external transceiver/wiring is untested)\r\n");
        return 0;
    }
    if (got_req)
    {
        printf("  VERDICT: request path OK, but no complete response came back\r\n");
        printf("           -> ISO-TP multi-frame path broken, or the 485 slave\r\n");
        return 2;
    }
    printf("  VERDICT: no ISO-TP message came back at all\r\n");
    printf("           -> check loopback bit / filter / ISO-TP PCI format\r\n");
    return 1;
}

/* ======================= 串口周期统计打印 ======================= */

void gw_print_stats(void)
{
    u8 lec, tec, rec, boff;

    CAN1_GetBusStatus(&lec, &tec, &rec, &boff);

    printf("[GW] up=%lus req=%lu rsp=%lu badcmd=%lu busy=%lu\r\n",
           (unsigned long)gw_stats.uptime_s,
           (unsigned long)gw_stats.can_req_rx,
           (unsigned long)gw_stats.can_rsp_tx,
           (unsigned long)gw_stats.can_unknown_cmd,
           (unsigned long)gw_stats.can_busy_drop);

    printf("[MB] ok=%lu to=%lu crc=%lu exc=%lu bad=%lu | tx=%luB\r\n",
           (unsigned long)mb_stats.txn_ok,
           (unsigned long)mb_stats.txn_timeout,
           (unsigned long)mb_stats.txn_crc,
           (unsigned long)mb_stats.txn_exception,
           (unsigned long)mb_stats.txn_badframe,
           (unsigned long)mb_stats.tx_bytes);

    printf("[485] rx=%luB ovf=%lu | [CAN] lec=%u tec=%u rec=%u boff=%u\r\n",
           (unsigned long)rs485_rx_total,
           (unsigned long)rs485_rx_overflow,
           (unsigned)lec, (unsigned)tec, (unsigned)rec, (unsigned)boff);

    /*
     * ★ 这一行是 2026-10-20 加的关键可观测项。
     *
     * 现场故障是"读到 16 个寄存器时固定少一片，status 却还是 OK"。
     * 排查到最后发现根因在 CAN 发送：CAN_Transmit() 抢到邮箱就返回索引，
     * 但发送失败（error-passive 下必然失败）时帧既没上线、又被老代码
     * 无条件出队 —— 无声消失。
     *
     * txerr 就是"提交给硬件但确认失败"的次数。它一旦非 0，
     * 说明 CAN 物理层（ACK/终端电阻/收发器）有问题，而不是 485 或从机。
     * 以前这个信息完全看不到，只能靠 SWD 直读 TSR 才发现。
     */
    printf("[CANQ] drop=%lu txerr=%lu | rsp_tx=%lu\r\n",
           (unsigned long)can_tx_dropped,
           (unsigned long)can_tx_error,
           (unsigned long)gw_stats.can_rsp_tx);

    printf("[CACHE] valid=%u bg_ok=%lu bg_err=%lu | r0=%u r1=%u r2=%u r3=%u\r\n",
           (unsigned)gw_cache.valid,
           (unsigned long)gw_cache.poll_ok,
           (unsigned long)gw_cache.poll_err,
           (unsigned)gw_cache.val[0], (unsigned)gw_cache.val[1],
           (unsigned)gw_cache.val[2], (unsigned)gw_cache.val[3]);

    printf("[SELFTEST] req=%lu ok=%lu fail=%lu stage=%u | txevict=%lu\r\n",
           (unsigned long)gw_stats.loop_req,
           (unsigned long)gw_stats.loop_ok,
           (unsigned long)gw_stats.loop_fail,
           (unsigned)gw_selftest_stage,
           (unsigned long)gw_stats.can_tx_evict);
}
