#include "iso_tp.h"
#include "can.h"
#include "sys.h"
#include <string.h>

/* ==========================================================================
 * ISO-TP (ISO 15765-2) 实现 —— 从 "CAN/F103 CAN" 工程移植
 *
 * 与源实现的差异（都是为了适配网关的非阻塞主循环）：
 *   1) 底层用 CAN1_Post()（入队即返回），不用阻塞式 CAN1_Send_Msg()。
 *   2) 发送失败时如实返回错误，不再假装成功。
 *   3) 收发状态独立（rx_state / tx_state），网关双向同时收发才不会被互相踩。
 * ==========================================================================*/

static u32 get_ms_tick(void)
{
    return sys_tick_ms;
}

/*
 * 底层发送封装。
 * 返回 0 = 已入队；1 = 发送环满，本帧没进去。
 * ★ 网关的 CAN1_Post 是纯入队，真正的写邮箱由 CAN1_TxPoll() 做，
 *   所以这里"成功"只代表进了环，不代表已经上了总线。
 */
static u8 isotp_can_send(isotp_ctx_t *ctx, u8 *data, u8 len)
{
    return CAN1_Post(ctx->can_id_tx, ctx->ide, data, len);
}

/**
 * @brief 初始化 ISO-TP 通道
 */
void isotp_init(isotp_ctx_t *ctx, u32 tx_id, u32 rx_id, u8 ide)
{
    memset(ctx, 0, sizeof(isotp_ctx_t));
    ctx->can_id_tx = tx_id;
    ctx->can_id_rx = rx_id;
    ctx->ide = ide;
    ctx->rx_state = ISOTP_IDLE;
    ctx->tx_state = ISOTP_IDLE;
    ctx->tx_stmin = ISOTP_TX_STMIN_MS;
}

/**
 * @brief 发送 ISO-TP 消息
 * @return ISOTP_OK 已发出 / ISOTP_BUSY 通道忙或发送环满（稍后重试）
 */
isotp_result_t isotp_send(isotp_ctx_t *ctx, const u8 *data, u32 len)
{
    u8 frame[8];

    if (len == 0 || len > ISOTP_MAX_MSG_LEN) return ISOTP_ERR_OVERFLOW;

    /* 只看发送方向：接收正在拼包不影响这边发应答 */
    if (ctx->tx_state != ISOTP_IDLE) return ISOTP_BUSY;

    if (len <= 7) {
        /* 单帧 SF：首字节 0x0N，数据紧跟 */
        frame[0] = (u8)(PCI_SF | (u8)len);
        memcpy(&frame[1], data, len);

        /* ★ 发送环满时不能假报成功：否则上层以为发完了，
         *   实际 PC 永远收不到这一帧。原实现在这里是盲发。 */
        if (isotp_can_send(ctx, frame, (u8)(len + 1u)) != 0) {
            return ISOTP_BUSY;
        }

        ctx->tx_data       = 0;
        ctx->tx_total_len  = len;
        ctx->tx_cur_offset = len;
        ctx->tx_state      = ISOTP_IDLE;
        ctx->tx_complete   = 1;
        ctx->last_error    = ISOTP_OK;
        return ISOTP_OK;
    }

    /* 首帧 FF：0x1H + 长度低字节 + 6 字节数据 */
    frame[0] = (u8)(PCI_FF | ((len >> 8) & 0x0F));
    frame[1] = (u8)(len & 0xFF);
    memcpy(&frame[2], data, 6);

    if (isotp_can_send(ctx, frame, 8) != 0) {
        return ISOTP_BUSY;              /* 环满，整条稍后重发 */
    }

    ctx->tx_data       = data;          /* ★ 调用方必须保证这块内存在发完前有效 */
    ctx->tx_total_len  = len;
    ctx->tx_cur_offset = 6;
    ctx->tx_sn         = 1;
    ctx->tx_bs_count   = 0;
    ctx->tx_complete   = 0;
    ctx->tx_state      = ISOTP_TX_WAIT_FC;
    ctx->tx_tick       = get_ms_tick();
    ctx->last_error    = ISOTP_OK;
    return ISOTP_OK;
}

/**
 * @brief 将 CAN 原始帧喂给 ISO-TP 状态机
 */
void isotp_feed_can_frame(isotp_ctx_t *ctx, u32 id, u8 ide, u8 *data, u8 len)
{
    u8 pci_type;

    if (len < 1) return;
    if (ide != ctx->ide) return;
    if (id != ctx->can_id_rx) return;

    pci_type = (u8)(data[0] & 0xF0);

    switch (pci_type) {
    case PCI_SF: {
        /* 接收单帧 */
        u8 sf_len = (u8)(data[0] & 0x0F);

        if (sf_len > 7 || sf_len > (len - 1)) break;

        /* 单帧是"整条新消息"，可以打断还没拼完的多帧接收 */
        memcpy(ctx->rx_buf, &data[1], sf_len);
        ctx->rx_total_len = sf_len;
        ctx->rx_cur_len   = sf_len;
        ctx->rx_state     = ISOTP_IDLE;
        ctx->rx_complete  = 1;
        /* ★ 只清 rx_state，绝不碰 tx_state */
        break;
    }

    case PCI_FF: {
        /* 接收首帧 */
        u32 ff_len;
        u8  fc[3];

        if (len < 8) break;

        ff_len = ((u32)(data[0] & 0x0F) << 8) | data[1];
        if (ff_len > ISOTP_MAX_MSG_LEN) {
            fc[0] = (u8)(PCI_FC | FC_OVFLW);
            fc[1] = 0;
            fc[2] = 0;
            (void)isotp_can_send(ctx, fc, 3);
            break;
        }

        memcpy(ctx->rx_buf, &data[2], 6);
        ctx->rx_total_len    = ff_len;
        ctx->rx_cur_len      = 6;
        ctx->rx_sn_expected  = 1;
        ctx->rx_state        = ISOTP_RX_IN_PROGRESS;
        ctx->rx_tick         = get_ms_tick();

        /* 回送流控制：允许继续，块大小 0（不限），最小间隔 STmin */
        fc[0] = (u8)(PCI_FC | FC_CTS);
        fc[1] = ISOTP_DEFAULT_BS;
        fc[2] = ISOTP_TX_STMIN_MS;
        (void)isotp_can_send(ctx, fc, 3);
        break;
    }

    case PCI_CF: {
        /* 接收连续帧 */
        u8  sn;
        u32 remaining;
        u8  copy_len;

        if (ctx->rx_state != ISOTP_RX_IN_PROGRESS) break;

        sn = (u8)(data[0] & 0x0F);
        if (sn != ctx->rx_sn_expected) {
            ctx->rx_state   = ISOTP_IDLE;
            ctx->last_error = ISOTP_ERR_PCI;     /* 序号断了，整条作废 */
            break;
        }

        remaining = ctx->rx_total_len - ctx->rx_cur_len;
        copy_len  = (u8)((remaining > 7) ? 7 : remaining);

        if ((ctx->rx_cur_len + copy_len) > ISOTP_MAX_MSG_LEN) break;

        memcpy(&ctx->rx_buf[ctx->rx_cur_len], &data[1], copy_len);
        ctx->rx_cur_len     += copy_len;
        ctx->rx_sn_expected  = (u8)((sn + 1) & 0x0F);
        ctx->rx_tick         = get_ms_tick();

        if (ctx->rx_cur_len >= ctx->rx_total_len) {
            ctx->rx_complete = 1;
            ctx->rx_state    = ISOTP_IDLE;
        }
        break;
    }

    case PCI_FC: {
        /* 接收流控制帧 */
        u8 fs;

        if (ctx->tx_state != ISOTP_TX_WAIT_FC) break;

        fs = (u8)(data[0] & 0x0F);
        if (fs == FC_OVFLW || fs == FC_WT) {
            ctx->tx_state   = ISOTP_IDLE;
            ctx->last_error = ISOTP_ERR_TIMEOUT;
            /* 收方放弃，本次发送按"结束"处理，别让上层永远等 */
            ctx->tx_complete = 1;
            break;
        }

        ctx->tx_bs        = data[1];
        ctx->tx_stmin     = data[2];
        ctx->tx_bs_count  = 0;
        ctx->tx_state     = ISOTP_TX_IN_PROGRESS;
        ctx->tx_tick      = get_ms_tick();
        break;
    }

    default:
        break;
    }
}

/**
 * @brief ISO-TP 轮询（主循环每拍调用）
 */
void isotp_poll(isotp_ctx_t *ctx)
{
    u32 now = get_ms_tick();

    /* ---- 接收方向 ---- */
    if (ctx->rx_state == ISOTP_RX_IN_PROGRESS) {
        if ((now - ctx->rx_tick) > ISOTP_RX_TIMEOUT_MS) {
            ctx->rx_state   = ISOTP_IDLE;
            ctx->last_error = ISOTP_ERR_TIMEOUT;
        }
    }

    /* ---- 发送方向 ---- */
    if (ctx->tx_state == ISOTP_TX_WAIT_FC) {
        if ((now - ctx->tx_tick) > ISOTP_RX_TIMEOUT_MS) {
            ctx->tx_state    = ISOTP_IDLE;
            ctx->tx_complete = 1;
            ctx->last_error  = ISOTP_ERR_TIMEOUT;
        }
        return;
    }

    if (ctx->tx_state == ISOTP_TX_IN_PROGRESS) {
        u8  frame[8];
        u32 remaining;
        u8  payload_len;

        /* STmin 是"两帧之间至少隔多久" */
        if ((now - ctx->tx_tick) < ctx->tx_stmin) return;

        /* 块大小到了，等下一个 FC */
        if (ctx->tx_bs != 0 && ctx->tx_bs_count >= ctx->tx_bs) {
            ctx->tx_state = ISOTP_TX_WAIT_FC;
            ctx->tx_tick  = now;
            return;
        }

        remaining   = ctx->tx_total_len - ctx->tx_cur_offset;
        payload_len = (u8)((remaining > 7) ? 7 : remaining);

        frame[0] = (u8)(PCI_CF | (ctx->tx_sn & 0x0F));
        memcpy(&frame[1], &ctx->tx_data[ctx->tx_cur_offset], payload_len);

        /* 环满就下一拍再来，偏移和序号都不动 */
        if (isotp_can_send(ctx, frame, (u8)(payload_len + 1u)) == 0) {
            ctx->tx_cur_offset += payload_len;
            ctx->tx_sn          = (u8)((ctx->tx_sn + 1) & 0x0F);
            ctx->tx_bs_count++;
            ctx->tx_tick        = now;

            if (ctx->tx_cur_offset >= ctx->tx_total_len) {
                ctx->tx_state    = ISOTP_IDLE;
                ctx->tx_complete = 1;
            }
        }
    }
}

u32 isotp_get_rx_data(isotp_ctx_t *ctx, u8 *out_buf, u32 max_len)
{
    u32 copy_len;

    if (!ctx->rx_complete) return 0;

    copy_len = (ctx->rx_total_len > max_len) ? max_len : ctx->rx_total_len;
    memcpy(out_buf, ctx->rx_buf, copy_len);
    ctx->rx_complete = 0;
    return copy_len;
}

u8 isotp_is_rx_complete(isotp_ctx_t *ctx) { return ctx->rx_complete; }
u8 isotp_is_tx_complete(isotp_ctx_t *ctx) { return ctx->tx_complete; }
