/**
 ******************************************************************************
 * @file    iso_tp.c
 * @brief   ISO-TP (ISO 15765-2) 分段传输协议
 *          移植自 OTA-main/F407 CAN/HARDWARE/CAN/iso_tp.c
 *          (SF/FF/CF/FC 四类帧, 支持 >7 字节长报文分段收发)
 ******************************************************************************
 */

#include "iso_tp.h"
#include "bsp_can.h"
#include "bsp_clock.h"          /* GetTick() */
#include <string.h>

/* 底层CAN发送封装 */
static uint8_t isotp_can_send(isotp_ctx_t *ctx, uint8_t *data, uint8_t len)
{
    return CAN1_Send_Msg(ctx->can_id_tx, ctx->ide, data, len);
}

/* 回一个流控帧(FC): fs=CTS/WAIT/OVFLW */
static void isotp_send_fc(isotp_ctx_t *ctx, uint8_t fs, uint8_t bs, uint8_t stmin)
{
    uint8_t fc[3];

    fc[0] = (uint8_t)(PCI_FC | fs);
    fc[1] = bs;
    fc[2] = stmin;
    isotp_can_send(ctx, fc, 3);
}

/**
 * @brief 初始化ISO-TP上下文
 */
void isotp_init(isotp_ctx_t *ctx, uint32_t tx_id, uint32_t rx_id, uint8_t ide)
{
    memset(ctx, 0, sizeof(isotp_ctx_t));
    ctx->can_id_tx = tx_id;
    ctx->can_id_rx = rx_id;
    ctx->ide        = ide;
    ctx->state      = ISOTP_IDLE;
    ctx->tx_stmin   = ISOTP_TX_STMIN_MS;
}

/**
 * @brief 发起ISO-TP发送请求
 */
isotp_result_t isotp_send(isotp_ctx_t *ctx, const uint8_t *data, uint32_t len)
{
    uint8_t frame[8];

    if (len == 0 || len > ISOTP_MAX_MSG_LEN) {
        return ISOTP_ERR_OVERFLOW;
    }
    if (ctx->state != ISOTP_IDLE) {
        return ISOTP_BUSY;
    }

    ctx->tx_data       = data;
    ctx->tx_total_len  = len;
    ctx->tx_cur_offset = 0;
    ctx->tx_sn         = 0;
    ctx->tx_bs_count   = 0;
    ctx->tx_complete   = 0;
    ctx->last_error    = ISOTP_OK;

    if (len <= 7) {
        /* === 单帧 SF === */
        frame[0] = PCI_SF | (uint8_t)len;
        memcpy(&frame[1], data, len);
        isotp_can_send(ctx, frame, (uint8_t)(len + 1));
        ctx->state       = ISOTP_IDLE;
        ctx->tx_complete = 1;
    } else {
        /* === 首帧 FF === */
        frame[0] = PCI_FF | ((len >> 8) & 0x0F);
        frame[1] = (uint8_t)(len & 0xFF);
        memcpy(&frame[2], data, 6);
        isotp_can_send(ctx, frame, 8);

        ctx->tx_cur_offset = 6;
        ctx->tx_sn         = 1;
        ctx->state         = ISOTP_TX_WAIT_FC;
        ctx->timeout_tick  = GetTick();
    }

    return ISOTP_OK;
}

/**
 * @brief 喂入从CAN FIFO读出的原始帧给ISO-TP解析
 */
void isotp_feed_can_frame(isotp_ctx_t *ctx, uint32_t id, uint8_t ide, uint8_t *data, uint8_t len)
{
    uint8_t pci_type;

    if (len < 1) {
        return;
    }
    /* ID校验: 只接收本通道的帧 */
    if (ide != ctx->ide) {
        return;
    }
    if (id != ctx->can_id_rx) {
        return;
    }

    pci_type = data[0] & 0xF0;

    switch (pci_type) {
        case PCI_SF: {
            /* === 接收单帧 === */
            uint8_t sf_len = data[0] & 0x0F;
            if (sf_len > 7 || sf_len > (uint8_t)(len - 1)) {
                break;
            }
            memcpy(ctx->rx_buf, &data[1], sf_len);
            ctx->rx_total_len = sf_len;
            ctx->rx_cur_len   = sf_len;
            ctx->rx_complete  = 1;
            ctx->state        = ISOTP_IDLE;
            break;
        }

        case PCI_FF: {
            /* === 接收首帧 === */
            uint32_t ff_len;
            if (len < 8) {
                break;
            }
            ff_len = ((uint32_t)(data[0] & 0x0F) << 8) | data[1];
            if (ff_len > ISOTP_MAX_MSG_LEN) {
                isotp_send_fc(ctx, FC_OVFLW, 0, 0);
                break;
            }

            memcpy(ctx->rx_buf, &data[2], 6);
            ctx->rx_total_len   = ff_len;
            ctx->rx_cur_len     = 6;
            ctx->rx_sn_expected = 1;
            ctx->state          = ISOTP_RX_IN_PROGRESS;
            ctx->timeout_tick   = GetTick();

            /* 立即回复流控帧 FC(CTS), BS=0 表示不限制块大小 */
            isotp_send_fc(ctx, FC_CTS, ISOTP_DEFAULT_BS, ISOTP_FC_STMIN_MS);
            break;
        }

        case PCI_CF: {
            /* === 接收连续帧 === */
            uint8_t sn;
            uint32_t remaining;
            uint8_t copy_len;

            if (ctx->state != ISOTP_RX_IN_PROGRESS) {
                break;
            }

            sn = data[0] & 0x0F;
            if (sn != ctx->rx_sn_expected) {
                ctx->state      = ISOTP_IDLE;       /* 序列号错误, 本包作废 */
                ctx->last_error = ISOTP_ERR_PCI;
                break;
            }

            /* 防御: 已收满就不再接收, 防止 remaining 下溢 */
            if (ctx->rx_cur_len >= ctx->rx_total_len) {
                ctx->state      = ISOTP_IDLE;
                ctx->last_error = ISOTP_ERR_OVERFLOW;
                break;
            }

            remaining = ctx->rx_total_len - ctx->rx_cur_len;
            copy_len  = (remaining > 7) ? 7 : (uint8_t)remaining;

            if ((ctx->rx_cur_len + copy_len) > ISOTP_MAX_MSG_LEN) {
                break;
            }

            memcpy(&ctx->rx_buf[ctx->rx_cur_len], &data[1], copy_len);
            ctx->rx_cur_len    += copy_len;
            ctx->rx_sn_expected = (uint8_t)((sn + 1) & 0x0F);
            ctx->timeout_tick   = GetTick();    /* 刷新超时 */

            if (ctx->rx_cur_len >= ctx->rx_total_len) {
                ctx->rx_complete = 1;
                ctx->state       = ISOTP_IDLE;
            }
            break;
        }

        case PCI_FC: {
            /* === 接收流控帧 === */
            uint8_t fs;
            if (ctx->state != ISOTP_TX_WAIT_FC) {
                break;
            }

            fs = data[0] & 0x0F;
            if (fs == FC_OVFLW || fs == FC_WT) {
                ctx->state      = ISOTP_IDLE;
                ctx->last_error = ISOTP_ERR_TIMEOUT;
                break;
            }

            ctx->tx_bs       = data[1];
            ctx->tx_stmin    = data[2];
            ctx->tx_bs_count = 0;
            ctx->state       = ISOTP_TX_IN_PROGRESS;
            ctx->timeout_tick = GetTick();
            break;
        }

        default:
            break;
    }
}

/**
 * @brief ISO-TP 轮询任务(必须在主循环中周期调用)
 */
void isotp_poll(isotp_ctx_t *ctx)
{
    uint32_t now = GetTick();

    /* --- 接收超时检测 --- */
    if (ctx->state == ISOTP_RX_IN_PROGRESS) {
        if ((now - ctx->timeout_tick) > ISOTP_RX_TIMEOUT_MS) {
            ctx->state      = ISOTP_IDLE;
            ctx->last_error = ISOTP_ERR_TIMEOUT;
        }
    }

    /* --- 发送等待FC超时 --- */
    if (ctx->state == ISOTP_TX_WAIT_FC) {
        if ((now - ctx->timeout_tick) > ISOTP_RX_TIMEOUT_MS) {
            ctx->state       = ISOTP_IDLE;
            ctx->last_error  = ISOTP_ERR_TIMEOUT;
            /* 注意: 不置 tx_complete, 调用方应检查 last_error 而非 tx_complete */
        }
    }

    /* --- 连续帧发送节奏控制 --- */
    if (ctx->state == ISOTP_TX_IN_PROGRESS) {
        uint8_t  frame[8];
        uint32_t remaining;
        uint8_t  payload_len;

        if ((now - ctx->timeout_tick) < ctx->tx_stmin) {
            return;
        }

        if (ctx->tx_bs != 0 && ctx->tx_bs_count >= ctx->tx_bs) {
            ctx->state        = ISOTP_TX_WAIT_FC;
            ctx->timeout_tick = now;
            return;
        }

        remaining   = ctx->tx_total_len - ctx->tx_cur_offset;
        payload_len = (remaining > 7) ? 7 : (uint8_t)remaining;

        frame[0] = PCI_CF | (ctx->tx_sn & 0x0F);
        memcpy(&frame[1], &ctx->tx_data[ctx->tx_cur_offset], payload_len);

        if (isotp_can_send(ctx, frame, (uint8_t)(payload_len + 1)) == 0) {
            ctx->tx_cur_offset += payload_len;
            ctx->tx_sn          = (uint8_t)((ctx->tx_sn + 1) & 0x0F);
            ctx->tx_bs_count++;
            ctx->timeout_tick   = now;

            if (ctx->tx_cur_offset >= ctx->tx_total_len) {
                ctx->state       = ISOTP_IDLE;
                ctx->tx_complete = 1;
            }
        }
    }
}

/**
 * @brief 取出收齐的报文
 */
uint32_t isotp_get_rx_data(isotp_ctx_t *ctx, uint8_t *out_buf, uint32_t max_len)
{
    uint32_t copy_len;

    if (!ctx->rx_complete) {
        return 0;
    }

    copy_len = (ctx->rx_total_len > max_len) ? max_len : ctx->rx_total_len;
    memcpy(out_buf, ctx->rx_buf, copy_len);
    ctx->rx_complete = 0;       /* 读取后清除标志 */

    return copy_len;
}

uint8_t isotp_is_rx_complete(isotp_ctx_t *ctx)
{
    return ctx->rx_complete;
}
