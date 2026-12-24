#include "iso_tp.h"
#include "can.h"
#include "delay.h"
#include <string.h>

// 获取系统毫秒时间戳(使用SysTick或你的delay_us转换)
static u32 get_ms_tick(void)
{
    // 简单实现：利用STM32的SysTick
    extern volatile u32 sys_tick_ms; // 需要在delay.c中暴露一个ms计数器
    return sys_tick_ms; 
}

// 底层CAN发送封装
static u8 isotp_can_send(isotp_ctx_t *ctx, u8 *data, u8 len)
{
    return CAN1_Send_Msg(ctx->can_id_tx, ctx->ide, data, len);
}

/**
 * @brief 初始化ISO-TP上下文
 */
void isotp_init(isotp_ctx_t *ctx, u32 tx_id, u32 rx_id, u8 ide)
{
    memset(ctx, 0, sizeof(isotp_ctx_t));
    ctx->can_id_tx = tx_id;
    ctx->can_id_rx = rx_id;
    ctx->ide = ide;
    ctx->state = ISOTP_IDLE;
    ctx->tx_stmin = ISOTP_TX_STMIN_MS;
}

/**
 * @brief 发起ISO-TP发送请求
 */
isotp_result_t isotp_send(isotp_ctx_t *ctx, const u8 *data, u32 len)
{
    if(len == 0 || len > ISOTP_MAX_MSG_LEN) return ISOTP_ERR_OVERFLOW;
    if(ctx->state != ISOTP_IDLE) return ISOTP_BUSY;
    
    ctx->tx_data = data;
    ctx->tx_total_len = len;
    ctx->tx_cur_offset = 0;
    ctx->tx_sn = 0;
    ctx->tx_bs_count = 0;
    ctx->tx_complete = 0;
    ctx->last_error = ISOTP_OK;
    
    u8 frame[8];
    
    if(len <= 7) {
        // === 单帧 SF ===
        frame[0] = PCI_SF | (u8)len;
        memcpy(&frame[1], data, len);
        isotp_can_send(ctx, frame, len + 1);
        ctx->state = ISOTP_IDLE;
        ctx->tx_complete = 1;
    } else {
        // === 首帧 FF ===
        frame[0] = PCI_FF | ((len >> 8) & 0x0F);
        frame[1] = (u8)(len & 0xFF);
        memcpy(&frame[2], data, 6);
        isotp_can_send(ctx, frame, 8);
        
        ctx->tx_cur_offset = 6;
        ctx->tx_sn = 1;
        ctx->state = ISOTP_TX_WAIT_FC;
        ctx->timeout_tick = get_ms_tick();
    }
    
    return ISOTP_OK;
}

/**
 * @brief 喂入从CAN FIFO读出的原始帧给ISO-TP解析
 * @note 在主循环检测到can_rx_flag后调用
 */
void isotp_feed_can_frame(isotp_ctx_t *ctx, u32 id, u8 ide, u8 *data, u8 len)
{
    if(len < 1) return;
    /* ID validation: only frames for this channel are accepted */
    if(ide != ctx->ide) return;
    if(id != ctx->can_id_rx) return;
    
    u8 pci_type = data[0] & 0xF0;   
    switch(pci_type) {
        case PCI_SF: {
            // === 接收单帧 ===
            u8 sf_len = data[0] & 0x0F;
            if(sf_len > 7 || sf_len > (len - 1)) break;
            
            memcpy(ctx->rx_buf, &data[1], sf_len);
            ctx->rx_total_len = sf_len;
            ctx->rx_cur_len = sf_len;
            ctx->rx_complete = 1;
            ctx->state = ISOTP_IDLE;
            break;
        }
        
        case PCI_FF: {
            // === 接收首帧 ===
            if(len < 8) break;
            u32 ff_len = ((u32)(data[0] & 0x0F) << 8) | data[1];
            if(ff_len > ISOTP_MAX_MSG_LEN) {
                // 发送Overflow FC
                u8 fc[3] = {PCI_FC | FC_OVFLW, 0, 0};
                isotp_can_send(ctx, fc, 3);
                break;
            }
            
            memcpy(ctx->rx_buf, &data[2], 6);
            ctx->rx_total_len = ff_len;
            ctx->rx_cur_len = 6;
            ctx->rx_sn_expected = 1;
            ctx->state = ISOTP_RX_IN_PROGRESS;
            ctx->timeout_tick = get_ms_tick();
            
            // 立即发送FC(CTS), BS=0表示不限制块大小
            u8 fc[3] = {PCI_FC | FC_CTS, ISOTP_DEFAULT_BS, ISOTP_TX_STMIN_MS};
            isotp_can_send(ctx, fc, 3);
            break;
        }
        
        case PCI_CF: {
            // === 接收连续帧 ===
            if(ctx->state != ISOTP_RX_IN_PROGRESS) break;
            
            u8 sn = data[0] & 0x0F;
            if(sn != ctx->rx_sn_expected) {
                // 序列号错误，重置
                ctx->state = ISOTP_IDLE;
                ctx->last_error = ISOTP_ERR_PCI;
                break;
            }
            
            u32 remaining = ctx->rx_total_len - ctx->rx_cur_len;
            u8 copy_len = (remaining > 7) ? 7 : (u8)remaining;
            
            if((ctx->rx_cur_len + copy_len) > ISOTP_MAX_MSG_LEN) break;
            
            memcpy(&ctx->rx_buf[ctx->rx_cur_len], &data[1], copy_len);
            ctx->rx_cur_len += copy_len;
            ctx->rx_sn_expected = (sn + 1) & 0x0F;
            ctx->timeout_tick = get_ms_tick(); // 刷新超时
            
            // 检查是否接收完成
            if(ctx->rx_cur_len >= ctx->rx_total_len) {
                ctx->rx_complete = 1;
                ctx->state = ISOTP_IDLE;
            }
            break;
        }
        
        case PCI_FC: {
            // === 接收流控帧 ===
            if(ctx->state != ISOTP_TX_WAIT_FC) break;
            
            u8 fs = data[0] & 0x0F;
            if(fs == FC_OVFLW || fs == FC_WT) {
                // 对方拒绝或等待，暂时停止(简化处理：直接报错复位)
                ctx->state = ISOTP_IDLE;
                ctx->last_error = ISOTP_ERR_TIMEOUT;
                break;
            }
            
            // CTS: 继续发送
            ctx->tx_bs = data[1];
            ctx->tx_stmin = data[2]; // 实际应解析STmin编码，此处简化为直接ms值
            ctx->tx_bs_count = 0;
            ctx->state = ISOTP_TX_IN_PROGRESS;
            ctx->timeout_tick = get_ms_tick();
            break;
        }
    }
}

/**
 * @brief ISO-TP 轮询任务（必须在主循环中周期调用）
 * @note 处理超时、连续帧发送节奏控制
 */
void isotp_poll(isotp_ctx_t *ctx)
{
    u32 now = get_ms_tick();
    
    // --- 接收超时检测 ---
    if(ctx->state == ISOTP_RX_IN_PROGRESS) {
        if((now - ctx->timeout_tick) > ISOTP_RX_TIMEOUT_MS) {
            ctx->state = ISOTP_IDLE;
            ctx->last_error = ISOTP_ERR_TIMEOUT;
        }
    }
    
    // --- 发送等待FC超时 ---
    if(ctx->state == ISOTP_TX_WAIT_FC) {
        if((now - ctx->timeout_tick) > ISOTP_RX_TIMEOUT_MS) {
            ctx->state = ISOTP_IDLE;
            ctx->tx_complete = 1;
            ctx->last_error = ISOTP_ERR_TIMEOUT;
        }
    }
    
    // --- 连续帧发送节奏控制 ---
    if(ctx->state == ISOTP_TX_IN_PROGRESS) {
        // 检查STmin间隔
        if((now - ctx->timeout_tick) < ctx->tx_stmin) return;
        
        // 检查BS限制
        if(ctx->tx_bs != 0 && ctx->tx_bs_count >= ctx->tx_bs) {
            ctx->state = ISOTP_TX_WAIT_FC;
            ctx->timeout_tick = now;
            return;
        }
        
        // 构造并发送CF
        u8 frame[8];
        u32 remaining = ctx->tx_total_len - ctx->tx_cur_offset;
        u8 payload_len = (remaining > 7) ? 7 : (u8)remaining;
        
        frame[0] = PCI_CF | (ctx->tx_sn & 0x0F);
        memcpy(&frame[1], &ctx->tx_data[ctx->tx_cur_offset], payload_len);
        
        if(isotp_can_send(ctx, frame, payload_len + 1) == 0) {
            ctx->tx_cur_offset += payload_len;
            ctx->tx_sn = (ctx->tx_sn + 1) & 0x0F;
            ctx->tx_bs_count++;
            ctx->timeout_tick = now;
            
            if(ctx->tx_cur_offset >= ctx->tx_total_len) {
                ctx->state = ISOTP_IDLE;
                ctx->tx_complete = 1;
            }
        }
    }
}

u32 isotp_get_rx_data(isotp_ctx_t *ctx, u8 *out_buf, u32 max_len)
{
    if(!ctx->rx_complete) return 0;
    u32 copy_len = (ctx->rx_total_len > max_len) ? max_len : ctx->rx_total_len;
    memcpy(out_buf, ctx->rx_buf, copy_len);
    ctx->rx_complete = 0; // 读取后清除标志
    return copy_len;
}

u8 isotp_is_rx_complete(isotp_ctx_t *ctx) { return ctx->rx_complete; }
u8 isotp_is_tx_complete(isotp_ctx_t *ctx) { return ctx->tx_complete; }
