#ifndef __ISOTP_H
#define __ISOTP_H

#include "sys.h"

/*======================== 配置区 ========================*/
#define ISOTP_MAX_MSG_LEN   4096    // 最大支持的消息长度
#define ISOTP_TX_BUF_SIZE   8       // CAN单帧最大数据长度
#define ISOTP_RX_TIMEOUT_MS 1000    // 接收CF/FC超时时间(ms)
#define ISOTP_TX_STMIN_MS   10      // 发送连续帧最小间隔(ms)
#define ISOTP_DEFAULT_BS    0       // 默认块大小(0=无限)
#define ISOTP_CTX_NUM   3       // ISO-TP channel count (one per RX CAN ID)

// ISO-TP PCI类型
#define PCI_SF  0x00  // Single Frame
#define PCI_FF  0x10  // First Frame
#define PCI_CF  0x20  // Consecutive Frame
#define PCI_FC  0x30  // Flow Control

// 流控参数
#define FC_CTS  0x00  // Clear To Send
#define FC_WT   0x01  // Wait
#define FC_OVFLW 0x02 // Overflow

// 状态机状态
typedef enum {
    ISOTP_IDLE = 0,
    ISOTP_RX_IN_PROGRESS,
    ISOTP_TX_WAIT_FC,
    ISOTP_TX_IN_PROGRESS
} isotp_state_t;

// 返回码
typedef enum {
    ISOTP_OK = 0,
    ISOTP_ERR_TIMEOUT,
    ISOTP_ERR_OVERFLOW,
    ISOTP_ERR_PCI,
    ISOTP_BUSY
} isotp_result_t;

// ISO-TP 上下文结构体
typedef struct {
    // 接收相关
    u8  rx_buf[ISOTP_MAX_MSG_LEN];
    u32 rx_total_len;
    u32 rx_cur_len;
    u8  rx_sn_expected;     // 期望的序列号 (0-F)
    
    // 发送相关
    const u8 *tx_data;
    u32 tx_total_len;
    u32 tx_cur_offset;
    u8  tx_sn;              // 当前发送序列号
    u8  tx_bs;              // 块大小
    u8  tx_stmin;           // STmin (ms)
    u8  tx_bs_count;        // 已发CF计数
    
    // 公共
    volatile isotp_state_t state;
    volatile u32 timeout_tick;  // 超时基准tick
    u32 can_id_tx;          // 发送CAN ID
    u32 can_id_rx;          // 接收CAN ID (用于过滤验证)
    u8  ide;                // 标准帧/扩展帧
    
    // 完成标志
    volatile u8 rx_complete;
    volatile u8 tx_complete;
    volatile isotp_result_t last_error;
} isotp_ctx_t;

// API函数声明
void isotp_init(isotp_ctx_t *ctx, u32 tx_id, u32 rx_id, u8 ide);
void isotp_feed_can_frame(isotp_ctx_t *ctx, u32 id, u8 ide, u8 *data, u8 len);
void isotp_poll(isotp_ctx_t *ctx);
isotp_result_t isotp_send(isotp_ctx_t *ctx, const u8 *data, u32 len);
u32 isotp_get_rx_data(isotp_ctx_t *ctx, u8 *out_buf, u32 max_len);
u8 isotp_is_rx_complete(isotp_ctx_t *ctx);
u8 isotp_is_tx_complete(isotp_ctx_t *ctx);

#endif
