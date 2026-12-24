#ifndef __ISOTP_H
#define __ISOTP_H

#include "sys.h"

/* ==========================================================================
 * ISO-TP (ISO 15765-2) —— 从 "CAN/F103 CAN" 工程移植
 *
 *   本文件与源工程保持协议行为一致，只有两处工程适配：
 *     1) 底层发送改为网关的 CAN1_Post()（非阻塞入队），
 *        原工程用的是阻塞式 CAN1_Send_Msg()——网关主循环不能被 CAN 卡住，
 *        否则 485 事务会被拖慢。
 *     2) 发送失败（发送环满）不再静默丢弃，而是返回 ISOTP_BUSY 让上层重试。
 *        原实现在 isotp_send() 的 SF 分支里没看返回值，环满时会假报成功。
 *
 *   PCI 类型（首字节高 4 位）：
 *     0x0N  SF  单帧，N=数据长度(1~7)
 *     0x1H  FF  首帧，H+下一字节=12 位总长度，数据 6 字节
 *     0x2N  CF  连续帧，N=序号(1,2,...0 循环)，数据 7 字节
 *     0x3N  FC  流控帧，N=0继续/1等待/2溢出，后跟 BS、STmin
 *
 *   ★ rx_state / tx_state 必须分开（原工程合用一个 state，网关上行不通）：
 *     网关是"收请求 + 发应答"同时进行的双向通道。PC 发来 7 字节 SF 请求时，
 *     网关可能正处在 TX_WAIT_FC / TX_IN_PROGRESS（应答还在分片发送）。
 *     合用一个 state 的话，收 SF 那一句 `state = IDLE` 会把发送状态一起清掉，
 *     于是首帧之后剩余的连续帧永远不再发出——现场表现就是 PC 回完流控就断了。
 * ==========================================================================*/

/* F103 RAM 有限，最大消息长度限制在 256 字节 */
#define ISOTP_MAX_MSG_LEN   256
#define ISOTP_TX_BUF_SIZE   8
#define ISOTP_RX_TIMEOUT_MS 1000
#define ISOTP_TX_STMIN_MS   10
#define ISOTP_DEFAULT_BS    0
#define ISOTP_CTX_NUM       3

/* ISO-TP PCI 类型定义 */
#define PCI_SF  0x00
#define PCI_FF  0x10
#define PCI_CF  0x20
#define PCI_FC  0x30

/* 流控制类型 */
#define FC_CTS   0x00
#define FC_WT    0x01
#define FC_OVFLW 0x02

/* 状态机状态 */
typedef enum {
    ISOTP_IDLE = 0,
    ISOTP_RX_IN_PROGRESS,
    ISOTP_TX_WAIT_FC,
    ISOTP_TX_IN_PROGRESS
} isotp_state_t;

/* 返回值 */
typedef enum {
    ISOTP_OK = 0,
    ISOTP_ERR_TIMEOUT,
    ISOTP_ERR_OVERFLOW,
    ISOTP_ERR_PCI,
    ISOTP_BUSY
} isotp_result_t;

/* ISO-TP 上下文结构体 */
typedef struct {
    /* 接收相关 */
    u8  rx_buf[ISOTP_MAX_MSG_LEN];
    u32 rx_total_len;
    u32 rx_cur_len;
    u8  rx_sn_expected;
    volatile isotp_state_t rx_state;     /* 只取 IDLE / RX_IN_PROGRESS */
    volatile u32 rx_tick;

    /* 发送相关 */
    const u8 *tx_data;
    u32 tx_total_len;
    u32 tx_cur_offset;
    u8  tx_sn;
    u8  tx_bs;
    u8  tx_stmin;
    u8  tx_bs_count;
    volatile isotp_state_t tx_state;     /* 只取 IDLE / TX_WAIT_FC / TX_IN_PROGRESS */
    volatile u32 tx_tick;

    /* 控制 */
    u32 can_id_tx;
    u32 can_id_rx;
    u8  ide;

    /* 完成标志 */
    volatile u8 rx_complete;
    volatile u8 tx_complete;
    volatile isotp_result_t last_error;
} isotp_ctx_t;

/* API */
void isotp_init(isotp_ctx_t *ctx, u32 tx_id, u32 rx_id, u8 ide);
void isotp_feed_can_frame(isotp_ctx_t *ctx, u32 id, u8 ide, u8 *data, u8 len);
void isotp_poll(isotp_ctx_t *ctx);
isotp_result_t isotp_send(isotp_ctx_t *ctx, const u8 *data, u32 len);
u32 isotp_get_rx_data(isotp_ctx_t *ctx, u8 *out_buf, u32 max_len);
u8 isotp_is_rx_complete(isotp_ctx_t *ctx);
u8 isotp_is_tx_complete(isotp_ctx_t *ctx);

#endif /* __ISOTP_H */
