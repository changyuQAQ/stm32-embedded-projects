/**
 ******************************************************************************
 * @file    iso_tp.h
 * @brief   ISO-TP (ISO 15765-2) 分段传输协议
 *          移植自 OTA-main/F407 CAN/HARDWARE/CAN/iso_tp.c(原正点原子工程),
 *          改动: 时间基准改用 bsp_clock 的 GetTick(),
 *                最大消息长度按 CAN 升级的 1KB 数据块设定
 ******************************************************************************
 */

#ifndef _ISO_TP_H
#define _ISO_TP_H

#include "stm32f4xx.h"

/*======================== 配置区 ========================*/
#define ISOTP_MAX_MSG_LEN   1100    /* 最大消息长度: 1KB数据 + 命令头 */
#define ISOTP_TX_BUF_SIZE   8       /* CAN单帧最大数据长度 */
#define ISOTP_RX_TIMEOUT_MS 1000    /* 接收CF/FC超时时间(ms) */

/* STmin(连续帧最小间隔)
 * ★ 2026-10-28 定稿: 改回 0(不要间隔)。
 *   之前为了跑稳定性测试故意放宽到 TX=10ms / FC=5ms —— 上位机每发一帧都要等,
 *   一个 1KB 块约 147 帧, 光等待就 0.7s, 896KB 得十几分钟。
 *   现在 0: 全速发, 由 CAN 总线本身(500K, 约 260µs/帧)和 USB-CAN 的发送耗时兜底;
 *   板子这边 64 帧接收队列 + 主循环 1ms 排空跟得上(上位机是"整块发完再等 ACK",
 *   板子写 Flash 时总线上没有下一块)。
 *   ★ 若现场出现"包 N 重发 5 次仍失败", 先查线束/120R 终端电阻; 还不行再把
 *     FC 那行改成 1~2 回退, 不要直接跳回 5。
 */
#define ISOTP_TX_STMIN_MS   0       /* 本端发送连续帧最小间隔(ms) */
#define ISOTP_FC_STMIN_MS   0       /* 回复给对方的STmin: 0 = 不等待, 全速收 */
#define ISOTP_DEFAULT_BS    0       /* 默认块大小(0=无限) */

/* ISO-TP PCI类型 */
#define PCI_SF  0x00  /* 单帧 */
#define PCI_FF  0x10  /* 首帧 */
#define PCI_CF  0x20  /* 连续帧 */
#define PCI_FC  0x30  /* 流控帧 */

/* 流控参数 */
#define FC_CTS   0x00 /* 继续发送 */
#define FC_WT    0x01 /* 等待 */
#define FC_OVFLW 0x02 /* 溢出 */

/* 状态机状态 */
typedef enum {
    ISOTP_IDLE = 0,
    ISOTP_RX_IN_PROGRESS,
    ISOTP_TX_WAIT_FC,
    ISOTP_TX_IN_PROGRESS
} isotp_state_t;

/* 返回码 */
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
    uint8_t  rx_buf[ISOTP_MAX_MSG_LEN];
    uint32_t rx_total_len;
    uint32_t rx_cur_len;
    uint8_t  rx_sn_expected;        /* 期望的序列号(0~F) */

    /* 发送相关 */
    const uint8_t *tx_data;
    uint32_t tx_total_len;
    uint32_t tx_cur_offset;
    uint8_t  tx_sn;                 /* 当前发送序列号 */
    uint8_t  tx_bs;                 /* 块大小 */
    uint8_t  tx_stmin;              /* STmin(ms) */
    uint8_t  tx_bs_count;           /* 已发CF计数 */

    /* 公共 */
    volatile isotp_state_t state;
    volatile uint32_t timeout_tick; /* 超时基准tick */
    uint32_t can_id_tx;             /* 发送CAN ID */
    uint32_t can_id_rx;             /* 接收CAN ID */
    uint8_t  ide;                   /* 标准帧/扩展帧 */

    /* 完成标志 */
    volatile uint8_t rx_complete;
    volatile uint8_t tx_complete;
    volatile isotp_result_t last_error;
} isotp_ctx_t;

/* API函数声明 */
void           isotp_init(isotp_ctx_t *ctx, uint32_t tx_id, uint32_t rx_id, uint8_t ide);
void           isotp_feed_can_frame(isotp_ctx_t *ctx, uint32_t id, uint8_t ide, uint8_t *data, uint8_t len);
void           isotp_poll(isotp_ctx_t *ctx);
isotp_result_t isotp_send(isotp_ctx_t *ctx, const uint8_t *data, uint32_t len);
uint32_t       isotp_get_rx_data(isotp_ctx_t *ctx, uint8_t *out_buf, uint32_t max_len);
uint8_t        isotp_is_rx_complete(isotp_ctx_t *ctx);

#endif /* _ISO_TP_H */
