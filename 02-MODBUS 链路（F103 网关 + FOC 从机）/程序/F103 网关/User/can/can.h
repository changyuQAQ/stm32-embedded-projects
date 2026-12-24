#ifndef __CAN_H
#define __CAN_H

#include "sys.h"

/* ==========================================================================
 * CAN1 —— PB8(RX) / PB9(TX)，部分重映射
 *   PA11/PA12 被板载 USB 占用，所以必须用 Remap1 -> PB8/PB9
 *   500 Kbps，扩展帧
 *
 * 发送是【非阻塞】的：网关主循环不能被 CAN 发送卡住，否则 485 事务会延迟。
 * CAN_TX_QUEUE_SIZE 必须是 2 的幂。
 * ==========================================================================*/
#define CAN_RX_QUEUE_SIZE   32      /* 接收环（必须是 2 的幂，用于掩码回绕） */
#define CAN_TX_QUEUE_SIZE   16      /* 发送环（2 的幂） */

typedef struct {
    u32 id;
    u8  ide;        /* CAN_Id_Standard / CAN_Id_Extended */
    u8  len;
    u8  data[8];
} can_msg_t;

extern volatile can_msg_t can_rx_queue[CAN_RX_QUEUE_SIZE];
extern volatile u8 can_rx_head;
extern volatile u8 can_rx_tail;

extern volatile can_msg_t can_tx_queue[CAN_TX_QUEUE_SIZE];
extern volatile u8 can_tx_head;
extern volatile u8 can_tx_tail;

#define CAN_RX_QUEUE_EMPTY()   (can_rx_head == can_rx_tail)
#define CAN_TX_QUEUE_EMPTY()   (can_tx_head == can_tx_tail)
#define CAN_RX_QUEUE_NEXT(p)   ((u8)(((p) + 1) & (CAN_RX_QUEUE_SIZE - 1)))
#define CAN_TX_QUEUE_NEXT(p)   ((u8)(((p) + 1) & (CAN_TX_QUEUE_SIZE - 1)))

/* 初始化 CAN1：(tsjw, tbs2, tbs1, brp) = 500Kbps @ APB1 36MHz */
u8  CAN1_Mode_Init(u8 tsjw, u8 tbs2, u8 tbs1, u16 brp, u8 mode);

/* 非阻塞发送：入队后立即返回。队列满返回 1 */
u8  CAN1_Post(u32 id, u8 ide, const u8 *data, u8 len);

/* 主循环调用：把队列里的帧推给硬件（一次推一帧，绝不等） */
void CAN1_TxPoll(void);

/* 查询方式收一帧（保留给调试用；正常路径走中断队列） */
u8  CAN1_Receive_Msg(u8 *buf);

/* 总线健康：返回 LEC / TEC / REC，便于判断链路问题 */
void CAN1_GetBusStatus(u8 *lec, u8 *tec, u8 *rec, u8 *boff);

/* 切换 CAN1 环回模式（1=内部环回，0=正常模式；仅用于自检） */
void CAN1_SetLoopback(u8 on);

/* 清空收发软件环形队列（仅在自检隔离残余流量时调用） */
void CAN1_ResetQueues(void);

extern volatile u32 can_rx_overflow;    /* 接收环溢出丢帧计数 */
extern volatile u32 can_tx_dropped;     /* 发送环满丢帧计数 */
extern volatile u32 can_tx_error;       /* 硬件仲裁/错误丢帧计数 */

#endif /* __CAN_H */
