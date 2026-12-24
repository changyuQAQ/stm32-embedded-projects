/**
 ******************************************************************************
 * @file    bsp_can.h
 * @brief   CAN1 驱动 (PA11/PA12, 可选 CAN BL 升级触发用)
 *
 *  说明:
 *    - 当 APP_USE_CAN == 0 (默认) 时, 本驱动不参与链接 (OneElfS 自动裁剪),
 *      不占用 Flash / RAM, 也不初始化 PA11/PA12 或 CAN1。
 *    - 硬件滤波器按 SYSTEM/ota_proto.h 的 OTA_CAN_RX_ID + OTA_CAN_IDE_EXT 精确过滤,
 *      远程帧(RTR)在中断内直接丢弃。
 ******************************************************************************
 */

#ifndef _BSP_CAN_H
#define _BSP_CAN_H

#include "stm32f4xx.h"

/* CAN 接收环形队列深度 (必须为 2 的幂; APP 仅处理单帧 PING/IDENT, 16 槽足够) */
#define CAN_RX_QUEUE_SIZE       16u

typedef struct {
    uint32_t id;
    uint8_t  ide;
    uint8_t  len;
    uint8_t  data[8];
} can_msg_t;

extern volatile can_msg_t can_rx_queue[CAN_RX_QUEUE_SIZE];
extern volatile uint8_t   can_rx_head;
extern volatile uint8_t   can_rx_tail;

#define CAN_RX_QUEUE_EMPTY()    (can_rx_head == can_rx_tail)

uint8_t CAN1_Mode_Init(uint8_t tsjw, uint8_t tbs2, uint8_t tbs1, uint16_t brp, uint8_t mode);
uint8_t CAN1_Send_Msg(uint32_t id, uint8_t ide, uint8_t *msg, uint8_t len);
void    CAN1_RxIrqHandler(void);

#endif /* _BSP_CAN_H */
