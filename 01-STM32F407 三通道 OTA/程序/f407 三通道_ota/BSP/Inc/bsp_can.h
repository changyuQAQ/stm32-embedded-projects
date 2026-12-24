/**
 ******************************************************************************
 * @file    bsp_can.h
 * @brief   CAN1 驱动 (PA11/PA12)
 *
 *  接收: FIFO0 中断 -> can_rx_queue 环形队列 (主循环取走)
 *  发送: CAN1_Send_Msg()
 *  硬件滤波器按 SYSTEM/ota_proto.h 的 OTA_CAN_RX_ID + OTA_CAN_IDE_EXT 精确过滤,
 *  远程帧(RTR)在中断内直接丢弃。
 ******************************************************************************
 */

#ifndef _BSP_CAN_H
#define _BSP_CAN_H

#include "stm32f4xx.h"

/* CAN 接收环形队列深度 (必须为 2 的幂) */
#define CAN_RX_QUEUE_SIZE       64u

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
