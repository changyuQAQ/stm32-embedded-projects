/**
 ******************************************************************************
 * @file    bsp_can.c
 * @brief   CAN1 驱动实现 (PA11/PA12, 精确 ID/IDE 滤波 + 环形接收队列)
 ******************************************************************************
 */

#include "bsp_can.h"
#include "ota_proto.h"
#include <string.h>

volatile can_msg_t can_rx_queue[CAN_RX_QUEUE_SIZE];
volatile uint8_t   can_rx_head = 0u;
volatile uint8_t   can_rx_tail = 0u;

static void CAN1_CalcFilter(uint16_t *id_high, uint16_t *id_low,
                            uint16_t *mask_high, uint16_t *mask_low)
{
#if (OTA_CAN_IDE_EXT != 0)
    *id_high   = (uint16_t)((OTA_CAN_RX_ID >> 13) & 0xFFFFu);
    *id_low    = (uint16_t)(((OTA_CAN_RX_ID & 0x1FFFu) << 3) | 0x04u);
#else
    *id_high   = (uint16_t)((OTA_CAN_RX_ID & 0x7FFu) << 5);
    *id_low    = 0x0000u;
#endif

    *mask_high = 0xFFFFu;
    *mask_low  = 0xFFFCu;
}

uint8_t CAN1_Mode_Init(uint8_t tsjw, uint8_t tbs2, uint8_t tbs1, uint16_t brp, uint8_t mode)
{
    GPIO_InitTypeDef      GPIO_InitStructure;
    CAN_InitTypeDef       CAN_InitStructure;
    CAN_FilterInitTypeDef CAN_FilterInitStructure;
    NVIC_InitTypeDef      NVIC_InitStructure;

    can_rx_head = 0u;
    can_rx_tail = 0u;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_11 | GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource11, GPIO_AF_CAN1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource12, GPIO_AF_CAN1);

    CAN_InitStructure.CAN_TTCM      = DISABLE;
    CAN_InitStructure.CAN_ABOM      = ENABLE;
    CAN_InitStructure.CAN_AWUM      = DISABLE;
    CAN_InitStructure.CAN_NART      = ENABLE;
    CAN_InitStructure.CAN_RFLM      = DISABLE;
    CAN_InitStructure.CAN_TXFP      = DISABLE;
    CAN_InitStructure.CAN_Mode      = mode;
    CAN_InitStructure.CAN_SJW       = tsjw;
    CAN_InitStructure.CAN_BS1       = tbs1;
    CAN_InitStructure.CAN_BS2       = tbs2;
    CAN_InitStructure.CAN_Prescaler = brp;
    CAN_Init(CAN1, &CAN_InitStructure);

    CAN1_CalcFilter(&CAN_FilterInitStructure.CAN_FilterIdHigh,
                    &CAN_FilterInitStructure.CAN_FilterIdLow,
                    &CAN_FilterInitStructure.CAN_FilterMaskIdHigh,
                    &CAN_FilterInitStructure.CAN_FilterMaskIdLow);

    CAN_FilterInitStructure.CAN_FilterNumber         = 0;
    CAN_FilterInitStructure.CAN_FilterMode           = CAN_FilterMode_IdMask;
    CAN_FilterInitStructure.CAN_FilterScale          = CAN_FilterScale_32bit;
    CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;
    CAN_FilterInitStructure.CAN_FilterActivation     = ENABLE;
    CAN_FilterInit(&CAN_FilterInitStructure);

    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = CAN1_RX0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    return 0u;
}

void CAN1_RxIrqHandler(void)
{
    CanRxMsg rx;

    if (CAN_GetITStatus(CAN1, CAN_IT_FMP0) != RESET) {
        CAN_Receive(CAN1, CAN_FIFO0, &rx);

        if (rx.RTR == CAN_RTR_Remote) {
            return;
        }

        {
            uint8_t next = (uint8_t)((can_rx_head + 1u) & (CAN_RX_QUEUE_SIZE - 1u));

            if (next != can_rx_tail) {
                uint8_t i;

                can_rx_queue[can_rx_head].id  = (rx.IDE == CAN_Id_Extended) ? rx.ExtId : rx.StdId;
                can_rx_queue[can_rx_head].ide = (uint8_t)rx.IDE;
                can_rx_queue[can_rx_head].len = rx.DLC;
                for (i = 0u; i < rx.DLC; i++) {
                    can_rx_queue[can_rx_head].data[i] = rx.Data[i];
                }
                can_rx_head = next;
            }
        }
    }
}

uint8_t CAN1_Send_Msg(uint32_t id, uint8_t ide, uint8_t *msg, uint8_t len)
{
    CanTxMsg TxMessage;
    uint8_t  mbox;
    uint16_t wait;

    if (len > 8u) {
        return 1u;
    }

    TxMessage.RTR = CAN_RTR_Data;
    TxMessage.DLC = len;

    if (ide == CAN_Id_Extended) {
        TxMessage.ExtId = id;
        TxMessage.IDE   = CAN_Id_Extended;
    } else {
        TxMessage.StdId = id;
        TxMessage.IDE   = CAN_Id_Standard;
    }

    memcpy(TxMessage.Data, msg, len);
    mbox = CAN_Transmit(CAN1, &TxMessage);

    for (wait = 0u; (wait < 0xFFFu) && (CAN_TransmitStatus(CAN1, mbox) == CAN_TxStatus_Failed); wait++) {
    }

    return (wait >= 0xFFFu) ? 1u : 0u;
}
