/**
 ******************************************************************************
 * @file    ota_cnt.h
 * @brief   单计数器双跨页槽记录层 (APP 侧共享部分, AT24C02 布局 v3: 0x20 / 0x28)
 ******************************************************************************
 */

#ifndef _OTA_CNT_H
#define _OTA_CNT_H

#include "stm32f4xx.h"

#define OTA_CNT_SLOT_A_ADDR     0x20u
#define OTA_CNT_SLOT_B_ADDR     0x28u
#define OTA_CNT_MAX_VALID       7u

int8_t  OtaCnt_Read(uint8_t *out_c);
uint8_t OtaCnt_Write(uint8_t c);
int8_t  OtaCnt_Confirm(void);

#endif /* _OTA_CNT_H */
