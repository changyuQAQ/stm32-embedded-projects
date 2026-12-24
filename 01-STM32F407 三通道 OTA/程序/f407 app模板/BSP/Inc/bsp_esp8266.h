/**
 ******************************************************************************
 * @file    bsp_esp8266.h
 * @brief   ESP8266 AT 驱动: 硬件使能/复位、STA/AP 组网、TCP Server、二进制发送
 *
 *  硬件接线:
 *    USART3 PB10(TX) -> 模块 URXD, PB11(RX) <- 模块 UTXD
 *    PF6 -> CH_PD (高电平使能), PC0 -> RST (低电平复位)
 ******************************************************************************
 */

#ifndef _BSP_ESP8266_H
#define _BSP_ESP8266_H

#include "stm32f4xx.h"
#include "bsp_at24c02.h"

void    esp8266_init(void);
uint8_t esp8266_bringup(const WifiConfigHandle_t *cfg);
uint8_t esp8266_send_link(uint8_t link_id, const uint8_t *data, uint16_t len);

#endif /* _BSP_ESP8266_H */
