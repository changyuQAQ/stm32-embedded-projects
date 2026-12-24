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

/**
 * @brief  硬件使能 + 复位 + 等待模块启动稳定
 */
void    esp8266_init(void);

/**
 * @brief  设置建链总时间预算 (ms_from_now=0 表示取消限制)
 */
void    esp8266_set_deadline_ms(uint32_t ms_from_now);

/**
 * @brief  按 EEPROM 中的 WiFi 配置拉起 STA/AP 网络与 TCP 服务器
 */
uint8_t esp8266_bringup(const WifiConfigHandle_t *cfg);

/**
 * @brief  向指定 TCP link 发送二进制报文 (AT+CIPSEND)
 */
uint8_t esp8266_send_link(uint8_t link_id, const uint8_t *data, uint16_t len);

#endif /* _BSP_ESP8266_H */
