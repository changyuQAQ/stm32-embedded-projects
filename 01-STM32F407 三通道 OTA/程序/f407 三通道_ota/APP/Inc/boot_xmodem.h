/**
 ******************************************************************************
 * @file    boot_xmodem.h
 * @brief   自包含 Xmodem-1K (1024 B/包, STX=0x02) 接收状态机
 *
 *  设计铁律:
 *    1) 仅支持 1024 B STX 帧 (不兼容 128 B SOH, 收到即回 NAK);
 *    2) 必须先 OtaWriter_Put() 落盘完成再回 ACK (防止写 Flash 期间丢下包);
 *    3) 接收期间由调用方保证 console_mirror = 0 (避免文本污染二进制流);
 *    4) 单字节 EOT 立即回 ACK 并返回 XM_RES_DONE 交由上层校验与提交。
 ******************************************************************************
 */

#ifndef _BOOT_XMODEM_H
#define _BOOT_XMODEM_H

#include "stm32f4xx.h"
#include "ota_writer.h"

typedef enum {
    XM_RES_BUSY = 0,        /* 仍在接收中 */
    XM_RES_DONE,            /* 收到 EOT 并已回 ACK, 等待上层 OtaWriter_End + 提交 */
    XM_RES_CANCELLED        /* 主机发 CAN(0x18) 取消 */
} boot_xm_result_t;

typedef struct {
    /* 二选一: 帧模式(USART1: uart_take) 设 take_frame; 流模式(WiFi: Wifi_Link_Read) 设 read_stream */
    uint16_t (*take_frame)(uint8_t *buf, uint16_t max_len);
    uint16_t (*read_stream)(uint8_t *buf, uint16_t max_len);
    void     (*send_byte)(uint8_t ch);
} boot_xm_io_t;

void             Xmodem_Start(ota_writer_t *writer, const boot_xm_io_t *io);
void             Xmodem_Cancel(void);
boot_xm_result_t Xmodem_Poll(void);
uint32_t         Xmodem_GetPackets(void);
uint16_t         Xmodem_Crc16(const uint8_t *data, uint16_t datalen);

#endif /* _BOOT_XMODEM_H */
