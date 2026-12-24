/**
 ******************************************************************************
 * @file    boot_xmodem.c
 * @brief   自包含 Xmodem-1K (1024 B/包) 接收状态机实现
 ******************************************************************************
 */

#include "boot_xmodem.h"
#include "ota_proto.h"
#include "bsp_clock.h"
#include <stdio.h>

#define XM_STX                  OTA_XM_STX
#define XM_SOH                  0x01u
#define XM_EOT                  OTA_XM_EOT
#define XM_CAN                  0x18u
#define XM_ACK                  OTA_XM_ACK
#define XM_NAK                  OTA_XM_NAK

#define XM_DATA                 OTA_XM_PACKET_SIZE
#define XM_FRAME_SIZE           (1u + 1u + 1u + XM_DATA + 2u)   /* 1029 */

#define XM_POLL_CHAR            OTA_XM_POLL_CHAR
#define XM_POLL_INTERVAL_MS     100u

/* +1 预留给 uart_take() 的结尾 '\0', 避免把最后一个 CRC 字节截断 (栈仅 0x400, 放静态区) */
static uint8_t      s_xm_buf[XM_FRAME_SIZE + 1u];
static uint16_t     s_xm_got      = 0u;
static uint32_t     s_xm_packets  = 0u;
static uint8_t      s_xm_last_seq = 0u;
static uint8_t      s_xm_polling  = 0u;
static uint32_t     s_xm_poll_tick = 0u;
static ota_writer_t *s_xm_writer  = NULL;
static boot_xm_io_t  s_xm_io;

static void xmodem_ack(void)
{
    s_xm_io.send_byte(XM_ACK);
}

static void xmodem_nak(void)
{
    s_xm_io.send_byte(XM_NAK);
}

static uint16_t xmodem_recv_frame(void)
{
    if (s_xm_io.take_frame != NULL) {
        return s_xm_io.take_frame(s_xm_buf, (uint16_t)sizeof(s_xm_buf));
    }

    if (s_xm_got == 0u) {
        uint16_t n = s_xm_io.read_stream(&s_xm_buf[0], (uint16_t)XM_FRAME_SIZE);
        if (n == 0u) {
            return 0u;
        }
        s_xm_got = n;
    }

    /* 单字节控制帧 (EOT/CAN) 立即定性, 不等满 1029 字节 */
    if ((s_xm_buf[0] == XM_EOT) || (s_xm_buf[0] == XM_CAN)) {
        return s_xm_got;
    }

    while (s_xm_got < XM_FRAME_SIZE) {
        uint16_t n = s_xm_io.read_stream(&s_xm_buf[s_xm_got],
                                         (uint16_t)(XM_FRAME_SIZE - s_xm_got));
        if (n == 0u) {
            return 0u;
        }
        s_xm_got = (uint16_t)(s_xm_got + n);
    }

    return s_xm_got;
}

static void xmodem_on_data_frame(uint16_t frame_len)
{
    uint8_t  seq     = s_xm_buf[1];
    uint8_t  seq_inv = s_xm_buf[2];
    uint16_t crc_val;
    uint16_t crc_recv;

    if ((frame_len != XM_FRAME_SIZE) || (s_xm_buf[0] != XM_STX)) {
        xmodem_nak();
        return;
    }

    crc_val  = Xmodem_Crc16(&s_xm_buf[3], (uint16_t)XM_DATA);
    crc_recv = (uint16_t)(((uint16_t)s_xm_buf[XM_FRAME_SIZE - 2u] << 8) |
                          s_xm_buf[XM_FRAME_SIZE - 1u]);

    if (((uint8_t)(seq + seq_inv) != 0xFFu) || (crc_val != crc_recv)) {
        xmodem_nak();
        return;
    }

    /* 重传包 (上一包 ACK 丢失): 仅补 ACK, 绝不重复落盘 */
    if ((s_xm_packets > 0u) && (seq == s_xm_last_seq)) {
        xmodem_ack();
        return;
    }

    /* 铁律: 先落盘完成再发 ACK, 避免写 Flash 期间漏收下一包 */
    if (OtaWriter_Put(s_xm_writer, &s_xm_buf[3], (uint16_t)XM_DATA) != OTA_OK) {
        xmodem_nak();
        return;
    }

    s_xm_last_seq = seq;
    s_xm_packets++;
    s_xm_polling = 0u;
    xmodem_ack();

    if ((s_xm_packets & 0x0Fu) == 0u) {
        printf("recv %lu/%lu bytes\r\n",
               (unsigned long)(s_xm_packets * XM_DATA),
               (unsigned long)s_xm_writer->size);
    }
}

void Xmodem_Start(ota_writer_t *writer, const boot_xm_io_t *io)
{
    s_xm_writer    = writer;
    s_xm_io        = *io;
    s_xm_got       = 0u;
    s_xm_packets   = 0u;
    s_xm_last_seq  = 0u;
    s_xm_polling   = 1u;
    s_xm_poll_tick = GetTick();
}

void Xmodem_Cancel(void)
{
    s_xm_got     = 0u;
    s_xm_polling = 0u;
    s_xm_writer  = NULL;
}

uint32_t Xmodem_GetPackets(void)
{
    return s_xm_packets;
}

boot_xm_result_t Xmodem_Poll(void)
{
    uint16_t         frame_len;
    boot_xm_result_t res = XM_RES_BUSY;

    if (s_xm_writer == NULL) {
        return XM_RES_CANCELLED;
    }

    frame_len = xmodem_recv_frame();

    /* 周期发 'C' 催主机发首包, 收到第一帧有效数据后自动停止 */
    if (s_xm_polling != 0u) {
        if ((uint32_t)(GetTick() - s_xm_poll_tick) >= XM_POLL_INTERVAL_MS) {
            s_xm_poll_tick = GetTick();
            s_xm_io.send_byte(XM_POLL_CHAR);
        }
    }

    if (frame_len == 0u) {
        return XM_RES_BUSY;
    }

    if (s_xm_buf[0] == XM_STX) {
        xmodem_on_data_frame(frame_len);
    } else if (s_xm_buf[0] == XM_EOT) {
        /* 先 ACK 让主机立即退出, 防止大备份块 CRC 校验超过主机 1s 超时 */
        xmodem_ack();
        s_xm_polling = 0u;
        res = XM_RES_DONE;
    } else if (s_xm_buf[0] == XM_CAN) {
        printf("host cancelled the transfer\r\n");
        s_xm_polling = 0u;
        res = XM_RES_CANCELLED;
    } else if (s_xm_buf[0] == XM_SOH) {
        printf("128B packet not supported, please use 1024B\r\n");
        xmodem_nak();
    } else {
        xmodem_nak();
    }

    s_xm_got = 0u;
    return res;
}

uint16_t Xmodem_Crc16(const uint8_t *data, uint16_t datalen)
{
    uint8_t  i;
    uint16_t crc  = 0x0000u;
    uint16_t poly = 0x1021u;

    while (datalen-- > 0u) {
        crc = (uint16_t)(((uint16_t)(*data) << 8) ^ crc);
        for (i = 0u; i < 8u; i++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ poly) : (uint16_t)(crc << 1);
        }
        data++;
    }

    return crc;
}
