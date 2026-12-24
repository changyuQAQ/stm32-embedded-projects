#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "lcd.h"
#include "key.h"
#include "can.h"
#include "iso_tp.h"
#include <stdio.h>


isotp_ctx_t g_isotp[ISOTP_CTX_NUM];


u8 test_tx_buf[] = "Hello ISO-TP! This is a multi-frame test message from STM32F407.";

int main(void)
{
    u8 rx_buf[256];
    u32 rx_len;

    Key_Init();
    delay_init(168);
    uart_init(115200);

    // CAN init: 500Kbps, normal mode
    CAN1_Mode_Init(CAN_SJW_1tq, CAN_BS2_6tq, CAN_BS1_7tq, 6, CAN_Mode_Normal);

    // Init ISO-TP channels (one per RX ID / frame type)CAN_Id_Standard 
    isotp_init(&g_isotp[0], 0x101, 0x102, CAN_Id_Extended);
    isotp_init(&g_isotp[1], 0x102, 0x103, CAN_Id_Extended);
	  isotp_init(&g_isotp[2], 0x103, 0x204, CAN_Id_Extended);

    printf("System Ready. ISO-TP Multi-Channel Initialized.\r\n");

    while (1)
    {
        /* 1. Route queued frames to the matching channel by (ID, frame type) */
        while (!CAN_RX_QUEUE_EMPTY())
        {
            can_msg_t *m = (can_msg_t *)&can_rx_queue[can_rx_tail];
            for (u8 ch = 0; ch < ISOTP_CTX_NUM; ch++)
            {
                if (m->ide == g_isotp[ch].ide && m->id == g_isotp[ch].can_id_rx)
                {
                    isotp_feed_can_frame(&g_isotp[ch], m->id, m->ide, (u8 *)m->data, m->len);
                    break;   // one frame belongs to exactly one channel
                }
            }
            can_rx_tail = (u8)((can_rx_tail + 1) & (CAN_RX_QUEUE_SIZE - 1));
        }

        /* 2. Run ISO-TP state machines for all channels */
        for (u8 ch = 0; ch < ISOTP_CTX_NUM; ch++)
            isotp_poll(&g_isotp[ch]);

        /* 3. Print + echo back per channel */
        for (u8 ch = 0; ch < ISOTP_CTX_NUM; ch++)
        {
            if (isotp_is_rx_complete(&g_isotp[ch]))
            {
                rx_len = isotp_get_rx_data(&g_isotp[ch], rx_buf, sizeof(rx_buf));
                printf("[RX ch%u] Len=%lu, Data=", ch, rx_len);
                rx_buf[rx_len] = 0;
                printf("%s\r\n", rx_buf);   // print as string (UTF-8 from PC)
                isotp_send(&g_isotp[ch], rx_buf, rx_len);
            }
        }
    }
}