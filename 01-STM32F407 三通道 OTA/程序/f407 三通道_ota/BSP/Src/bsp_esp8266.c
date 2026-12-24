/**
 ******************************************************************************
 * @file    bsp_esp8266.c
 * @brief   ESP8266 AT 驱动实现 (共享单一静态 AT 接收缓冲, 节省 3 KB RAM)
 ******************************************************************************
 */

#include "bsp_esp8266.h"
#include "bsp_usart3.h"
#include "bsp_clock.h"
#include "bsp_iwdg.h"
#include "wifi_config.h"
#include <stdio.h>
#include <string.h>

/* 全局建链截止时刻 (0 = 不限制) */
static uint32_t s_deadline = 0u;

/* 共享 AT 帧接收缓冲 (wait_for 与 print_ip 串行调用, 共用一份省 3 KB RAM) */
static char     s_at_frame[UART3_RX_BUF_SIZE + 1u];

void esp8266_set_deadline_ms(uint32_t ms_from_now)
{
    s_deadline = (ms_from_now == 0u) ? 0u : (GetTick() + ms_from_now);
}

static uint32_t esp8266_clamp_timeout(uint32_t timeout)
{
    int32_t left;

    if (s_deadline == 0u) {
        return timeout;
    }

    left = (int32_t)(s_deadline - GetTick());
    if (left <= 0) {
        return 0u;
    }

    return ((uint32_t)left < timeout) ? (uint32_t)left : timeout;
}

static uint8_t esp8266_wait_for(const char *ack, uint32_t timeout)
{
    uint32_t start = GetTick();
    int      len;

    timeout = esp8266_clamp_timeout(timeout);

    while ((uint32_t)(GetTick() - start) < timeout) {
        Bsp_Iwdg_Feed();
        len = UART_GetFrameRaw(s_at_frame, (int)sizeof(s_at_frame) - 1);
        if (len > 0) {
            char *hit;
            char *ipd;
            char  saved = 0;

            s_at_frame[len] = '\0';

            /* 仅在 "+IPD," 之前查找 AT 应答, 避免二进制载荷误匹配 */
            ipd = strstr(s_at_frame, "+IPD,");
            if (ipd != NULL) {
                saved = *ipd;
                *ipd  = '\0';
            }

            hit = strstr(s_at_frame, ack);

            if (ipd != NULL) {
                *ipd = saved;
            }

            if (hit != NULL) {
                int used = (int)(hit - s_at_frame) + (int)strlen(ack);

                if (used < len) {
                    UART_PushBack(s_at_frame + used, len - used);
                }
                return 1u;
            }

            UART_PushBack(s_at_frame, len);
        }
    }

    return 0u;
}

static uint8_t esp8266_send_cmd(const char *cmd, const char *ack, uint32_t timeout)
{
    UART_Reset();
    USART3_SendString(cmd);
    USART3_SendString("\r\n");
    return esp8266_wait_for(ack, timeout);
}

static uint8_t esp8266_server_start(uint16_t port)
{
    char cmd[24];

    if (!esp8266_send_cmd("AT+CIPMUX=1", "OK", 3000u)) {
        printf("CIPMUX FAIL\r\n");
        return 0u;
    }

    sprintf(cmd, "AT+CIPSERVER=1,%d", port);
    if (!esp8266_send_cmd(cmd, "OK", 3000u)) {
        printf("CIPSERVER FAIL\r\n");
        return 0u;
    }

    printf("TCP server listening :%d\r\n", port);
    return 1u;
}

static void esp8266_print_ip(void)
{
    uint32_t start = GetTick();
    int      len;

    UART_Reset();
    USART3_SendString("AT+CIFSR\r\n");

    while ((uint32_t)(GetTick() - start) < 3000u) {
        Bsp_Iwdg_Feed();
        len = UART_GetFrameRaw(s_at_frame, (int)sizeof(s_at_frame) - 1);
        if (len > 0) {
            char *p;
            char *q;
            char *e;

            s_at_frame[len] = '\0';
            p = strstr(s_at_frame, "STAIP");
            if (p == NULL) {
                continue;
            }
            q = strchr(p, '"');
            if (q == NULL) {
                break;
            }
            e = strchr(q + 1, '"');
            if (e != NULL) {
                *e = '\0';
            }
            printf("Board STAIP: %s\r\n", q + 1);
            return;
        }
    }

    printf("Board STAIP: unknown (CIFSR no answer)\r\n");
}

static uint8_t esp8266_mdns_start(void)
{
#if WIFI_MDNS_ENABLE
    char cmd[96];

    sprintf(cmd, "AT+MDNS=1,\"%s\",\"%s\",%d",
            WIFI_MDNS_HOSTNAME, WIFI_MDNS_SERVICE, WIFI_MDNS_PORT);

    if (!esp8266_send_cmd(cmd, "OK", 3000u)) {
        printf("MDNS FAIL (opmode/AT firmware?)\r\n");
        return 0u;
    }
    printf("mDNS up: %s.local:%d (connect by name, no IP needed)\r\n",
           WIFI_MDNS_HOSTNAME, WIFI_MDNS_PORT);
    return 1u;
#else
    return 0u;
#endif
}

static uint8_t esp8266_sta_setup(const char *ssid, const char *pwd)
{
    char    cmd[160];
    uint8_t i;

    if (!esp8266_send_cmd("AT+CWMODE=1", "OK", 3000u)) {
        printf("CWMODE=1 FAIL\r\n");
        return 0u;
    }
    Delay_ms(200u);

    if (!esp8266_send_cmd("AT+CIPSTA=\"0.0.0.0\"", "OK", 2000u)) {
        (void)esp8266_send_cmd("AT+CIPSTA_CUR=\"0.0.0.0\"", "OK", 2000u);
    }
    if (!esp8266_send_cmd("AT+CWDHCP=1,1", "OK", 2000u)) {
        (void)esp8266_send_cmd("AT+CWDHCP_CUR=1,1", "OK", 2000u);
    }
    printf("static STAIP cleared, STA DHCP on\r\n");
    Delay_ms(200u);

    for (i = 0u; i < WIFI_JOIN_RETRY_TIMES; i++) {
        sprintf(cmd, "AT+CWJAP=\"%s\",\"%s\"", ssid, pwd);
        printf("Join AP \"%s\" (%d/%d)\r\n", ssid, (int)i + 1, WIFI_JOIN_RETRY_TIMES);

        if (esp8266_send_cmd(cmd, "OK", WIFI_JOIN_WAIT_MS)) {
            printf("Join AP OK\r\n");
            esp8266_print_ip();
            (void)esp8266_mdns_start();
            return esp8266_server_start(WIFI_TCP_SERVER_PORT);
        }
    }

    printf("Join AP FAIL\r\n");
    return 0u;
}

static uint8_t esp8266_ap_setup(const char *ssid, const char *pwd)
{
    char    cmd[160];
    uint8_t ecn;

    if (!esp8266_send_cmd("AT+CWMODE=2", "OK", 3000u)) {
        printf("CWMODE=2 FAIL\r\n");
        return 0u;
    }
    Delay_ms(200u);

    ecn = (strlen(pwd) >= 8u) ? WIFI_AP_ECN_WPA2 : WIFI_AP_ECN_OPEN;
    sprintf(cmd, "AT+CWSAP=\"%s\",\"%s\",%d,%d", ssid, pwd, WIFI_AP_CHANNEL, (int)ecn);

    if (!esp8266_send_cmd(cmd, "OK", 5000u)) {
        printf("CWSAP FAIL\r\n");
        return 0u;
    }

    printf("AP created: \"%s\" ecn=%d (connect phone/PC to it)\r\n", ssid, (int)ecn);
    printf("note: ESP8266 SoftAP does not support mDNS, connect to 192.168.4.1\r\n");
    return esp8266_server_start(WIFI_TCP_SERVER_PORT);
}

void esp8266_init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOF, ENABLE);

    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_0;
    GPIO_Init(GPIOC, &GPIO_InitStruct);
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_6;
    GPIO_Init(GPIOF, &GPIO_InitStruct);

    Bsp_Iwdg_Feed();
    GPIO_SetBits(GPIOF, GPIO_Pin_6);
    Delay_ms(500u);

    Bsp_Iwdg_Feed();
    GPIO_ResetBits(GPIOC, GPIO_Pin_0);
    Delay_ms(500u);
    GPIO_SetBits(GPIOC, GPIO_Pin_0);

    Bsp_Iwdg_Feed();
    Delay_ms(WIFI_MODULE_BOOT_MS);
    Bsp_Iwdg_Feed();
}

uint8_t esp8266_bringup(const WifiConfigHandle_t *cfg)
{
    if (cfg->mode == WIFI_MODE_STA) {
        if (cfg->ssid[0] == '\0') {
            printf("SSID empty, abort\r\n");
            return 0u;
        }
        return esp8266_sta_setup(cfg->ssid, cfg->pwd);
    }

    if (cfg->mode == WIFI_MODE_AP) {
        if (cfg->ssid[0] == '\0') {
            printf("AP SSID empty, abort\r\n");
            return 0u;
        }
        return esp8266_ap_setup(cfg->ssid, cfg->pwd);
    }

    printf("Invalid wifi mode: %d\r\n", (int)cfg->mode);
    return 0u;
}

uint8_t esp8266_send_link(uint8_t link_id, const uint8_t *data, uint16_t len)
{
    char cmd[32];

    /* 只清接收缓冲, 严禁清退回流(可能存着下一帧 +IPD) */
    UART_FlushRx();
    sprintf(cmd, "AT+CIPSEND=%d,%d\r\n", (int)link_id, (int)len);
    USART3_SendString(cmd);

    if (!esp8266_wait_for(">", WIFI_TX_PROMPT_WAIT_MS)) {
        printf("CIPSEND no '>'\r\n");
        return 0u;
    }

    USART3_SendRaw(data, len);

    if (!esp8266_wait_for("SEND OK", WIFI_TX_SENDOK_WAIT_MS)) {
        printf("CIPSEND timeout\r\n");
        return 0u;
    }

    return 1u;
}
