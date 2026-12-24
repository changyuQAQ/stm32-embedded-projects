/**
 ******************************************************************************
 * @file    app_ota.c
 * @brief   A 区 APP 模板 —— 非阻塞 OTA 触发、自动喂狗与试运行确认实现
 *
 *  结构分区:
 *    1) 可选 WiFi 辅助区 (#if APP_USE_WIFI 集中收敛, 关闭时零编译开销)
 *    2) 可选 CAN  辅助区 (#if APP_USE_CAN  集中收敛, 关闭时零编译开销)
 *    3) 串口 / 身份识别 / 试运行确认核心逻辑 (纯非阻塞)
 ******************************************************************************
 */

#include "app_ota.h"
#include "app_port.h"
#include "ota_layout.h"
#include "ota_magic.h"
#include "ota_proto.h"
#include "ota_cnt.h"
#include "bsp_clock.h"
#include "bsp_at24c02.h"
#include "bsp_iwdg.h"
#include <stdio.h>
#include <string.h>

#if APP_USE_WIFI
#include "bsp_usart3.h"
#include "bsp_esp8266.h"
#include "wifi_config.h"
#endif

#if APP_USE_CAN
#include "bsp_can.h"
#endif

/* ======================= 核心状态 ======================= */
static ota_magic_t s_magic;                 /* "oottaa" 跨帧匹配器 */
static ota_match_t s_ident;                 /* "bl?" 身份查询匹配器 */
static uint32_t    s_trial_init_tick;       /* App_Init() 时刻 */
static uint32_t    s_trial_retry_tick;      /* I2C 失败后重试时刻 */
static uint32_t    s_trial_loops;           /* 主循环已跑圈数 */
static uint8_t     s_trial_done;            /* 1 = 本次上电已完成试运行确认检查 */
static uint8_t     s_trial_retrying;        /* 1 = 上次 I2C 失败等待重试 */

static void app_feed(uint8_t c, uint8_t from_wifi);
static void app_on_trigger(uint8_t from_wifi);

/* ========================================================================
 *  1. 可选 WiFi 通道辅助区 (所有 #if APP_USE_WIFI 集中于此)
 * ======================================================================== */

#if APP_USE_WIFI

#define APP_WIFI_FRAME_MAX      512u

static char     s_wifi_frame[APP_WIFI_FRAME_MAX];
static uint8_t  s_link_id = 0xFFu;
static char     s_line[APP_LINE_MAX];
static uint16_t s_line_len             = 0u;
static uint8_t  s_wifi_trigger_pending = 0u;

static void app_wifi_reset_line(void)
{
    s_line_len             = 0u;
    s_line[0]              = '\0';
    s_wifi_trigger_pending = 0u;
}

static void app_wifi_send_text(const char *text)
{
    if (s_link_id != 0xFFu) {
        (void)esp8266_send_link(s_link_id, (const uint8_t *)text, (uint16_t)strlen(text));
    }
}

static void app_wifi_parse_params(char *ssid, char *pwd, uint8_t *mode)
{
    const char *hit;

    ssid[0] = '\0';
    pwd[0]  = '\0';
    *mode   = 0u;

    hit = strstr(s_line, OTA_MAGIC);
    if (hit == NULL) {
        return;
    }

    hit += OTA_MAGIC_LEN;
    if (*hit != ':') {
        return;
    }
    hit++;

    if ((hit[0] == 'a') && (hit[1] == 'p') && (hit[2] == ',')) {
        *mode = WIFI_MODE_AP;
        hit  += 3;
    } else if ((hit[0] == 's') && (hit[1] == 't') && (hit[2] == 'a') && (hit[3] == ',')) {
        *mode = WIFI_MODE_STA;
        hit  += 4;
    } else {
        return;
    }

    {
        uint8_t n = 0u;

        while ((*hit != '\0') && (*hit != ',') && (*hit != '\r') && (*hit != '\n') && (*hit != ' ')) {
            if (n < WIFI_SSID_MAX_LEN) {
                ssid[n++] = *hit;
            }
            hit++;
        }
        ssid[n] = '\0';
    }

    if (*hit != ',') {
        return;
    }
    hit++;

    {
        uint8_t n = 0u;

        while ((*hit != '\0') && (*hit != '\r') && (*hit != '\n') && (*hit != ' ')) {
            if (n < WIFI_PWD_MAX_LEN) {
                pwd[n++] = *hit;
            }
            hit++;
        }
        pwd[n] = '\0';
    }
}

static void app_wifi_write_cfg(const char *ssid, const char *pwd, uint8_t mode)
{
    WifiConfigHandle_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = ((mode == WIFI_MODE_STA) || (mode == WIFI_MODE_AP))
             ? mode
             : (uint8_t)APP_DEFAULT_WIFI_MODE;

    snprintf(cfg.ssid, sizeof(cfg.ssid), "%s",
             ((ssid != NULL) && (ssid[0] != '\0')) ? ssid : APP_DEFAULT_WIFI_SSID);
    snprintf(cfg.pwd, sizeof(cfg.pwd), "%s",
             ((pwd != NULL) && (pwd[0] != '\0')) ? pwd : APP_DEFAULT_WIFI_PWD);

    printf("[APP] OTA request: mode=%s ssid=\"%s\"\r\n",
           (cfg.mode == WIFI_MODE_AP) ? "AP" : "STA", cfg.ssid);

    /* 先落盘 WiFi 参数, 再置 OTA 标志 */
    Bsp_At24c02_Write_WifiConfig(&cfg);
}

static void app_wifi_on_byte(uint8_t c, uint8_t from_wifi)
{
    if ((c == '\r') || (c == '\n')) {
        if (from_wifi && s_wifi_trigger_pending) {
            s_wifi_trigger_pending = 0u;
            app_on_trigger(1u);
        }
        s_line_len = 0u;
        s_line[0]  = '\0';
    } else if (s_line_len < (uint16_t)(APP_LINE_MAX - 1u)) {
        s_line[s_line_len++] = (char)c;
        s_line[s_line_len]   = '\0';
    }
}

static uint8_t app_wifi_defer_trigger(uint8_t from_wifi)
{
    if (from_wifi) {
        /* 等行尾或本帧结束, 以便带上 ":ap/sta,SSID,PWD" 参数 */
        s_wifi_trigger_pending = 1u;
        return 1u;
    }
    return 0u;
}

static void app_wifi_commit_trigger(void)
{
    char    ssid[WIFI_SSID_MAX_LEN + 1];
    char    pwd[WIFI_PWD_MAX_LEN + 1];
    uint8_t mode;

    app_wifi_parse_params(ssid, pwd, &mode);
    App_Enter_BootLoader_Ex((ssid[0] != '\0') ? ssid : NULL,
                            (pwd[0]  != '\0') ? pwd  : NULL,
                            mode);
}

static void app_wifi_init(void)
{
    WifiConfigHandle_t cfg;

    USART3_Init(115200u);
    esp8266_init();

    Bsp_At24c02_Read_WifiConfig(&cfg);
    if ((cfg.mode != WIFI_MODE_STA) && (cfg.mode != WIFI_MODE_AP)) {
        cfg.mode = (uint8_t)APP_DEFAULT_WIFI_MODE;
        snprintf(cfg.ssid, sizeof(cfg.ssid), "%s", APP_DEFAULT_WIFI_SSID);
        snprintf(cfg.pwd,  sizeof(cfg.pwd),  "%s", APP_DEFAULT_WIFI_PWD);
        printf("[APP] no saved wifi cfg, use default (mode=%u ssid=\"%s\")\r\n",
               (unsigned)cfg.mode, cfg.ssid);
    }

    if (!esp8266_bringup(&cfg)) {
        printf("[APP] wifi bringup failed, TCP channel unavailable\r\n");
    } else {
        printf("[APP] TCP ready on port %u\r\n", (unsigned)WIFI_TCP_SERVER_PORT);
    }

    UART_Reset();
}

static void app_wifi_poll(void)
{
    int len;

    while ((len = UART_GetFrame(s_wifi_frame, (int)sizeof(s_wifi_frame))) > 0) {
        const char *p;
        int         i;

        s_link_id = 0xFFu;
        p = strstr(s_wifi_frame, "+IPD,");
        if (p != NULL) {
            int id = 0;

            p += 5;
            while ((*p >= '0') && (*p <= '9')) {
                id = id * 10 + (*p - '0');
                p++;
            }
            if (*p == ',') {
                s_link_id = (uint8_t)id;
            }
        }

        for (i = 0; i < len; i++) {
            app_feed((uint8_t)s_wifi_frame[i], 1u);
        }

        if (s_wifi_trigger_pending) {
            s_wifi_trigger_pending = 0u;
            app_on_trigger(1u);
        }
    }
}

#else /* APP_USE_WIFI == 0 */

static void    app_wifi_reset_line(void) {}
static void    app_wifi_send_text(const char *text) { (void)text; }
static void    app_wifi_write_cfg(const char *s, const char *p, uint8_t m) { (void)s; (void)p; (void)m; }
static void    app_wifi_on_byte(uint8_t c, uint8_t from_wifi) { (void)c; (void)from_wifi; }
static uint8_t app_wifi_defer_trigger(uint8_t from_wifi) { (void)from_wifi; return 0u; }
static void    app_wifi_commit_trigger(void) {}
static void    app_wifi_init(void) { printf("[APP] wifi disabled (APP_USE_WIFI=0)\r\n"); }
static void    app_wifi_poll(void) {}

#endif /* APP_USE_WIFI */

/* ========================================================================
 *  2. 可选 CAN 通道辅助区 (所有 #if APP_USE_CAN 集中于此)
 *     - 收单帧 IDENT [01 06]: 只读回 [04 86 ver_lo ver_hi 01] (01=APP)
 *     - 收单帧 PING  [01 04]: 不回 ACK_PING, 直接复位让 BL 在 2s 窗口内接管
 * ======================================================================== */

#if APP_USE_CAN

#if (OTA_CAN_IDE_EXT != 0)
#define APP_CAN_IDE             CAN_Id_Extended
#else
#define APP_CAN_IDE             CAN_Id_Standard
#endif

static void app_can_init(void)
{
    /* CAN1: 500 kbps Normal (42 MHz / ((7 + 6 + 1) * 6) = 500 kHz, 与 BL 一致) */
    CAN1_Mode_Init(CAN_SJW_1tq, CAN_BS2_6tq, CAN_BS1_7tq, 6u, CAN_Mode_Normal);
    printf("[APP] CAN OTA trigger ready (RX=0x%03lX TX=0x%03lX %uK %s)\r\n",
           (unsigned long)OTA_CAN_RX_ID,
           (unsigned long)OTA_CAN_TX_ID,
           (unsigned)(OTA_CAN_BAUD / 1000u),
           (OTA_CAN_IDE_EXT != 0) ? "ext" : "std");
}

static void app_can_poll(void)
{
    while (!CAN_RX_QUEUE_EMPTY()) {
        can_msg_t m = can_rx_queue[can_rx_tail];
        can_rx_tail = (uint8_t)((can_rx_tail + 1u) & (CAN_RX_QUEUE_SIZE - 1u));

        if ((m.id != OTA_CAN_RX_ID) || (m.ide != (uint8_t)APP_CAN_IDE)) {
            continue;
        }

        /* 仅响应 ISO-TP 单帧(PCI=0x0N): PING(0x04) / IDENT(0x06) */
        if ((m.len >= 2u) && ((m.data[0] & 0xF0u) == 0x00u)) {
            uint8_t sf_len = (uint8_t)(m.data[0] & 0x0Fu);
            uint8_t cmd;

            if ((sf_len < 1u) || ((uint8_t)(sf_len + 1u) > m.len)) {
                continue;
            }

            cmd = m.data[1];
            if (cmd == OTA_CMD_IDENT) {
                uint8_t rsp[5];

                rsp[0] = 0x04u; /* ISO-TP SF, len=4 */
                rsp[1] = (uint8_t)OTA_ACK_IDENT;
                rsp[2] = (uint8_t)(OTA_BL_VERSION & 0xFFu);
                rsp[3] = (uint8_t)(OTA_BL_VERSION >> 8);
                rsp[4] = 0x01u; /* 0x00=BL, 0x01=APP */
                (void)CAN1_Send_Msg(OTA_CAN_TX_ID, (uint8_t)APP_CAN_IDE, rsp, 5u);
            } else if (cmd == OTA_CMD_PING) {
                /* 不回 ACK_PING, 避免上位机在复位前发 START; 由 BL 接管下一帧 PING */
                App_Enter_BootLoader_Can();
            }
        }
    }
}

#else /* APP_USE_CAN == 0 */

static void app_can_init(void) { printf("[APP] can disabled (APP_USE_CAN=0)\r\n"); }
static void app_can_poll(void) {}

#endif /* APP_USE_CAN */

#if APP_USE_WIFI && APP_USE_CAN
#define APP_CHANNEL_DESC        " / TCP / CAN"
#elif APP_USE_WIFI
#define APP_CHANNEL_DESC        " or TCP"
#elif APP_USE_CAN
#define APP_CHANNEL_DESC        " or CAN"
#else
#define APP_CHANNEL_DESC        ""
#endif

/* ========================================================================
 *  3. 复位进 BL / 身份识别 / 字节级触发核心
 * ======================================================================== */

void App_Enter_BootLoader(void)
{
#if APP_USE_WIFI
    printf("[APP] OTA flag set (wifi), restarting into BL\r\n");
    Bsp_At24c02_Set_OTAFlagValue(OTA_SET_FLAG);
#else
    printf("[APP] OTA flag set (serial), restarting into BL\r\n");
    Bsp_At24c02_Set_OTAFlagValue(OTA_SET_FLAG_SERIAL);
#endif
    Delay_ms(50u);
    NVIC_SystemReset();
}

void App_Enter_BootLoader_Ex(const char *ssid, const char *pwd, uint8_t mode)
{
    app_wifi_write_cfg(ssid, pwd, mode);
    Bsp_At24c02_Set_OTAFlag();
    printf("[APP] OTA flag written, restarting into BL\r\n");
    Delay_ms(50u);
    NVIC_SystemReset();
}

void App_Enter_BootLoader_Can(void)
{
    printf("[APP] CAN PING hit, restarting into BL 2s window\r\n");
    Delay_ms(20u);
    NVIC_SystemReset();
}

static void app_ident_reply(uint8_t from_wifi)
{
    char buf[16];

    snprintf(buf, sizeof(buf), "APP %04X\r\n", (unsigned)OTA_BL_VERSION);
    printf("%s", buf);

    if (from_wifi) {
        app_wifi_send_text(buf);
    }
}

static void app_on_trigger(uint8_t from_wifi)
{
    printf("[APP] \"%s\" hit on %s\r\n", OTA_MAGIC, from_wifi ? "TCP" : "USART1");

    if (from_wifi) {
        char ack[16];
        snprintf(ack, sizeof(ack), "%s\r\n", OTA_ACK);
        app_wifi_send_text(ack);
    }
    printf("[APP] %s\r\n", OTA_ACK);

    if (!from_wifi) {
        Bsp_At24c02_Set_OTAFlagValue(OTA_SET_FLAG_SERIAL);
        printf("[APP] serial OTA flag set, restarting into BL\r\n");
        Delay_ms(50u);
        NVIC_SystemReset();
    }

    app_wifi_commit_trigger();
}

static void app_feed(uint8_t c, uint8_t from_wifi)
{
    app_wifi_on_byte(c, from_wifi);

    if (ota_match_feed(&s_ident, OTA_IDENT_TEXT, c)) {
        app_ident_reply(from_wifi);
        return;
    }

    if (ota_magic_feed(&s_magic, c)) {
        if (app_wifi_defer_trigger(from_wifi)) {
            return;
        }
        app_on_trigger(from_wifi);
    }
}

/* ========================================================================
 *  3. 试运行确认与对外启动/轮询接口
 * ======================================================================== */

void App_Trial_Confirm(void)
{
    int8_t rc;

    if (s_trial_done) {
        return;
    }

    rc = OtaCnt_Confirm();
    if (rc > 0) {
        s_trial_done     = 1u;
        s_trial_retrying = 0u;
        printf("[APP] trial run confirmed (c cleared to 0)\r\n");
    } else if (rc == 0) {
        s_trial_done     = 1u;
        s_trial_retrying = 0u;
    } else {
        s_trial_retrying   = 1u;
        s_trial_retry_tick = AppPort_Tick() + 1000u;
    }
}

void App_Init(void)
{
    uint8_t c = 0u;
    int8_t  trial_rc;

    ota_magic_reset(&s_magic);
    ota_match_reset(&s_ident);
    app_wifi_reset_line();

    s_trial_done     = 0u;
    s_trial_retrying = 0u;
    s_trial_loops    = 0u;

    AppPort_Init(APP_UART_BAUD);
    I2C_EE_Init();

    printf("\r\n=== APP template (ota trigger) ===\r\n");
    printf("[APP] iwdg enabled (%lu ms)\r\n", (unsigned long)BSP_IWDG_TIMEOUT_MS);

    trial_rc = OtaCnt_Read(&c);
    if ((trial_rc > 0) && (c != 0u)) {
        printf("[APP] trial run active (c=%u), auto-confirm after %lu loops/%lu ms (fallback %lu ms)\r\n",
               (unsigned)c,
               (unsigned long)APP_TRIAL_CONFIRM_LOOPS,
               (unsigned long)APP_TRIAL_MIN_MS,
               (unsigned long)APP_TRIAL_CONFIRM_MS);
    } else if (trial_rc < 0) {
        printf("[APP] trial read I2C error, will retry confirm\r\n");
    } else {
        s_trial_done = 1u;
    }

    printf("[APP] send \"%s\" on USART1%s to enter OTA\r\n", OTA_MAGIC, APP_CHANNEL_DESC);
    app_wifi_init();
    app_can_init();

    s_trial_init_tick = AppPort_Tick();
    printf("[APP] running ...\r\n");
}

void App_Poll(void)
{
    uint8_t c;

    AppPort_Poll();

#if APP_TRIAL_AUTO_CONFIRM
    if (!s_trial_done) {
        uint32_t now = AppPort_Tick();

        if (s_trial_retrying) {
            if ((int32_t)(now - s_trial_retry_tick) >= 0) {
                App_Trial_Confirm();
            }
        } else {
            uint32_t elapsed = now - s_trial_init_tick;

            if (s_trial_loops < 0xFFFFFFFFu) {
                s_trial_loops++;
            }
            if (((s_trial_loops >= APP_TRIAL_CONFIRM_LOOPS) && (elapsed >= APP_TRIAL_MIN_MS)) ||
                (elapsed >= APP_TRIAL_CONFIRM_MS)) {
                App_Trial_Confirm();
            }
        }
    }
#endif

    while (AppPort_ReadByte(&c)) {
        app_feed(c, 0u);
    }

    app_wifi_poll();
    app_can_poll();
}
