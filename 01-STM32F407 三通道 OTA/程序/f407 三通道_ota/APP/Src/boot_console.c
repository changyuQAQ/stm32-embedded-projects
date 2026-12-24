/**
 ******************************************************************************
 * @file    boot_console.c
 * @brief   BootLoader 交互控制台实现 (通道复用、心跳、探活、菜单与大小解析)
 ******************************************************************************
 */

#include "boot_console.h"
#include "boot.h"
#include "boot_xmodem.h"
#include "ota_cnt.h"
#include "ota_proto.h"
#include "ota_magic.h"
#include "wifi_ota.h"
#include "bsp_uart.h"
#include "bsp_clock.h"
#include "bsp_at24c02.h"
#include <stdio.h>
#include <string.h>

#define CMD_MIN                 '1'
#define CMD_MAX                 '4'
#define BLOCK_MIN               '1'
#define BLOCK_MAX               '8'

typedef enum {
    CLI_STATE_MENU = 0,         /* 空闲菜单, 等待 [1]~[4] 或 bl? */
    CLI_STATE_WAIT_SIZE_A,      /* [1] 等主机发 A 区固件 size[,crc32] */
    CLI_STATE_WAIT_BLK_DL,      /* [2] 等主机选外部备份块号 1~8 */
    CLI_STATE_WAIT_SIZE_BLK,    /* [2] 等主机发备份块 size[,crc32] */
    CLI_STATE_WAIT_BLK_APPLY,   /* [3] 等主机选搬运块号 1~8 */
    CLI_STATE_XMODEM_RECV       /* Xmodem-1K 二进制接收中 */
} boot_cli_state_t;

static console_src_t    s_console_active = CONSOLE_USART1;
static boot_cli_state_t s_cli_state      = CLI_STATE_MENU;
static uint8_t          s_need_show_menu = 0u;
static uint8_t          s_selected_block = 0u;
static uint32_t         s_hb_tick        = 0u;

/* "001A8000,1A2B3C4D" 为 17 字符, 24 B 防止截断 */
static uint8_t          s_cmd_buf[24];

/* ========================================================================
 *  输入解析小工具
 * ======================================================================== */

static uint8_t scan_digit(const uint8_t *buf, uint16_t len, uint8_t lo, uint8_t hi)
{
    uint16_t i;

    for (i = 0u; i < len; i++) {
        if ((buf[i] >= lo) && (buf[i] <= hi)) {
            return buf[i];
        }
    }
    return 0u;
}

static uint32_t parse_hex_value(const uint8_t *buf, uint16_t len)
{
    uint32_t val = 0u;
    uint16_t i   = 0u;

    if ((len >= 2u) && (buf[0] == '0') && ((buf[1] == 'x') || (buf[1] == 'X'))) {
        i = 2u;
    }

    if (((len - i) == 0u) || ((len - i) > 8u)) {
        return 0u;
    }

    for (; i < len; i++) {
        uint8_t c = buf[i];
        uint8_t nib;

        if ((c >= '0') && (c <= '9'))      nib = (uint8_t)(c - '0');
        else if ((c >= 'a') && (c <= 'f')) nib = (uint8_t)(c - 'a' + 10u);
        else if ((c >= 'A') && (c <= 'F')) nib = (uint8_t)(c - 'A' + 10u);
        else return 0u;

        val = (val << 4) | nib;
    }

    return val;
}

static uint8_t parse_size_line(const uint8_t *buf, uint16_t len,
                               uint32_t *size, uint32_t *crc, uint8_t *has_crc)
{
    uint16_t i;
    uint16_t comma = len;
    uint32_t v;

    for (i = 0u; i < len; i++) {
        if (buf[i] == ',') {
            comma = i;
            break;
        }
    }

    v = parse_hex_value(buf, comma);
    if (v == 0u) {
        return 0u;
    }

    *size    = v;
    *crc     = 0u;
    *has_crc = 0u;

    if (comma < len) {
        uint32_t c = parse_hex_value(&buf[comma + 1u], (uint16_t)(len - comma - 1u));

        if (c == 0u) {
            return 0u;
        }
        *crc     = c;
        *has_crc = 1u;
    }

    return 1u;
}

static uint8_t ident_is_probe(const uint8_t *buf, uint16_t len)
{
    static const char pat[] = OTA_IDENT_TEXT;
    uint16_t i;

    if (len != (uint16_t)(sizeof(pat) - 1u)) {
        return 0u;
    }
    for (i = 0u; i < len; i++) {
        if (ota_magic_lower(buf[i]) != ota_magic_lower((uint8_t)pat[i])) {
            return 0u;
        }
    }
    return 1u;
}

/* ========================================================================
 *  控制台通道收发复用 (USART1 / WiFi)
 * ======================================================================== */

static void con_raw(const uint8_t *d, uint16_t n)
{
    if (s_console_active == CONSOLE_USART1) {
        uart_write(&uart_pc, d, n);
    } else {
        (void)Wifi_Link_Send(d, n);
    }
}

static void con_putc(uint8_t c)
{
    con_raw(&c, 1u);
}

static uint16_t con_xm_take_usart1(uint8_t *buf, uint16_t max_len)
{
    return uart_take(&uart_pc, buf, max_len);
}

static uint16_t con_take_line(uint8_t *buf, uint16_t max)
{
    uint16_t len;

    if (s_console_active == CONSOLE_USART1) {
        uart_poll_gap(&uart_pc);
        len = uart_take(&uart_pc, buf, max);
    } else {
        len = Wifi_Console_Take(buf, max);
    }

    while ((len > 0u) &&
           ((buf[len - 1u] == '\r') || (buf[len - 1u] == '\n') || (buf[len - 1u] == ' '))) {
        buf[--len] = '\0';
    }

    return len;
}

static void console_back_to_menu(void)
{
    Xmodem_Cancel();
    s_cli_state = CLI_STATE_MENU;

    if (s_console_active == CONSOLE_WIFI) {
        Wifi_SetSink(WIFI_SINK_TEXT);
        console_mirror = 1u;
    }

    BootConsole_ShowMenu();
}

static void console_check_fallback(void)
{
    uint8_t  closed;
    uint32_t idle_ms;
    uint32_t idle_limit;

    if (s_console_active != CONSOLE_WIFI) {
        (void)Wifi_Link_TakeClosed();
        return;
    }

    closed  = Wifi_Link_TakeClosed();
    idle_ms = Wifi_Link_IdleMs();

    if (closed) {
        if (s_cli_state != CLI_STATE_MENU) {
            printf("[WIFI] closed during a session, aborted, back to menu\r\n");
            console_back_to_menu();
        }
        Wifi_SetSink(WIFI_SINK_TEXT);
        console_mirror = 1u;
        printf("[WIFI] client closed, stay in wifi console (waiting for next client)\r\n");
        return;
    }

    idle_limit = Wifi_Link_Ready() ? WIFI_CONSOLE_IDLE_LINK_MS : WIFI_CONSOLE_IDLE_MS;

    if (idle_ms > idle_limit) {
        Xmodem_Cancel();
        s_cli_state      = CLI_STATE_MENU;
        s_console_active = CONSOLE_USART1;
        console_mirror   = 0u;
        Wifi_SetSink(WIFI_SINK_TEXT);

        Bsp_At24c02_Reset_OTAFlag();
        s_need_show_menu = 1u;
        Boot_Heartbeat_Kick();
        printf("[WIFI] idle (%lus no client), fallback to USART1\r\n",
               (unsigned long)(idle_limit / 1000u));
    }
}

/* ========================================================================
 *  各子流程处理
 * ======================================================================== */

static void handle_menu_cmd(void)
{
    uint16_t cmd_len = con_take_line(s_cmd_buf, (uint16_t)sizeof(s_cmd_buf));
    uint8_t  cmd_ch;

    if (cmd_len == 0u) {
        return;
    }

    if (ident_is_probe(s_cmd_buf, cmd_len)) {
        BootConsole_IdentReply();
        return;
    }

    cmd_ch = scan_digit(s_cmd_buf, cmd_len, CMD_MIN, CMD_MAX);
    if (cmd_ch == 0u) {
        if (s_console_active == CONSOLE_WIFI) {
            BootConsole_ShowMenu();
        } else {
            printf("Unknown command: [%s]\r\n", s_cmd_buf);
            BootConsole_ShowMenu();
        }
        return;
    }

    switch (cmd_ch) {
        case '1':
            printf("Download Area A via Xmodem-1K.\r\n");
            s_cli_state = CLI_STATE_WAIT_SIZE_A;
            printf("Send firmware size in hex (e.g. 1A8000[,CRC32]), end with Enter:\r\n");
            break;

        case '2':
            s_cli_state = CLI_STATE_WAIT_BLK_DL;
            printf("Select block (1~8):\r\n");
            break;

        case '3':
            s_cli_state = CLI_STATE_WAIT_BLK_APPLY;
            printf("Select which program to use (1~8)\r\n");
            break;

        case '4':
            Bsp_At24c02_Reset_OTAFlag();
            printf("clear ota flag, boot from Area A\r\n");
            Boot_LaunchAreaA();
            break;

        default:
            break;
    }

    Wifi_Console_Flush();
}

static void handle_select_backup_block(void)
{
    uint16_t cmd_len = con_take_line(s_cmd_buf, (uint16_t)sizeof(s_cmd_buf));
    uint8_t  blk_ch;

    if (cmd_len == 0u) {
        return;
    }

    blk_ch = scan_digit(s_cmd_buf, cmd_len, BLOCK_MIN, BLOCK_MAX);
    if (blk_ch == 0u) {
        printf("Invalid block number, cancelled.\r\n");
        console_back_to_menu();
        return;
    }

    s_selected_block = (uint8_t)(blk_ch - '0');
    s_cli_state      = CLI_STATE_WAIT_SIZE_BLK;
    printf("Block %d selected. Send firmware size in hex (e.g. 1A8000[,CRC32]), end with Enter:\r\n",
           (int)s_selected_block);
}

static void handle_wait_size(ota_writer_t *writer)
{
    uint16_t     len = con_take_line(s_cmd_buf, (uint16_t)sizeof(s_cmd_buf));
    uint32_t     fw_size = 0u;
    uint32_t     fw_crc  = 0u;
    uint8_t      has_crc = 0u;
    uint8_t      target;
    int          rc;
    boot_xm_io_t io;

    if (len == 0u) {
        return;
    }

    if (!parse_size_line(s_cmd_buf, len, &fw_size, &fw_crc, &has_crc)) {
        printf("Invalid size, please re-send hex bytes (e.g. 1A8000[,CRC32])\r\n");
        return;
    }

    printf("Got firmware size: %lu (0x%08lX)%s\r\n",
           (unsigned long)fw_size, (unsigned long)fw_size,
           has_crc ? ", with CRC32" : "");

    target = (s_cli_state == CLI_STATE_WAIT_SIZE_A) ? OTA_TARGET_STAGE_A : s_selected_block;

    rc = OtaWriter_Begin(writer, target, fw_size);
    if (rc != OTA_OK) {
        console_back_to_menu();
        return;
    }

    if (has_crc) {
        OtaWriter_SetCrc(writer, fw_crc);
    }

    printf("Erased, ready. Send Xmodem-1K frames (STX, 1024B/packet).\r\n");
    Wifi_Console_Flush();

    /* 二进制传输期间必须关闭控制台镜像, 防止文本污染 Xmodem 流 */
    console_mirror = 0u;
    if (s_console_active == CONSOLE_WIFI) {
        Wifi_SetSink(WIFI_SINK_BINARY);
        io.take_frame  = NULL;
        io.read_stream = Wifi_Link_Read;
    } else {
        io.take_frame  = con_xm_take_usart1;
        io.read_stream = NULL;
    }
    io.send_byte = con_putc;

    Xmodem_Start(writer, &io);
    s_cli_state = CLI_STATE_XMODEM_RECV;
}

static void handle_xmodem_done(ota_writer_t *writer)
{
    int rc;

    s_cli_state = CLI_STATE_MENU;

    /* 传输结束, 恢复 WiFi 文本消费者和日志镜像 */
    if (s_console_active == CONSOLE_WIFI) {
        Wifi_SetSink(WIFI_SINK_TEXT);
        console_mirror = 1u;
    }

    printf("transfer done: %lu bytes in %lu packet(s), verifying ...\r\n",
           (unsigned long)writer->size, (unsigned long)Xmodem_GetPackets());

    rc = OtaWriter_End(writer, 1u);
    if (rc == OTA_ERR_CRC) {
        printf("CRC32 check FAILED, image NOT applied. back to menu.\r\n");
        console_back_to_menu();
        return;
    }
    if (rc != OTA_OK) {
        printf("flash finish failed (%d), back to menu.\r\n", rc);
        console_back_to_menu();
        return;
    }

    if (writer->target == OTA_TARGET_STAGE_A) {
        rc = OtaWriter_CommitStage(writer);
        if (rc != OTA_OK) {
            printf("stage commit failed (%d), back to menu.\r\n", rc);
            console_back_to_menu();
            return;
        }
        Boot_FinishAreaAUpdate(1u);
    } else {
        uint32_t crc_save = (writer->has_crc != 0u) ? writer->crc_run : 0u;
        if (!Boot_FinishBackupUpdate(s_selected_block, writer->size, crc_save)) {
            console_back_to_menu();
        }
    }
}

static void handle_apply_backup(ota_writer_t *writer)
{
    uint16_t cmd_len = con_take_line(s_cmd_buf, (uint16_t)sizeof(s_cmd_buf));
    uint8_t  blk_ch;
    uint8_t  block;
    int      rc;

    if (cmd_len == 0u) {
        return;
    }

    blk_ch = scan_digit(s_cmd_buf, cmd_len, BLOCK_MIN, BLOCK_MAX);
    if (blk_ch == 0u) {
        printf("Invalid block number, cancelled.\r\n");
        console_back_to_menu();
        return;
    }

    block = (uint8_t)(blk_ch - '0');
    printf("use block:%d\r\n", (int)block);

    rc = OtaWriter_Apply(writer, block);
    if (rc != OTA_OK) {
        printf("apply failed (%d), Area A keeps old content.\r\n", rc);
        console_back_to_menu();
        return;
    }

    Boot_FinishAreaAUpdate((block != OTA_CNT_ROLLBACK_BLK) ? 1u : 0u);
}

/* ========================================================================
 *  对外接口
 * ======================================================================== */

void BootConsole_SetActive(console_src_t src)
{
    s_console_active = src;
    console_mirror   = (src == CONSOLE_WIFI) ? 1u : 0u;
}

void BootConsole_RequestShowMenu(void)
{
    s_need_show_menu = 1u;
}

void BootConsole_ShowMenu(void)
{
    printf("\r\n");
    printf("[1]Serial/IAP download for Area A (Xmodem-1K, 1024B/packet)\r\n");
    printf("[2]Download the program to the external Flash\r\n");
    printf("[3]Use the external Flash internal program\r\n");
    printf("[4]Boot from Area A (clear the OTA flag)\r\n");
    Wifi_Console_Flush();
}

void BootConsole_IdentReply(void)
{
    printf("BL %04X\r\n", (unsigned)OTA_BL_VERSION);
    Wifi_Console_Flush();
}

void Boot_Heartbeat_Kick(void)
{
    s_hb_tick = GetTick() - BOOT_HEARTBEAT_MS;
}

void Boot_Heartbeat(void)
{
    static const char hex[] = "0123456789ABCDEF";
    char        buf[32];
    uint16_t    n = 0u;
    uint32_t    now;
    const char *chan;
    const char *p;

    if (s_cli_state == CLI_STATE_XMODEM_RECV) {
        return;
    }

    now = GetTick();
    if ((uint32_t)(now - s_hb_tick) < BOOT_HEARTBEAT_MS) {
        return;
    }
    s_hb_tick = now;

    chan = (s_console_active == CONSOLE_WIFI) ? "wifi" : "usart1";

    for (p = "[BL] alive "; (*p != '\0') && (n < (uint16_t)(sizeof(buf) - 8u)); p++) {
        buf[n++] = *p;
    }
    for (p = chan; (*p != '\0') && (n < (uint16_t)(sizeof(buf) - 8u)); p++) {
        buf[n++] = *p;
    }
    buf[n++] = ' ';
    buf[n++] = hex[(OTA_BL_VERSION >> 12) & 0x0Fu];
    buf[n++] = hex[(OTA_BL_VERSION >> 8) & 0x0Fu];
    buf[n++] = hex[(OTA_BL_VERSION >> 4) & 0x0Fu];
    buf[n++] = hex[OTA_BL_VERSION & 0x0Fu];
    buf[n++] = '\r';
    buf[n++] = '\n';

    con_raw((const uint8_t *)buf, n);
}

uint8_t BootConsole_IsIdle(void)
{
    return (s_cli_state == CLI_STATE_MENU) ? 1u : 0u;
}

uint8_t BootConsole_IsReceiving(void)
{
    return (s_cli_state == CLI_STATE_XMODEM_RECV) ? 1u : 0u;
}

void BootConsole_Poll(ota_writer_t *writer)
{
    if (s_need_show_menu != 0u) {
        BootConsole_ShowMenu();
        s_need_show_menu = 0u;
    }

    console_check_fallback();

    /* 铁律: 主循环持续结算串口帧间隔, 保障单字节 EOT 切帧 */
    if (s_console_active == CONSOLE_USART1) {
        uart_poll_gap(&uart_pc);
    }

    switch (s_cli_state) {
        case CLI_STATE_MENU:
            handle_menu_cmd();
            break;

        case CLI_STATE_WAIT_SIZE_A:
        case CLI_STATE_WAIT_SIZE_BLK:
            handle_wait_size(writer);
            break;

        case CLI_STATE_WAIT_BLK_DL:
            handle_select_backup_block();
            break;

        case CLI_STATE_WAIT_BLK_APPLY:
            handle_apply_backup(writer);
            break;

        case CLI_STATE_XMODEM_RECV: {
            boot_xm_result_t xm_res = Xmodem_Poll();
            if (xm_res == XM_RES_DONE) {
                handle_xmodem_done(writer);
            } else if (xm_res == XM_RES_CANCELLED) {
                console_back_to_menu();
            }
            break;
        }

        default:
            s_cli_state = CLI_STATE_MENU;
            break;
    }
}
