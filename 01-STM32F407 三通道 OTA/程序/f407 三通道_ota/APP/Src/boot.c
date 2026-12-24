/**
 ******************************************************************************
 * @file    boot.c
 * @brief   BootLoader(B 区) 顶层启动编排实现
 *
 *  启动流程:
 *    上电 -> [0~2s 并行窗口: CAN PING / USART1 "oottaa" / 只读 "bl?"]
 *         -> EEPROM 标志 (0x55667788 串口 / 0x11223344 WiFi 限时建链)
 *         -> Boot_LaunchAreaA() (单计数器试运行/回滚决策 -> Boot_JumpToApp)
 ******************************************************************************
 */

#include "boot.h"
#include "boot_jump.h"
#include "boot_console.h"
#include "ota_layout.h"
#include "ota_proto.h"
#include "ota_magic.h"
#include "ota_writer.h"
#include "ota_cnt.h"
#include "can_ota.h"
#include "wifi_ota.h"
#include "bsp_clock.h"
#include "bsp_uart.h"
#include "bsp_at24c02.h"
#include "bsp_iwdg.h"
#include <stdio.h>

/* 写入器约 1 KB, 栈仅 0x400, 放静态区 */
static ota_writer_t s_writer;

/* 2s 窗口期间用于承接 USART1 帧的小缓冲 */
static uint8_t      s_win_buf[24];

/**
 * @brief  上电等待升级请求窗口 (串口 "oottaa" 与 CAN PING 并行监听)
 * @return 0=超时, 1=串口魔法串命中, 2=CAN PING 命中
 */
static uint8_t boot_wait_upgrade_window(uint8_t timeout_sec)
{
    uint8_t     ticks;
    ota_magic_t magic;
    ota_match_t ident;

    ota_magic_reset(&magic);
    ota_match_reset(&ident);

    printf("[BL] send \"%s\" within %ds (or CAN PING) to enter upgrade mode\r\n",
           OTA_MAGIC, (int)timeout_sec);

    ticks = (uint8_t)(timeout_sec * 10u);
    while (ticks > 0u) {
        Bsp_Iwdg_Feed();

        CanOta_Poll();
        if (CanOta_EnterRequested()) {
            return 2u;
        }

        uart_poll_gap(&uart_pc);
        if (uart_pc.done) {
            uint16_t len = uart_take(&uart_pc, s_win_buf, (uint16_t)sizeof(s_win_buf));
            uint16_t i;

            for (i = 0u; i < len; i++) {
                if (ota_match_feed(&ident, OTA_IDENT_TEXT, s_win_buf[i])) {
                    BootConsole_IdentReply();
                    continue;
                }
                if (ota_magic_feed(&magic, s_win_buf[i])) {
                    return 1u;
                }
            }
        }

        ticks--;
        Delay_ms(100u);
    }

    return 0u;
}

void Boot_FinishAreaAUpdate(uint8_t enable_trial)
{
    OtaCnt_OnAreaAUpdated(enable_trial);
    Bsp_At24c02_Reset_OTAFlag();
    printf("Restart STM32\r\n");
    Boot_ResetNow(10u);
}

uint8_t Boot_FinishBackupUpdate(uint8_t block, uint32_t size, uint32_t crc32)
{
    if (!Bsp_At24c02_Write_BackupMeta(block, size, crc32)) {
        printf("EEPROM write backup meta failed (block %u), back to menu\r\n",
               (unsigned)block);
        return 0u;
    }

    Bsp_At24c02_Reset_OTAFlag();
    printf("ota flag cleared (backup block %u stored)\r\n", (unsigned)block);
    printf("Restart STM32\r\n");
    Boot_ResetNow(10u);
    return 1u;
}

void Boot_LaunchAreaA(void)
{
    ota_cnt_action_t act = OtaCnt_BootCheck(&s_writer, Bsp_ResetCause_Get());

    if (act == OTA_CNT_ACT_ROLLED_BACK) {
        Boot_ResetNow(10u);
        return;
    }

    if (act == OTA_CNT_ACT_STAY_CLI) {
        BootConsole_RequestShowMenu();
        return;
    }

    printf("jump to A section\r\n");
    Wifi_Console_Flush();
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {
    }

    if (!Boot_JumpToApp(APP_START)) {
        uint8_t c = 0u;

        /* 试运行期间 A 区向量表异常: 尝试直接回滚备份块 1, 失败落命令行 */
        if ((OtaCnt_Read(&c) > 0) && (c >= 1u) && (c <= OTA_CNT_ROLLBACK_TH)) {
            printf("[BL] invalid trial image (c=%u), auto rollback block %u ...\r\n",
                   (unsigned)c, (unsigned)OTA_CNT_ROLLBACK_BLK);
            if ((OtaWriter_Apply(&s_writer, OTA_CNT_ROLLBACK_BLK) == OTA_OK) &&
                OtaCnt_Write(4u)) {
                Bsp_At24c02_Reset_OTAFlag();
                Boot_ResetNow(200u);
            }
        }

        BootConsole_RequestShowMenu();
    }
}

void BootLoader_Branch(void)
{
    uint8_t  enter = boot_wait_upgrade_window(2u);
    uint32_t ota_flag;

    if (enter == 2u) {
        printf("CAN download request\r\n");
        CanOta_Run();
        BootConsole_RequestShowMenu();
        return;
    }

    if (enter == 1u) {
        printf("serial request, enter command mode\r\n");
        BootConsole_RequestShowMenu();
        return;
    }

    ota_flag = Bsp_At24c02_Read_OTAFlag();

    if (ota_flag == OTA_SET_FLAG_SERIAL) {
        printf("serial flag request, enter command mode\r\n");
        BootConsole_RequestShowMenu();
        return;
    }

    if (ota_flag == OTA_SET_FLAG) {
        WifiConfigHandle_t cfg;

        printf("ota update mode (wifi)\r\n");
        Bsp_At24c02_Read_WifiConfig(&cfg);

        if (Wifi_Console_Enter(&cfg)) {
            BootConsole_SetActive(CONSOLE_WIFI);
            printf("[BL] wifi console ready\r\n");
            Boot_Heartbeat_Kick();
        } else {
            printf("wifi bringup failed, fallback to USART1\r\n");
            Boot_Heartbeat_Kick();
        }
        BootConsole_RequestShowMenu();
        return;
    }

    Boot_LaunchAreaA();
}

void Boot_Poll(void)
{
    /* Xmodem 传输时 1 ms 响应; 命令行模式 10 ms 即可 */
    Delay_ms(BootConsole_IsReceiving() ? 1u : 10u);

    Wifi_Link_Poll();
    BootConsole_Poll(&s_writer);
    CanOta_Poll();
    Boot_Heartbeat();

    /* 菜单空闲时允许 CAN 请求直接抢占 */
    if (BootConsole_IsIdle() && CanOta_IsRequested()) {
        printf("CAN download request\r\n");
        CanOta_Run();
        BootConsole_ShowMenu();
    }
}
