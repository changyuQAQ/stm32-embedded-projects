/**
 ******************************************************************************
 * @file    boot_console.h
 * @brief   BootLoader 交互控制台 (USART1 / WiFi 通道复用、心跳、探活与菜单 [1]~[4])
 ******************************************************************************
 */

#ifndef _BOOT_CONSOLE_H
#define _BOOT_CONSOLE_H

#include "stm32f4xx.h"
#include "ota_writer.h"

/* 交互输入来源 (printf 永远输出至 USART1; console_mirror=1 时同步镜像至 WiFi) */
typedef enum {
    CONSOLE_USART1 = 0,
    CONSOLE_WIFI   = 1
} console_src_t;

/* 心跳周期: 每秒一行 "[BL] alive <usart1|wifi> <ver>" */
#define BOOT_HEARTBEAT_MS       1000u

void    BootConsole_SetActive(console_src_t src);
void    BootConsole_RequestShowMenu(void);
void    BootConsole_ShowMenu(void);
void    BootConsole_Poll(ota_writer_t *writer);

void    Boot_Heartbeat_Kick(void);
void    Boot_Heartbeat(void);
void    BootConsole_IdentReply(void);

uint8_t BootConsole_IsIdle(void);
uint8_t BootConsole_IsReceiving(void);

#endif /* _BOOT_CONSOLE_H */
