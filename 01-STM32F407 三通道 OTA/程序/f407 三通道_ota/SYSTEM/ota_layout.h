/**
 ******************************************************************************
 * @file    ota_layout.h
 * @brief   STM32F407ZG OTA Flash/SRAM 分区契约、小端读写与向量表校验 (BL/APP 共用)
 *
 *  纯编译期契约 + 内联工具头文件, 零上层依赖:
 *    - 消除 BSP -> APP 的逆向依赖 (bsp_at24c02 / bsp_internal_flash 仅依赖本文件)
 *    - 统一 A 区向量表校验 Ota_IsValidAppVector(), 避免 boot_jump 与 ota_writer 重复维护
 *
 *  STM32F407ZG 内部 Flash 1 MB (0x08000000 ~ 0x080FFFFF):
 *    | B 区 BootLoader (32 KB, Sector 0~1) | A 区 APP (992 KB, Sector 2~11) |
 *    0x08000000                           0x08008000                     0x080FFFFF
 ******************************************************************************
 */

#ifndef _OTA_LAYOUT_H
#define _OTA_LAYOUT_H

#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"

/* ======================= 内部 Flash 分区 ======================= */
#define FLASH_START             0x08000000u
#define FLASH_SIZE              0x00100000u

#define BOOT_SIZE               0x00008000u                     /* B 区 32 KB (Sector 0~1) */
#define BOOT_START              FLASH_START
#define BOOT_END                (BOOT_START + BOOT_SIZE - 1u)   /* 0x08007FFF */

#define APP_START               (BOOT_END + 1u)                 /* 0x08008000, Sector 2 起始 */
#define APP_MAX_SIZE            (FLASH_SIZE - BOOT_SIZE)        /* 992 KB */
#define APP_SIZE                APP_MAX_SIZE
#define APP_END                 (APP_START + APP_MAX_SIZE - 1u) /* 0x080FFFFF */

/* A 区擦除范围: Sector 2~11 (16K + 16K + 64K + 128K * 7 = 992 KB) */
#define APP_ERASE_FIRST_SECTOR  FLASH_Sector_2
#define APP_ERASE_SECTOR_NUM    10u

/* ======================= SRAM / CCM 范围 =======================
 *  满递减栈顶允许指向末字节 + 1 (0x20020000 / 0x10010000)
 */
#define SRAM_MEMORY_STARTADDR   0x20000000u
#define SRAM_MEMORY_ENDADDR     0x20020000u
#define CCM_MEMORY_STARTADDR    0x10000000u
#define CCM_MEMORY_ENDADDR      0x10010000u

/* ======================= OTA 数据块与备份块范围 ======================= */
#define OTA_BLOCK_SIZE          1024u
#define OTA_BACKUP_BLOCK_MIN    1u
#define OTA_BACKUP_BLOCK_MAX    8u

/* ======================= 小端读写内联工具 ======================= */

static __inline uint32_t Ota_ReadU32LE(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static __inline void Ota_WriteU32LE(uint8_t *p, uint32_t val)
{
    p[0] = (uint8_t)(val & 0xFFu);
    p[1] = (uint8_t)((val >> 8) & 0xFFu);
    p[2] = (uint8_t)((val >> 16) & 0xFFu);
    p[3] = (uint8_t)((val >> 24) & 0xFFu);
}

/* ======================= A 区中断向量表合法性校验 =======================
 *  SP: 4 字节对齐, 落在 SRAM (128 KB) 或 CCM (64 KB) 范围内
 *  PC: 落在 A 区 Flash 范围内且 Thumb 位 (bit0) 为 1
 */
static __inline uint8_t Ota_IsValidAppVector(uint32_t sp, uint32_t pc)
{
    uint8_t sp_ok = ((((sp > SRAM_MEMORY_STARTADDR) && (sp <= SRAM_MEMORY_ENDADDR)) ||
                      ((sp > CCM_MEMORY_STARTADDR)  && (sp <= CCM_MEMORY_ENDADDR))) &&
                     ((sp & 0x03u) == 0u)) ? 1u : 0u;
    uint8_t pc_ok = ((pc >= APP_START) && (pc <= APP_END) &&
                     ((pc & 0x01u) == 0x01u)) ? 1u : 0u;

    return (sp_ok && pc_ok) ? 1u : 0u;
}

#endif /* _OTA_LAYOUT_H */
