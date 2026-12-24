/**
 ******************************************************************************
 * @file    bsp_internal_flash.c
 * @brief   STM32F407 内部 Flash 读写/擦除与 B 区 WRP 写保护 —— 标准外设库版本
 ******************************************************************************
 */

#include "bsp_internal_flash.h"
#include "bsp_iwdg.h"
#include "ota_layout.h"
#include <stdio.h>

/* A 区 (扇区 2~11) 各扇区起始地址 */
static const uint32_t app_sector_start[APP_ERASE_SECTOR_NUM] = {
    0x08008000u, 0x0800C000u, 0x08010000u, 0x08020000u, 0x08040000u,
    0x08060000u, 0x08080000u, 0x080A0000u, 0x080C0000u, 0x080E0000u
};

#define APP_SECTOR_NUM  ((uint8_t)(sizeof(app_sector_start) / sizeof(app_sector_start[0])))

uint8_t Bsp_Internal_Flash_Erasure(uint32_t first_sector, uint8_t num)
{
    FLASH_Status status;
    uint8_t ok = 1u;
    uint8_t i;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    for (i = 0u; i < num; i++) {
        Bsp_Iwdg_Feed();
        status = FLASH_EraseSector(first_sector + ((uint32_t)i * BSP_FLASH_SECTOR_STEP),
                                   VoltageRange_3);
        Bsp_Iwdg_Feed();
        if (status != FLASH_COMPLETE) {
            printf("Erase failed at sector %d, status=%d\r\n", (int)i, (int)status);
            ok = 0u;
            break;
        }
    }

    FLASH_Lock();
    return ok;
}

uint8_t Bsp_Internal_Flash_Write(uint32_t addr, uint8_t *pdata, uint32_t word_cnt)
{
    uint8_t  ok = 1u;
    uint32_t i;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    for (i = 0u; i < word_cnt; i++) {
        uint32_t word = Ota_ReadU32LE(&pdata[4u * i]);

        if (FLASH_ProgramWord(addr + 4u * i, word) != FLASH_COMPLETE) {
            printf("write failed at 0x%08lX\r\n", (unsigned long)(addr + 4u * i));
            ok = 0u;
            break;
        }
    }

    FLASH_Lock();
    return ok;
}

uint8_t Bsp_Internal_Flash_SectorsNeeded(uint32_t size_bytes)
{
    uint32_t end = APP_START + size_bytes + 4u;
    uint8_t  num = 0u;

    while ((num < APP_SECTOR_NUM) && (app_sector_start[num] < end)) {
        num++;
    }

    return (num == 0u) ? 1u : num;
}

uint8_t Bsp_Internal_Flash_ProtectBoot(void)
{
    const uint32_t boot_mask = OB_WRP_Sector_0 | OB_WRP_Sector_1;
    uint16_t       wrp;
    FLASH_Status   st;

    /* STM32F4 OPTCR nWRP: bit=0 表示写保护已激活 */
    wrp = FLASH_OB_GetWRP();
    if ((wrp & (uint16_t)boot_mask) == 0u) {
        printf("[BL] WRP active (Sector 0~1 hardware protected)\r\n");
        return 1u;
    }

    Bsp_Iwdg_Feed();
    FLASH_OB_Unlock();
    FLASH_OB_WRPConfig(boot_mask, ENABLE);
    st = FLASH_OB_Launch();
    FLASH_OB_Lock();
    Bsp_Iwdg_Feed();

    if (st != FLASH_COMPLETE) {
        printf("[BL] WRP sector 0~1 failed (st=%d)\r\n", (int)st);
        return 0u;
    }

    printf("[BL] WRP sector 0~1 enabled\r\n");
    return 1u;
}
