/**
 ******************************************************************************
 * @file    bsp_internal_flash.h
 * @brief   STM32F407 内部 Flash 读写/擦除与 B 区写保护 —— 标准外设库版本
 ******************************************************************************
 */

#ifndef _BSP_INTERNAL_FLASH_H
#define _BSP_INTERNAL_FLASH_H

#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"

/* FLASH_Sector_x 宏的编码是 (扇区号 << 3), 连续扇区步长为 8 */
#define BSP_FLASH_SECTOR_STEP   8u

uint8_t Bsp_Internal_Flash_Erasure(uint32_t first_sector, uint8_t num);
uint8_t Bsp_Internal_Flash_Write(uint32_t addr, uint8_t *pdata, uint32_t word_cnt);
uint8_t Bsp_Internal_Flash_SectorsNeeded(uint32_t size_bytes);

/**
 * @brief  开启内部 Flash 扇区 0~1 (B 区 BootLoader) 硬件写保护 (WRP)
 * @return 1=已保护或开启成功, 0=开启失败
 * @note   若已开启则直接返回 1 (零 Option Byte 写入)
 */
uint8_t Bsp_Internal_Flash_ProtectBoot(void);

#endif /* _BSP_INTERNAL_FLASH_H */
