/**
 ******************************************************************************
 * @file    bsp_w25q128.h
 * @brief   W25Q128 (16 MB SPI NorFlash) 自包含驱动 (SPI1: PB3/4/5, CS=PB14)
 *
 *  外部 Flash 空间分配:
 *    Block0        : 0x000000 ~ 0x0FFFFF  (1 MB)   A 区下载暂存区
 *    Block1~Block8 : 0x100000 ~ 0x7FFFFF  (8x896KB) 8 份备份镜像
 ******************************************************************************
 */

#ifndef _BSP_W25Q128_H
#define _BSP_W25Q128_H

#include "stm32f4xx.h"

#define W25Q_PAGE_SIZE          256u
#define W25Q_SECTOR_SIZE        4096u

#define ExterFlash_ADDR         0x00000000u
#define BLOCK0_SIZE             0x00100000u
#define BLOCK0_END              (ExterFlash_ADDR + BLOCK0_SIZE - 1u)
#define BACKUP_BLOCK_START      (BLOCK0_END + 1u)       /* 0x00100000 */
#define BACKUP_BLOCK_SIZE       0x000E0000u             /* 896 KB */

/**
 * @brief  初始化 SPI1 与 W25Q128 片选引脚 (PB14), 速度 21 MHz
 */
void    Bsp_W25q128_Init(void);

/**
 * @brief  写数据 (最多 256 B, 不跨页)
 */
void    Bsp_W25q128_Write_Page(uint32_t addr, uint8_t *pdata, uint16_t len);

/**
 * @brief  读数据 (最多 1024 B)
 */
void    Bsp_W25q128_Read_Page(uint32_t addr, uint8_t *pdata, uint16_t len);

/**
 * @brief  擦除一个 4 KB 扇区并读回首尾各 4 字节校验 0xFF
 * @return 1=成功, 0=失败
 */
uint8_t Bsp_W25q128_Erasure_Sector(uint32_t addr);

#endif /* _BSP_W25Q128_H */
