/**
 ******************************************************************************
 * @file    bsp_at24c02.h
 * @brief   AT24C02 (I2C1 EEPROM, PB8/PB9) 自包含驱动与元数据存储 (布局 v3)
 *
 *  AT24C02 256 B (每页 8 B, 0x00~0x6F 全连续、无空洞、全页对齐):
 *    P0      (0x00~0x07) : OTA 升级标志 (0x00~0x03: 0x11223344=WiFi / 0x55667788=串口)
 *    P1~P3   (0x08~0x1F) : WiFi 配置区 (Erase_WifiConfig 整擦 3 页)
 *                            0x08~0x0F SSID (8 B 定长, P1)
 *                            0x10~0x17 PWD  (8 B 定长, P2)
 *                            0x18      Mode (1=STA, 2=AP, P3)
 *                            0x19~0x1B 保留 (3 B)
 *                            0x1C~0x1F 布局版本 (0x00000003 = v3, 4 B LE)
 *    P4      (0x20~0x27) : 试运行计数槽 A ([0x20]=c, [0x21]=~c, 由 ota_cnt 管理)
 *    P5      (0x28~0x2F) : 试运行计数槽 B ([0x28]=c, [0x29]=~c, 由 ota_cnt 管理)
 *    P6~P13  (0x30~0x6F) : 备份块 1~8 元数据表 (每块 1 独立页: 0x30 + (block-1)*8)
 *                            +0..3 固件大小 size  (4 B LE)
 *                            +4..7 固件 CRC32    (4 B LE; 0 / 0xFFFFFFFF = 未记录)
 *    P14~P31 (0x70~0xFF) : 144 B 连续空闲区
 ******************************************************************************
 */

#ifndef _BSP_AT24C02_H
#define _BSP_AT24C02_H

#include "stm32f4xx.h"

/* ======================= I2C1 硬件参数 ======================= */
#define EEPROM_I2C              I2C1
#define EEPROM_I2C_CLK          RCC_APB1Periph_I2C1
#define EEPROM_I2C_GPIO_PORT    GPIOB
#define EEPROM_I2C_GPIO_CLK     RCC_AHB1Periph_GPIOB
#define EEPROM_I2C_SCL_PIN      GPIO_Pin_8
#define EEPROM_I2C_SDA_PIN      GPIO_Pin_9
#define EEPROM_I2C_AF           GPIO_AF_I2C1

#define EEPROM_DEV_ADDR         0xA0u
#define EEPROM_PAGE_SIZE        8u
#define EEPROM_MAX_TIMEOUT      0xFFFFu

#define AT_PAGE_SIZE            EEPROM_PAGE_SIZE
#define AT_FLAG_SIZE            4u
#define AT_STA_ADDR             0x00u

/* ======================= WiFi 配置 (布局 v3, P1~P3) ======================= */
#define WIFI_MODE_STA           1u
#define WIFI_MODE_AP            2u

#define WIFI_SSID_FIELD_SIZE    8u
#define WIFI_PWD_FIELD_SIZE     8u
#define WIFI_SSID_MAX_LEN       WIFI_SSID_FIELD_SIZE
#define WIFI_PWD_MAX_LEN        WIFI_PWD_FIELD_SIZE

#define AT_WIFI_CFG_START       0x08u
#define AT_WIFI_CFG_SIZE        24u     /* P1~P3: 0x08~0x1F */
#define AT_WIFI_SSID_ADDR       0x08u   /* P1: 8 B 定长 */
#define AT_WIFI_PWD_ADDR        0x10u   /* P2: 8 B 定长 */
#define AT_WIFI_MODE_ADDR       0x18u   /* P3: 1 B */
#define AT_LAYOUT_VER_ADDR      0x1Cu   /* P3: 4 B LE */
#define AT_LAYOUT_VER_VALUE     0x00000003u

/* ======================= 备份块 1~8 元数据表 (P6~P13) ======================= */
#define AT_BACKUP_META_ADDR     0x30u
#define AT_BACKUP_META_STRIDE   8u      /* 每块 1 个 8 B 页: size[4] + crc32[4] */

typedef struct {
    uint8_t mode;
    char    ssid[WIFI_SSID_MAX_LEN + 1];
    char    pwd[WIFI_PWD_MAX_LEN + 1];
} WifiConfigHandle_t;

/* I2C1 底层接口 (0=成功, 1=失败) */
void     I2C_EE_Init(void);
uint8_t  I2C_EE_ByteWrite(uint16_t addr, uint8_t *pData, uint8_t len);
uint8_t  I2C_EE_ByteRead(uint16_t addr, uint8_t *pData, uint8_t len);

/* 元数据读写接口 */
void     Bsp_At24c02_Write_Page(uint16_t addr, uint8_t *data, uint16_t size);
void     Bsp_At24c02_Read_Page(uint16_t addr, uint8_t *data, uint16_t size);

uint32_t Bsp_At24c02_Read_OTAFlag(void);
void     Bsp_At24c02_Set_OTAFlagValue(uint32_t flag);
void     Bsp_At24c02_Set_OTAFlag(void);
void     Bsp_At24c02_Reset_OTAFlag(void);

void     Bsp_At24c02_Read_WifiConfig(WifiConfigHandle_t *cfg);
void     Bsp_At24c02_Write_WifiConfig(const WifiConfigHandle_t *cfg);
void     Bsp_At24c02_Erase_WifiConfig(void);

uint8_t  Bsp_At24c02_Read_BackupMeta(uint8_t block, uint32_t *size, uint32_t *crc32);
uint8_t  Bsp_At24c02_Write_BackupMeta(uint8_t block, uint32_t size, uint32_t crc32);

#endif /* _BSP_AT24C02_H */
