/**
 ******************************************************************************
 * @file    bsp_at24c02.h
 * @brief   AT24C02 (I2C1 EEPROM, PB8/PB9) 自包含驱动 —— 连续页对齐布局 v3 (与 BL 同源)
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

typedef struct {
    uint8_t mode;
    char    ssid[WIFI_SSID_MAX_LEN + 1];
    char    pwd[WIFI_PWD_MAX_LEN + 1];
} WifiConfigHandle_t;

void     I2C_EE_Init(void);
uint8_t  I2C_EE_ByteWrite(uint16_t addr, uint8_t *pData, uint8_t len);
uint8_t  I2C_EE_ByteRead(uint16_t addr, uint8_t *pData, uint8_t len);

void     Bsp_At24c02_Write_Page(uint16_t addr, uint8_t *data, uint16_t size);
void     Bsp_At24c02_Read_Page(uint16_t addr, uint8_t *data, uint16_t size);

uint32_t Bsp_At24c02_Read_OTAFlag(void);
void     Bsp_At24c02_Set_OTAFlagValue(uint32_t flag);
void     Bsp_At24c02_Set_OTAFlag(void);
void     Bsp_At24c02_Reset_OTAFlag(void);

void     Bsp_At24c02_Read_WifiConfig(WifiConfigHandle_t *cfg);
void     Bsp_At24c02_Write_WifiConfig(const WifiConfigHandle_t *cfg);
void     Bsp_At24c02_Erase_WifiConfig(void);

#endif /* _BSP_AT24C02_H */
