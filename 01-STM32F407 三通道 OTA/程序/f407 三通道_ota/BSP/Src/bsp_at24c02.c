/**
 ******************************************************************************
 * @file    bsp_at24c02.c
 * @brief   AT24C02 (I2C1 EEPROM) 自包含驱动 —— 连续页对齐布局 v3 (0x00~0x6F)
 ******************************************************************************
 */

#include "bsp_at24c02.h"
#include "bsp_clock.h"
#include "ota_layout.h"
#include "ota_proto.h"
#include <stdio.h>
#include <string.h>

/* ========================================================================
 *  I2C1 底层驱动 (PB8=SCL, PB9=SDA, 100 kHz)
 * ======================================================================== */

static uint8_t I2C_WaitEvent(uint32_t event)
{
    uint32_t timeout = EEPROM_MAX_TIMEOUT;

    while (!I2C_CheckEvent(EEPROM_I2C, event)) {
        if (--timeout == 0u) {
            return 1u;
        }
    }
    return 0u;
}

void I2C_EE_Init(void)
{
    GPIO_InitTypeDef gpioInit;
    I2C_InitTypeDef  i2cInit;

    RCC_AHB1PeriphClockCmd(EEPROM_I2C_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(EEPROM_I2C_CLK, ENABLE);

    gpioInit.GPIO_Pin   = EEPROM_I2C_SCL_PIN | EEPROM_I2C_SDA_PIN;
    gpioInit.GPIO_Mode  = GPIO_Mode_AF;
    gpioInit.GPIO_OType = GPIO_OType_OD;
    gpioInit.GPIO_PuPd  = GPIO_PuPd_UP;
    gpioInit.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(EEPROM_I2C_GPIO_PORT, &gpioInit);

    GPIO_PinAFConfig(EEPROM_I2C_GPIO_PORT, GPIO_PinSource8, EEPROM_I2C_AF);
    GPIO_PinAFConfig(EEPROM_I2C_GPIO_PORT, GPIO_PinSource9, EEPROM_I2C_AF);

    I2C_DeInit(EEPROM_I2C);
    i2cInit.I2C_Mode                = I2C_Mode_I2C;
    i2cInit.I2C_DutyCycle           = I2C_DutyCycle_2;
    i2cInit.I2C_OwnAddress1         = 0x00;
    i2cInit.I2C_Ack                 = I2C_Ack_Enable;
    i2cInit.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2cInit.I2C_ClockSpeed          = 100000;
    I2C_Init(EEPROM_I2C, &i2cInit);

    I2C_Cmd(EEPROM_I2C, ENABLE);
    I2C_AcknowledgeConfig(EEPROM_I2C, ENABLE);
}

uint8_t I2C_EE_ByteWrite(uint16_t addr, uint8_t *pData, uint8_t len)
{
    uint16_t offset = 0u;
    uint8_t  error  = 0u;

    if (addr > 255u) {
        return 1u;
    }

    while (offset < len) {
        uint8_t remainInPage = (uint8_t)(EEPROM_PAGE_SIZE - (addr % EEPROM_PAGE_SIZE));
        uint8_t bytesToWrite = ((len - offset) < remainInPage)
                             ? (uint8_t)(len - offset)
                             : remainInPage;

        do {
            uint16_t i;

            I2C_GenerateSTART(EEPROM_I2C, ENABLE);
            if (I2C_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT)) { error = 1u; break; }

            I2C_Send7bitAddress(EEPROM_I2C, EEPROM_DEV_ADDR, I2C_Direction_Transmitter);
            if (I2C_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) { error = 1u; break; }

            I2C_SendData(EEPROM_I2C, (uint8_t)addr);
            if (I2C_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) { error = 1u; break; }

            for (i = 0u; i < bytesToWrite; i++) {
                I2C_SendData(EEPROM_I2C, pData[offset + i]);
                if (I2C_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) { error = 1u; break; }
            }
            if (error) {
                break;
            }

            I2C_GenerateSTOP(EEPROM_I2C, ENABLE);
            Delay_ms(5u);
        } while (0);

        if (error) {
            I2C_GenerateSTOP(EEPROM_I2C, ENABLE);
            return 1u;
        }

        offset = (uint16_t)(offset + bytesToWrite);
        addr   = (uint16_t)(addr + bytesToWrite);
    }

    return 0u;
}

uint8_t I2C_EE_ByteRead(uint16_t addr, uint8_t *pData, uint8_t len)
{
    uint8_t error = 0u;

    if (addr > 255u) {
        return 1u;
    }

    do {
        uint16_t i;

        I2C_GenerateSTART(EEPROM_I2C, ENABLE);
        if (I2C_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT)) { error = 1u; break; }

        I2C_Send7bitAddress(EEPROM_I2C, EEPROM_DEV_ADDR, I2C_Direction_Transmitter);
        if (I2C_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) { error = 1u; break; }

        I2C_SendData(EEPROM_I2C, (uint8_t)addr);
        if (I2C_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) { error = 1u; break; }

        I2C_GenerateSTART(EEPROM_I2C, ENABLE);
        if (I2C_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT)) { error = 1u; break; }

        I2C_Send7bitAddress(EEPROM_I2C, EEPROM_DEV_ADDR, I2C_Direction_Receiver);
        if (I2C_WaitEvent(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)) { error = 1u; break; }

        for (i = 0u; i < len; i++) {
            if (i == (uint16_t)(len - 1u)) {
                I2C_AcknowledgeConfig(EEPROM_I2C, DISABLE);
            }

            if (I2C_WaitEvent(I2C_EVENT_MASTER_BYTE_RECEIVED)) {
                error = 1u;
                break;
            }

            pData[i] = I2C_ReceiveData(EEPROM_I2C);
        }
        if (error) {
            break;
        }

        I2C_GenerateSTOP(EEPROM_I2C, ENABLE);
        I2C_AcknowledgeConfig(EEPROM_I2C, ENABLE);
    } while (0);

    if (error) {
        I2C_GenerateSTOP(EEPROM_I2C, ENABLE);
        I2C_AcknowledgeConfig(EEPROM_I2C, ENABLE);
        return 1u;
    }

    return 0u;
}

/* ========================================================================
 *  AT24C02 页读写与 OTA 元数据 (布局 v3)
 * ======================================================================== */

void Bsp_At24c02_Write_Page(uint16_t addr, uint8_t *data, uint16_t size)
{
    if (size == 0u) {
        return;
    }
    if (I2C_EE_ByteWrite(addr, data, (uint8_t)size) != 0u) {
        printf("AT24C02 write fail at addr 0x%02X\r\n", (unsigned)addr);
    }
}

void Bsp_At24c02_Read_Page(uint16_t addr, uint8_t *data, uint16_t size)
{
    if (I2C_EE_ByteRead(addr, data, (uint8_t)size) != 0u) {
        printf("AT24C02 read fail at addr 0x%02X\r\n", (unsigned)addr);
    }
}

uint32_t Bsp_At24c02_Read_OTAFlag(void)
{
    uint8_t buf[AT_FLAG_SIZE] = {0};

    if (I2C_EE_ByteRead(AT_STA_ADDR, buf, AT_FLAG_SIZE) != 0u) {
        return 0u;
    }
    return Ota_ReadU32LE(buf);
}

void Bsp_At24c02_Set_OTAFlagValue(uint32_t flag)
{
    uint8_t buf[AT_FLAG_SIZE];

    Ota_WriteU32LE(buf, flag);
    Bsp_At24c02_Write_Page(AT_STA_ADDR, buf, AT_FLAG_SIZE);
}

void Bsp_At24c02_Set_OTAFlag(void)
{
    Bsp_At24c02_Set_OTAFlagValue(OTA_SET_FLAG);
}

void Bsp_At24c02_Reset_OTAFlag(void)
{
    uint8_t buf[AT_FLAG_SIZE] = {0};

    Bsp_At24c02_Write_Page(AT_STA_ADDR, buf, AT_FLAG_SIZE);
}

/* ======================= WiFi 配置 (布局 v3, P1~P3) ======================= */

static void at24c02_write_fixed_str(uint16_t addr, const char *s, uint16_t field_size)
{
    uint8_t  buf[WIFI_SSID_FIELD_SIZE];
    uint16_t n = 0u;

    while ((n < field_size) && (s[n] != '\0')) {
        n++;
    }
    memcpy(buf, s, n);
    if (n < field_size) {
        memset(&buf[n], 0x00, (size_t)(field_size - n));
    }
    Bsp_At24c02_Write_Page(addr, buf, field_size);
}

void Bsp_At24c02_Read_WifiConfig(WifiConfigHandle_t *cfg)
{
    uint8_t  ver_le[4] = {0};
    uint32_t ver;

    memset(cfg, 0, sizeof(*cfg));

    if (I2C_EE_ByteRead(AT_LAYOUT_VER_ADDR, ver_le, 4u) != 0u) {
        return;
    }
    ver = Ota_ReadU32LE(ver_le);
    if (ver != AT_LAYOUT_VER_VALUE) {
        printf("AT24C02 layout ver 0x%08lX != 0x%08lX, ignore saved wifi cfg\r\n",
               (unsigned long)ver, (unsigned long)AT_LAYOUT_VER_VALUE);
        return;
    }

    Bsp_At24c02_Read_Page(AT_WIFI_MODE_ADDR, &cfg->mode, 1u);
    Bsp_At24c02_Read_Page(AT_WIFI_SSID_ADDR, (uint8_t *)cfg->ssid, WIFI_SSID_FIELD_SIZE);
    Bsp_At24c02_Read_Page(AT_WIFI_PWD_ADDR,  (uint8_t *)cfg->pwd,  WIFI_PWD_FIELD_SIZE);

    cfg->ssid[WIFI_SSID_MAX_LEN] = '\0';
    cfg->pwd[WIFI_PWD_MAX_LEN]   = '\0';
}

void Bsp_At24c02_Write_WifiConfig(const WifiConfigHandle_t *cfg)
{
    uint8_t p3[8];

    at24c02_write_fixed_str(AT_WIFI_SSID_ADDR, cfg->ssid, WIFI_SSID_FIELD_SIZE);
    at24c02_write_fixed_str(AT_WIFI_PWD_ADDR,  cfg->pwd,  WIFI_PWD_FIELD_SIZE);

    memset(p3, 0, sizeof(p3));
    p3[0] = cfg->mode;
    Ota_WriteU32LE(&p3[4], AT_LAYOUT_VER_VALUE);
    Bsp_At24c02_Write_Page(AT_WIFI_MODE_ADDR, p3, (uint16_t)sizeof(p3));
}

void Bsp_At24c02_Erase_WifiConfig(void)
{
    uint8_t ff[AT_PAGE_SIZE];
    uint8_t i;

    memset(ff, 0xFF, sizeof(ff));
    for (i = 0u; i < (AT_WIFI_CFG_SIZE / AT_PAGE_SIZE); i++) {
        Bsp_At24c02_Write_Page((uint16_t)(AT_WIFI_CFG_START + (uint16_t)i * AT_PAGE_SIZE),
                               ff, AT_PAGE_SIZE);
    }
}

/* ======================= 备份块 1~8 元数据表 (P6~P13) ======================= */

uint8_t Bsp_At24c02_Read_BackupMeta(uint8_t block, uint32_t *size, uint32_t *crc32)
{
    uint8_t  raw[AT_BACKUP_META_STRIDE];
    uint16_t addr;

    if ((block < 1u) || (block > 8u)) {
        return 0u;
    }

    addr = (uint16_t)(AT_BACKUP_META_ADDR + (uint16_t)(block - 1u) * AT_BACKUP_META_STRIDE);
    if (I2C_EE_ByteRead(addr, raw, AT_BACKUP_META_STRIDE) != 0u) {
        return 0u;
    }

    if (size != NULL) {
        *size = Ota_ReadU32LE(&raw[0]);
    }
    if (crc32 != NULL) {
        *crc32 = Ota_ReadU32LE(&raw[4]);
    }
    return 1u;
}

uint8_t Bsp_At24c02_Write_BackupMeta(uint8_t block, uint32_t size, uint32_t crc32)
{
    uint8_t  raw[AT_BACKUP_META_STRIDE];
    uint8_t  rb[AT_BACKUP_META_STRIDE];
    uint16_t addr;

    if ((block < 1u) || (block > 8u)) {
        return 0u;
    }

    addr = (uint16_t)(AT_BACKUP_META_ADDR + (uint16_t)(block - 1u) * AT_BACKUP_META_STRIDE);
    Ota_WriteU32LE(&raw[0], size);
    Ota_WriteU32LE(&raw[4], crc32);

    if (I2C_EE_ByteWrite(addr, raw, AT_BACKUP_META_STRIDE) != 0u) {
        printf("AT24C02 backup meta write fail (block %u)\r\n", (unsigned)block);
        return 0u;
    }
    if ((I2C_EE_ByteRead(addr, rb, AT_BACKUP_META_STRIDE) != 0u) ||
        (memcmp(raw, rb, AT_BACKUP_META_STRIDE) != 0)) {
        printf("AT24C02 backup meta verify fail (block %u)\r\n", (unsigned)block);
        return 0u;
    }

    printf("Backup block %u meta saved (size=0x%08lX crc32=0x%08lX)\r\n",
           (unsigned)block, (unsigned long)size, (unsigned long)crc32);
    return 1u;
}
