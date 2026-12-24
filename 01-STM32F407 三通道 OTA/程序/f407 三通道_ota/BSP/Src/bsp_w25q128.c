/**
 ******************************************************************************
 * @file    bsp_w25q128.c
 * @brief   W25Q128 (16 MB SPI NorFlash) 自包含驱动实现 (SPI1: PB3/4/5, CS=PB14)
 ******************************************************************************
 */

#include "bsp_w25q128.h"
#include <stdio.h>

#define W25Q_MAX_READ_LEN       (W25Q_PAGE_SIZE * 4u)   /* 1024 B */
#define W25Q_BUSY_TIMEOUT       0xFFFFFu

#define FLASH_CS_LOW()          GPIO_ResetBits(GPIOB, GPIO_Pin_14)
#define FLASH_CS_HIGH()         GPIO_SetBits(GPIOB, GPIO_Pin_14)

/* W25Q128 命令字 */
#define W25X_WriteEnable        0x06u
#define W25X_ReadStatusReg      0x05u
#define W25X_ReadData           0x03u
#define W25X_PageProgram        0x02u
#define W25X_SectorErase        0x20u

/* ========================================================================
 *  SPI1 底层通信
 * ======================================================================== */

static uint8_t spi1_rw_byte(uint8_t tx_data)
{
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET) {
    }
    SPI_I2S_SendData(SPI1, tx_data);
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET) {
    }
    return (uint8_t)SPI_I2S_ReceiveData(SPI1);
}

static void spi1_send_addr24(uint32_t addr)
{
    spi1_rw_byte((uint8_t)((addr >> 16) & 0xFFu));
    spi1_rw_byte((uint8_t)((addr >> 8) & 0xFFu));
    spi1_rw_byte((uint8_t)(addr & 0xFFu));
}

static void w25q_write_enable(void)
{
    FLASH_CS_LOW();
    spi1_rw_byte(W25X_WriteEnable);
    FLASH_CS_HIGH();
}

static uint8_t w25q_read_status(void)
{
    uint8_t status;

    FLASH_CS_LOW();
    spi1_rw_byte(W25X_ReadStatusReg);
    status = spi1_rw_byte(0xFFu);
    FLASH_CS_HIGH();
    return status;
}

static void w25q_wait_busy(void)
{
    uint32_t timeout = W25Q_BUSY_TIMEOUT;

    /* 带超时上限, 防止外置 Flash 未接好时死循环 */
    while (((w25q_read_status() & 0x01u) != 0u) && (--timeout != 0u)) {
    }
}

static void w25q_read_raw(uint32_t addr, uint8_t *buf, uint32_t len)
{
    FLASH_CS_LOW();
    spi1_rw_byte(W25X_ReadData);
    spi1_send_addr24(addr);
    while (len-- > 0u) {
        *buf++ = spi1_rw_byte(0xFFu);
    }
    FLASH_CS_HIGH();
}

static void w25q_write_page_raw(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    w25q_write_enable();
    FLASH_CS_LOW();
    spi1_rw_byte(W25X_PageProgram);
    spi1_send_addr24(addr);
    while (len-- > 0u) {
        spi1_rw_byte(*buf++);
    }
    FLASH_CS_HIGH();
    w25q_wait_busy();
}

/* ========================================================================
 *  对外接口
 * ======================================================================== */

void Bsp_W25q128_Init(void)
{
    GPIO_InitTypeDef gpio;
    SPI_InitTypeDef  spi;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);

    /* CS: PB14 推挽输出 */
    gpio.GPIO_Pin   = GPIO_Pin_14;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    FLASH_CS_HIGH();

    /* SCK(PB3) / MISO(PB4) / MOSI(PB5) 复用为 SPI1 */
    gpio.GPIO_Pin  = GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    GPIO_Init(GPIOB, &gpio);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource3, GPIO_AF_SPI1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource4, GPIO_AF_SPI1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource5, GPIO_AF_SPI1);

    /* SPI1 主模式 Mode0, PCLK2(84MHz)/4 = 21MHz */
    spi.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode              = SPI_Mode_Master;
    spi.SPI_DataSize          = SPI_DataSize_8b;
    spi.SPI_CPOL              = SPI_CPOL_Low;
    spi.SPI_CPHA              = SPI_CPHA_1Edge;
    spi.SPI_NSS               = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_4;
    spi.SPI_FirstBit          = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial     = 7;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);
}

void Bsp_W25q128_Write_Page(uint32_t addr, uint8_t *pdata, uint16_t len)
{
    uint32_t remain = len;

    if ((len == 0u) || (len > W25Q_PAGE_SIZE)) {
        printf("Error: Write_Page len=%d invalid\r\n", (int)len);
        return;
    }

    while (remain > 0u) {
        uint32_t page_remain = W25Q_PAGE_SIZE - (addr % W25Q_PAGE_SIZE);
        uint32_t n           = (remain < page_remain) ? remain : page_remain;

        w25q_write_page_raw(addr, pdata, n);
        addr   += n;
        pdata  += n;
        remain -= n;
    }
}

void Bsp_W25q128_Read_Page(uint32_t addr, uint8_t *pdata, uint16_t len)
{
    if ((len == 0u) || (len > W25Q_MAX_READ_LEN)) {
        printf("Error: Read_Page len=%d invalid\r\n", (int)len);
        return;
    }

    w25q_read_raw(addr, pdata, len);
}

uint8_t Bsp_W25q128_Erasure_Sector(uint32_t addr)
{
    uint8_t buf[4];
    uint8_t i;

    w25q_write_enable();
    FLASH_CS_LOW();
    spi1_rw_byte(W25X_SectorErase);
    spi1_send_addr24(addr);
    FLASH_CS_HIGH();
    w25q_wait_busy();

    /* 读回扇区首尾各 4 字节确认已擦成 0xFF */
    w25q_read_raw(addr, buf, sizeof(buf));
    for (i = 0u; i < sizeof(buf); i++) {
        if (buf[i] != 0xFFu) {
            printf("External flash erase verify failed @0x%06lX (head[%d]=0x%02X)\r\n",
                   (unsigned long)addr, (int)i, buf[i]);
            return 0u;
        }
    }

    w25q_read_raw(addr + W25Q_SECTOR_SIZE - sizeof(buf), buf, sizeof(buf));
    for (i = 0u; i < sizeof(buf); i++) {
        if (buf[i] != 0xFFu) {
            printf("External flash erase verify failed @0x%06lX (tail[%d]=0x%02X)\r\n",
                   (unsigned long)(addr + W25Q_SECTOR_SIZE - sizeof(buf)), (int)i, buf[i]);
            return 0u;
        }
    }

    return 1u;
}
