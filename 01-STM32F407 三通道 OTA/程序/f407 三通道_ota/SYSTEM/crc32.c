/**
 ******************************************************************************
 * @file    crc32.c
 * @brief   整片固件 CRC32 实现(与 Python zlib.crc32 一致)
 *
 *  逐位实现而非查表: 表要占 1 KB Flash, B 区一共只有 32 KB,
 *  而校验只在传输结束/搬运结束时算一次, 慢几毫秒无所谓。
 ******************************************************************************
 */

#include "crc32.h"
#include "bsp_w25q128.h"
#include "bsp_iwdg.h"

#define CRC32_CHUNK     1024u

/* 外部 Flash 分块读回缓冲(栈只有 0x400, 不能放局部) */
static uint8_t crc_rbuf[CRC32_CHUNK];

/**
 * @brief  增量更新 CRC 寄存器(初值 0xFFFFFFFF, 不取反)
 */
uint32_t Ota_Crc32_Update(uint32_t crc, const uint8_t *data, uint32_t len)
{
    uint32_t i;
    uint8_t  b;

    for (i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (b = 0; b < 8; b++) {
            if (crc & 0x00000001u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc = (crc >> 1);
            }
        }
    }

    return crc;
}

/**
 * @brief  计算一片固件的 CRC32(内部直接寻址 / 外部分块读回)
 */
uint32_t Ota_Crc32_Image(uint32_t base, uint32_t size, uint8_t from_ext)
{
    uint32_t reg = 0xFFFFFFFFu;
    uint32_t off = 0;

    while (off < size) {
        uint32_t n = size - off;
        const uint8_t *p;

        Bsp_Iwdg_Feed();

        if (n > CRC32_CHUNK) {
            n = CRC32_CHUNK;
        }

        if (from_ext) {
            Bsp_W25q128_Read_Page(base + off, crc_rbuf, (uint16_t)n);
            p = crc_rbuf;
        } else {
            p = (const uint8_t *)(base + off);
        }

        reg = Ota_Crc32_Update(reg, p, n);
        off += n;
    }

    return ~reg;
}
