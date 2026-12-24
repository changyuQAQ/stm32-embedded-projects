/**
 ******************************************************************************
 * @file    ota_writer.h
 * @brief   统一写入器: 外部暂存/备份落盘 + 4 字节尾块补齐 + 整片 CRC32 + 原子搬运 A 区
 ******************************************************************************
 */

#ifndef _OTA_WRITER_H
#define _OTA_WRITER_H

#include "stm32f4xx.h"
#include "ota_layout.h"

/* 落盘粒度 = Xmodem-1K 一帧的数据长度 */
#define OTA_WRITER_BLOCK    OTA_BLOCK_SIZE

/* 目标定义: 0 = 外部 W25Q128 Block 0 暂存区(校验通过后再 CommitStage 进 A 区), 1~8 = 备份块 */
#define OTA_TARGET_STAGE_A  0u

/* 返回码: 0 成功, 负数为错误 */
#define OTA_OK              0
#define OTA_ERR_PARAM      (-1)     /* 目标/长度非法 */
#define OTA_ERR_FLASH      (-2)     /* 擦除/写入失败 */
#define OTA_ERR_CRC        (-3)     /* 整片 CRC 不一致 */

typedef struct {
    uint8_t  target;            /* 0 = 暂存区(W25Q Block0), 1~8 = 备份块, 0xFF = 内部 A 区 */
    uint8_t  has_crc;           /* 1 = 已设定期望 CRC32 */
    uint32_t size;              /* 固件总长, Begin 时给定 */
    uint32_t written;           /* 已接收字节数(不含填充) */
    uint32_t flushed;           /* 已落盘字节数(含填充) */
    uint32_t crc_expect;        /* 期望 CRC32 */
    uint32_t crc_run;           /* End 时读回算出的 CRC32 */
    uint16_t fill;              /* 当前 1KB 块已攒字节数 */
    uint8_t  buf[OTA_WRITER_BLOCK + 4u];   /* +4: 尾块用 0xFF 补齐到 4 字节 */
} ota_writer_t;

void OtaWriter_SetCrc(ota_writer_t *w, uint32_t crc);
int  OtaWriter_Begin(ota_writer_t *w, uint8_t target, uint32_t size);
int  OtaWriter_Put(ota_writer_t *w, const uint8_t *d, uint16_t n);
int  OtaWriter_WriteBlock(ota_writer_t *w, uint32_t seq, const uint8_t *d, uint16_t n);
int  OtaWriter_End(ota_writer_t *w, uint8_t verify_crc);
int  OtaWriter_CommitStage(ota_writer_t *w);
int  OtaWriter_Apply(ota_writer_t *w, uint8_t block);

#endif /* _OTA_WRITER_H */
