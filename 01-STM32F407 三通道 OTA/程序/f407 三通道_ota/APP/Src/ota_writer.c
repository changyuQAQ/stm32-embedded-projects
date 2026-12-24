/**
 ******************************************************************************
 * @file    ota_writer.c
 * @brief   统一写入器实现 —— 三路共用“外部暂存/备份落盘 + 校验 + 原子搬运 A 区”
 *
 *  存储映射:
 *    - target = 0 (OTA_TARGET_STAGE_A): W25Q128 Block 0 (0x000000, 上限 APP_SIZE 992KB)
 *        下载期间完全不动内部 A 区; 整片 CRC32 + 向量表校验通过后, 再由
 *        OtaWriter_CommitStage() 一次性搬运至内部 A 区。
 *    - target = 1~8                   : W25Q128 备份块 1~8 (0x100000 起, 每块 896KB)
 *    - target = 0xFF (内部专用)        : 内部 A 区 (APP_START = 0x08008000)
 ******************************************************************************
 */

#include "ota_writer.h"
#include "ota_cnt.h"
#include "crc32.h"
#include "bsp_internal_flash.h"
#include "bsp_w25q128.h"
#include "bsp_at24c02.h"
#include "bsp_iwdg.h"
#include <stdio.h>
#include <string.h>

/* 内部专用目标: 仅在 OtaWriter_CommitStage / OtaWriter_Apply 搬运到 A 区时使用 */
#define OTA_TARGET_INTERNAL_A   0xFFu

/* 搬运(外部块/暂存区 -> A区)用的中转缓冲: 栈只有 0x400, 必须静态 */
static uint8_t apply_buf[OTA_WRITER_BLOCK];
/* CAN 按块写入时的 4 字节补齐缓冲(同样不能放栈上) */
static uint8_t blk_buf[OTA_WRITER_BLOCK + 4u];

/* ------------------------------------------------------------------
 *  目标基址与介质判别
 * ------------------------------------------------------------------ */
static uint8_t OtaWriter_IsInternal(const ota_writer_t *w)
{
    return (w->target == OTA_TARGET_INTERNAL_A) ? 1u : 0u;
}

static uint32_t OtaWriter_Base(const ota_writer_t *w)
{
    if (w->target == OTA_TARGET_INTERNAL_A) {
        return APP_START;
    }
    if (w->target == OTA_TARGET_STAGE_A) {
        return ExterFlash_ADDR;
    }
    return BACKUP_BLOCK_START + ((uint32_t)(w->target - 1u) * BACKUP_BLOCK_SIZE);
}

/* ------------------------------------------------------------------
 *  设置期望 CRC32
 * ------------------------------------------------------------------ */
void OtaWriter_SetCrc(ota_writer_t *w, uint32_t crc)
{
    w->crc_expect = crc;
    w->has_crc    = 1u;
}

/* ------------------------------------------------------------------
 *  校验外部 Flash 镜像前 8 字节 F407 A 区向量表
 * ------------------------------------------------------------------ */
static uint8_t otawriter_check_ext_vector(uint32_t ext_base, const char *label)
{
    uint8_t  hdr[8];
    uint32_t sp, pc;

    Bsp_W25q128_Read_Page(ext_base, hdr, 8u);
    sp = Ota_ReadU32LE(&hdr[0]);
    pc = Ota_ReadU32LE(&hdr[4]);

    if (!Ota_IsValidAppVector(sp, pc)) {
        printf("%s invalid vector table (sp=0x%08lX pc=0x%08lX), Area A untouched\r\n",
               label, (unsigned long)sp, (unsigned long)pc);
        return 0u;
    }
    return 1u;
}

/* ------------------------------------------------------------------
 *  原始写入(len 必须是 4 的倍数: 内部 Flash 按字编程)
 * ------------------------------------------------------------------ */
static int OtaWriter_RawWrite(ota_writer_t *w, uint32_t addr,
                              const uint8_t *d, uint16_t len)
{
    if (OtaWriter_IsInternal(w)) {
        if (!Bsp_Internal_Flash_Write(addr, (uint8_t *)d, (uint32_t)len / 4u)) {
            printf("internal write failed @0x%08lX\r\n", (unsigned long)addr);
            return OTA_ERR_FLASH;
        }
        return OTA_OK;
    } else {
        uint16_t off = 0;

        while (off < len) {
            /* W25Q 一次最多写一页(256B), 且不能跨页 */
            uint16_t page_remain = (uint16_t)(W25Q_PAGE_SIZE - ((addr + off) & 0xFFu));
            uint16_t chunk       = (uint16_t)(len - off);

            if (chunk > page_remain) {
                chunk = page_remain;
            }
            Bsp_W25q128_Write_Page(addr + off, (uint8_t *)&d[off], chunk);
            off = (uint16_t)(off + chunk);
        }
        return OTA_OK;
    }
}

/* ------------------------------------------------------------------
 *  把攒满的 1KB 块落盘
 * ------------------------------------------------------------------ */
static int OtaWriter_Flush(ota_writer_t *w)
{
    int rc;

    if (w->fill == 0) {
        return OTA_OK;
    }

    rc = OtaWriter_RawWrite(w, OtaWriter_Base(w) + w->flushed,
                            w->buf, w->fill);
    if (rc != OTA_OK) {
        return rc;
    }

    w->flushed = (uint32_t)(w->flushed + w->fill);
    w->fill    = 0;

    return OTA_OK;
}

/* ------------------------------------------------------------------
 *  Begin: 校验 + 按 size 精准擦除
 * ------------------------------------------------------------------ */
int OtaWriter_Begin(ota_writer_t *w, uint8_t target, uint32_t size)
{
    w->target     = target;
    w->has_crc    = 0u;
    w->size       = size;
    w->written    = 0u;
    w->flushed    = 0u;
    w->fill       = 0u;
    w->crc_expect = 0u;
    w->crc_run    = 0u;

    if (size == 0u) {
        printf("invalid size 0\r\n");
        return OTA_ERR_PARAM;
    }

    if (target == OTA_TARGET_INTERNAL_A) {
        /* ---------- 内部 A 区(仅供 CommitStage / Apply 调用) ---------- */
        uint8_t num;

        if (size > APP_SIZE) {
            printf("size %lu > Area A (%lu)\r\n",
                   (unsigned long)size, (unsigned long)APP_SIZE);
            return OTA_ERR_PARAM;
        }

        num = Bsp_Internal_Flash_SectorsNeeded(size);
        printf("erasing Area A: %lu B, %u sector(s)\r\n",
               (unsigned long)size, (unsigned)num);

        if (!Bsp_Internal_Flash_Erasure(APP_ERASE_FIRST_SECTOR, num)) {
            printf("internal erase failed\r\n");
            return OTA_ERR_FLASH;
        }
    } else if (target == OTA_TARGET_STAGE_A) {
        /* ---------- 外部 W25Q128 Block 0 暂存区(不触碰内部 A 区) ---------- */
        uint32_t sectors;
        uint32_t i;

        if ((size > APP_SIZE) || (size > BLOCK0_SIZE)) {
            printf("size %lu > Area A / staging (%lu)\r\n",
                   (unsigned long)size, (unsigned long)APP_SIZE);
            return OTA_ERR_PARAM;
        }

        sectors = (size + W25Q_SECTOR_SIZE - 1u) / W25Q_SECTOR_SIZE;
        printf("erasing W25Q stage (block 0): %lu B, %lu sector(s) [Area A untouched]\r\n",
               (unsigned long)size, (unsigned long)sectors);

        for (i = 0u; i < sectors; i++) {
            Bsp_Iwdg_Feed();
            if (!Bsp_W25q128_Erasure_Sector(ExterFlash_ADDR + i * W25Q_SECTOR_SIZE)) {
                printf("stage erase failed @0x%06lX\r\n",
                       (unsigned long)(ExterFlash_ADDR + i * W25Q_SECTOR_SIZE));
                return OTA_ERR_FLASH;
            }
        }
    } else if ((target >= 1u) && (target <= 8u)) {
        /* ---------- 外部备份块 1~8 ---------- */
        uint32_t base = OtaWriter_Base(w);
        uint32_t sectors;
        uint32_t i;

        if (size > BACKUP_BLOCK_SIZE) {
            printf("size %lu > block %u (%lu)\r\n",
                   (unsigned long)size, (unsigned)target,
                   (unsigned long)BACKUP_BLOCK_SIZE);
            return OTA_ERR_PARAM;
        }

        sectors = (size + W25Q_SECTOR_SIZE - 1u) / W25Q_SECTOR_SIZE;
        printf("erasing backup block %u: %lu B, %lu sector(s)\r\n",
               (unsigned)target, (unsigned long)size, (unsigned long)sectors);

        for (i = 0u; i < sectors; i++) {
            Bsp_Iwdg_Feed();
            if (!Bsp_W25q128_Erasure_Sector(base + i * W25Q_SECTOR_SIZE)) {
                printf("external erase failed @0x%06lX\r\n",
                       (unsigned long)(base + i * W25Q_SECTOR_SIZE));
                return OTA_ERR_FLASH;
            }
        }
    } else {
        printf("invalid target %u\r\n", (unsigned)target);
        return OTA_ERR_PARAM;
    }

    return OTA_OK;
}

/* ------------------------------------------------------------------
 *  Put: 顺序追加, 攒满 1KB 落盘
 * ------------------------------------------------------------------ */
int OtaWriter_Put(ota_writer_t *w, const uint8_t *d, uint16_t n)
{
    while ((n > 0) && (w->written < w->size)) {
        uint16_t room = (uint16_t)(OTA_WRITER_BLOCK - w->fill);
        uint32_t left = w->size - w->written;
        uint16_t take = (n < room) ? n : room;
        int      rc;

        /* 只接受 size 以内的字节: 主机用 0x1A 补齐的尾巴到此为止,
         * 这样落盘长度与整片 CRC 的区间都是 size(对齐后 4 字节) */
        if ((uint32_t)take > left) {
            take = (uint16_t)left;
        }

        memcpy(&w->buf[w->fill], d, take);
        w->fill     = (uint16_t)(w->fill + take);
        w->written  = (uint32_t)(w->written + take);
        d           = d + take;
        n           = (uint16_t)(n - take);

        if (w->fill >= OTA_WRITER_BLOCK) {
            rc = OtaWriter_Flush(w);
            if (rc != OTA_OK) {
                return rc;
            }
        }
    }

    return OTA_OK;
}

/* ------------------------------------------------------------------
 *  WriteBlock: 按块号写(CAN 用)
 * ------------------------------------------------------------------ */
int OtaWriter_WriteBlock(ota_writer_t *w, uint32_t seq, const uint8_t *d, uint16_t n)
{
    uint16_t len = n;
    uint16_t pad;
    uint32_t addr;
    int      rc;

    if (n == 0 || n > OTA_WRITER_BLOCK) {
        return OTA_ERR_PARAM;
    }
    if ((uint32_t)(seq * OTA_WRITER_BLOCK) >= w->size) {
        return OTA_ERR_PARAM;       /* 落在声明的固件长度之外 */
    }

    memcpy(blk_buf, d, n);
    pad = (uint16_t)((4u - (n & 3u)) & 3u);     /* 按 4 字节补齐, 与内部字编程一致 */
    if (pad != 0) {
        memset(&blk_buf[n], 0xFF, pad);
        len = (uint16_t)(len + pad);
    }

    addr = OtaWriter_Base(w) + seq * OTA_WRITER_BLOCK;
    rc   = OtaWriter_RawWrite(w, addr, blk_buf, len);
    if (rc != OTA_OK) {
        return rc;
    }

    /* 记录"已写到哪": End 的 CRC 读回长度由 size 决定, 这里只用于统计 */
    if ((uint32_t)(seq * OTA_WRITER_BLOCK + n) > w->flushed) {
        w->flushed = (uint32_t)(seq * OTA_WRITER_BLOCK + n);
    }
    if ((uint32_t)(seq * OTA_WRITER_BLOCK + n) > w->written) {
        w->written = (uint32_t)(seq * OTA_WRITER_BLOCK + n);
    }

    return OTA_OK;
}

/* ------------------------------------------------------------------
 *  End: 尾块补齐落盘 + 整片 CRC 校验
 * ------------------------------------------------------------------ */
int OtaWriter_End(ota_writer_t *w, uint8_t verify_crc)
{
    int rc;

    /* 尾块: 不足 4 字节的部分补 0xFF(内部 Flash 按字编程的硬要求) */
    if (w->fill > 0) {
        uint16_t pad = (uint16_t)((4u - (w->fill & 3u)) & 3u);

        if (pad != 0) {
            memset(&w->buf[w->fill], 0xFF, pad);
            w->fill = (uint16_t)(w->fill + pad);
        }

        rc = OtaWriter_Flush(w);
        if (rc != OTA_OK) {
            return rc;
        }
    }

    if (verify_crc && (w->has_crc != 0u)) {
        uint8_t is_ext = OtaWriter_IsInternal(w) ? 0u : 1u;

        /* ★ 只算 size 字节, 不含任何填充 */
        w->crc_run = Ota_Crc32_Image(OtaWriter_Base(w), w->size, is_ext);

        if (w->crc_run != w->crc_expect) {
            printf("CRC32 mismatch: calc=0x%08lX expect=0x%08lX\r\n",
                   (unsigned long)w->crc_run, (unsigned long)w->crc_expect);
            return OTA_ERR_CRC;
        }

        printf("CRC32 OK: 0x%08lX\r\n", (unsigned long)w->crc_run);
    }

    return OTA_OK;
}

/* ------------------------------------------------------------------
 *  公共搬运引擎: 外部 Flash [ext_base, size) -> 内部 A 区 + 双侧 CRC32 复核
 * ------------------------------------------------------------------ */
static int otawriter_copy_ext_to_area_a(ota_writer_t *w, uint32_t ext_base,
                                        uint32_t size, uint32_t crc_ext)
{
    uint32_t off;
    uint32_t crc_int;
    int      rc;

    rc = OtaWriter_Begin(w, OTA_TARGET_INTERNAL_A, size);
    if (rc != OTA_OK) {
        return rc;
    }

    for (off = 0u; off < size; ) {
        uint32_t n = size - off;

        Bsp_Iwdg_Feed();
        if (n > OTA_WRITER_BLOCK) {
            n = OTA_WRITER_BLOCK;
        }

        Bsp_W25q128_Read_Page(ext_base + off, apply_buf, (uint16_t)n);

        rc = OtaWriter_Put(w, apply_buf, (uint16_t)n);
        if (rc != OTA_OK) {
            return rc;
        }
        off += n;
    }

    rc = OtaWriter_End(w, 0u);
    if (rc != OTA_OK) {
        return rc;
    }

    /* 搬运完成后校验内部 A 区与外部源镜像 CRC32 完全一致 */
    crc_int = Ota_Crc32_Image(APP_START, size, 0u);
    if (crc_int != crc_ext) {
        printf("apply verify failed: int=0x%08lX ext=0x%08lX\r\n",
               (unsigned long)crc_int, (unsigned long)crc_ext);
        return OTA_ERR_CRC;
    }

    printf("apply OK (crc32=0x%08lX)\r\n", (unsigned long)crc_int);
    return OTA_OK;
}

/* ------------------------------------------------------------------
 *  CommitStage: 暂存区(W25Q128 Block 0)校验无误后提交到内部 A 区
 * ------------------------------------------------------------------ */
int OtaWriter_CommitStage(ota_writer_t *w)
{
    uint32_t size = w->size;
    uint32_t crc_ext;

    if ((w->target != OTA_TARGET_STAGE_A) || (size < 8u) || (size > APP_SIZE)) {
        printf("stage commit bad param (target=%u size=%lu)\r\n",
               (unsigned)w->target, (unsigned long)size);
        return OTA_ERR_PARAM;
    }

    /* 擦除 A 区前先校验暂存镜像首 8 字节向量表, 异常绝不动 A 区 */
    if (!otawriter_check_ext_vector(ExterFlash_ADDR, "stage")) {
        return OTA_ERR_PARAM;
    }

    /* 若 End 已算过暂存区 CRC32 直接复用, 否则补算一次用于搬运后复核 */
    crc_ext = (w->has_crc != 0u)
            ? w->crc_run
            : Ota_Crc32_Image(ExterFlash_ADDR, size, 1u);

    printf("committing stage (size=%lu crc32=0x%08lX) -> Area A\r\n",
           (unsigned long)size, (unsigned long)crc_ext);

    /* 仅在暂存镜像校验完全通过、真正准备擦 A 区前才置试运行计数 c=1 */
    OtaCnt_ArmBeforeErase();

    return otawriter_copy_ext_to_area_a(w, ExterFlash_ADDR, size, crc_ext);
}

/* ------------------------------------------------------------------
 *  Apply: 外部备份块 1~8 -> A 区(串口命令[3] / WiFi / CAN COPY / 自动回滚)
 * ------------------------------------------------------------------ */
int OtaWriter_Apply(ota_writer_t *w, uint8_t block)
{
    uint32_t size = 0u;
    uint32_t stored_crc = 0u;
    uint32_t ext_base;
    uint32_t crc_ext;
    char     label[16];

    if ((block < 1u) || (block > 8u)) {
        return OTA_ERR_PARAM;
    }

    /* 单次 8B 读出该备份块的 size + crc32 (AT24C02 布局 v3) */
    if (!Bsp_At24c02_Read_BackupMeta(block, &size, &stored_crc)) {
        printf("block %u meta read failed\r\n", (unsigned)block);
        return OTA_ERR_PARAM;
    }

    if ((size < 8u) || (size > BACKUP_BLOCK_SIZE) || (size > APP_SIZE)) {
        printf("block %u empty or bad size: 0x%08lX\r\n",
               (unsigned)block, (unsigned long)size);
        return OTA_ERR_PARAM;
    }

    ext_base = BACKUP_BLOCK_START + ((uint32_t)(block - 1u) * BACKUP_BLOCK_SIZE);

    /* 擦除 A 区前先校验备份镜像首 8 字节向量表, 防止全 0xFF/损坏镜像覆盖有效 A 区 */
    snprintf(label, sizeof(label), "block %u", (unsigned)block);
    if (!otawriter_check_ext_vector(ext_base, label)) {
        return OTA_ERR_PARAM;
    }

    /* 擦除 A 区前先计算外部备份块 CRC32 并与 EEPROM 记录值比对(不符绝不动 A 区) */
    crc_ext = Ota_Crc32_Image(ext_base, size, 1u);
    if ((stored_crc != 0u) && (stored_crc != 0xFFFFFFFFu)) {
        if (crc_ext != stored_crc) {
            printf("block %u CRC32 mismatch: calc=0x%08lX stored=0x%08lX, Area A untouched\r\n",
                   (unsigned)block, (unsigned long)crc_ext, (unsigned long)stored_crc);
            return OTA_ERR_CRC;
        }
        printf("block %u source CRC32 OK: 0x%08lX\r\n",
               (unsigned)block, (unsigned long)crc_ext);
    } else {
        printf("block %u WARNING: no stored CRC32, relative check only (ext=0x%08lX)\r\n",
               (unsigned)block, (unsigned long)crc_ext);
    }

    printf("applying block %u (size=%lu) -> Area A\r\n",
           (unsigned)block, (unsigned long)size);

    /* 搬运备份块 2~8 -> A 区时, 源校验通过后在擦 A 区前前置置 c=1;
     * 备份块 1(兜底/自动回滚)不动 c, 避免冲掉自动回滚进行中的 c=3 */
    if (block != OTA_CNT_ROLLBACK_BLK) {
        OtaCnt_ArmBeforeErase();
    }

    return otawriter_copy_ext_to_area_a(w, ext_base, size, crc_ext);
}
