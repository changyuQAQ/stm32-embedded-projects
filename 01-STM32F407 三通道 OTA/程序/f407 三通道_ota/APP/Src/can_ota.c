/**
 ******************************************************************************
 * @file    can_ota.c
 * @brief   CAN(ISO-TP) 固件下载与备份搬运实现
 *
 *  支持模式(与串口/WiFi 控制台完全对称):
 *   - block=0   : 直写内部 A 区 -> 整片 CRC32 -> 开启试运行 -> 清标志 -> 复位
 *   - block=1~8 : 写外部 W25Q128 备份块 -> 整片 CRC32 -> 记大小至 EEPROM -> 清标志 -> 复位
 *   - COPY 0x05 : 将指定备份块搬运至内部 A 区(双侧 CRC32 校验) -> 清标志 -> 复位
 *   - IDENT 0x06: 只读身份探测, 仅回版本号, 不改变任何状态
 ******************************************************************************
 */

#include "can_ota.h"
#include "bsp_can.h"
#include "iso_tp.h"
#include "bsp_clock.h"
#include "ota_layout.h"
#include "ota_writer.h"
#include "bsp_at24c02.h"
#include "bsp_iwdg.h"
#include "bsp_w25q128.h"
#include "boot_jump.h"
#include "ota_cnt.h"
#include <stdio.h>
#include <string.h>

/* 写入器的落盘粒度必须与 CAN 报文里的 seq 步长一致, 否则地址会错位 */
#if (CANOTA_BLOCK_SIZE != OTA_WRITER_BLOCK)
#error "CANOTA_BLOCK_SIZE 必须等于 OTA_WRITER_BLOCK"
#endif

/* ======================= 内部状态 ======================= */
static isotp_ctx_t   canota_ctx;
static uint8_t       canota_msg[ISOTP_MAX_MSG_LEN];         /* 收到的完整ISO-TP报文 */
static ota_writer_t  canota_w;                              /* 统一写入器(R3) */

static uint8_t  canota_dropped   = 0;       /* 因 ID/帧格式不符被丢掉的帧数(仅日志) */
static uint8_t  canota_enter     = 0;       /* 收到过【合法 PING】= 允许进入升级 */
static uint8_t  canota_requested = 0;       /* 收到 PING/START(参数合法) */
static uint8_t  canota_active    = 0;       /* 已收到 START, 正在接收固件 */
static uint32_t canota_fw_size   = 0;       /* START 里声明的固件大小 */
static uint32_t canota_fw_crc    = 0;       /* START/END 里声明的 CRC32 */
static uint32_t canota_last_tick = 0;       /* 最近一次收到CAN报文的时刻 */

/* 下载目标区域:
 *   block=0   -> 直接写内部A区, 校验通过后自动复位
 *   block=1~8 -> 写外部备份块, 校验通过后只把大小记入AT24C02, 由串口命令[3]应用 */
static uint8_t  canota_block     = 0;

/* CRC32 与"按 size 精准擦除"已统一到 SYSTEM/crc32.c 与 APP/Src/ota_writer.c(需求 R3/R4),
 * 本文件不再保留第二份实现 —— 三路只需对齐一个判据 */

/* ======================= 应答 ======================= */
static void CanOta_SendAck(uint8_t ack, uint16_t seq, uint8_t result, uint8_t with_seq)
{
    uint8_t buf[4];
    uint8_t len;

    if (with_seq) {
        buf[0] = ack;
        buf[1] = (uint8_t)(seq & 0xFF);
        buf[2] = (uint8_t)((seq >> 8) & 0xFF);
        buf[3] = result;
        len = 4;
    } else {
        buf[0] = ack;
        buf[1] = result;
        len = 2;
    }

    isotp_send(&canota_ctx, buf, len);
}

/* ======================= 命令处理 ======================= */
static void CanOta_OnPing(const uint8_t *msg, uint32_t len);
static void CanOta_OnStart(const uint8_t *msg, uint32_t len);
static void CanOta_OnData(const uint8_t *msg, uint32_t len);
static void CanOta_OnEnd(const uint8_t *msg, uint32_t len);
static void CanOta_OnCopy(const uint8_t *msg, uint32_t len);
static void CanOta_OnIdent(const uint8_t *msg, uint32_t len);

/* ---------------- PING: 询问是否处于BootLoader, 同时是"进门槛"的敲门砖 ---------------- */
static void CanOta_OnPing(const uint8_t *msg, uint32_t len)
{
    uint8_t buf[4];

    (void)msg;
    (void)len;

    buf[0] = CANOTA_ACK_PING;
    buf[1] = (uint8_t)(CANOTA_BOOT_VER & 0xFF);
    buf[2] = (uint8_t)(CANOTA_BOOT_VER >> 8);
    buf[3] = 0x00;
    isotp_send(&canota_ctx, buf, 4);

    /* ★ 只有走到这里(完整 PING 报文)才算"允许进入 CAN 升级" */
    canota_enter     = 1;
    canota_requested = 1;
    printf("[CAN OTA] PING, boot ver=0x%04X\r\n", CANOTA_BOOT_VER);
}

/* ---------------- IDENT: 身份识别, 只回版本, 不改任何状态 ----------------
 * 上位机要在"不把板子拉进升级"的前提下确认它是不是 BL。
 * ★ 这里绝对不能设 canota_enter / canota_requested —— 那等同于 PING 的敲门效果,
 *   一次"检测"就会让板子停在 BL 里。
 */
static void CanOta_OnIdent(const uint8_t *msg, uint32_t len)
{
    uint8_t buf[4];

    (void)msg;
    (void)len;

    buf[0] = CANOTA_ACK_IDENT;
    buf[1] = (uint8_t)(CANOTA_BOOT_VER & 0xFF);
    buf[2] = (uint8_t)(CANOTA_BOOT_VER >> 8);
    buf[3] = 0x00;
    isotp_send(&canota_ctx, buf, 4);
}

/* ---------------- START: 记录大小/CRC/块号, 按块号擦内部A区或外部备份块 ---------------- */
static void CanOta_OnStart(const uint8_t *msg, uint32_t len)
{
    uint8_t res = CANOTA_RES_OK;

    if (len < CANOTA_START_MIN_LEN) {
        res = CANOTA_RES_PARAM_ERR;
    } else {
        canota_fw_size = Ota_ReadU32LE(&msg[CANOTA_START_OFF_SIZE]);
        canota_fw_crc  = Ota_ReadU32LE(&msg[CANOTA_START_OFF_CRC]);
        canota_block   = msg[CANOTA_START_OFF_BLOCK];

        if (canota_fw_size == 0) {
            res = CANOTA_RES_PARAM_ERR;
        } else if (canota_block == 0) {
            /* 内部A区模式: 擦内部A区, 大小上限=APP_SIZE */
            if (canota_fw_size > APP_SIZE) {
                res = CANOTA_RES_PARAM_ERR;
            }
        } else if (canota_block >= 1 && canota_block <= 8) {
            /* 外部备份块模式: 与命令[2]相同的区域, 上限=896KB */
            if (canota_fw_size > BACKUP_BLOCK_SIZE) {
                res = CANOTA_RES_PARAM_ERR;
            }
        } else {
            res = CANOTA_RES_PARAM_ERR;
        }

        if (res == CANOTA_RES_OK) {
            printf("[CAN OTA] START size=%lu(0x%lX) crc32=0x%08lX block=%u\r\n",
                   canota_fw_size, canota_fw_size, canota_fw_crc, canota_block);

            /* 擦除统一交给写入器: 按 size 只擦用得到的扇区(R3) */
            if (OtaWriter_Begin(&canota_w, canota_block, canota_fw_size) != OTA_OK) {
                res = CANOTA_RES_FLASH_ERR;
                printf("[CAN OTA] erase failed, abort\r\n");
            } else {
                OtaWriter_SetCrc(&canota_w, canota_fw_crc);   /* 结束时整体比对 */
            }

            if (res == CANOTA_RES_OK) {
                canota_active = 1;
                printf("[CAN OTA] erased, ready to receive\r\n");
            }
        }
    }

    CanOta_SendAck(CANOTA_ACK_START, 0, res, 0);

    /* ★ 只有被接受的 START 才允许抢占主循环; 参数错误的 START 不能把板子拖住 */
    if (res == CANOTA_RES_OK) {
        canota_enter     = 1;
        canota_requested = 1;
    }
}

/* ---------------- DATA: block=0写内部A区, block=1~8写外部备份块 ---------------- */
static void CanOta_OnData(const uint8_t *msg, uint32_t len)
{
    uint16_t seq;
    uint32_t data_len;
    uint8_t  res = CANOTA_RES_OK;

    if (len < CANOTA_DATA_MIN_LEN) {
        CanOta_SendAck(CANOTA_ACK_DATA, 0, CANOTA_RES_PARAM_ERR, 1);
        return;
    }

    seq      = (uint16_t)((uint16_t)msg[CANOTA_DATA_OFF_SEQ] |
                          ((uint16_t)msg[CANOTA_DATA_OFF_SEQ + 1] << 8));
    data_len = len - CANOTA_DATA_OFF_PAYLOAD;

    if (!canota_active) {
        res = CANOTA_RES_BUSY;
    } else if (data_len == 0 || data_len > CANOTA_BLOCK_SIZE) {
        res = CANOTA_RES_PARAM_ERR;
    } else if (seq >= ((canota_fw_size + CANOTA_BLOCK_SIZE - 1u) / CANOTA_BLOCK_SIZE)) {
        /* seq 超出 START 声明的大小所覆盖的块数: 拒绝往固件末尾之后写
         * (尾包本身按1KB整块算, 所以带0xFF补齐的上位机也能通过) */
        res = CANOTA_RES_PARAM_ERR;
        printf("[CAN OTA] seq %u beyond declared size (%lu bytes)\r\n",
               (unsigned)seq, (unsigned long)canota_fw_size);
    } else {
        /* 落盘统一走写入器: 内部按字写 / 外部按页跨页写, 4字节补齐都由它处理 */
        int rc = OtaWriter_WriteBlock(&canota_w, seq,
                                     &msg[CANOTA_DATA_OFF_PAYLOAD], (uint16_t)data_len);

        if (rc == OTA_ERR_PARAM) {
            res = CANOTA_RES_PARAM_ERR;
            printf("[CAN OTA] seq %u rejected\r\n", (unsigned)seq);
        } else if (rc != OTA_OK) {
            res = CANOTA_RES_FLASH_ERR;
            printf("[CAN OTA] write failed, seq=%u\r\n", (unsigned)seq);
        } else if ((seq & 0x0F) == 0x0F) {
            printf("[CAN OTA] wrote %lu/%lu bytes (block=%u)\r\n",
                   (unsigned long)canota_w.written,
                   (unsigned long)canota_fw_size, canota_block);
        }
    }

    CanOta_SendAck(CANOTA_ACK_DATA, seq, res, 1);
}

/* ---------------- END: 校验CRC32; block=0复位, block=1~8记录大小到AT24C02 ---------------- */
static void CanOta_OnEnd(const uint8_t *msg, uint32_t len)
{
    uint8_t  res = CANOTA_RES_OK;
    uint32_t size, crc;

    if (!canota_active) {
        res = CANOTA_RES_BUSY;
    } else if (len < CANOTA_END_MIN_LEN) {
        res = CANOTA_RES_PARAM_ERR;     /* 长度先判, 免得解出缓冲区里的残留数据 */
    } else {
        size = Ota_ReadU32LE(&msg[CANOTA_END_OFF_SIZE]);
        crc  = Ota_ReadU32LE(&msg[CANOTA_END_OFF_CRC]);

        if (size != canota_fw_size || crc != canota_fw_crc) {
            res = CANOTA_RES_PARAM_ERR;
        } else {
            int rc;

            printf("[CAN OTA] verifying image (%lu bytes) ...\r\n", (unsigned long)size);

            /* 尾块补齐 + 整片 CRC32 都由写入器统一完成(R3/R4) */
            rc = OtaWriter_End(&canota_w, 1);

            if (rc == OTA_ERR_CRC) {
                res = CANOTA_RES_CRC_ERR;
            } else if (rc != OTA_OK) {
                res = CANOTA_RES_FLASH_ERR;
            } else if (canota_block == 0) {
                /* 暂存区校验通过 -> 原子提交内部 A 区 -> 开启试运行 */
                rc = OtaWriter_CommitStage(&canota_w);
                if (rc == OTA_ERR_CRC) {
                    res = CANOTA_RES_CRC_ERR;
                } else if (rc == OTA_ERR_PARAM) {
                    res = CANOTA_RES_PARAM_ERR;
                } else if (rc != OTA_OK) {
                    res = CANOTA_RES_FLASH_ERR;
                } else {
                    OtaCnt_OnAreaAUpdated(1u);
                    printf("[CAN OTA] CRC32 OK, Area A updated\r\n");
                }
            } else {
                /* 外部备份模式: 单页原子写入 size+crc32 到 AT24C02 */
                if (!Bsp_At24c02_Write_BackupMeta(canota_block, size, canota_w.crc_run)) {
                    res = CANOTA_RES_FLASH_ERR;
                    printf("[CAN OTA] EEPROM write backup meta failed (block %u)\r\n",
                           canota_block);
                } else {
                    printf("[CAN OTA] CRC32 OK, backup block %u saved (size=%lu crc32=0x%08lX).\r\n",
                           canota_block, (unsigned long)size, (unsigned long)canota_w.crc_run);
                }
            }
        }
    }

    CanOta_SendAck(CANOTA_ACK_END, 0, res, 0);

    /* 下载/校验成功: 清 OTA 标志并等待应答帧发出后复位 */
    if (res == CANOTA_RES_OK) {
        Bsp_At24c02_Reset_OTAFlag();
        printf("[CAN OTA] ota flag cleared, restart STM32\r\n");
        Boot_ResetNow(50u);                     /* 等应答帧/日志发出去 */
    } else {
        printf("[CAN OTA] verify/write failed, res=0x%02X\r\n", res);
    }
}

/* ---------------- COPY: 外部备份块 -> A 区(与串口命令行 [3] 等价) ----------------
 * 报文: [05][block:1B] -> [85][result]
 * ★ 能力补齐: 原来只有串口 [3] 和 WiFi 的 COPY 能做这件事, CAN 下载到备份块之后
 *   就卡住了。这里复用 OtaWriter_Apply, 三路的"搬块"落到同一份实现。
 */
static void CanOta_OnCopy(const uint8_t *msg, uint32_t len)
{
    uint8_t res = CANOTA_RES_OK;
    int     rc;

    if (len < CANOTA_COPY_MIN_LEN) {
        res = CANOTA_RES_PARAM_ERR;
    } else {
        uint8_t block = msg[CANOTA_COPY_OFF_BLOCK];

        if (block < 1 || block > 8) {
            res = CANOTA_RES_PARAM_ERR;
        } else {
            printf("[CAN OTA] COPY block %u -> Area A ...\r\n", (unsigned)block);
            rc = OtaWriter_Apply(&canota_w, block);

            if (rc == OTA_ERR_PARAM) {
                res = CANOTA_RES_PARAM_ERR;
            } else if (rc == OTA_ERR_CRC) {
                res = CANOTA_RES_CRC_ERR;
            } else if (rc != OTA_OK) {
                res = CANOTA_RES_FLASH_ERR;
            } else {
                /* 搬运备份 2~8 开启试运行; 手动搬运备份 1 本身清试运行标志 */
                OtaCnt_OnAreaAUpdated((block != OTA_CNT_ROLLBACK_BLK) ? 1u : 0u);
            }
        }
    }

    CanOta_SendAck(CANOTA_ACK_COPY, 0, res, 0);

    /* 搬运成功: 清标志并复位(与串口 [3] 一致); 失败只回错误码, 板子留在 BL 可重试 */
    if (res == CANOTA_RES_OK) {
        Bsp_At24c02_Reset_OTAFlag();
        Boot_ResetNow(50u);
    } else {
        printf("[CAN OTA] COPY failed, res=0x%02X\r\n", res);
    }
}

static void CanOta_HandleMessage(uint8_t *msg, uint32_t len)
{
    uint8_t cmd;

    if (len < 1) {
        return;
    }

    cmd = msg[0];

    switch (cmd) {
        case CANOTA_CMD_PING:  CanOta_OnPing(msg, len);   break;
        case CANOTA_CMD_START: CanOta_OnStart(msg, len);  break;
        case CANOTA_CMD_DATA:  CanOta_OnData(msg, len);   break;
        case CANOTA_CMD_END:   CanOta_OnEnd(msg, len);    break;
        case CANOTA_CMD_COPY:  CanOta_OnCopy(msg, len);   break;
        case CANOTA_CMD_IDENT: CanOta_OnIdent(msg, len);  break;
        default: break;
    }
}

/* ======================= 对外接口 ======================= */
void CanOta_Init(void)
{
    /* CAN1: 500Kbps, Normal 模式 (42M/((7+6+1)*6)=500K) */
    CAN1_Mode_Init(CAN_SJW_1tq, CAN_BS2_6tq, CAN_BS1_7tq, 6, CAN_Mode_Normal);

    /* ISO-TP: 收发 ID 与帧格式都来自 ota_proto.h */
    isotp_init(&canota_ctx, CANOTA_TX_ID, CANOTA_RX_ID, CANOTA_IDE);

    canota_last_tick = GetTick();
    canota_enter     = 0;
    canota_requested = 0;
    canota_active    = 0;
    canota_dropped   = 0;
}

void CanOta_Poll(void)
{
    uint8_t got_frame = 0;

    /* 1. 把中断收到的帧分发给 ISO-TP
     *    ★ 这里再做一次 ID + 帧格式的软件校验(硬件滤波器是第一道门):
     *      不符的帧只计数丢弃, 绝不参与"是否进入升级"的判定。 */
    while (!CAN_RX_QUEUE_EMPTY()) {
        can_msg_t *m = (can_msg_t *)&can_rx_queue[can_rx_tail];
        uint8_t    match;

        match = (uint8_t)((m->id == CANOTA_RX_ID) && (m->ide == CANOTA_IDE)) ? 1u : 0u;

        if (match) {
            isotp_feed_can_frame(&canota_ctx, m->id, m->ide, (uint8_t *)m->data, m->len);
            got_frame = 1;
        } else if (!canota_dropped) {
            /* 只打印一次, 便于现场确认"ID 或帧格式配错了" */
            canota_dropped = 1;
            printf("[CAN OTA] drop frame id=0x%08lX ide=%u (expect id=0x%03lX ide=%u)\r\n",
                   (unsigned long)m->id, (unsigned)m->ide,
                   (unsigned long)CANOTA_RX_ID,
                   (unsigned)((CANOTA_IDE == CAN_Id_Extended) ? 1 : 0));
        }

        can_rx_tail = (uint8_t)((can_rx_tail + 1) & (CAN_RX_QUEUE_SIZE - 1));
    }

    if (got_frame) {
        canota_last_tick = GetTick();
    }

    /* 2. 跑 ISO-TP 状态机(超时判定) */
    isotp_poll(&canota_ctx);

    /* 3. 收齐一个完整报文就处理 */
    if (isotp_is_rx_complete(&canota_ctx)) {
        uint32_t len = isotp_get_rx_data(&canota_ctx, canota_msg, sizeof(canota_msg));

        canota_last_tick = GetTick();
        CanOta_HandleMessage(canota_msg, len);
    }
}

uint8_t CanOta_EnterRequested(void)
{
    return canota_enter;
}

uint8_t CanOta_IsRequested(void)
{
    return canota_requested;
}

void CanOta_Run(void)
{
    canota_requested = 0;
    canota_last_tick = GetTick();

    /* CAN 独占轮询期间不发心跳(由 ISO-TP 命令应答判活); 超时后退回命令行 */
    printf("[CAN OTA] waiting for PC (RX=0x%03lX TX=0x%03lX, %uK, %s) "
           "-> block0=internal, 1~8=external backup\r\n",
           (unsigned long)CANOTA_RX_ID, (unsigned long)CANOTA_TX_ID,
           (unsigned)(OTA_CAN_BAUD / 1000u),
           (CANOTA_IDE == CAN_Id_Extended) ? "extended" : "standard");

    while (1) {
        Bsp_Iwdg_Feed();
        CanOta_Poll();

        /* 长时间没有CAN报文则退出, 回到串口命令行 */
        if ((GetTick() - canota_last_tick) > CANOTA_ABORT_TIMEOUT_MS) {
            printf("[CAN OTA] timeout, back to command mode\r\n");
            canota_active = 0;
            return;
        }

        Delay_ms(1);
    }
}
