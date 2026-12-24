/**
 ******************************************************************************
 * @file    can_ota.h
 * @brief   CAN(ISO-TP) 固件下载升级 —— 应用层协议(两个 BootLoader 共用)
 *
 *  ---------------------------------------------------------------------------
 *  地址与帧格式(来自 SYSTEM/ota_proto.h, 改协议改那里)
 *  ---------------------------------------------------------------------------
 *    PC -> 板  RX = OTA_CAN_RX_ID (默认 0x101)
 *    板 -> PC  TX = OTA_CAN_TX_ID (默认 0x102)
 *    帧格式    = OTA_CAN_IDE_EXT  (1=扩展帧, 0=标准帧)
 *    波特率    = OTA_CAN_BAUD     (默认 500K)
 *
 *  ---------------------------------------------------------------------------
 *  ★ 进入升级的门槛(本版加严)
 *  ---------------------------------------------------------------------------
 *    必须同时满足下面三条, BootLoader 才认为"PC 要升级":
 *      [1] 硬件滤波器放行: ID 精确等于 OTA_CAN_RX_ID, 且帧格式等于 OTA_CAN_IDE_EXT
 *          —— 其它 ID / 同 ID 但格式不符的帧根本不会进队列;
 *      [2] 是数据帧(远程帧在中断里就丢了);
 *      [3] 能拼出一条完整的 ISO-TP 报文, 且首字节是 PING(或 START)
 *          —— 只是"总线上有这个 ID 的杂帧"不算。
 *    详见 CanOta_Poll() / CanOta_EnterRequested()。
 *
 *  ---------------------------------------------------------------------------
 *  报文格式(ISO-TP 载荷)
 *  ---------------------------------------------------------------------------
 *    PING  : [04]                                  -> [84][ver_lo][ver_hi][00]
 *    START : [01][size:4B LE][crc32:4B LE][block:1B] -> [81][result]
 *    DATA  : [02][seq:2B LE][data:nB]              -> [82][seq:2B LE][result]
 *    END   : [03][size:4B LE][crc32:4B LE]         -> [83][result]
 *
 *  block (START 第10字节, 选择下载目标):
 *    0   -> 直接写内部A区: END校验通过后自动复位运行新固件
 *    1~8 -> 写外部W25Q128对应备份块: END校验通过后把固件大小记入 AT24C02,
 *           不搬运, 存好即清标志并复位; 之后用 COPY(0x05) 或串口[3]选同一块号更新到A区
 *
 *  result: 0x00=成功 0x01=擦除/写入失败 0x02=长度或参数错误
 *          0x03=CRC32校验失败 0xFF=未收到START(忙)
 *
 *  DATA 每包最大1024字节(尾包按0xFF补齐4字节); CRC32与Python zlib.crc32()一致
 ******************************************************************************
 */

#ifndef _CAN_OTA_H
#define _CAN_OTA_H

#include "stm32f4xx.h"
#include "stm32f4xx_can.h"
#include "ota_proto.h"

/* ---------------- 协议常量: 统一由 ota_proto.h 提供 ---------------- */
#define CANOTA_RX_ID            OTA_CAN_RX_ID
#define CANOTA_TX_ID            OTA_CAN_TX_ID

#if (OTA_CAN_IDE_EXT != 0)
#define CANOTA_IDE              CAN_Id_Extended
#else
#define CANOTA_IDE              CAN_Id_Standard
#endif

/* 每包数据块大小, 同时是地址步长 */
#define CANOTA_BLOCK_SIZE       1024

/* 命令字 / 应答字 / 结果码 */
#define CANOTA_CMD_PING         OTA_CMD_PING
#define CANOTA_CMD_START        OTA_CMD_START
#define CANOTA_CMD_DATA         OTA_CMD_DATA
#define CANOTA_CMD_END          OTA_CMD_END
#define CANOTA_CMD_COPY         OTA_CMD_COPY    /* 外部备份块 -> A 区(对齐串口 [3]) */
#define CANOTA_CMD_IDENT        OTA_CMD_IDENT   /* 身份识别: 只回答, 不改状态 */

#define CANOTA_ACK_PING         OTA_ACK_PING
#define CANOTA_ACK_START        OTA_ACK_START
#define CANOTA_ACK_DATA         OTA_ACK_DATA
#define CANOTA_ACK_END          OTA_ACK_END
#define CANOTA_ACK_COPY         OTA_ACK_COPY
#define CANOTA_ACK_IDENT        OTA_ACK_IDENT

/* COPY 报文: [05][block:1B] -> [85][result] */
#define CANOTA_COPY_OFF_BLOCK   1
#define CANOTA_COPY_MIN_LEN     2

#define CANOTA_RES_OK           OTA_RES_OK
#define CANOTA_RES_FLASH_ERR    OTA_RES_FLASH_ERR
#define CANOTA_RES_PARAM_ERR    OTA_RES_PARAM_ERR
#define CANOTA_RES_CRC_ERR      OTA_RES_CRC_ERR
#define CANOTA_RES_BUSY         OTA_RES_BUSY

#define CANOTA_BOOT_VER         OTA_BL_VERSION

/* START 报文字节偏移: [cmd][size:4B LE][crc32:4B LE][block:1B] */
#define CANOTA_START_OFF_SIZE    1
#define CANOTA_START_OFF_CRC     5
#define CANOTA_START_OFF_BLOCK   9
#define CANOTA_START_MIN_LEN     10

/* DATA 报文字节偏移: [cmd][seq:2B LE][data:nB] */
#define CANOTA_DATA_OFF_SEQ      1
#define CANOTA_DATA_OFF_PAYLOAD  3
#define CANOTA_DATA_MIN_LEN      4

/* END 报文字节偏移: [cmd][size:4B LE][crc32:4B LE] */
#define CANOTA_END_OFF_SIZE      1
#define CANOTA_END_OFF_CRC       5
#define CANOTA_END_MIN_LEN       9

/* 没有任何CAN报文超过该时间则退出CAN升级模式(ms) */
#define CANOTA_ABORT_TIMEOUT_MS  30000

/* ======================= CAN 通道: 没有心跳 =======================
 *  ISO-TP 维持原协议(不改 STmin、不改报文格式), 命令-应答本身就是"活着"的证据,
 *  CAN 通道不发也不需要任何心跳(boot.c 里只给串口/WiFi 发)。
 *  见 CanOta_Run() 的注释。 */

/**
 * @brief  CAN + ISO-TP 初始化(按 ota_proto.h 的 ID/帧格式/500K)
 */
void CanOta_Init(void);

/**
 * @brief  CAN升级轮询: 收帧 -> ISO-TP -> 命令处理
 * @note   需在主循环(以及上电等待窗口)中反复调用, 不可阻塞
 */
void CanOta_Poll(void);

/**
 * @brief  是否收到过【合法的进入请求】(完整 PING 报文)
 * @note   ★ 这是进入 CAN 升级的唯一判据。
 *         只是总线上出现同 ID 的帧、或帧格式不符、或报文残缺, 都不算。
 */
uint8_t CanOta_EnterRequested(void);

/**
 * @brief  是否收到了进入升级的请求(PING/START 且 START 参数合法)
 * @note   供串口命令行空闲时"抢占"进 CAN 升级用
 */
uint8_t CanOta_IsRequested(void);

/**
 * @brief  进入CAN升级主循环
 * @note   升级完成后自动复位; 超过 CANOTA_ABORT_TIMEOUT_MS 没有CAN报文则返回
 */
void CanOta_Run(void);

#endif /* _CAN_OTA_H */
