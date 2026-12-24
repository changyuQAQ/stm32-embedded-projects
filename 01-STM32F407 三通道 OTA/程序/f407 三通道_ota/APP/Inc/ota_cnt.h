/**
 ******************************************************************************
 * @file    ota_cnt.h
 * @brief   单计数器试运行与自动回滚模块 (AT24C02 布局 v3 双跨页槽 0x20 / 0x28)
 *
 *  计数器语义 (c = 0~7):
 *    0     : 已确认 / 空片 -> 跳 A 区, 零 EEPROM 写入
 *    1, 2  : 新固件试运行中 -> 仅 IWDG 复位时写 c+1 后跳 A 区
 *    3     : 新固件连续 3 次 IWDG -> 自动校验源 CRC32 并回滚备份块 1;
 *            成功写 c=4、清 OTA 标志并复位; 失败停 BL 命令行
 *    4, 5  : 回滚后兜底固件试运行中 -> 仅 IWDG 复位时写 c+1 后跳 A 区
 *    6     : 兜底固件连续 3 次 IWDG -> 写 c=7 并停 BL 命令行
 *    7     : 救援锁定 -> 不写不复位, 停 BL 命令行
 ******************************************************************************
 */

#ifndef _OTA_CNT_H
#define _OTA_CNT_H

#include "stm32f4xx.h"
#include "ota_writer.h"

#define OTA_CNT_SLOT_A_ADDR     0x20u   /* P4 独立页: [0x20]=c, [0x21]=~c */
#define OTA_CNT_SLOT_B_ADDR     0x28u   /* P5 独立页: [0x28]=c, [0x29]=~c */

#define OTA_CNT_ROLLBACK_TH     3u      /* 新固件第 3 次 IWDG -> 自动回滚 */
#define OTA_CNT_RESCUE_TH       6u      /* 回滚固件第 3 次 IWDG -> 写 7 停命令行 */
#define OTA_CNT_LOCKED          7u      /* 救援锁定值 */
#define OTA_CNT_MAX_VALID       7u
#define OTA_CNT_ROLLBACK_BLK    1u      /* 默认自动回滚源: W25Q128 备份块 1 */

typedef enum {
    OTA_CNT_ACT_JUMP = 0,               /* 允许跳转 A 区 */
    OTA_CNT_ACT_ROLLED_BACK,            /* 已自动回滚备份块 1, 调用方立即软复位 */
    OTA_CNT_ACT_STAY_CLI                /* 救援锁定或回滚失败, 停 BL 命令行 */
} ota_cnt_action_t;

/* 共享记录层 */
int8_t  OtaCnt_Read(uint8_t *out_c);
uint8_t OtaCnt_Write(uint8_t c);
int8_t  OtaCnt_Confirm(void);

/* BootLoader 决策层 */
void             OtaCnt_PrintBanner(uint8_t reset_cause);
void             OtaCnt_ArmBeforeErase(void);
void             OtaCnt_OnAreaAUpdated(uint8_t enable_trial);
ota_cnt_action_t OtaCnt_BootCheck(ota_writer_t *w, uint8_t reset_cause);

#endif /* _OTA_CNT_H */
