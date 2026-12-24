/**
 ******************************************************************************
 * @file    ota_cnt.c
 * @brief   单计数器双跨页槽记录层与 BootLoader 自动回滚决策实现
 ******************************************************************************
 */

#include "ota_cnt.h"
#include "bsp_at24c02.h"
#include "bsp_iwdg.h"
#include <stdio.h>

static uint8_t otacnt_slot_valid(const uint8_t raw[2])
{
    return ((raw[0] <= OTA_CNT_MAX_VALID) &&
            ((uint8_t)(raw[0] ^ raw[1]) == 0xFFu)) ? 1u : 0u;
}

static uint8_t otacnt_write_slot(uint16_t addr, uint8_t c)
{
    uint8_t raw[2];
    uint8_t rb[2];

    raw[0] = c;
    raw[1] = (uint8_t)(~c);

    if (I2C_EE_ByteWrite(addr, raw, 2u) != 0) {
        return 0u;
    }
    if ((I2C_EE_ByteRead(addr, rb, 2u) != 0) ||
        (rb[0] != raw[0]) || (rb[1] != raw[1])) {
        return 0u;
    }
    return 1u;
}

/**
 * @brief  读取双跨页计数槽 (取两槽有效值中较大者)
 * @return 1=至少一槽有效, 0=两槽均无效/空片(*out_c=0), -1=两槽 I2C 均读失败
 */
int8_t OtaCnt_Read(uint8_t *out_c)
{
    uint8_t raw_a[2], raw_b[2];
    int     err_a, err_b;
    uint8_t ok_a, ok_b;

    *out_c = 0u;

    err_a = I2C_EE_ByteRead(OTA_CNT_SLOT_A_ADDR, raw_a, 2u);
    err_b = I2C_EE_ByteRead(OTA_CNT_SLOT_B_ADDR, raw_b, 2u);

    if ((err_a != 0) && (err_b != 0)) {
        return -1;
    }

    ok_a = (err_a == 0) ? otacnt_slot_valid(raw_a) : 0u;
    ok_b = (err_b == 0) ? otacnt_slot_valid(raw_b) : 0u;

    if (ok_a && ok_b) {
        *out_c = (raw_a[0] >= raw_b[0]) ? raw_a[0] : raw_b[0];
        return 1;
    }
    if (ok_a) {
        *out_c = raw_a[0];
        return 1;
    }
    if (ok_b) {
        *out_c = raw_b[0];
        return 1;
    }
    return 0;
}

/**
 * @brief  向双跨页槽同时写入 c 与 ~c 并读回比对
 * @return 1=两槽均写入且读回一致, 0=失败
 */
uint8_t OtaCnt_Write(uint8_t c)
{
    uint8_t ok_a;
    uint8_t ok_b;

    if (c > OTA_CNT_MAX_VALID) {
        c = OTA_CNT_MAX_VALID;
    }

    ok_a = otacnt_write_slot(OTA_CNT_SLOT_A_ADDR, c);
    ok_b = otacnt_write_slot(OTA_CNT_SLOT_B_ADDR, c);

    if (!ok_a || !ok_b) {
        printf("[BL] OtaCnt write(%u) warn: slotA=%u slotB=%u\r\n",
               (unsigned)c, (unsigned)ok_a, (unsigned)ok_b);
    }
    return (ok_a && ok_b) ? 1u : 0u;
}

/**
 * @brief  确认固件稳定 (先读后写: c==0 零写入)
 * @return 1=已清零, 0=原本即 0(零写入), -1=I2C 读写失败
 */
int8_t OtaCnt_Confirm(void)
{
    uint8_t c = 0u;
    int8_t  rc;

    rc = OtaCnt_Read(&c);
    if (rc < 0) {
        return -1;
    }
    if (c == 0u) {
        return 0;
    }
    return OtaCnt_Write(0u) ? 1 : -1;
}

void OtaCnt_PrintBanner(uint8_t reset_cause)
{
    uint8_t c = 0u;
    int8_t  rc;

    printf("[BL] reset cause: %s (0x%02X)\r\n",
           Bsp_ResetCause_Name(reset_cause), (unsigned)reset_cause);

    rc = OtaCnt_Read(&c);
    if (rc < 0) {
        printf("[BL] trial counter read I2C error (treat as c=0)\r\n");
    } else if (c != 0u) {
        printf("[BL] trial counter: c=%u\r\n", (unsigned)c);
    }
}

void OtaCnt_ArmBeforeErase(void)
{
    if (!OtaCnt_Write(1u)) {
        printf("[BL] WARN: arm trial c=1 before erase failed\r\n");
    }
}

void OtaCnt_OnAreaAUpdated(uint8_t enable_trial)
{
    if (enable_trial) {
        uint8_t c = 0u;
        if ((OtaCnt_Read(&c) <= 0) || (c != 1u)) {
            (void)OtaCnt_Write(1u);
        }
        printf("[BL] trial armed (c=1, rollback=block %u)\r\n",
               (unsigned)OTA_CNT_ROLLBACK_BLK);
    } else {
        (void)OtaCnt_Confirm();
        printf("[BL] trial cleared (c=0)\r\n");
    }
}

ota_cnt_action_t OtaCnt_BootCheck(ota_writer_t *w, uint8_t reset_cause)
{
    uint8_t c = 0u;
    int8_t  rc;

    rc = OtaCnt_Read(&c);
    if ((rc <= 0) || (c == 0u)) {
        return OTA_CNT_ACT_JUMP;            /* 正常启动 / 空片 / I2C 错 -> 零写入 */
    }

    if (c >= OTA_CNT_LOCKED) {
        printf("[BL] rescue locked (c=%u), stay in CLI\r\n", (unsigned)c);
        return OTA_CNT_ACT_STAY_CLI;
    }

    /* 仅 IWDG 复位推进计数; POR / PIN / SOFT 一律不计数、不写 EEPROM */
    if ((reset_cause & BSP_RST_IWDG) == 0u) {
        printf("[BL] trial c=%u (non-IWDG reset, keep c)\r\n", (unsigned)c);
        return OTA_CNT_ACT_JUMP;
    }

    if (c == OTA_CNT_ROLLBACK_TH) {
        int apply_rc;

        printf("[BL] 3x IWDG during trial (c=3) -> auto rollback block %u\r\n",
               (unsigned)OTA_CNT_ROLLBACK_BLK);
        apply_rc = OtaWriter_Apply(w, OTA_CNT_ROLLBACK_BLK);
        if (apply_rc != OTA_OK) {
            printf("[BL] rollback block %u FAILED (%d), stay in CLI\r\n",
                   (unsigned)OTA_CNT_ROLLBACK_BLK, apply_rc);
            return OTA_CNT_ACT_STAY_CLI;
        }
        if (!OtaCnt_Write(4u)) {
            printf("[BL] rollback OK but write c=4 FAILED, stay in CLI\r\n");
            return OTA_CNT_ACT_STAY_CLI;
        }
        Bsp_At24c02_Reset_OTAFlag();
        printf("[BL] rollback OK (c=4), restarting ...\r\n");
        return OTA_CNT_ACT_ROLLED_BACK;
    }

    if (c >= OTA_CNT_RESCUE_TH) {
        printf("[BL] fallback image also failed 3x IWDG (c=%u) -> lock c=7, stay in CLI\r\n",
               (unsigned)c);
        (void)OtaCnt_Write(OTA_CNT_LOCKED);
        return OTA_CNT_ACT_STAY_CLI;
    }

    /* c in {1, 2, 4, 5}: 推进计数后继续跳 A 区 */
    printf("[BL] IWDG during trial: c %u -> %u\r\n", (unsigned)c, (unsigned)(c + 1u));
    (void)OtaCnt_Write((uint8_t)(c + 1u));
    return OTA_CNT_ACT_JUMP;
}
