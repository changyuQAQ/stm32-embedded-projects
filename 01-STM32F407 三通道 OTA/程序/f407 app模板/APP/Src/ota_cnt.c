/**
 ******************************************************************************
 * @file    ota_cnt.c
 * @brief   单计数器双跨页槽记录层 (APP 侧共享实现, 正常启动 c==0 零写入)
 ******************************************************************************
 */

#include "ota_cnt.h"
#include "bsp_at24c02.h"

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

uint8_t OtaCnt_Write(uint8_t c)
{
    uint8_t ok_a;
    uint8_t ok_b;

    if (c > OTA_CNT_MAX_VALID) {
        c = OTA_CNT_MAX_VALID;
    }

    ok_a = otacnt_write_slot(OTA_CNT_SLOT_A_ADDR, c);
    ok_b = otacnt_write_slot(OTA_CNT_SLOT_B_ADDR, c);
    return (ok_a && ok_b) ? 1u : 0u;
}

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
