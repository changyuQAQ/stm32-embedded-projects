#include "touch_cap.h"
#include "touch_pins.h"
#include "Delay.h"

#include <stdio.h>
#include <string.h>

/* ============================================================================
 *  1. 电容屏类型与状态
 * ========================================================================== */

typedef enum {
    CAP_TYPE_NONE = 0,
    CAP_TYPE_GT9XX,
    CAP_TYPE_FT6X36,
    CAP_TYPE_CST716
} cap_type_t;

static cap_type_t s_cap_type = CAP_TYPE_NONE;
static uint8_t    s_gt_addr  = 0x28u;   /* GT9xx 8-bit 写地址：0x28 或 0xBA */

/* ============================================================================
 *  2. 软件 I2C 位操作（PB0=SCL, PF11=SDA）
 * ========================================================================== */

static void ct_i2c_start(void)
{
    tp_sda_out();
    TP_SDA_H();
    TP_SCL_H();
    Delay_us(4);
    TP_SDA_L();
    Delay_us(4);
    TP_SCL_L();
}

static void ct_i2c_stop(void)
{
    tp_sda_out();
    TP_SCL_L();
    TP_SDA_L();
    Delay_us(4);
    TP_SCL_H();
    Delay_us(4);
    TP_SDA_H();
    Delay_us(4);
}

static uint8_t ct_i2c_wait_ack(void)
{
    uint8_t t = 0;

    tp_sda_in();
    TP_SDA_H();
    Delay_us(2);
    TP_SCL_H();
    Delay_us(2);
    while (TP_SDA_IN_RD()) {
        if (++t > 200u) {
            ct_i2c_stop();
            return 1;
        }
        Delay_us(1);
    }
    TP_SCL_L();
    return 0;
}

static void ct_i2c_ack(void)
{
    TP_SCL_L();
    tp_sda_out();
    TP_SDA_L();
    Delay_us(2);
    TP_SCL_H();
    Delay_us(2);
    TP_SCL_L();
}

static void ct_i2c_nack(void)
{
    TP_SCL_L();
    tp_sda_out();
    TP_SDA_H();
    Delay_us(2);
    TP_SCL_H();
    Delay_us(2);
    TP_SCL_L();
}

static void ct_i2c_send_byte(uint8_t b)
{
    uint8_t i;

    tp_sda_out();
    TP_SCL_L();
    for (i = 0; i < 8u; i++) {
        if (b & 0x80u) TP_SDA_H();
        else           TP_SDA_L();
        b <<= 1;
        Delay_us(2);
        TP_SCL_H();
        Delay_us(2);
        TP_SCL_L();
    }
}

static uint8_t ct_i2c_read_byte(uint8_t ack)
{
    uint8_t i, val = 0;

    tp_sda_in();
    for (i = 0; i < 8u; i++) {
        TP_SCL_L();
        Delay_us(2);
        TP_SCL_H();
        val <<= 1;
        if (TP_SDA_IN_RD()) val |= 1u;
        Delay_us(2);
    }
    if (ack) ct_i2c_ack();
    else     ct_i2c_nack();
    return val;
}

static uint8_t ct_write_reg16(uint8_t addr8, uint16_t reg, const uint8_t *buf, uint8_t len)
{
    uint8_t i;

    ct_i2c_start();
    ct_i2c_send_byte(addr8);
    if (ct_i2c_wait_ack()) return 1;
    ct_i2c_send_byte((uint8_t)(reg >> 8));
    if (ct_i2c_wait_ack()) return 1;
    ct_i2c_send_byte((uint8_t)(reg & 0xFFu));
    if (ct_i2c_wait_ack()) return 1;
    for (i = 0; i < len; i++) {
        ct_i2c_send_byte(buf[i]);
        if (ct_i2c_wait_ack()) return 1;
    }
    ct_i2c_stop();
    return 0;
}

static uint8_t ct_read_reg16(uint8_t addr8, uint16_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    ct_i2c_start();
    ct_i2c_send_byte(addr8);
    if (ct_i2c_wait_ack()) return 1;
    ct_i2c_send_byte((uint8_t)(reg >> 8));
    if (ct_i2c_wait_ack()) return 1;
    ct_i2c_send_byte((uint8_t)(reg & 0xFFu));
    if (ct_i2c_wait_ack()) return 1;
    ct_i2c_start();
    ct_i2c_send_byte((uint8_t)(addr8 | 1u));
    if (ct_i2c_wait_ack()) return 1;
    for (i = 0; i < len; i++) {
        buf[i] = ct_i2c_read_byte((uint8_t)(i + 1u < len));
    }
    ct_i2c_stop();
    return 0;
}

static uint8_t ct_read_reg8(uint8_t addr8, uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    ct_i2c_start();
    ct_i2c_send_byte(addr8);
    if (ct_i2c_wait_ack()) return 1;
    ct_i2c_send_byte(reg);
    if (ct_i2c_wait_ack()) return 1;
    ct_i2c_start();
    ct_i2c_send_byte((uint8_t)(addr8 | 1u));
    if (ct_i2c_wait_ack()) return 1;
    for (i = 0; i < len; i++) {
        buf[i] = ct_i2c_read_byte((uint8_t)(i + 1u < len));
    }
    ct_i2c_stop();
    return 0;
}

/* ============================================================================
 *  3. 电容芯片探测与坐标读取
 * ========================================================================== */

uint8_t TouchCap_Probe(char *chip_name, size_t name_sz)
{
    uint8_t buf[5];

    s_cap_type = CAP_TYPE_NONE;

    /* 硬件复位电容触控芯片（PC13 拉低 15 ms 后拉高 60 ms） */
    TP_CS_L();
    Delay_ms(15);
    TP_CS_H();
    Delay_ms(60);

    /* 1. 探测 GT9xx / GT5663（地址 0x28 与 0xBA，读 0x8140 产品 ID） */
    memset(buf, 0, sizeof(buf));
    if (ct_read_reg16(0x28u, 0x8140u, buf, 4) == 0 && buf[0] >= '0' && buf[0] <= '9') {
        s_cap_type = CAP_TYPE_GT9XX;
        s_gt_addr  = 0x28u;
        if (chip_name != NULL && name_sz > 0) {
            snprintf(chip_name, name_sz, "GT%.4s", (char *)buf);
        }
        return 1;
    }
    memset(buf, 0, sizeof(buf));
    if (ct_read_reg16(0xBAu, 0x8140u, buf, 4) == 0 && buf[0] >= '0' && buf[0] <= '9') {
        s_cap_type = CAP_TYPE_GT9XX;
        s_gt_addr  = 0xBAu;
        if (chip_name != NULL && name_sz > 0) {
            snprintf(chip_name, name_sz, "GT%.4s", (char *)buf);
        }
        return 1;
    }

    /* 2. 探测 FT6236 / FT5336（地址 0x70） */
    if (ct_read_reg8(0x70u, 0xA8u, buf, 1) == 0 &&
        (buf[0] == 0x11u || buf[0] == 0x51u || buf[0] == 0x79u)) {
        s_cap_type = CAP_TYPE_FT6X36;
        if (chip_name != NULL && name_sz > 0) {
            snprintf(chip_name, name_sz, "FT6x36(0x%02X)", buf[0]);
        }
        return 1;
    }

    /* 3. 探测 CST716（地址 0x2A） */
    if (ct_read_reg8(0x2Au, 0xA7u, buf, 1) == 0 && buf[0] != 0x00u && buf[0] != 0xFFu) {
        s_cap_type = CAP_TYPE_CST716;
        if (chip_name != NULL && name_sz > 0) {
            snprintf(chip_name, name_sz, "CST716(0x%02X)", buf[0]);
        }
        return 1;
    }

    return 0;
}

uint8_t TouchCap_Read(uint16_t *x, uint16_t *y)
{
    uint8_t  buf[6];
    uint16_t tx = 0, ty = 0;

    if (s_cap_type == CAP_TYPE_GT9XX) {
        uint8_t st = 0, zero = 0;
        if (ct_read_reg16(s_gt_addr, 0x814Eu, &st, 1) != 0) return 0;
        if ((st & 0x80u) == 0u) return 0;
        ct_write_reg16(s_gt_addr, 0x814Eu, &zero, 1);
        if ((st & 0x0Fu) == 0u) return 0;
        if (ct_read_reg16(s_gt_addr, 0x8150u, buf, 4) != 0) return 0;
        tx = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8));
        ty = (uint16_t)(buf[2] | ((uint16_t)buf[3] << 8));
    } else if (s_cap_type == CAP_TYPE_FT6X36 || s_cap_type == CAP_TYPE_CST716) {
        uint8_t addr = (s_cap_type == CAP_TYPE_FT6X36) ? 0x70u : 0x2Au;
        if (ct_read_reg8(addr, 0x02u, buf, 5) != 0) return 0;
        if ((buf[0] & 0x0Fu) == 0u) return 0;
        tx = (uint16_t)(((uint16_t)(buf[1] & 0x0Fu) << 8) | buf[2]);
        ty = (uint16_t)(((uint16_t)(buf[3] & 0x0Fu) << 8) | buf[4]);
    } else {
        return 0;
    }

    if (x) *x = tx;
    if (y) *y = ty;
    return 1;
}
