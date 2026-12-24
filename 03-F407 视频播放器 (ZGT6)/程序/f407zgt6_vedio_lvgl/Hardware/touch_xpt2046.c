#include "touch_xpt2046.h"
#include "touch_pins.h"
#include "lcd_ili9488.h"
#include "Delay.h"

#include <string.h>
#include <math.h>

/* ============================================================================
 *  1. 校准状态（默认兜底系数，校准后覆盖并由上层持久化到 SD）
 * ========================================================================== */

static uint8_t s_calibrated = 0;

static touch_cal_t s_cal = {
    TOUCH_CAL_MAGIC,
    -0.091840f,  0.002687f,  336.318970f,
     0.002588f,  0.134715f,  -35.258625f,
    0x1D2DDDA0u
};

/* ============================================================================
 *  2. XPT2046 软件 SPI + 5 采样中值均值滤波
 * ========================================================================== */

static void xpt_write_byte(uint8_t cmd)
{
    uint8_t i;

    for (i = 0; i < 8u; i++) {
        if (cmd & 0x80u) TP_SDA_H();
        else             TP_SDA_L();
        cmd <<= 1;
        TP_SCL_L();
        Delay_us(1);
        TP_SCL_H();
        Delay_us(1);
    }
}

static uint16_t xpt_read_adc(uint8_t cmd)
{
    uint8_t  i;
    uint16_t val = 0;

    tp_sda_out();
    TP_SCL_L();
    TP_SDA_L();
    TP_CS_L();
    xpt_write_byte(cmd);
    Delay_us(6);
    TP_SCL_L();
    Delay_us(1);
    TP_SCL_H();
    Delay_us(1);
    TP_SCL_L();

    for (i = 0; i < 12u; i++) {
        val <<= 1;
        TP_SCL_L();
        Delay_us(1);
        TP_SCL_H();
        if (TP_MISO_RD()) val |= 1u;
    }
    TP_CS_H();
    return val;
}

/* 连续 5 次采样去掉最大最小值取均值，抑制电阻屏毛刺 */
static uint16_t xpt_read_filtered(uint8_t cmd)
{
    uint16_t s[5];
    uint8_t  i, j;
    uint32_t sum = 0;

    for (i = 0; i < 5u; i++) {
        s[i] = xpt_read_adc(cmd);
    }
    for (i = 0; i < 4u; i++) {
        for (j = (uint8_t)(i + 1u); j < 5u; j++) {
            if (s[i] > s[j]) {
                uint16_t t = s[i];
                s[i] = s[j];
                s[j] = t;
            }
        }
    }
    for (i = 1u; i < 4u; i++) {
        sum += s[i];
    }
    return (uint16_t)(sum / 3u);
}

/* ============================================================================
 *  3. 4 点最小二乘仿射校准 + FNV-1a 校验
 * ========================================================================== */

static uint32_t cal_checksum(const touch_cal_t *c)
{
    const uint8_t *p = (const uint8_t *)c;
    uint32_t h = 2166136261u;
    size_t i, n = sizeof(*c) - sizeof(c->checksum);

    for (i = 0; i < n; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

/* 3x3 线性方程组求解（列主元高斯消元） */
static uint8_t solve_3x3(double A[3][3], const double b[3], double x[3])
{
    double m[3][4];
    int i, j, k, piv;

    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            m[i][j] = A[i][j];
        }
        m[i][3] = b[i];
    }

    for (k = 0; k < 3; k++) {
        piv = k;
        for (i = k + 1; i < 3; i++) {
            if (fabs(m[i][k]) > fabs(m[piv][k])) piv = i;
        }
        if (fabs(m[piv][k]) < 1e-6) return 1;
        if (piv != k) {
            for (j = k; j < 4; j++) {
                double t = m[k][j];
                m[k][j] = m[piv][j];
                m[piv][j] = t;
            }
        }
        for (i = k + 1; i < 3; i++) {
            double f = m[i][k] / m[k][k];
            for (j = k; j < 4; j++) {
                m[i][j] -= f * m[k][j];
            }
        }
    }
    for (i = 2; i >= 0; i--) {
        double s = m[i][3];
        for (j = i + 1; j < 3; j++) {
            s -= m[i][j] * x[j];
        }
        x[i] = s / m[i][i];
    }
    return 0;
}

/* ============================================================================
 *  4. 对外接口
 * ========================================================================== */

void TouchXpt_Init(void)
{
    s_calibrated = 0;
    tp_sda_out();
    TP_CS_H();
    TP_SCL_L();
}

uint8_t TouchXpt_IsPenDown(void)
{
    return (uint8_t)TP_PEN_DOWN();
}

uint8_t TouchXpt_IsCalibrated(void)
{
    return s_calibrated;
}

uint8_t TouchXpt_ReadRaw(uint16_t *rx, uint16_t *ry)
{
    uint16_t x, y;

    if (!TP_PEN_DOWN()) return 0;

    x = xpt_read_filtered(0xD0u);
    y = xpt_read_filtered(0x90u);
    if (!TP_PEN_DOWN()) return 0;
    if (x < 50u || x > 4050u || y < 50u || y > 4050u) return 0;

    if (rx) *rx = x;
    if (ry) *ry = y;
    return 1;
}

uint8_t TouchXpt_Read(uint16_t *x, uint16_t *y)
{
    uint16_t rx = 0, ry = 0;
    int32_t  sx, sy;

    if (!TouchXpt_ReadRaw(&rx, &ry)) return 0;

    sx = (int32_t)(s_cal.ax * (float)rx + s_cal.bx * (float)ry + s_cal.cx + 0.5f);
    sy = (int32_t)(s_cal.ay * (float)rx + s_cal.by * (float)ry + s_cal.cy + 0.5f);
    if (sx < 0)           sx = 0;
    if (sx >= LCD_WIDTH)  sx = LCD_WIDTH  - 1;
    if (sy < 0)           sy = 0;
    if (sy >= LCD_HEIGHT) sy = LCD_HEIGHT - 1;

    if (x) *x = (uint16_t)sx;
    if (y) *y = (uint16_t)sy;
    return 1;
}

uint8_t TouchXpt_CalibrateFrom4Points(const uint16_t sx[4], const uint16_t sy[4],
                                      const uint16_t rx[4], const uint16_t ry[4])
{
    double ata[3][3];
    double bx[3] = {0, 0, 0};
    double by[3] = {0, 0, 0};
    double px[3], py[3];
    int i, r, c;

    memset(ata, 0, sizeof(ata));
    for (i = 0; i < 4; i++) {
        double v[3];
        v[0] = (double)rx[i];
        v[1] = (double)ry[i];
        v[2] = 1.0;
        for (r = 0; r < 3; r++) {
            for (c = 0; c < 3; c++) {
                ata[r][c] += v[r] * v[c];
            }
            bx[r] += v[r] * (double)sx[i];
            by[r] += v[r] * (double)sy[i];
        }
    }

    if (solve_3x3(ata, bx, px) != 0 || solve_3x3(ata, by, py) != 0) {
        return 1;
    }

    /* 校验 4 点残差（允许 <= 18 px） */
    for (i = 0; i < 4; i++) {
        double ex = px[0] * rx[i] + px[1] * ry[i] + px[2] - sx[i];
        double ey = py[0] * rx[i] + py[1] * ry[i] + py[2] - sy[i];
        if (fabs(ex) > 18.0 || fabs(ey) > 18.0) {
            return 1;
        }
    }

    s_cal.magic = TOUCH_CAL_MAGIC;
    s_cal.ax = (float)px[0]; s_cal.bx = (float)px[1]; s_cal.cx = (float)px[2];
    s_cal.ay = (float)py[0]; s_cal.by = (float)py[1]; s_cal.cy = (float)py[2];
    s_cal.checksum = cal_checksum(&s_cal);
    s_calibrated   = 1;
    return 0;
}

uint8_t TouchXpt_GetCalData(touch_cal_t *out)
{
    if (out == NULL || !s_calibrated) return 1;
    *out = s_cal;
    return 0;
}

uint8_t TouchXpt_SetCalData(const touch_cal_t *in)
{
    if (in == NULL) return 1;
    if (in->magic != TOUCH_CAL_MAGIC || in->checksum != cal_checksum(in)) {
        return 1;
    }
    s_cal        = *in;
    s_calibrated = 1;
    return 0;
}
