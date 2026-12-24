/**
 * @file    bl_entry.c
 * @brief   串口进入 BootLoader + IWDG 喂狗 + AT24C02 布局 v3 试运行双槽确认
 *
 * ── AT24C02 布局 v3(与 B 区 BootLoader 严格一致) ────────────────────────
 *   0x00~0x03 : OTA 升级标志(0x55667788 = 串口直接进命令行)
 *   0x20~0x21 : 试运行计数槽 A ([0x20]=c, [0x21]=~c, 独立页 P4)
 *   0x28~0x29 : 试运行计数槽 B ([0x28]=c, [0x29]=~c, 独立页 P5)
 */
#include "bl_entry.h"
#include "ota_magic.h"
#include "ota_proto.h"
#include "foc_config.h"
#include "foc_axis.h"
#include "hw_board.h"
#include "hw_i2c.h"
#include "hw_pwm.h"
#include "hw_uart.h"

#define BL_EE_ADDR8             0xA0u
#define BL_EE_FLAG_REG          0x00u
#define BL_EE_CNT_SLOT_A_REG    0x20u
#define BL_EE_CNT_SLOT_B_REG    0x28u
#define BL_EE_TWR_MS            7u      /* AT24C02 页写周期 max 5ms, 留 2ms 余量 */

#define BL_CNT_OK               0u
#define BL_CNT_MAX              7u

#define BL_TRIAL_CONFIRM_LOOPS  200u
#define BL_TRIAL_MIN_MS         300u
#define BL_TRIAL_FALLBACK_MS    3000u
#define BL_TRIAL_RETRY_MS       1000u

/* IWDG 8s: LSI(32kHz) / 256 = 125 Hz (8ms/tick), 8000 / 8 = 1000 -> RLR = 999 */
#define BL_IWDG_RELOAD_8S       999u

static ota_magic_t s_magic;             /* "oottaa" 匹配状态(跨帧) */
static ota_match_t s_ident;             /* "bl?"    匹配状态(跨帧) */

static uint32_t    s_trial_init_ms;
static uint32_t    s_trial_retry_ms;
static uint16_t    s_trial_loops;
static uint8_t     s_trial_done = 1u;   /* 默认已完成, 等 TrialInit 激活 */

static void bl_delay_ms(uint32_t ms)
{
    uint32_t t0 = hw_board_ms();

    while ((hw_board_ms() - t0) < ms)
    {
    }
}

static void bl_iwdg_init(void)
{
    uint32_t guard;

    DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP, ENABLE);

    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_256);
    IWDG_SetReload(BL_IWDG_RELOAD_8S);

    guard = 0x10000u;
    while (((IWDG->SR & (IWDG_FLAG_PVU | IWDG_FLAG_RVU)) != 0u) && (--guard != 0u))
    {
    }

    IWDG_ReloadCounter();
    IWDG_Enable();
}

static uint8_t bl_slot_valid(const uint8_t raw[2])
{
    return ((raw[0] <= BL_CNT_MAX) &&
            ((uint8_t)(raw[0] ^ raw[1]) == 0xFFu)) ? 1u : 0u;
}

static int8_t bl_cnt_read(uint8_t *out_c)
{
    uint8_t raw_a[2] = {0xFFu, 0xFFu};
    uint8_t raw_b[2] = {0xFFu, 0xFFu};
    uint8_t io_a, io_b;
    uint8_t ok_a, ok_b;

    *out_c = BL_CNT_OK;

    /* ★ 避免无条件 hw_i2c_reinit(HW_I2C_BUS_A) 打断与 I2C1 共线的 A 轴 AS5600 编码器；
     *   仅在首次读取失败时才尝试恢复一次总线。 */
    io_a = (hw_i2c_read(HW_I2C_BUS_A, BL_EE_ADDR8, BL_EE_CNT_SLOT_A_REG, raw_a, 2u) == 0u) ? 1u : 0u;
    io_b = (hw_i2c_read(HW_I2C_BUS_A, BL_EE_ADDR8, BL_EE_CNT_SLOT_B_REG, raw_b, 2u) == 0u) ? 1u : 0u;

    if (!io_a && !io_b)
    {
        hw_i2c_reinit(HW_I2C_BUS_A);
        io_a = (hw_i2c_read(HW_I2C_BUS_A, BL_EE_ADDR8, BL_EE_CNT_SLOT_A_REG, raw_a, 2u) == 0u) ? 1u : 0u;
        io_b = (hw_i2c_read(HW_I2C_BUS_A, BL_EE_ADDR8, BL_EE_CNT_SLOT_B_REG, raw_b, 2u) == 0u) ? 1u : 0u;
    }

    if (!io_a && !io_b)
    {
        return -1;
    }

    ok_a = (io_a && bl_slot_valid(raw_a)) ? 1u : 0u;
    ok_b = (io_b && bl_slot_valid(raw_b)) ? 1u : 0u;

    if (ok_a && ok_b)
    {
        *out_c = (raw_a[0] >= raw_b[0]) ? raw_a[0] : raw_b[0];
        return 1;
    }
    if (ok_a)
    {
        *out_c = raw_a[0];
        return 1;
    }
    if (ok_b)
    {
        *out_c = raw_b[0];
        return 1;
    }

    *out_c = BL_CNT_OK;
    return 0;
}

static uint8_t bl_cnt_write_slot(uint8_t reg, uint8_t c)
{
    uint8_t inv = (uint8_t)(~c);
    uint8_t rb[2];

    if (hw_i2c_write(HW_I2C_BUS_A, BL_EE_ADDR8, reg, c) != 0u)
    {
        return 0u;
    }
    bl_delay_ms(BL_EE_TWR_MS);

    if (hw_i2c_write(HW_I2C_BUS_A, BL_EE_ADDR8, (uint8_t)(reg + 1u), inv) != 0u)
    {
        return 0u;
    }
    bl_delay_ms(BL_EE_TWR_MS);

    if ((hw_i2c_read(HW_I2C_BUS_A, BL_EE_ADDR8, reg, rb, 2u) != 0u) ||
        (rb[0] != c) || (rb[1] != inv))
    {
        return 0u;
    }
    return 1u;
}

static int8_t bl_cnt_confirm(void)
{
    uint8_t c = 0u;
    int8_t  rc;
    uint8_t ok_a, ok_b;

    rc = bl_cnt_read(&c);
    if (rc < 0)
    {
        return -1;
    }
    if (c == BL_CNT_OK)
    {
        return 0;       /* 正常态零写入 */
    }

    ok_a = bl_cnt_write_slot(BL_EE_CNT_SLOT_A_REG, BL_CNT_OK);
    ok_b = bl_cnt_write_slot(BL_EE_CNT_SLOT_B_REG, BL_CNT_OK);
    IWDG_ReloadCounter();

    return (ok_a && ok_b) ? 1 : -1;
}

/**
 * @brief  往 AT24C02 0x00 写 4 字节 OTA 标志, 并读回校验
 * @return 0=成功/已校验   1=I2C 写失败   2=I2C 读失败   3=读回值不符
 */
static uint8_t bl_write_flag(uint32_t flag)
{
    uint8_t  i;
    uint8_t  buf[4];
    uint32_t rb = 0u;

    hw_i2c_reinit(HW_I2C_BUS_A);

    for (i = 0u; i < 4u; i++)
    {
        uint8_t b = (uint8_t)((flag >> (8u * i)) & 0xFFu);

        if (hw_i2c_write(HW_I2C_BUS_A, BL_EE_ADDR8, (uint8_t)(BL_EE_FLAG_REG + i), b) != 0u)
        {
            return 1u;
        }

        bl_delay_ms(BL_EE_TWR_MS);
    }

    /* hw_i2c_read 仅支持 1 或 2 字节, 分两次 2B 读回 4 字节标志 */
    if ((hw_i2c_read(HW_I2C_BUS_A, BL_EE_ADDR8, BL_EE_FLAG_REG, &buf[0], 2u) != 0u) ||
        (hw_i2c_read(HW_I2C_BUS_A, BL_EE_ADDR8, (uint8_t)(BL_EE_FLAG_REG + 2u), &buf[2], 2u) != 0u))
    {
        return 2u;
    }

    for (i = 0u; i < 4u; i++)
    {
        rb |= (uint32_t)buf[i] << (8u * i);
    }

    return (rb == flag) ? 0u : 3u;
}

void BL_Entry_Init(void)
{
    ota_magic_reset(&s_magic);
    ota_match_reset(&s_ident);
    bl_iwdg_init();
}

void BL_Entry_TrialInit(void)
{
    uint8_t c = 0u;
    int8_t  rc;

    IWDG_ReloadCounter();
    s_trial_init_ms  = hw_board_ms();
    s_trial_retry_ms = 0u;
    s_trial_loops    = 0u;

    rc = bl_cnt_read(&c);
    if (rc < 0)
    {
        s_trial_done = 0u;
        hw_uart_puts("[FOC] trial counter read I2C error, will retry confirm\r\n");
    }
    else if (c != BL_CNT_OK)
    {
        s_trial_done = 0u;
        hw_uart_printf("[FOC] trial run active (c=%u)\r\n", (unsigned)c);
    }
    else
    {
        s_trial_done = 1u;
    }
}

void BL_Entry_Poll(void)
{
    IWDG_ReloadCounter();

    if (s_trial_done)
    {
        return;
    }

    {
        uint32_t now     = hw_board_ms();
        uint32_t elapsed = now - s_trial_init_ms;
        uint8_t  due     = 0u;

        if (s_trial_loops < BL_TRIAL_CONFIRM_LOOPS)
        {
            s_trial_loops++;
        }

        if (s_trial_retry_ms != 0u)
        {
            if ((int32_t)(now - s_trial_retry_ms) >= 0)
            {
                s_trial_retry_ms = 0u;
                due = 1u;
            }
        }
        else if (((s_trial_loops >= BL_TRIAL_CONFIRM_LOOPS) && (elapsed >= BL_TRIAL_MIN_MS)) ||
                 (elapsed >= BL_TRIAL_FALLBACK_MS))
        {
            due = 1u;
        }

        if (due)
        {
            /* ★ I2C1 总线安全闸门：AT24C02 与 A 轴 AS5600 共用 I2C1，
             *   EEPROM 写周期阻塞 ~28ms，仅允许在双轴均为 STOP 且 A 轴编码器无在途
             *   I2C 事务时才执行确认，避免在闭环旋转中造成 28ms 控制停摆或 I2C1 抢占。 */
            if ((g_axis[FOC_AXIS_A].mode != FOC_MODE_STOP) ||
                (g_axis[FOC_AXIS_B].mode != FOC_MODE_STOP) ||
                (g_axis[FOC_AXIS_A].enc.rx_pend != 0u))
            {
                return;
            }

            {
                int8_t rc = bl_cnt_confirm();

                if (rc > 0)
                {
                    s_trial_done = 1u;
                    hw_uart_puts("[FOC] trial run confirmed (c -> 0)\r\n");
                }
                else if (rc == 0)
                {
                    s_trial_done = 1u;
                }
                else
                {
                    s_trial_retry_ms = hw_board_ms() + BL_TRIAL_RETRY_MS;
                    hw_uart_puts("[FOC] trial confirm I2C error, retry in 1000 ms\r\n");
                }
            }
        }
    }
}

void BL_Enter(void)
{
    uint8_t i;
    uint8_t rc;

    IWDG_ReloadCounter();

    /* 1. 电机安全落地: 停轴 -> 中性占空比 -> 关驱动使能 */
    for (i = 0; i < FOC_AXIS_NUM; i++)
    {
        foc_axis_stop(i);
    }

    for (i = 0; i < FOC_AXIS_NUM; i++)
    {
        hw_pwm_set_duty(i, 0.5f, 0.5f, 0.5f);
    }

    hw_board_motor_disable();

    /* 2. 写串口升级请求标志(0x55667788 @ EEPROM 0x00) */
    rc = bl_write_flag(OTA_SET_FLAG_SERIAL);

    /* 3. 回显 */
    hw_uart_puts("\r\n" OTA_ACK "\r\n");

    if (rc == 0u)
    {
        hw_uart_puts("[APP] serial OTA flag written (0x55667788), resetting into BL menu\r\n");
    }
    else
    {
        hw_uart_printf("[APP] OTA flag write failed (rc=%u), reset only\r\n", (unsigned)rc);
        hw_uart_puts("[APP] fallback: send \"" OTA_MAGIC "\" again within 2s\r\n");
    }

    hw_uart_wait_tx_done(50u);
    NVIC_SystemReset();
}

void BL_Entry_Feed(uint8_t c)
{
    if (ota_match_feed(&s_ident, OTA_IDENT_TEXT, c))
    {
        hw_uart_printf("\r\nAPP %04X\r\n", (unsigned)OTA_BL_VERSION);
        return;
    }

    if (ota_magic_feed(&s_magic, c))
    {
        BL_Enter();
    }
}
