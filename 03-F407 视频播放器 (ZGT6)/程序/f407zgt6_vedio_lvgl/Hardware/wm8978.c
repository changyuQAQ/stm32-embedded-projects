#include "wm8978.h"
#include "Delay.h"

#include <string.h>

/* ============================================================================
 *  本地寄存器镜像
 *
 *  很多配置是"读出来改几位再写回去"（音量、静音位等），而 WM8978 不可靠回读，
 *  所以这里自己记一份。所有写入都必须经过 WM8978_WriteReg()。
 * ========================================================================== */
static uint16_t s_regs[128];

/* ============================================================================
 *  I2C1：PB8 = SCL，PB9 = SDA
 * ========================================================================== */
static void wm8978_i2c_init(void)
{
    GPIO_InitTypeDef gpio;
    I2C_InitTypeDef  i2c;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(WM8978_I2C_CLK, ENABLE);

    GPIO_PinAFConfig(WM8978_SCL_PORT, WM8978_SCL_SRC, GPIO_AF_I2C1);
    GPIO_PinAFConfig(WM8978_SDA_PORT, WM8978_SDA_SRC, GPIO_AF_I2C1);

    /* I2C 必须开漏。板上要有 4.7k 上拉到 3.3V；没焊的话内部上拉偏弱，长线可能不够 */
    gpio.GPIO_Pin   = WM8978_SCL_PIN | WM8978_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_OD;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Fast_Speed;
    GPIO_Init(WM8978_SCL_PORT, &gpio);

    I2C_DeInit(WM8978_I2C);
    i2c.I2C_Mode                = I2C_Mode_I2C;
    i2c.I2C_DutyCycle           = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1         = 0x00;
    i2c.I2C_Ack                 = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed          = 400000;
    I2C_Init(WM8978_I2C, &i2c);
    I2C_Cmd(WM8978_I2C, ENABLE);
}

uint8_t WM8978_WriteReg(uint8_t reg, uint16_t val)
{
    uint32_t timeout;

    timeout = 0xFFFF;
    while (I2C_GetFlagStatus(WM8978_I2C, I2C_FLAG_BUSY) && timeout--) {}
    if (timeout == 0) return 1;

    I2C_GenerateSTART(WM8978_I2C, ENABLE);
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(WM8978_I2C, I2C_EVENT_MASTER_MODE_SELECT) && timeout--) {}
    if (timeout == 0) { I2C_GenerateSTOP(WM8978_I2C, ENABLE); return 2; }

    I2C_Send7bitAddress(WM8978_I2C, WM8978_I2C_ADDR, I2C_Direction_Transmitter);
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(WM8978_I2C, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) && timeout--) {}
    if (timeout == 0) { I2C_GenerateSTOP(WM8978_I2C, ENABLE); return 3; }

    /* 第 1 字节：寄存器地址(bit7:1) + 数据的最高位(bit0) */
    I2C_SendData(WM8978_I2C, (uint8_t)((reg << 1) | ((val >> 8) & 0x01)));
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(WM8978_I2C, I2C_EVENT_MASTER_BYTE_TRANSMITTING) && timeout--) {}
    if (timeout == 0) { I2C_GenerateSTOP(WM8978_I2C, ENABLE); return 4; }

    /* 第 2 字节：数据低 8 位 */
    I2C_SendData(WM8978_I2C, (uint8_t)(val & 0xFF));
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(WM8978_I2C, I2C_EVENT_MASTER_BYTE_TRANSMITTED) && timeout--) {}

    I2C_GenerateSTOP(WM8978_I2C, ENABLE);
    if (timeout == 0) return 5;

    if (reg < 128) s_regs[reg] = val;
    return 0;
}

uint16_t WM8978_ReadReg(uint8_t reg)
{
    return (reg < 128) ? s_regs[reg] : 0;
}

uint8_t WM8978_Init(void)
{
    memset(s_regs, 0, sizeof(s_regs));
    wm8978_i2c_init();

    if (WM8978_WriteReg(0, 0x000))  return 1;   /* 软复位 */
    Delay_ms(2);

    /* R1  电源管理1：MICEN=1 BIASEN=1 VMIDSEL=11(5k) */
    if (WM8978_WriteReg(1, 0x1B))   return 2;

    /* R2  电源管理2：LOUT1EN/ROUT1EN=1（★ 耳机就走这一路）+ BOOSTL/R */
    if (WM8978_WriteReg(2, 0x1B0))  return 3;

    /* R3  电源管理3：LMIXEN/RMIXEN + LOUT2EN/ROUT2EN(bit6/5) 打开混音器与喇叭输出；
     *     板上音频实际从 LOUT2/ROUT2 喇叭口出来（耳机口 LOUT1/ROUT1 由 R2 同时使能） */
    if (WM8978_WriteReg(3, 0x06C))  return 4;

    /* R6  时钟：MS=0 从机（BCLK/LRCK 由 STM32 提供），MCLKDIV=1，CLKSEL=MCLK */
    if (WM8978_WriteReg(6, 0x000))  return 5;

    /* R43 [4]INVROUT2 反相（驱动喇叭用，耳机不受影响） */
    if (WM8978_WriteReg(43, 1 << 4)) return 6;

    /* R47/R48 PGABOOST 左右 MIC 20dB（放音用不到，保持参考值） */
    if (WM8978_WriteReg(47, 1 << 8)) return 7;
    if (WM8978_WriteReg(48, 1 << 8)) return 8;

    /* R49 [1]TSDEN 过热保护 */
    if (WM8978_WriteReg(49, 1 << 1)) return 9;

    /* R10/R14 128x 过采样，最佳 SNR */
    if (WM8978_WriteReg(10, 1 << 3)) return 10;
    if (WM8978_WriteReg(14, 1 << 3)) return 11;

    return 0;
}

/* format: 0=右对齐 1=左对齐 2=飞利浦 I2S 3=PCM/DSP
 * length: 0=16bit 1=20bit 2=24bit 3=32bit
 * I2S2 配的是 Phillips + 16bit → 必须 ConfigI2s(2, 0)，两边不一致会变噪声 */
void WM8978_ConfigI2s(uint8_t format, uint8_t length)
{
    WM8978_WriteReg(4, (uint16_t)(((format & 0x03) << 3) | ((length & 0x03) << 5)));
}

void WM8978_EnableDacAdc(uint8_t dac_on, uint8_t adc_on)
{
    uint16_t val;

    val = WM8978_ReadReg(3);
    if (dac_on) val |= (3 << 0); else val &= (uint16_t)~(3 << 0);
    WM8978_WriteReg(3, val);

    val = WM8978_ReadReg(2);
    if (adc_on) val |= (3 << 0); else val &= (uint16_t)~(3 << 0);
    WM8978_WriteReg(2, val);
}

void WM8978_ConfigOutput(uint8_t dac_on, uint8_t bypass_on)
{
    uint16_t val = 0;

    if (dac_on)    val |= (1 << 0);
    if (bypass_on) val |= (1 << 1) | (5 << 2);
    WM8978_WriteReg(50, val);
    WM8978_WriteReg(51, val);
}

void WM8978_SetHeadphoneVolume(uint8_t left, uint8_t right)
{
    left  &= 0x3F;
    right &= 0x3F;
    if (left  == 0) left  |= (1 << 6);
    if (right == 0) right |= (1 << 6);

    WM8978_WriteReg(52, left);
    WM8978_WriteReg(53, (uint16_t)(right | (1 << 8)));   /* bit8 = HPVU 同步更新 */
}

void WM8978_SetSpeakerVolume(uint8_t volume)
{
    volume &= 0x3F;
    if (volume == 0) volume |= (1 << 6);

    WM8978_WriteReg(54, volume);
    WM8978_WriteReg(55, (uint16_t)(volume | (1 << 8)));
}

/* 软静音：走 R11/R12 的 DAC 数字音量（R10 bit5 是保留位，写它无效！）
 * DACVOL 0x00 = Digital Mute，0xFF = 0dB；DACVU(bit8) 同步更新左右声道 */
void WM8978_Mute(uint8_t mute)
{
    uint16_t vol = mute ? 0x000u : 0x0FFu;

    WM8978_WriteReg(11, vol);
    WM8978_WriteReg(12, (uint16_t)(vol | (1u << 8)));
}

/* 顺序不能乱：基础寄存器 → I2S 格式 → 开 DAC 与输出 → 音量 */
uint8_t WM8978_HeadphoneInit(uint8_t volume)
{
    if (WM8978_Init() != 0) return 1;

    WM8978_ConfigI2s(WM8978_I2S_FORMAT_I2S, WM8978_I2S_LEN_16BIT);
    WM8978_EnableDacAdc(1, 0);
    WM8978_ConfigOutput(1, 0);
    WM8978_SetHeadphoneVolume(volume, volume);
    WM8978_SetSpeakerVolume(volume);   /* 板上实际出声的是喇叭口 LOUT2/ROUT2 */
    WM8978_Mute(0);

    return 0;
}
