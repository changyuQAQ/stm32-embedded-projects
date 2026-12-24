/**
 ******************************************************************************
 * @file    main.c
 * @brief   STM32F407 三通道 BootLoader(B 区) 主程序
 *
 *  分层依赖: USER -> APP -> SYSTEM -> BSP -> FWLIB
 *
 *  三通道:
 *    串口  USART1  Xmodem-1K           上电 2s 窗口内发 "oottaa" 或 EEPROM 串口标志
 *    CAN   CAN1    ISO-TP [cmd]        上电 2s 窗口内 PC 发 PING (或菜单空闲抢占)
 *    WiFi  USART3  Xmodem-1K over TCP  EEPROM WiFi 标志有效时初始化 ESP8266
 *
 *  安全机制:
 *    - 启动即开启独立看门狗 (IWDG, 标称 8s) 与 Sector 0~1 硬件写保护 (WRP)
 *    - A 区更新后写入单计数器 c=1 (AT24C02 双跨页槽 0x20/0x28), 仅计 IWDG 复位,
 *      连续 3 次未确认自动校验源 CRC32 并回滚备份块 1; 兜底镜像再败 3 次停 BL 命令行
 ******************************************************************************
 */

#include "boot.h"
#include "ota_cnt.h"
#include "can_ota.h"
#include "bsp_clock.h"
#include "bsp_uart.h"
#include "bsp_at24c02.h"
#include "bsp_w25q128.h"
#include "bsp_internal_flash.h"
#include "bsp_iwdg.h"

int main(void)
{
    uint8_t reset_cause;

    /* 1. 系统时钟与 1 ms 时基: HSE 8 MHz -> PLL 168 MHz */
    HseClock_Init(8u, 336u, 2u, 7u);
    SysTick_Init();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    /* 2. 调试/交互串口 USART1 (PA9/PA10, 115200 8N1) */
    uart_pc_init(115200u);

    /* 3. 采集复位原因 + 启动 8s 独立看门狗 + 校验/锁定 B 区 WRP (Sector 0~1) */
    reset_cause = Bsp_ResetCause_Capture();
    Bsp_Iwdg_Init(BSP_IWDG_TIMEOUT_MS);
    (void)Bsp_Internal_Flash_ProtectBoot();

    /* 4. 板级存储与通信外设: W25Q128 (SPI1) / AT24C02 (I2C1) / CAN1 (500K) */
    Bsp_W25q128_Init();
    I2C_EE_Init();
    CanOta_Init();

    /* 5. 打印复位/试运行横幅并执行启动分支 (2s 窗口 -> EEPROM 标志 -> 试运行回滚 -> 跳 A 区) */
    OtaCnt_PrintBanner(reset_cause);
    BootLoader_Branch();

    /* 6. 控制台与三通道主循环 */
    while (1) {
        Bsp_Iwdg_Feed();
        Boot_Poll();
    }
}
