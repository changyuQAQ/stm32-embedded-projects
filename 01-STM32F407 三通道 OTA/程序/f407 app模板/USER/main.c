/**
 ******************************************************************************
 * @file    main.c
 * @brief   STM32F407 A 区 APP 模板(最简版) —— 可直接当新项目起点
 *
 *  分层依赖: USER -> APP -> SYSTEM -> BSP -> FWLIB
 *
 *  本模板只做四件事:
 *    1) 向量表指向 A 区 + 时钟/串口/IWDG/AT24C02 初始化 -> App_Init()
 *    2) 非阻塞喂狗 + 试运行稳定确认                     -> App_Poll()
 *    3) 非阻塞收字符, 命中 "oottaa" 复位进 BL           -> App_Poll()
 *    4) 业务占位 (1s 心跳打印)                          -> App_MainLoop()
 ******************************************************************************
 */

#include "stm32f4xx.h"
#include "ota_layout.h"
#include "app_ota.h"
#include "bsp_clock.h"
#include <stdio.h>

static void App_MainLoop(void)
{
    static uint32_t last = 0u;
    static uint32_t cnt  = 0u;

    if ((uint32_t)(GetTick() - last) >= 1000u) {
        last = GetTick();
        printf("[APP] alive %lu s\r\n", (unsigned long)(++cnt));
    }
}

int main(void)
{
    /* 向量表必须指向 A 区 (0x08008000), 且在开任何中断之前生效 */
    SCB->VTOR = APP_START;

    App_Init();

    while (1) {
        App_Poll();
        App_MainLoop();
    }
}
