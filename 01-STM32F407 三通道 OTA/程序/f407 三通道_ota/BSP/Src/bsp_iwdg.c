/**
 ******************************************************************************
 * @file    bsp_iwdg.c
 * @brief   STM32F407 独立看门狗(IWDG) + 复位原因采集实现
 ******************************************************************************
 */

#include "bsp_iwdg.h"

/* LSI 标称 32 kHz / 256 = 125 Hz -> 8 ms/tick */
#define IWDG_TICK_MS            8u
#define IWDG_MAX_RELOAD         0x0FFFu
#define IWDG_WAIT_GUARD         0xFFFFFu

static uint8_t s_reset_cause = BSP_RST_NONE;

uint8_t Bsp_ResetCause_Capture(void)
{
    uint8_t flags = BSP_RST_NONE;

    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) {
        flags |= BSP_RST_IWDG;
    }
    if (RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET) {
        flags |= BSP_RST_WWDG;
    }
    if (RCC_GetFlagStatus(RCC_FLAG_SFTRST) != RESET) {
        flags |= BSP_RST_SOFT;
    }
    if (RCC_GetFlagStatus(RCC_FLAG_PORRST) != RESET) {
        flags |= BSP_RST_POR;
    }
    if (RCC_GetFlagStatus(RCC_FLAG_PINRST) != RESET) {
        flags |= BSP_RST_PIN;
    }
    if (RCC_GetFlagStatus(RCC_FLAG_LPWRRST) != RESET) {
        flags |= BSP_RST_LPWR;
    }

    RCC_ClearFlag();
    s_reset_cause = flags;
    return flags;
}

uint8_t Bsp_ResetCause_Get(void)
{
    return s_reset_cause;
}

const char *Bsp_ResetCause_Name(uint8_t flags)
{
    /* 按诊断优先级返回主因(POR/SOFT/IWDG 往往会伴随 PINRST) */
    if (flags & BSP_RST_IWDG) return "IWDG";
    if (flags & BSP_RST_WWDG) return "WWDG";
    if (flags & BSP_RST_SOFT) return "SOFT";
    if (flags & BSP_RST_POR)  return "POR";
    if (flags & BSP_RST_LPWR) return "LPWR";
    if (flags & BSP_RST_PIN)  return "PIN";
    return "UNKNOWN";
}

void Bsp_Iwdg_Init(uint32_t timeout_ms)
{
    uint32_t reload;
    uint32_t guard;

    if (timeout_ms < IWDG_TICK_MS) {
        timeout_ms = IWDG_TICK_MS;
    }
    reload = (timeout_ms + (IWDG_TICK_MS - 1u)) / IWDG_TICK_MS;
    if (reload > IWDG_MAX_RELOAD) {
        reload = IWDG_MAX_RELOAD;
    }

    /* 仿真器暂停 CPU 时冻结 IWDG, 方便在线调试 */
    DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP, ENABLE);

    /* 若前级已启动看门狗, 先喂一次防止配置期间临界超时; 再使能 IWDG(确保 LSI 开启) */
    IWDG_ReloadCounter();
    IWDG_Enable();

    /* 解锁 PR/RLR 写权限, 等待同步标志空闲后再写入 */
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);

    guard = IWDG_WAIT_GUARD;
    while ((IWDG_GetFlagStatus(IWDG_FLAG_PVU) != RESET) && (guard > 0u)) {
        guard--;
    }
    IWDG_SetPrescaler(IWDG_Prescaler_256);

    guard = IWDG_WAIT_GUARD;
    while ((IWDG_GetFlagStatus(IWDG_FLAG_RVU) != RESET) && (guard > 0u)) {
        guard--;
    }
    IWDG_SetReload((uint16_t)reload);

    /* 等待 PR/RLR 均同步到 LSI 时钟域后再重载计数器, 确保新超时立即生效 */
    guard = IWDG_WAIT_GUARD;
    while (((IWDG_GetFlagStatus(IWDG_FLAG_PVU) != RESET) ||
            (IWDG_GetFlagStatus(IWDG_FLAG_RVU) != RESET)) && (guard > 0u)) {
        guard--;
    }

    IWDG_ReloadCounter();
}

void Bsp_Iwdg_Feed(void)
{
    IWDG_ReloadCounter();
}
