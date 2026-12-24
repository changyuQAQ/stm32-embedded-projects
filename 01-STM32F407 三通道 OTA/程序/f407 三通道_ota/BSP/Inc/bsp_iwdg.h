/**
 ******************************************************************************
 * @file    bsp_iwdg.h
 * @brief   STM32F407 独立看门狗(IWDG) + 复位原因采集驱动(BL / APP 共用)
 *
 *  ---------------------------------------------------------------------------
 *  硬件参数(STM32F407ZG)
 *  ---------------------------------------------------------------------------
 *    时钟源 : LSI (标称 32 kHz, 数据手册范围 17~47 kHz)
 *    预分频 : IWDG_Prescaler_256 -> 标称 125 Hz (8 ms/tick)
 *    重装值 : 1 ~ 4095 (标称最长 ~32.76 s)
 *    默认超时: BSP_IWDG_TIMEOUT_MS = 8000 ms
 *              (标称 8.0 s; 最快 LSI 47 kHz 下约 5.45 s, 仍远大于单扇区
 *               128 KB 内部 Flash 擦除最大耗时 2.0 s)
 *
 *  ★ 注意:
 *    1) IWDG 一旦启动, 只有硬件复位才能停止; BL 启动后跳进 A 区 APP 时
 *       IWDG 仍在运行 —— 这正是"试运行坏固件自动触发复位并回滚"的硬件保障。
 *    2) 内部使能 DBGMCU_IWDG_STOP, 仿真器断点暂停时自动冻结看门狗。
 ******************************************************************************
 */

#ifndef _BSP_IWDG_H
#define _BSP_IWDG_H

#include "stm32f4xx.h"

/* 默认看门狗超时时间(ms): 标称 8s, 兼顾 Flash 擦除余量与试运行回滚速度 */
#define BSP_IWDG_TIMEOUT_MS     8000u

/* 复位原因位图(由 Bsp_ResetCause_Capture 从 RCC->CSR 采集后清除硬件标志) */
#define BSP_RST_NONE            0x00u
#define BSP_RST_IWDG            0x01u   /* 独立看门狗复位 */
#define BSP_RST_WWDG            0x02u   /* 窗口看门狗复位 */
#define BSP_RST_SOFT            0x04u   /* 软件复位(NVIC_SystemReset) */
#define BSP_RST_POR             0x08u   /* 上电/掉电复位 */
#define BSP_RST_PIN             0x10u   /* 外部 NRST 引脚复位 */
#define BSP_RST_LPWR            0x20u   /* 低功耗复位 */

/**
 * @brief  采集本次上电的复位原因位图, 并清除 RCC 硬件复位标志
 * @return BSP_RST_* 位或组合
 * @note   应在系统启动阶段调用一次; 之后可通过 Bsp_ResetCause_Get() 查询
 */
uint8_t Bsp_ResetCause_Capture(void);

/**
 * @brief  获取已采集的复位原因位图
 */
uint8_t Bsp_ResetCause_Get(void);

/**
 * @brief  返回复位原因的可读短名称(ASCII, 如 "IWDG" / "SOFT" / "POR" / "PIN")
 */
const char *Bsp_ResetCause_Name(uint8_t flags);

/**
 * @brief  初始化并启动独立看门狗(允许在 IWDG 已运行时安全重载超时)
 * @param  timeout_ms: 目标超时时间(ms), 范围 8 ~ 32760
 */
void Bsp_Iwdg_Init(uint32_t timeout_ms);

/**
 * @brief  喂狗(重载 IWDG 计数器)
 */
void Bsp_Iwdg_Feed(void);

#endif /* _BSP_IWDG_H */
