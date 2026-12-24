/**
 ******************************************************************************
 * @file    boot_jump.h
 * @brief   BootLoader 底层跳转、外设清理与软复位模块
 ******************************************************************************
 */

#ifndef _BOOT_JUMP_H
#define _BOOT_JUMP_H

#include "stm32f4xx.h"

/**
 * @brief  跳转前清理所有已用外设、关中断并重设 SCB->VTOR = APP_START
 * @note   保留 IWDG 持续运行以监视新启动的 A 区 APP
 */
void    BootLoader_Clear_Register(void);

/**
 * @brief  校验 A 区向量表并跳转运行
 * @param  app_addr: 目标向量表起始地址 (APP_START)
 * @return 合法时不返回; 向量表非法时打印日志并返回 0
 */
uint8_t Boot_JumpToApp(uint32_t app_addr);

/**
 * @brief  等待 WiFi 镜像和串口发送完毕后执行系统软复位 (不返回)
 * @param  delay_ms: 复位前可选延时 (ms), 便于 CAN/WiFi 应答发出
 */
void    Boot_ResetNow(uint32_t delay_ms);

#endif /* _BOOT_JUMP_H */
