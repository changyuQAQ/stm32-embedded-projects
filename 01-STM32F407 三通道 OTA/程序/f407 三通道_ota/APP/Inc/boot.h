/**
 ******************************************************************************
 * @file    boot.h
 * @brief   BootLoader(B 区) 顶层启动编排与主循环入口
 ******************************************************************************
 */

#ifndef _BOOT_H
#define _BOOT_H

#include "stm32f4xx.h"

/**
 * @brief  启动分支决策: 2s 多通道窗口 -> EEPROM 升级标志 -> 试运行/自动回滚 -> 跳 A 区
 */
void    BootLoader_Branch(void);

/**
 * @brief  主循环轮询: WiFi 链路 + 控制台/Xmodem 状态机 + CAN 轮询 + 心跳 + CAN 空闲抢占
 */
void    Boot_Poll(void);

/**
 * @brief  A 区统一启动入口: 试运行计数/回滚决策 -> 跳转 A 区 (失败则回落命令行)
 */
void    Boot_LaunchAreaA(void);

/**
 * @brief  A 区更新完成收尾: 置试运行计数 -> 清 OTA 标志 -> 软复位
 */
void    Boot_FinishAreaAUpdate(uint8_t enable_trial);

/**
 * @brief  备份块写入完成收尾: 写备份元数据 -> 清 OTA 标志 -> 软复位
 * @return 0=EEPROM 元数据写入失败 (调用方回菜单); 成功时不返回
 */
uint8_t Boot_FinishBackupUpdate(uint8_t block, uint32_t size, uint32_t crc32);

#endif /* _BOOT_H */
