/**
 ******************************************************************************
 * @file    app_ota.h
 * @brief   A 区 APP 模板 —— OTA 触发、看门狗喂狗与试运行确认
 *
 *  ---------------------------------------------------------------------------
 *  配套 B 区三通道 BootLoader(f407 三通道_ota)
 *  ---------------------------------------------------------------------------
 *    APP 侧不负责固件下载, 只做四件事:
 *      1) 初始化时钟 / USART1(非阻塞接收) / IWDG(8s) / I2C1(AT24C02)
 *      2) 主循环周期喂狗(App_Poll -> AppPort_Poll -> Bsp_Iwdg_Feed)
 *      3) 试运行稳定满 APP_TRIAL_CONFIRM_MS(3s) 后自动确认固件(清 EEPROM PENDING)
 *      4) 跨帧监听 "oottaa" 复位进 BL, 以及只读探测 "bl?" 回 "APP <ver>"
 *
 *  ---------------------------------------------------------------------------
 *  触发指令
 *  ---------------------------------------------------------------------------
 *    - 串口 USART1 : 发 "oottaa" -> 回 "OTA_SET" 并复位(不写 WiFi 标志,
 *                    复位后在 BL 2s 窗口内再发 "oottaa" 直接进串口命令行)
 *    - WiFi TCP    : 开启 APP_USE_WIFI=1 后可用:
 *                      oottaa                      用默认 WiFi 参数
 *                      oottaa:ap,<SSID>,<PWD>      AP 模式升级(字段定长 <=8 字符)
 *                      oottaa:sta,<SSID>,<PWD>     STA 模式升级(字段定长 <=8 字符)
 *    - CAN ISO-TP  : 开启 APP_USE_CAN=1 后可用(CAN1 PA11/PA12, 500kbps, 0x101/0x102):
 *                      PING  [01 04] -> 复位进入 BL 2s 窗口, 由 BL 接管后续 CAN OTA
 *                      IDENT [01 06] -> 只读回 [04 86 ver_lo ver_hi 01] (不复位)
 ******************************************************************************
 */

#ifndef _APP_OTA_H
#define _APP_OTA_H

#include "stm32f4xx.h"

/* ========================================================================
 *  ★ 编译开关
 *      APP_USE_WIFI = 0 : 默认关闭 WiFi(USART3/ESP8266 代码不参与链接)
 *      APP_USE_WIFI = 1 : 开启 WiFi(TCP) 升级入口
 *      APP_USE_CAN  = 0 : 默认关闭 CAN(CAN1 PA11/PA12 不初始化, 不参与链接)
 *      APP_USE_CAN  = 1 : 开启 CAN(ISO-TP PING/IDENT) 升级入口, 无需串口复位即可进 BL
 * ======================================================================== */
#ifndef APP_USE_WIFI
#define APP_USE_WIFI            0
#endif

#ifndef APP_USE_CAN
#define APP_USE_CAN             0
#endif

/* ========================================================================
 *  ★ 试运行自动确认(与 BootLoader 单计数器+3次 IWDG 自动回滚备份1配合)
 *      APP_TRIAL_AUTO_CONFIRM = 1 : 主循环跑通 200 圈且距 Init >=300ms(3s 兜底)
 *                                   自动调用 OtaCnt_Confirm() 将双槽清 0(c==0 零磨损)
 *      APP_TRIAL_AUTO_CONFIRM = 0 : 由业务完成自检后手动调用 App_Trial_Confirm()
 * ======================================================================== */
#define APP_TRIAL_AUTO_CONFIRM  1
#define APP_TRIAL_CONFIRM_LOOPS 200u
#define APP_TRIAL_MIN_MS        300u
#define APP_TRIAL_CONFIRM_MS    3000u

/* 一次性收下的文本上限(够放 "oottaa:sta,SSID,PWD") */
#define APP_LINE_MAX            64

/* ========================================================================
 *  bl 复位函数(核心 API)
 * ======================================================================== */

/**
 * @brief  只写升级标志位并复位 —— 串口 OTA / BL 默认 WiFi 参数
 * @note   不返回
 */
void App_Enter_BootLoader(void);

/**
 * @brief  写升级标志位 + WiFi 参数并复位 —— WiFi OTA 用
 * @param  ssid: WiFi 名称, NULL 用 wifi_config.h 默认值
 * @param  pwd : WiFi 密码, NULL 用默认值
 * @param  mode: WIFI_MODE_STA / WIFI_MODE_AP, 0 用默认值
 * @note   不返回; APP_USE_WIFI=0 时 ssid/pwd/mode 被忽略
 */
void App_Enter_BootLoader_Ex(const char *ssid, const char *pwd, uint8_t mode);

/**
 * @brief  复位进入 BL 的 2s 窗口以响应 CAN OTA (不写 EEPROM 标志, 零磨损)
 * @note   不返回; 上位机持续发送 CAN PING 时, BL 会在 2s 窗口内直接接管升级
 */
void App_Enter_BootLoader_Can(void);

/* ========================================================================
 *  启动与轮询
 * ======================================================================== */

/**
 * @brief  初始化: 端口层(时钟+串口) + 可选 WiFi 组网
 * @note   组网失败不阻塞, 串口通道照常可用
 */
void App_Init(void);

/**
 * @brief  确认当前固件试运行通过(将 EEPROM 试运行状态清为 NONE)
 * @note   仅当处于 PENDING 状态时才会写 EEPROM, 重复调用无副作用
 */
void App_Trial_Confirm(void);

/**
 * @brief  主循环调用, ★ 纯非阻塞(内部不 Delay, 没有数据立刻返回)
 * @note   内部自动喂狗 + 试运行到期确认 + 监听 "oottaa" 触发复位
 */
void App_Poll(void);

#endif /* _APP_OTA_H */
