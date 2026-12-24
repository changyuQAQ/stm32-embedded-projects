/**
 ******************************************************************************
 * @file    wifi_ota.h
 * @brief   WiFi 通道链路层 —— 建链 + "+IPD" 剥头 + 收发封装(需求 R5)
 *
 *  ---------------------------------------------------------------------------
 *  合并后 WiFi 通道不再有自己的应用协议
 *  ---------------------------------------------------------------------------
 *  原来的 wifi_ota.c 自带一套 [cmd][seq][data] 应用协议(3257 B), 与串口 Xmodem
 *  并列 —— 两套报文语义、两套应答规则、两套错误码。需求 D4 决定:
 *      WiFi 通道复用串口那套 Xmodem(1024B 包)传输逻辑, 只保留 ESP8266 特有的部分:
 *        - AT 建链(CWMODE/CWJAP/CIPMUX/CIPSERVER)   -> esp8266.c, 不动
 *        - "+IPD" 剥头                               -> 本文件
 *        - 发送封装 AT+CIPSEND=<id>,<len> ... SEND OK -> esp8266_send_link
 *
 *  本文件因此只剩三个职责:
 *      1) 把 TCP 收到的字节整理成"控制台输入行"或"Xmodem 字节流"
 *      2) 把控制台输出(菜单/日志)发回 TCP 客户端
 *      3) 管理当前 TCP link(连上/断开/空闲超时)
 *
 *  ---------------------------------------------------------------------------
 *  两种"消费者"(由 boot.c 切换)
 *  ---------------------------------------------------------------------------
 *      SINK_TEXT   : 菜单/命令输入, 按行交付(PC 端必须发完整一行 + '\n')
 *      SINK_BINARY : Xmodem 数据帧, 按字节流交付
 *  切换点是"等到固件大小 -> 开始收包", 传完自动切回 TEXT。
 ******************************************************************************
 */

#ifndef _WIFI_OTA_H
#define _WIFI_OTA_H

#include "stm32f4xx.h"
#include "bsp_at24c02.h"

/* 建链参数(需求 R6: 有限次重试, 不让热点没开时永远卡住) */
#define WIFI_BRINGUP_RETRY_TIMES    3
#define WIFI_BRINGUP_TIMEOUT_MS     15000

/* 控制台空闲超时: WiFi 会话这么久没有任何输入就回落到串口(需求 R8)
 *
 *  ★ 2026-10-28 拆成两个值, 因为"客户端连没连上"是两种完全不同的情况:
 *      IDLE_MS      还没有任何客户端连进来 -> 30s 后落回串口
 *                   (热点通了但 PC 一直不连, 不能把串口这个救援口永远堵住)
 *      IDLE_LINK_MS 客户端已经连上        -> 3 分钟"既收不到也发不出"才兜底回落
 *                   (只防"客户端掉线却不发 CLOSED"的死链接; 心跳能发出去
 *                    就不算空闲, 所以挂着看日志多久都不会被踢)
 *    老写法只有一个 30s: 客户端明明连着、只是在安静地看心跳, 到 30s 也会被
 *    切回串口, 于是 WiFi 脚本"连上了却收不到回应"。心跳能一直发出去的前提
 *    就是这里别乱回落(需求 2): wifi 连上了就只待在 wifi 控制台。 */
#define WIFI_CONSOLE_IDLE_MS        30000
#define WIFI_CONSOLE_IDLE_LINK_MS   180000

typedef enum {
    WIFI_SINK_TEXT   = 0,       /* 控制台命令行 */
    WIFI_SINK_BINARY = 1        /* Xmodem 字节流 */
} wifi_sink_t;

/**
 * @brief  进入 WiFi 升级模式: 初始化 USART3 + ESP8266, 限时建链
 * @param  cfg: WiFi 参数(从 AT24C02 读)
 * @return 1=建链成功可以走 WiFi 控制台, 0=失败(调用方回落到 USART1)
 * @note   最多重试 WIFI_BRINGUP_RETRY_TIMES 次, 且总耗时不超过 WIFI_BRINGUP_TIMEOUT_MS
 */
uint8_t Wifi_Console_Enter(const WifiConfigHandle_t *cfg);

/* 排空 USART3 收到的帧并解析 "+IPD"(主循环每圈调一次)
 *
 *  ★ 顺带解析链路通知 "0,CONNECT" / "0,CLOSED"(CIPSERVER 模式模块自己打印的):
 *      收到 CONNECT 就把 link_id 记下来 —— 客户端**刚连上**这条链路就算有效,
 *      不必等它先发一个字节(+IPD)才知道它在哪个 link。
 *      这是"WiFi 连接成功后每秒发心跳供脚本检测"(需求 2)能成立的前提:
 *      PC 一连上 TCP 就立刻能收到 "[BL] alive wifi 0101", 不用先发问句试探。
 */
void Wifi_Link_Poll(void);

/* 是否已建链(有有效的 TCP link) */
uint8_t Wifi_Link_Ready(void);

/* 客户端是否断开过(读取后自动清除, boot.c 据此回落串口) */
uint8_t Wifi_Link_TakeClosed(void);

/* 距上次收到 TCP 数据的毫秒数(空闲超时回落用) */
uint32_t Wifi_Link_IdleMs(void);

/* 向当前 TCP 客户端发数据 */
uint8_t Wifi_Link_Send(const uint8_t *data, uint16_t len);

/* 切换消费者: 控制台文本 / Xmodem 字节流 */
void Wifi_SetSink(wifi_sink_t sink);

/* 取一行控制台输入(以 '\n' 结尾算一行); 0 = 还没有完整一行 */
uint16_t Wifi_Console_Take(uint8_t *buf, uint16_t max);

/* 读 Xmodem 字节流; 0 = 暂无数据 */
uint16_t Wifi_Link_Read(uint8_t *buf, uint16_t max);

/* 丢掉字节流(切换消费者/会话重置时用) */
void Wifi_Link_FlushStream(void);

/**
 * @brief  fputc 镜像钩子(需求 R8): 由 bsp_uart.c 的 fputc 在
 *         console_mirror 打开时调用, 攒够一行再发, 避免逐字符 CIPSEND
 * @note   函数名与 bsp_uart.c 里的 __weak 默认实现同名, 这里提供强符号
 */
void Console_Mirror(uint8_t ch);

/* 把镜像缓冲里剩下的半行立刻发出去 */
void Wifi_Console_Flush(void);

#endif /* _WIFI_OTA_H */
