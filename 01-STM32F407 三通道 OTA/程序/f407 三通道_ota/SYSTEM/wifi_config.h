/**
 ******************************************************************************
 * @file    wifi_config.h
 * @brief   WiFi OTA 编译期配置
 *
 *          注意: 与参考工程 wifi 不同, WiFi 名称/密码/STA-AP 模式不再写死在
 *          本文件, 而是在运行时从 AT24C02 读取(WifiConfigHandle_t),
 *          BootLoader 仅在 OTA 标志位有效时才初始化 WiFi 并读取它们。
 *          本文件只放与连接方式无关的常量: TCP 端口、超时、AP 信道等。
 ******************************************************************************
 */

#ifndef __WIFI_CONFIG_H
#define __WIFI_CONFIG_H

/* 板载 TCP 服务器监听端口 (STA/AP 两种模式下板端都是 TCP Server) */
#define WIFI_TCP_SERVER_PORT      8888

/* ---- mDNS: 上位机用固定主机名(而不是 IP)连接 ----
 *   AT+MDNS=1,"<hostname>","<service>",<port>
 *   生效后板端可直接用 <hostname>.local 访问, 例如 f407ota.local:8888
 *   注意:
 *     1) 仅 STA 模式支持 (ESP8266 SoftAP 不支持 mDNS), 需与电脑连同一路由器,
 *        且路由器未开启 AP 隔离;
 *     2) hostname / service 不能含 '.' 或协议名(如 http);
 *     3) 模块 AT 固件需支持 AT+MDNS (AT 1.0 及以上)。 */
#define WIFI_MDNS_ENABLE          1
#define WIFI_MDNS_HOSTNAME        "f407ota"          /* 访问名: f407ota.local */
#define WIFI_MDNS_SERVICE         "_ota"             /* 服务名, 不要用 http 等协议名 */
#define WIFI_MDNS_PORT            WIFI_TCP_SERVER_PORT

/* AT 探测: 发命令后等待应答的最大时间 */
#define WIFI_AT_WAIT_MS           2000
#define WIFI_AT_RETRY_TIMES       5

/* STA: AT+CWJAP 等待时间与整体重试次数 */
#define WIFI_JOIN_WAIT_MS         20000
#define WIFI_JOIN_RETRY_TIMES     3

/* 网络整体拉起失败后, 重试间隔 */
#define WIFI_BRINGUP_RETRY_MS     3000

/* AP: 信道与加密方式 (0=OPEN, 3=WPA2_PSK, 4=WPA_WPA2_PSK) */
#define WIFI_AP_CHANNEL           5
#define WIFI_AP_ECN_OPEN          0
#define WIFI_AP_ECN_WPA2          4

/* 发送一帧应答报文: 等待 ">" 与 "SEND OK" 的超时 */
#define WIFI_TX_PROMPT_WAIT_MS    1000
#define WIFI_TX_SENDOK_WAIT_MS    3000

/* 上电后模块启动稳定时间 */
#define WIFI_MODULE_BOOT_MS       1500

#endif /* __WIFI_CONFIG_H */
