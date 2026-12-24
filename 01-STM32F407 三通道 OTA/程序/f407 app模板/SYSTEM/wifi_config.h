/**
 ******************************************************************************
 * @file    wifi_config.h
 * @brief   WiFi 编译期配置 (A 区 APP 模板 / B 区 BootLoader 通用)
 *
 *          注意: WiFi 名称/密码/STA-AP 模式 **不写死在本文件**,
 *          而是运行时从 AT24C02 读取(WifiConfigHandle_t) ——
 *          A 区 APP 把参数写进去, BootLoader 仅在 OTA 标志位有效时读取。
 *          本文件只放与连接方式无关的常量: TCP 端口、超时、AP 信道等。
 *
 *          想让 APP 上电自动用某个热点, 改下面 APP_DEFAULT_* 即可。
 ******************************************************************************
 */

#ifndef __WIFI_CONFIG_H
#define __WIFI_CONFIG_H

/* ==================================================================
 *  A 区 APP 模板: 触发升级时写进 EEPROM 的默认 WiFi 参数
 *
 *  本项目的组网方式(脚本 f407_wifi_ota_download.py 与之配套):
 *      PC 连手机热点上网, PC 自己再开热点 "pc-f407" / "12345678",
 *      开发板作为 STA 去连 PC 这个热点; PC 扫自己热点网段
 *      (Windows 移动热点默认 192.168.137.0/24) 找到板子 IP,
 *      再连板端 8888 下发升级标志位与固件。
 *  所以默认是 **STA 模式**, SSID/PWD 填 PC 开的热点。
 *
 *  ⚠ EEPROM 里 SSID/密码都是 8 字节【定长】字段(见 bsp_at24c02.h 布局 v3),
 *    所以热点名和密码都必须 <= 8 个字符, 超长会被截断导致连不上。
 *
 *    - APP_DEFAULT_WIFI_MODE: WIFI_MODE_STA(1) / WIFI_MODE_AP(2)
 *    - STA: 板子连 PC 热点, PC 用扫到的 IP:8888 连板子
 *    - AP : 板子自己开热点, PC 连它之后用 192.168.4.1:8888
 *    - 想让脚本按参数下发, 用: --wifi-mode sta --ssid XX --pwd YY
 * ================================================================== */
#define APP_DEFAULT_WIFI_MODE     1                 /* 1=STA, 板子去连 PC 开的热点 */
#define APP_DEFAULT_WIFI_SSID     "pc-f407"         /* PC 开的热点名(7 字符, <=8) */
#define APP_DEFAULT_WIFI_PWD      "12345678"        /* PC 热点密码(8 字符, 正好填满) */

/* PC 热点网段(仅用于脚本提示, 板端不用) */
#define PC_AP_SUBNET_PREFIX       "192.168.137"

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
