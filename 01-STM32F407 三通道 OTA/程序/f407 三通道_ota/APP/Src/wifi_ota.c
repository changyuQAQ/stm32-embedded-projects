/**
 ******************************************************************************
 * @file    wifi_ota.c
 * @brief   WiFi(TCP) 链路层 —— 建链 + "+IPD" 剥头 + 控制台/字节流复用
 *
 *  ---------------------------------------------------------------------------
 *  ★ 本文件不再有任何应用层协议(需求 R5)
 *  ---------------------------------------------------------------------------
 *  传输逻辑完全复用串口那套 Xmodem-1K(见 APP/Src/boot.c), 本文件只做四件事:
 *
 *     1) 建链: USART3 + esp8266_init + esp8266_bringup, 限时有限次重试(R6)
 *     2) 剥头: 从 AT 的 "+IPD,<id>,<len>:<data>" 里把 <data> 取出来
 *     3) 认链: 解析模块自己打印的 "0,CONNECT" / "0,CLOSED", 让 link_id 在
 *        客户端"刚连上"就有效 —— 否则客户端连上但还没说话时板子不知道该往
 *        哪条链路发心跳, "连接成功就每秒发 wifi 心跳"这条需求就落不了地
 *     4) 分发: 按当前消费者把 <data> 交给"控制台行缓冲"或"Xmodem 字节流"
 *     5) 回发: 控制台输出(菜单/日志)镜像到 TCP, Xmodem 的 ACK/NAK 直发
 *
 *  ---------------------------------------------------------------------------
 *  AT 模块的两个恶心点(与合并前的实现保持一致)
 *  ---------------------------------------------------------------------------
 *   a) "SEND OK" 与下一条 "+IPD" 经常落在同一个 50ms 帧里。
 *      esp8266.c 的应答等待只认 "+IPD," 之前的文本, 并把尾巴 UART_PushBack()
 *      退回; 本文件的 Wifi_Link_Poll() 用 UART_GetFrame() 先取退回流。
 *   b) 二进制里的字符可能长得像 AT 应答(比如 '>' = 0x3E 不会出现, 但 'O''K'
 *      会出现在固件里), 所以解析顺序永远是"先剥头, 再当数据", 不能对整帧 strstr。
 ******************************************************************************
 */

#include "wifi_ota.h"
#include "bsp_esp8266.h"
#include "bsp_usart3.h"
#include "wifi_config.h"
#include "bsp_clock.h"
#include "bsp_uart.h"
#include "bsp_iwdg.h"
#include <stdio.h>
#include <string.h>

/* Xmodem-1K 一帧 1029B, 一个 +IPD 段最多 1039B, 再加点余量 */
#define WIFI_STREAM_SIZE    1600
#define WIFI_LINE_SIZE      96
#define WIFI_MIRROR_SIZE    256

/* ======================= +IPD 解析状态 ======================= */
typedef struct {
    uint8_t  hdr_state;         /* 0~4 匹配 "+IPD,"  5 解析 link id  6 解析长度  7 载荷 */
    uint8_t  link_id;
    uint16_t seg_len;
    uint16_t seg_got;
    uint8_t  closed_state;      /* "CLOSED" 匹配进度 */

    /* ★ 2026-10-28: 链路通知 "0,CONNECT" 的匹配进度与它前面的那个数字(link id)
     *   只靠 +IPD 才知道 link_id 有个大坑: 客户端连上但一句话都不发时,
     *   板子根本不知道该往哪条链路发心跳, 于是"连接成功就每秒发 wifi 心跳"
     *   这件事做不成。解析 CONNECT 就把它补上了。 */
    uint8_t  conn_state;
    uint8_t  link_digit;
} wifi_rx_t;

static wifi_rx_t rx;

/* ======================= 会话状态 ======================= */
static volatile uint8_t  s_sink       = WIFI_SINK_TEXT;
static volatile uint8_t  s_closed     = 0;      /* 收到过 "CLOSED" */
static volatile uint8_t  s_sending    = 0;      /* 正在 CIPSEND(防镜像递归) */
static uint32_t          s_last_rx_tick = 0;

/* 控制台输入行 */
static char     s_line[WIFI_LINE_SIZE];
static uint16_t s_line_len;
static volatile uint8_t s_line_done;

/* 控制台输出镜像(攒批发送) */
static char     s_mirror[WIFI_MIRROR_SIZE];
static uint16_t s_mirror_len;

/* Xmodem 字节流 */
static uint8_t  s_stream[WIFI_STREAM_SIZE];
static uint16_t s_stream_len;

/* UART_GetFrame 的落地缓冲(栈只有 0x400, 必须静态) */
static char     s_frame[UART3_RX_BUF_SIZE];

/* ======================= 对外: 状态查询 ======================= */
uint8_t Wifi_Link_Ready(void)
{
    return (uint8_t)((rx.link_id != 0xFF) ? 1u : 0u);
}

uint8_t Wifi_Link_TakeClosed(void)
{
    uint8_t c = s_closed;

    s_closed = 0;
    return c;
}

uint32_t Wifi_Link_IdleMs(void)
{
    return GetTick() - s_last_rx_tick;
}

/* ======================= 发送 ======================= */
uint8_t Wifi_Link_Send(const uint8_t *data, uint16_t len)
{
    uint8_t ok;

    if (rx.link_id == 0xFF || len == 0) {
        return 0;
    }

    /* 防递归: esp8266_send_link 内部可能 printf, printf 又会走镜像再进来 */
    if (s_sending) {
        return 0;
    }

    s_sending = 1;
    ok = esp8266_send_link(rx.link_id, data, len);
    s_sending = 0;

    /* ★ 能成功 CIPSEND 一次, 就说明这条链路是活的 —— 也算"有活动"。
     *   否则会话空闲判定只看"收到过字节", 客户端连上后只是安静看心跳,
     *   到 WIFI_CONSOLE_IDLE_LINK_MS 照样会被判空闲而回落串口。 */
    if (ok) {
        s_last_rx_tick = GetTick();
    }

    return ok;
}

/* ======================= 控制台镜像(需求 R8) ======================= */
void Wifi_Console_Flush(void)
{
    if (s_mirror_len == 0) {
        return;
    }
    (void)Wifi_Link_Send((const uint8_t *)s_mirror, s_mirror_len);
    s_mirror_len = 0;
}

void Console_Mirror(uint8_t ch)
{
    if (s_sending || rx.link_id == 0xFF) {
        return;                     /* 发送过程中/没连上, 不攒 */
    }

    if (ch == '\r') {
        return;                     /* 统一只发 '\n', 免得 TCP 端出现空行 */
    }

    if (s_mirror_len < sizeof(s_mirror)) {
        s_mirror[s_mirror_len++] = (char)ch;
    }

    /* 一次 AT+CIPSEND 要几十毫秒, 逐字符发会让菜单慢到不可用 —— 按行攒批 */
    if (ch == '\n' || s_mirror_len >= sizeof(s_mirror)) {
        Wifi_Console_Flush();
    }
}

/* ======================= 控制台/字节流 取数据 ======================= */
void Wifi_SetSink(wifi_sink_t sink)
{
    s_sink = sink;
    Wifi_Link_FlushStream();
}

void Wifi_Link_FlushStream(void)
{
    s_stream_len = 0;
    s_line_len   = 0;
    s_line_done  = 0;
}

uint16_t Wifi_Console_Take(uint8_t *buf, uint16_t max)
{
    uint16_t n;

    if (!s_line_done || max == 0) {
        return 0;
    }

    n = s_line_len;
    if (n > (uint16_t)(max - 1u)) {
        n = (uint16_t)(max - 1u);
    }

    memcpy(buf, s_line, n);
    buf[n] = '\0';

    s_line_len  = 0;
    s_line_done = 0;

    return n;
}

uint16_t Wifi_Link_Read(uint8_t *buf, uint16_t max)
{
    uint16_t n;

    if (s_stream_len == 0 || max == 0) {
        return 0;
    }

    n = (s_stream_len < max) ? s_stream_len : max;
    memcpy(buf, s_stream, n);

    if (n < s_stream_len) {
        memmove(s_stream, &s_stream[n], (size_t)(s_stream_len - n));
    }
    s_stream_len = (uint16_t)(s_stream_len - n);

    return n;
}

/* ======================= 载荷分发 ======================= */
static void Wifi_Dispatch(const uint8_t *data, uint16_t n)
{
    uint16_t i;

    s_last_rx_tick = GetTick();

    if (s_sink == WIFI_SINK_BINARY) {
        /* Xmodem 数据: 只往字节流里堆, 由 boot.c 按帧长自行切分 */
        for (i = 0; i < n; i++) {
            if (s_stream_len < WIFI_STREAM_SIZE) {
                s_stream[s_stream_len++] = data[i];
            }
        }
        return;
    }

    /* 控制台: 按行交付(PC 端必须发完整一行, 否则会和 +IPD 交错) */
    for (i = 0; i < n; i++) {
        uint8_t c = data[i];

        if (c == '\n') {
            s_line[s_line_len] = '\0';
            s_line_done = 1;
            continue;
        }
        if (c == '\r') {
            continue;
        }
        if (s_line_len < (uint16_t)(WIFI_LINE_SIZE - 1u)) {
            s_line[s_line_len++] = (char)c;
        }
    }
}

/* ======================= 链路通知 "0,CONNECT" =======================
 *  CIPSERVER=1 模式下, 客户端连上/断开时模块会自己打两行:
 *      0,CONNECT          客户端连上 link 0
 *      0,CLOSED           客户端断开
 *  这里只关心 CONNECT: 命中就把 link_id 记好, 让 Wifi_Link_Send 立刻可用,
 *  于是心跳(以及之后的所有菜单/日志)从"连上的那一刻"就能发出去。
 *
 *  ★ 本函数里刻意不 printf: 它跑在 Wifi_Link_Poll 的加分发路径上,
 *    那一层再去做一次 AT+CIPSEND(几十 ms 起步)会把后面的 +IPD 挤出帧缓冲。
 */
static void Wifi_FeedConnectNotice(uint8_t c)
{
    static const char conn_key[] = ",CONNECT";

    if ((c >= '0') && (c <= '9') && (rx.conn_state == 0)) {
        rx.link_digit = (uint8_t)(c - '0');
    }

    if (conn_key[rx.conn_state] == (char)c) {
        rx.conn_state++;
        if (conn_key[rx.conn_state] == '\0') {
            rx.conn_state = 0;                  /* 命中 ",CONNECT" */
            if (rx.link_digit < 5) {
                rx.link_id = rx.link_digit;     /* 0xFF -> 有效 link, 可以发心跳了 */
            }
        }
    } else {
        rx.conn_state = (uint8_t)((c == ',') ? 1u : 0u);
    }
}

/* ======================= "+IPD" 头解析 ======================= */
static void Wifi_FeedHeader(uint8_t c)
{
    static const char hp[] = "+IPD,";
    static const char cp[] = "CLOSED";

    /* 链路通知与 +IPD 各自独立匹配, 谁先命中都不影响另一个 */
    Wifi_FeedConnectNotice(c);

    if (rx.hdr_state <= 4) {
        /* CLOSED 匹配(独立进度) */
        if (cp[rx.closed_state] == (char)c) {
            rx.closed_state++;
        } else if (c == 'C') {
            rx.closed_state = 1;
        } else {
            rx.closed_state = 0;
        }
        if (rx.closed_state == 6) {
            rx.closed_state = 0;
            s_closed = 1;
            rx.link_id = 0xFF;          /* 链路没了: 心跳别再往这条死链上发 */
            printf("[WIFI] client closed\r\n");
        }

        /* +IPD 匹配 */
        if (hp[rx.hdr_state] == (char)c) {
            rx.hdr_state++;
        } else if (c == '+') {
            rx.hdr_state = 1;
        } else {
            rx.hdr_state = 0;
        }
        if (rx.hdr_state == 5) {
            rx.link_id = 0;
        }
    } else if (rx.hdr_state == 5) {
        /* link id 数字, 直到 ',' */
        if (c >= '0' && c <= '9') {
            rx.link_id = (uint8_t)(rx.link_id * 10u + (uint8_t)(c - '0'));
        } else if (c == ',') {
            rx.hdr_state = 6;
            rx.seg_len   = 0;
        } else {
            rx.hdr_state = 0;
        }
    } else if (rx.hdr_state == 6) {
        /* 长度数字, 直到 ':' */
        if (c >= '0' && c <= '9') {
            rx.seg_len = (uint16_t)(rx.seg_len * 10u + (uint16_t)(c - '0'));
        } else if (c == ':') {
            rx.hdr_state = 7;
            rx.seg_got   = 0;
        } else {
            rx.hdr_state = 0;
        }
    }
}

/* ======================= 原始帧喂入 ======================= */
static void Wifi_FeedRaw(const char *data, uint16_t len)
{
    uint16_t i = 0;

    while (i < len) {
        if (rx.hdr_state == 7) {
            uint16_t remain = (uint16_t)(rx.seg_len - rx.seg_got);
            uint16_t n      = (uint16_t)(len - i);

            if (n > remain) {
                n = remain;
            }
            Wifi_Dispatch((const uint8_t *)&data[i], n);
            rx.seg_got = (uint16_t)(rx.seg_got + n);
            i = (uint16_t)(i + n);

            if (rx.seg_got == rx.seg_len) {
                rx.hdr_state    = 0;
                rx.closed_state = 0;
                rx.seg_len      = 0;
                rx.seg_got      = 0;
            }
        } else {
            Wifi_FeedHeader((uint8_t)data[i]);
            i++;
        }
    }
}

/* ======================= 主循环轮询 ======================= */
void Wifi_Link_Poll(void)
{
    int len;

    while ((len = UART_GetFrame(s_frame, (int)sizeof(s_frame))) > 0) {
        Wifi_FeedRaw(s_frame, (uint16_t)len);
    }
}

/* ======================= 进入 WiFi 升级模式(R6) ======================= */
uint8_t Wifi_Console_Enter(const WifiConfigHandle_t *cfg)
{
    uint8_t  i;
    uint32_t t0;

    printf("[WIFI] ota flag set, init USART3 + ESP8266\r\n");

    USART3_Init(115200);
    /* ★ R6: 从"开始初始化"起算总预算, 热点没开时不会卡到 CWJAP 的 20s×3 */
    esp8266_set_deadline_ms(WIFI_BRINGUP_TIMEOUT_MS);
    esp8266_init();                 /* CH_PD/RST 时序 + 模块启动等待 */

    rx.link_id      = 0xFF;
    rx.hdr_state    = 0;
    rx.closed_state = 0;
    rx.seg_len      = 0;
    rx.seg_got      = 0;
    rx.conn_state   = 0;
    rx.link_digit   = 0;
    s_closed        = 0;
    s_sending       = 0;
    s_stream_len    = 0;
    s_line_len      = 0;
    s_line_done     = 0;
    s_mirror_len    = 0;
    s_sink          = WIFI_SINK_TEXT;
    s_last_rx_tick  = GetTick();

    t0 = GetTick();
    for (i = 0; i < WIFI_BRINGUP_RETRY_TIMES; i++) {
        Bsp_Iwdg_Feed();
        printf("[WIFI] bringup %u/%u ...\r\n",
               (unsigned)(i + 1u), (unsigned)WIFI_BRINGUP_RETRY_TIMES);

        if (esp8266_bringup(cfg)) {
            /* 建链成功后必须清掉预算, 否则后面 CIPSEND 的超时也会被压成 0 */
            esp8266_set_deadline_ms(0);
            UART_Reset();
            s_last_rx_tick = GetTick();
            printf("[WIFI] ready, waiting for TCP client on port %d\r\n",
                   WIFI_TCP_SERVER_PORT);
            return 1;
        }

        /* 限时: 热点没开/模块没插时不要把板子永远卡在这里 */
        if ((GetTick() - t0) >= WIFI_BRINGUP_TIMEOUT_MS) {
            break;
        }
        Delay_ms(300);
    }

    esp8266_set_deadline_ms(0);
    printf("[WIFI] bringup failed, fallback to USART1\r\n");
    return 0;
}
