/**
 ******************************************************************************
 * @file    ota_magic.h
 * @brief   升级触发串("oottaa")的流式匹配器 —— 头文件实现, BL 与 APP 共用
 *
 *  ---------------------------------------------------------------------------
 *  为什么不用 strstr
 *  ---------------------------------------------------------------------------
 *    1) 串口/网络都是【分包】到达的: "oot" + "taa" 分两帧时, strstr 永远匹配
 *       不到, 表现为"偶尔收不到指令";
 *    2) 需要不占缓冲: 这里只有一个 1 字节状态, 逐字节喂, 命中即返回 1。
 *
 *  用法:
 *      static ota_magic_t s_magic;
 *      ota_magic_reset(&s_magic);           // 开始一场新会话时清一次
 *      while (uart_read_byte(&c)) {         // 非阻塞取字节
 *          if (ota_magic_feed(&s_magic, c)) { ... 命中 ... }
 *      }
 *
 *  匹配规则: 大小写不敏感(串口助手容易打错大小写), 允许前后夹杂其它字节。
 ******************************************************************************
 */

#ifndef _OTA_MAGIC_H
#define _OTA_MAGIC_H

#include "ota_proto.h"

#define OTA_MAGIC_LEN   ((uint8_t)(sizeof(OTA_MAGIC) - 1u))   /* 不含结尾 '\0' */

typedef struct {
    uint8_t idx;    /* 已连续匹配的字符数 */
} ota_magic_t;

/* 小写化, 避免引入 ctype.h 的 locale 依赖 */
static __inline uint8_t ota_magic_lower(uint8_t c)
{
    return (uint8_t)((c >= 'A' && c <= 'Z') ? (c + ('a' - 'A')) : c);
}

static __inline void ota_magic_reset(ota_magic_t *m)
{
    m->idx = 0;
}

/**
 * @brief  喂入一个字节
 * @return 1=完整匹配到 OTA_MAGIC(状态自动复位), 0=未命中
 */
static __inline uint8_t ota_magic_feed(ota_magic_t *m, uint8_t c)
{
    uint8_t mc = ota_magic_lower(c);
    uint8_t pc = ota_magic_lower((uint8_t)OTA_MAGIC[m->idx]);

    if (mc == pc) {
        m->idx++;
        if (m->idx >= OTA_MAGIC_LEN) {
            m->idx = 0;
            return 1;
        }
    } else {
        /* 失配: 若当前字节正好是首字母, 就从 1 接着算(处理 "ooottaa" 这类输入) */
        m->idx = (mc == ota_magic_lower((uint8_t)OTA_MAGIC[0])) ? 1u : 0u;
    }

    return 0;
}


/* ========================================================================
 *  7.1 通用短串流式匹配器(给身份识别 "bl?" 这类非升级触发串用)
 *      与 ota_magic_feed 同样逐字节、大小写不敏感、跨帧可用;
 *      区别只是模式串由调用方传入(ota_magic_feed 固定匹配 OTA_MAGIC)。
 * ======================================================================== */
typedef struct {
    uint8_t idx;
} ota_match_t;

static __inline void ota_match_reset(ota_match_t *m)
{
    m->idx = 0;
}

/**
 * @brief  喂入一个字节
 * @param  m  : 匹配状态
 * @param  pat: 目标串(以 '\0' 结尾), 如 OTA_IDENT_TEXT
 * @return 1=完整匹配(状态自动复位), 0=未命中
 */
static __inline uint8_t ota_match_feed(ota_match_t *m, const char *pat, uint8_t c)
{
    uint8_t mc = ota_magic_lower(c);
    uint8_t pc = ota_magic_lower((uint8_t)pat[m->idx]);

    if (mc == pc) {
        m->idx++;
        if (pat[m->idx] == '\0') {
            m->idx = 0;
            return 1;
        }
    } else {
        m->idx = (mc == ota_magic_lower((uint8_t)pat[0])) ? 1u : 0u;
    }

    return 0;
}

#endif /* _OTA_MAGIC_H */
