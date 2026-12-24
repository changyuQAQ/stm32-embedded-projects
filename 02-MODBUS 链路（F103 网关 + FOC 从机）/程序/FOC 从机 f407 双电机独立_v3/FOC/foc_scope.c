/**
 * @file    foc_scope.c
 * @brief   VOFA+ JustFloat 波形输出
 *
 * ── 为什么用 JustFloat 而不是 FireWater(CSV) ────────────────────────────
 * 115200 8N1 = 11520 字节/秒。4 通道若用 CSV, 一帧 40 字节只能到 ~280Hz; 用
 * JustFloat 是 4*4+4=20 字节, 同样带宽能到 ~570Hz。波形密度差一倍, 而 VOFA+ 对
 * 两者的界面完全一样。
 *
 * ── 带宽与上限(这就是为什么 hz 会被钳位) ────────────────────────────────
 * 单轴 20 字节/帧: 11520/20 = 576 上限 -> 取 400(留 30% 给文本回显)
 * 双轴 36 字节/帧: 11520/36 = 320 上限 -> 取 250(留 22%)
 * ★ 别把 hz 顶到上限还同时开日志: 文本回显会被挤掉, 而发送缓冲满时是【静默丢
 *   字节】的, 看起来像"串口卡了"。
 * ★ 这些数只有把串口发送改成【中断搬字节】之后才成立(见 hw_uart.c)。
 *   判据: 'G' 里那一行 vofa= 的 skip 必须【不涨】。
 *
 * ── 和文本输出共存 ──────────────────────────────────────────────────────
 * 所有输出走同一个环形缓冲, 字节不会乱序, 但一条 'G' 的文本可能插在两帧之间。
 * VOFA+ 靠尾标记 00 00 80 7F 对齐, 文本里不可能出现 0x7F/0x80, 所以最多影响尾
 * 标记前的那一帧。=> 看波形时别一边刷 'G'。
 *
 * ── 默认关闭 ────────────────────────────────────────────────────────────
 * ★ 默认必须关闭: 打开着的话, 所有【按行解析文本】的工具都会把二进制当成乱码行,
 *   回归测试直接崩。要用波形就在发送框发一句 "O AB 200"。
 */

#include "foc_scope.h"
#include "foc_axis.h"
#include "foc_time.h"
#include "hw_adc.h"
#include "hw_uart.h"

#define HZ_MAX_ONE     400u
#define HZ_MAX_AB      250u
#define FILT_MS_MAX    500u

static uint8_t  s_mode      = FOC_SCOPE_OFF;
static uint16_t s_hz        = 200u;
static uint32_t s_period_us = 5000u;      /* 1e6 / 200 */
static uint32_t s_last_us   = 0u;
static uint32_t s_frames    = 0u;
static uint32_t s_skipped   = 0u;

/* 显示用一阶低通(只作用于送到 VOFA 的 ia/ib)。每个轴两路, 4 个状态;
 * 各自记自己的时间戳 —— 双轴模式下 emit_axis 一次调用两次, 用同一个 dt 会让
 * 第二个轴拿到 dt≈0 */
static float    s_f_ia[2]   = { 0.0f, 0.0f };
static float    s_f_ib[2]   = { 0.0f, 0.0f };
static uint32_t s_f_us[2]   = { 0u, 0u };
static uint8_t  s_f_seed[2] = { 0u, 0u };   /* 0 = 下一帧直接吃原值, 不从 0 爬 */
static uint16_t s_f_ms      = 10u;

/* float32 按小端塞进去。
 * ★ 用 union 而不是 memcpy: 栈只有 1KB, 也不想为一个 4 字节转换去 link 可能带
 *   memcpy 的调用 */
static void put_f32(float v)
{
    union { float f; uint32_t u; } cv;

    cv.f = v;
    hw_uart_putc((uint8_t)( cv.u        & 0xFFu));
    hw_uart_putc((uint8_t)((cv.u >>  8) & 0xFFu));
    hw_uart_putc((uint8_t)((cv.u >> 16) & 0xFFu));
    hw_uart_putc((uint8_t)((cv.u >> 24) & 0xFFu));
}

/* 一帧的尾巴。VOFA+ 就是靠这 4 个字节判"上一个 float 到此为止" */
static void put_tail(void)
{
    hw_uart_putc(0x00u);
    hw_uart_putc(0x00u);
    hw_uart_putc(0x80u);
    hw_uart_putc(0x7Fu);
}

/* 一个轴的 4 个通道: ia ib ic w */
static void emit_axis(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);
    hw_phase_t  ph;
    float       ia, ib, ic, w;
    uint8_t     slot = (id == FOC_AXIS_A) ? 0u : 1u;

    if (!ax)
    {
        /* 轴不存在: 补 4 个 0, 保持帧长固定 —— 帧长一变 VOFA+ 就没法对齐 */
        put_f32(0.0f); put_f32(0.0f); put_f32(0.0f); put_f32(0.0f);
        return;
    }

    ph = hw_adc_phase(id);
    ia = ph.ia;
    ib = ph.ib;

    /* ---- 显示用低通(只影响波形, 不进控制) ----
     * ★ 用【真实 dt】而不是"每拍固定 1/hz": 发帧被主循环节流, 实际间隔会抖, 拿
     *   名义值算 alpha 会让时间常数随工况漂。
     * ★ 第一帧直接吃原值: 否则会从 0 爬上来, 看起来像"上电冲击" */
    if (s_f_ms > 0u)
    {
        uint32_t now = foc_time_us();
        float    dt, tau, a;

        if (!s_f_seed[slot])
        {
            s_f_ia[slot] = ia;
            s_f_ib[slot] = ib;
            s_f_us[slot] = now;
            s_f_seed[slot] = 1u;
        }
        else
        {
            dt  = foc_time_dt(now, s_f_us[slot]);
            tau = (float)s_f_ms * 0.001f;
            if (dt > 0.0f && dt < 0.5f)
            {
                a = dt / (tau + dt);
                if (a > 1.0f) a = 1.0f;
                s_f_ia[slot] += (ia - s_f_ia[slot]) * a;
                s_f_ib[slot] += (ib - s_f_ib[slot]) * a;
                s_f_us[slot] = now;
            }
            else
            {
                /* 间隔异常(阻塞/掉线恢复): 这一拍 dt 不可信, 直接重播种 */
                s_f_ia[slot] = ia;
                s_f_ib[slot] = ib;
                s_f_us[slot] = now;
            }
        }
        ia = s_f_ia[slot];
        ib = s_f_ib[slot];
    }

    ic = -(ia + ib);                 /* 基尔霍夫: 三相和恒为 0 */

    /* ★ 走 foc_axis_velocity() 而不是自己写 dir*vel: 两处口径必须由同一段代码保证 */
    w = foc_axis_velocity(id);

    put_f32(ia);
    put_f32(ib);
    put_f32(ic);
    put_f32(w);
}

uint16_t foc_scope_set(uint8_t mode, uint16_t hz)
{
    uint16_t cap;

    if (mode > FOC_SCOPE_AB) mode = FOC_SCOPE_OFF;
    s_mode = mode;

    if (mode == FOC_SCOPE_OFF) return 0u;

    cap = (mode == FOC_SCOPE_AB) ? HZ_MAX_AB : HZ_MAX_ONE;

    if (hz != 0u)
    {
        if (hz > cap) hz = cap;
        s_hz = hz;
    }
    if (s_hz > cap) s_hz = cap;      /* 从单轴切到双轴时按新上限收一次 */
    if (s_hz < 1u)  s_hz = 1u;

    s_period_us = 1000000u / (uint32_t)s_hz;

    /* 让第一帧立刻出来, 否则改完命令要等一整个周期才看到变化 */
    s_last_us = foc_time_us() - s_period_us;

    /* 模式/频率变了 -> 让显示滤波器重新播种, 否则切换那一刻会看到一段从旧工况
     * 爬过来的过渡(假的) */
    s_f_seed[0] = 0u;
    s_f_seed[1] = 0u;

    return s_hz;
}

uint16_t foc_scope_set_filter(uint16_t ms)
{
    if (ms == FOC_SCOPE_FILT_QUERY) return s_f_ms;   /* 只读, 不动状态 */

    if (ms > FILT_MS_MAX) ms = FILT_MS_MAX;
    s_f_ms = ms;
    s_f_seed[0] = 0u;                /* 改了时间常数就从当前值重新起步 */
    s_f_seed[1] = 0u;
    return s_f_ms;
}

void foc_scope_service(void)
{
    uint32_t now;
    uint16_t need;

    if (s_mode == FOC_SCOPE_OFF) return;

    now = foc_time_us();
    if ((uint32_t)(now - s_last_us) < s_period_us) return;
    s_last_us = now;

    /* 一帧要占多少字节: (通道数 * 4) + 4 尾 */
    need = (uint16_t)((s_mode == FOC_SCOPE_AB
                       ? FOC_SCOPE_CH * 2u : FOC_SCOPE_CH) * 4u + 4u);

    /* ★ 缓冲放不下一整帧就【整帧不发】, 不能发半帧。
     *   半帧的后果不是"少一个点", 而是尾标记之后的数据被当成下一帧的开头, 波形
     *   会整体错位 —— 看起来像"通道串了", 极难查。宁可少一帧 */
    if (hw_uart_tx_free() < (uint16_t)(need + 8u))
    {
        s_skipped++;
        return;
    }

    if (s_mode == FOC_SCOPE_A)      { emit_axis(FOC_AXIS_A); }
    else if (s_mode == FOC_SCOPE_B) { emit_axis(FOC_AXIS_B); }
    else                            { emit_axis(FOC_AXIS_A); emit_axis(FOC_AXIS_B); }

    put_tail();
    s_frames++;
}

void foc_scope_stats(uint8_t *mode, uint16_t *hz,
                     uint32_t *frames, uint32_t *skipped)
{
    if (mode)    *mode    = s_mode;
    if (hz)      *hz      = (s_mode == FOC_SCOPE_OFF) ? 0u : s_hz;
    if (frames)  *frames  = s_frames;
    if (skipped) *skipped = s_skipped;
}

void foc_scope_print(void)
{
    static const char *kModeName[4] = { "OFF", "A", "B", "AB" };

    hw_uart_printf("[VOFA] mode=%s ch/axis=%u hz=%u frames=%lu skip=%lu\r\n",
                   kModeName[s_mode & 0x03u],
                   (unsigned)FOC_SCOPE_CH,
                   (unsigned)((s_mode == FOC_SCOPE_OFF) ? 0u : s_hz),
                   (unsigned long)s_frames,
                   (unsigned long)s_skipped);
    hw_uart_printf("[VOFA] ia/ib display low-pass tau=%u ms (0 = raw)\r\n",
                   (unsigned)s_f_ms);
    hw_uart_puts("[VOFA] JustFloat on COM12 115200: ia ib ic w"
                 " (then B: ia ib ic w)\r\n");
    hw_uart_puts("[VOFA] usage: O 0 | O A|B|AB [hz] [filt_ms]"
                 "  (max 400 one-axis / 250 two-axis)\r\n");
}
