/**
 * @file    foc_cog.c
 * @brief   齿槽补偿: 查表前馈 / 开环自标定 / 静态表装载 / 'C' 'X' 命令后端
 *
 * 结构: cog_comp 查表前馈 -> cog_tick 标定状态机 -> cog_finish 收尾; 上电由
 *       cog_load_static 装入编译进 Flash 的表。
 *
 * ── 为什么要有它 ────────────────────────────────────────────────────────
 * 低速下把前馈全关掉, uq 只在 0.12~0.33V 之间很平, 而转子速度照样在 0~2 码/ms
 * 之间摆 —— 说明速度起伏【不是控制电压造成的】, 是齿槽力矩 + 静摩擦。
 * 位置反馈天生滞后, 靠加增益补不掉; 而齿槽是【转角的函数】, 所以正确做法是按
 * 机械角前馈: 在"齿槽要拽你"的地方提前把电压抵回去。
 *
 * ★ 相对参考工程 HYWfoc 改了两处:
 *   ① 它补在 iq_target 上(要电流内环); 本工程同步从机是纯电压环, 所以直接补 uq;
 *   ② 它的表里存"电压"(已乘死系数), 这里存【角偏】, 增益运行时可调('T g'),
 *      于是重新标定后不用重算表, 反过来改增益也不用重扫。
 *
 * ── 标定原理(不需要转矩传感器) ──────────────────────────────────────────
 * 开环给一个固定电压矢量, 让虚拟机械角以 0.4rad/s 慢慢往前推 —— 等价于把电机当
 * 步进电机拖着走。齿槽力矩越大的位置, 转子被拉偏得越多:
 *     dtheta = 实测机械角 - 虚拟机械角
 * 按机械角分 512 个 bin 存起来, 运行时 uq += -scale*dtheta(raw)*dir。
 * ★ 符号: uq>0 产生的力矩指向【电角度增大】方向, 折算到编码器坐标系是 dir*uq。
 *   要抵消 dtheta 就得 uq = -scale*dtheta*dir。dir=±1 都成立, 不用存两张表。
 */

#include <math.h>
#include "foc_internal.h"
#include "foc_service.h"
#include "foc_time.h"
#include "hw_uart.h"
#include "foc_cog_a.h"
#include "foc_cog_b.h"

/* 补偿增益、速度门控与 VEL 开关(在线可改: 'T g <scale> [<gate>] [<vel_on>]')。scale = 0 即关掉 */
float   g_cog_scale  = FOC_COG_SCALE_V_PER_RAD;
float   g_cog_gate   = FOC_COG_GATE_RAD_S;
uint8_t g_cog_vel_on = FOC_COG_VEL_ENABLE;

/* p95 排序只在标定收尾使用; 放静态 RAM, 不把 1KB 临时数组压进 1KB 栈。 */
static int16_t s_cog_sort[FOC_COG_LUT_N];

/* 把角度折到 [0, 2pi)。与 fmodf 的区别只在实现: 这里是减法循环(最多转一圈)。
 * 齿槽查表/标定每拍都调, 所以用它; 而"raw*pp 之后可能离 0 很远"的电角度仍走
 * fmodf(见 foc_encoder.c), 免得循环几百次。 */
static float wrap_2pi(float angle)
{
    while (angle < 0.0f)   angle += FOC_2PI;
    while (angle >= FOC_2PI) angle -= FOC_2PI;
    return angle;
}

/* 机械角(0~2pi) -> bin 下标 */
static uint16_t bin_of(float raw)
{
    uint32_t idx;

    raw = wrap_2pi(raw);

    idx = (uint32_t)(raw * (float)FOC_COG_LUT_N / FOC_2PI);
    if (idx >= FOC_COG_LUT_N) idx = FOC_COG_LUT_N - 1u;
    return (uint16_t)idx;
}

/* 查表 + 线性插值, 返回【角偏】(rad)。表未标定时返回 0 */
static float angle_err(const foc_axis_t *ax, float raw)
{
    float    pos, frac, v0, v1;
    uint16_t i0, i1;

    if (ax->cog.valid == 0u) return 0.0f;

    raw  = wrap_2pi(raw);
    pos  = raw * (float)FOC_COG_LUT_N / FOC_2PI;
    i0   = (uint16_t)pos;
    if (i0 >= FOC_COG_LUT_N) i0 = (uint16_t)(FOC_COG_LUT_N - 1u);
    frac = pos - (float)i0;
    i1   = (uint16_t)(i0 + 1u);
    if (i1 >= FOC_COG_LUT_N) i1 = 0u;

    v0 = (float)ax->cog.lut[i0] * FOC_COG_LUT_LSB_RAD;
    v1 = (float)ax->cog.lut[i1] * FOC_COG_LUT_LSB_RAD;

    return v0 + frac * (v1 - v0);
}

/* 本拍该加多少补偿电压(V)。
 * ★ 慢速门控用【指令/目标速度】(无反馈通路): VEL 看 ax->cmd, SYNC 看 ax->ff_vel;
 *   在 [0.7*gate, gate] 区间线性平滑淡出至 0, 避免高速跨越门限时出现阶跃冲击。 */
float cog_comp(foc_axis_t *ax)
{
    float av, fade, e;

    if (ax->cog.valid == 0u || g_cog_scale == 0.0f || g_cog_gate <= 0.0f) return 0.0f;

    if (ax->mode == FOC_MODE_VEL)
    {
        if (!g_cog_vel_on) return 0.0f;
        av = foc_abs(ax->cmd);
    }
    else
    {
        av = foc_abs(ax->ff_vel);
    }

    if (av >= g_cog_gate) return 0.0f;

    fade = 1.0f;
    if (av > 0.7f * g_cog_gate)
    {
        fade = (g_cog_gate - av) / (0.3f * g_cog_gate);
    }

    e = angle_err(ax, ax->enc.raw);
    return -g_cog_scale * fade * e * (float)ax->dir;
}

/* ============================================================================
 *  上电装静态表(持久化的那一半)
 *
 * 表在 RAM 里, 掉电/复位就没了; 所以标定完由 tools/_cogcal.py 把表写进
 * foc_cog_a.h / foc_cog_b.h, 编译进 flash, 上电在这里装回 RAM。
 * 这样"标定一次 -> 以后每次上电都带补偿", 不用每次等 31 秒。
 *
 * ★ 两个头文件【始终存在】(未标定时 _VALID 0、全 0), 所以 include 不会因为
 *   "文件还没生成"而断编译 —— "文件在不在"不能靠预处理判断。
 * ★ 改了表必须【重新编译烧录】: 它是 const 数据, 不是运行时读的配置文件。
 * ============================================================================ */
void cog_load_static(foc_axis_t *ax)
{
    const int16_t *src = 0;
    uint16_t i;
    int16_t  peak = 0;

#if (FOC_COG_A_VALID == 1)
    if (ax->id == FOC_AXIS_A) src = g_cog_lut_a;
#endif
#if (FOC_COG_B_VALID == 1)
    if (ax->id == FOC_AXIS_B) src = g_cog_lut_b;
#endif

    if (!src) return;

    for (i = 0u; i < (uint16_t)FOC_COG_LUT_N; i++)
    {
        int16_t v = src[i];

        ax->cog.lut[i] = v;
        if (v < 0) v = (int16_t)(-v);
        if (v > peak) peak = v;
    }

    ax->cog.peak  = (float)peak * FOC_COG_LUT_LSB_RAD;
    ax->cog.valid = 1u;

    hw_uart_printf("[A%d] cog: static table loaded (peak %.4f rad, scale %.1f)\r\n",
                   (int)ax->id, (double)ax->cog.peak, (double)g_cog_scale);
}

/* 在虚拟角 pred 上施加开环电压矢量(仍走 out_drive 的斜率/热保护) */
static void cog_drive(foc_axis_t *ax, float pred, uint32_t now_ts)
{
    hw_phase_t ph = hw_adc_phase(ax->id);
    float uq = FOC_COG_CAL_VOLT * (float)ax->dir;   /* 让转子朝 +raw 方向走 */

    ax->uq_cmd = uq;
    (void)out_drive(ax, 0.0f, uq, enc_elec_from_raw(ax, pred), now_ts, ph.ia, ph.ib);
}

/* 收尾: 零均值 -> 去离群 -> 修边界 -> 置 valid */
static void cog_finish(foc_axis_t *ax)
{
    uint16_t i, n = (uint16_t)FOC_COG_LUT_N;
    int32_t  sum = 0, mean;
    int16_t  peak = 0;

    for (i = 0u; i < n; i++) sum += (int32_t)ax->cog.lut[i];
    mean = sum / (int32_t)n;
    for (i = 0u; i < n; i++) ax->cog.lut[i] = (int16_t)((int32_t)ax->cog.lut[i] - mean);

    /* 去离群: 与左右邻居都差得远的, 用邻居均值替掉。
     * 阈值 1200 LSB = 12 mrad, 与 HYWfoc 同量级(实测角偏 10~60 mrad) */
    for (i = 0u; i < n; i++)
    {
        int16_t l = ax->cog.lut[(i == 0u) ? (uint16_t)(n - 1u) : (uint16_t)(i - 1u)];
        int16_t r = ax->cog.lut[(i == (uint16_t)(n - 1u)) ? 0u : (uint16_t)(i + 1u)];
        int32_t dl = (int32_t)ax->cog.lut[i] - (int32_t)l;
        int32_t dr = (int32_t)ax->cog.lut[i] - (int32_t)r;

        if (dl < 0) dl = -dl;
        if (dr < 0) dr = -dr;
        if (dl > 1200 && dr > 1200)
            ax->cog.lut[i] = (int16_t)(((int32_t)l + (int32_t)r) / 2);
    }

    /* 边界: 0 与 n-1 是同一圈上的邻居。跳变过大就取平均, 否则低速过零点会看到
     * 一次台阶 —— 那正好是"每转一次顿"的来源 */
    {
        int32_t d = (int32_t)ax->cog.lut[0] - (int32_t)ax->cog.lut[n - 1u];

        if (d < 0) d = -d;
        if (d > 100)
        {
            int16_t m2 = (int16_t)(((int32_t)ax->cog.lut[0] +
                                    (int32_t)ax->cog.lut[n - 1u]) / 2);
            ax->cog.lut[0]      = m2;
            ax->cog.lut[n - 1u] = m2;
        }
    }

    for (i = 0u; i < n; i++)
    {
        int16_t v = ax->cog.lut[i];

        if (v < 0) v = (int16_t)(-v);
        if (v > peak) peak = v;
    }

    ax->cog.peak  = (float)peak * FOC_COG_LUT_LSB_RAD;
    ax->cog.valid = 1u;
    ax->cog.cal   = 0u;

    hw_uart_printf("[A%d] cog: done  max|dtheta|=%.4f rad  (%u bins)\r\n",
                   (int)ax->id, (double)ax->cog.peak, (unsigned)n);

    /* ★ 建议增益用 p95(|dtheta|) 而不是最大值: 表里偶尔会有一个毛刺, 用 max 会
     *   让建议值被单个坏点压低, 而补偿是按整条曲线给的。
     * ★ 系数 0.15(补偿峰值 0.15V 对应 p95): 五轮增益扫描下来最优点落在建议值的
     *   0.75~1.0 倍之间, 超过 1.0 倍会明显变差(有一轮 g=9.7 直接甩到 err 0.28)。
     *   前馈宜欠不宜过, 所以取 0.75 倍那一档。 */
    {
        uint16_t k, j;
        int16_t  p95;

        for (i = 0u; i < n; i++)
            s_cog_sort[i] = (int16_t)((ax->cog.lut[i] < 0) ? -ax->cog.lut[i] : ax->cog.lut[i]);

        /* 插入排序(512 个, 只在标定结束时跑一次, 不用 qsort 省代码) */
        for (k = 1u; k < n; k++)
        {
            int16_t key = s_cog_sort[k];

            j = k;
            while (j > 0u && s_cog_sort[j - 1u] > key)
            {
                s_cog_sort[j] = s_cog_sort[j - 1u];
                j--;
            }
            s_cog_sort[j] = key;
        }
        p95 = s_cog_sort[(uint16_t)((n * 95u) / 100u)];

        if (p95 > 0)
            hw_uart_printf("[A%d] cog: suggest 'T g %.1f %.1f' (p95=%.4f rad, "
                           "now scale=%.1f)\r\n",
                           (int)ax->id, (double)(0.15f / ((float)p95 * FOC_COG_LUT_LSB_RAD)),
                           (double)g_cog_gate,
                           (double)((float)p95 * FOC_COG_LUT_LSB_RAD),
                           (double)g_cog_scale);
    }

    hw_uart_printf("[A%d] cog: position base re-synced ('G' pos will jump)\r\n",
                   (int)ax->id);
}

void foc_cog_abort(foc_axis_t *ax)
{
    ax->cog.cal = 0u;
    ax->uq_cmd  = 0.0f;
    out_off(ax);
}

/* ============================================================================
 *  标定状态机的一拍。由 foc_axis_run 在 cog.cal != 0 时【接管整轴】
 * ============================================================================ */
void cog_tick(foc_axis_t *ax, uint32_t now_ts)
{
    float    dt, raw = 0.0f, pred_w, d, av;
    uint16_t idx;

    /* ---- 建立: 在起点稳住 ---- */
    if (ax->cog.cal == 1u)
    {
        cog_drive(ax, ax->cog.pred, now_ts);

        if ((uint32_t)(now_ts - ax->cog.start_ts) >=
            (uint32_t)FOC_COG_CAL_SETTLE_MS * 1000u)
        {
            ax->cog.cal      = 2u;
            ax->cog.bin      = 0u;
            ax->cog.last     = 0xFFFFu;
            ax->cog.ts       = now_ts;
            ax->cog.start_ts = now_ts;
            hw_uart_printf("[A%d] cog: scan start (%.1f s/rev, %.1f V)\r\n",
                           (int)ax->id,
                           (double)(FOC_2PI / FOC_COG_CAL_SPEED),
                           (double)FOC_COG_CAL_VOLT);
        }
        return;
    }

    if (ax->cog.cal != 2u) return;

    /* ---- 扫: 编码器读必须自己限到 1kHz ----
     * ★ 不能省: 只开一个轴时主循环跑 25kHz, 若每轮都读 I2C 会把总线和主循环
     *   一起拖死(两次阻塞读 = 1ms)。
     * ★★ dt 只能在【过了闸门之后】算 ★★
     *   第一版把 dt 放在函数入口算, 于是 dt 拿的是主循环周期(25kHz -> 40us),
     *   而 pred 只在闸门里推进一次, 虚拟角实际速度慢了 25 倍: 实测 15s 只收了
     *   28/512 个 bin。那种"慢"看起来像"转子没跟上", 其实转子和虚拟角是一起
     *   慢下来的。 */
    if ((uint32_t)(now_ts - ax->enc.last_ts) < FOC_ENC_PERIOD_US)
    {
        cog_drive(ax, ax->cog.pred, now_ts);
        return;
    }
    ax->enc.last_ts = now_ts;

    dt = foc_time_dt(now_ts, ax->cog.ts);
    ax->cog.ts = now_ts;
    if (dt <= 0.0f || dt > 0.02f) dt = 0.001f;

    if (enc_read_raw(ax, &raw) != 0u) return;      /* 读失败: 这一拍不算 */
    ax->enc.raw = raw;

    pred_w = wrap_2pi(ax->cog.pred);

    /* 角偏(传感器坐标系), 归一到 ±pi */
    d = raw - pred_w;
    while (d >  FOC_PI) d -= FOC_2PI;
    while (d < -FOC_PI) d += FOC_2PI;

    /* ★ 转子没跟上(打滑/卡住): 整张表都是垃圾, 必须中止而不是"记下来"。
     *   0.5rad 已远大于任何真实的齿槽角偏(实测 0.01~0.06) */
    av = foc_abs(d);
    if (av > 0.5f)
    {
        hw_uart_printf("[A%d] cog ABORT: rotor did not follow (dtheta=%.2f rad), "
                       "lower the calib voltage or sweep speed\r\n",
                       (int)ax->id, (double)d);
        foc_cog_abort(ax);
        return;
    }

    idx = bin_of(raw);

    /* 只接受"这一圈往里走"的 bin: 不许回写已经收过的, 否则抖动会把同一个 bin
     * 反复覆盖, 表就变成噪声。跨零点(511 -> 0)算前进。
     * ★ 第一个 bin 必须【也计数】: 第一版只把它当基准不计数, 于是整圈最多只能
     *   收到 511 个, cog.bin 永远到不了 512 —— 状态机卡在最后一格。 */
    {
        uint8_t accept = 0u;

        if (ax->cog.last == 0xFFFFu)
        {
            accept = 1u;
        }
        else if ((idx > ax->cog.last) ||
                 (idx < (uint16_t)(FOC_COG_LUT_N / 4u) &&
                  ax->cog.last >= (uint16_t)(FOC_COG_LUT_N * 3u / 4u)))
        {
            accept = 1u;
        }

        if (accept != 0u)
        {
            int32_t q = (int32_t)((d >= 0.0f) ? (d / FOC_COG_LUT_LSB_RAD + 0.5f)
                                              : (d / FOC_COG_LUT_LSB_RAD - 0.5f));

            if (q >  32767) q =  32767;
            if (q < -32768) q = -32768;

            if (ax->cog.pass == 0u)
                ax->cog.lut[idx] = (int16_t)q;
            else
                ax->cog.lut[idx] = (int16_t)(((int32_t)ax->cog.lut[idx] *
                                              (int32_t)ax->cog.pass + q) /
                                             (int32_t)(ax->cog.pass + 1u));

            ax->cog.last = idx;
            ax->cog.bin++;

            if ((ax->cog.bin % 64u) == 0u)
                hw_uart_printf("[A%d] cog: %u/%u bins\r\n", (int)ax->id,
                               (unsigned)ax->cog.bin, (unsigned)FOC_COG_LUT_N);
        }
    }

    /* 推进虚拟角(始终朝 +raw) */
    ax->cog.pred += FOC_COG_CAL_SPEED * dt;
    while (ax->cog.pred >= FOC_2PI) ax->cog.pred -= FOC_2PI;

    cog_drive(ax, ax->cog.pred, now_ts);

    if (ax->cog.bin >= (uint16_t)FOC_COG_LUT_N)
    {
        ax->cog.pass++;
        ax->cog.bin  = 0u;
        ax->cog.last = 0xFFFFu;

        if (ax->cog.pass >= (uint8_t)FOC_COG_CAL_TURNS)
        {
            out_off(ax);
            enc_reset_track(&ax->enc);        /* 转过一圈了, 位置基准必须重建 */
            cog_finish(ax);
        }
        else
        {
            hw_uart_printf("[A%d] cog: pass %u done, one more\r\n",
                           (int)ax->id, (unsigned)ax->cog.pass);
        }
    }
}

uint8_t foc_cog_busy(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    return (uint8_t)((ax && ax->cog.cal != 0u) ? 1u : 0u);
}

uint8_t foc_cog_start(uint8_t id)
{
    foc_axis_t *ax   = foc_axis_get(id);
    foc_axis_t *peer = foc_axis_get((uint8_t)(id ^ 1u));
    float    raw = 0.0f;
    uint16_t i;

    if (!ax) return 0u;

    /* 三条前置, 每条都给明确原因 —— 否则现场只看到"命令没反应"。
     * ★ 必须是"已对齐 + 两个轴都停机": 标定是开环拖动, 若有环在跑就会把角偏
     *   当成误差去纠正, 而那个角偏正是要测的东西 —— 测出来一定是 0。 */
    if (ax->zero_valid == 0u)
    {
        hw_uart_printf("[A%d] cog REJECT: not aligned yet (do 'R A 1' then 'S')\r\n",
                       (int)id);
        return 0u;
    }
    if (ax->armed || ax->mode != FOC_MODE_STOP)
    {
        hw_uart_printf("[A%d] cog REJECT: axis is closed-loop (do 'S' first)\r\n", (int)id);
        return 0u;
    }
    if (peer && (peer->armed || peer->mode != FOC_MODE_STOP))
    {
        hw_uart_printf("[A%d] cog REJECT: the other axis is running (do 'S' first)\r\n",
                       (int)id);
        return 0u;
    }
    if (ax->cog.cal != 0u) return 0u;

    /* 起点 = 当前实际机械角, 否则第一拍就是一个巨大的"角偏" */
    if (enc_read_raw(ax, &raw) != 0u)
    {
        hw_uart_printf("[A%d] cog REJECT: encoder not responding\r\n", (int)id);
        return 0u;
    }

    for (i = 0u; i < (uint16_t)FOC_COG_LUT_N; i++) ax->cog.lut[i] = 0;

    ax->cog.valid    = 0u;
    ax->cog.pass     = 0u;
    ax->cog.bin      = 0u;
    ax->cog.last     = 0xFFFFu;
    ax->cog.peak     = 0.0f;
    ax->cog.pred     = raw;
    ax->enc.raw      = raw;
    ax->cog.ts       = foc_time_us();
    ax->cog.start_ts = ax->cog.ts;
    ax->enc.last_ts  = ax->cog.ts;
    ax->cog.cal      = 1u;

    hw_uart_printf("[A%d] cog: start  %.1f V  %.1f rad/s  %u turn(s)  (%.0f s)\r\n",
                   (int)id, (double)FOC_COG_CAL_VOLT,
                   (double)FOC_COG_CAL_SPEED, (unsigned)FOC_COG_CAL_TURNS,
                   (double)(FOC_2PI * (float)FOC_COG_CAL_TURNS / FOC_COG_CAL_SPEED + 0.5f));
    return 1u;
}

void foc_cog_status(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return;
    hw_uart_printf("[A%d] cog: %s  valid=%u  bins=%u/%u  pass=%u/%u  "
                   "scale=%.2f V/rad  gate=%.2f rad/s  vel_on=%u  peak=%.4f rad\r\n",
                   (int)id, (ax->cog.cal != 0u) ? "RUN" : "idle",
                   (unsigned)ax->cog.valid, (unsigned)ax->cog.bin,
                   (unsigned)FOC_COG_LUT_N, (unsigned)ax->cog.pass,
                   (unsigned)FOC_COG_CAL_TURNS,
                   (double)g_cog_scale, (double)g_cog_gate,
                   (unsigned)g_cog_vel_on,
                   (double)ax->cog.peak);
}

void foc_cog_dump_table(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);
    uint16_t i;

    if (!ax) return;
    if (ax->cog.valid == 0u)
    {
        hw_uart_printf("[A%d] cog: table not calibrated, nothing to dump\r\n", (int)id);
        return;
    }

    hw_uart_printf("[A%d] cog table (int16, 1 LSB = %.0f urad, peak %.4f rad):\r\n",
                   (int)id, (double)(FOC_COG_LUT_LSB_RAD * 1.0e6f),
                   (double)ax->cog.peak);
    for (i = 0u; i < (uint16_t)FOC_COG_LUT_N; i++)
    {
        hw_uart_printf("%d%s", (int)ax->cog.lut[i],
                       ((i % 16u) == 15u) ? ",\r\n" : ",");
    }
    hw_uart_puts("\r\n");
}
