/**
 * @file    foc_current.c
 * @brief   dq 电流环(最内环) + 运行态零漂重标
 *
 * ── 为什么需要电流环, 以及为什么默认关 ───────────────────────────────────
 *  纯电压环把 Uq 直接当"电压"用, 而转矩其实正比于 Iq —— 两者之间隔着电阻 R 和
 *  反电动势。绕组温度、母线波动、采样噪声都会改变 Iq, 而电压环对 Iq 是【盲】的。
 *  默认关(FOC_CUR_ENABLE=0)的理由: Ki=25 重扫后只是"不再输给电压环", 尚未证明
 *  "值得赢"; 而且它只覆盖 VEL 模式。'T c 1' 随时可比。
 *
 * ── 三条硬约束 ──────────────────────────────────────────────────────────
 *  (1) 误差符号 = (target - Iq), 【不加 dir】: Iq 是用含 dir 的电角度做 Park 得到
 *      的, 再加一次就是正反馈。
 *  (2) d 轴必须闭环: 只做 q 轴时, 电角度零点偏几度就有一份恒定 Id 一直流在
 *      绕组里 —— 不出转矩、只发热, 而 q 轴环对它是瞎的。
 *  (3) Id 与 Iq 各自一个低通实例: 共用一个会互相污染, 且不报错, 只表现为
 *      "Id 读数跟着转矩抖"。
 */

#include "foc_internal.h"
#include "foc_time.h"
#include "hw_uart.h"

#define CURR_TRIM_TICKS  512u      /* 0.5 s @1kHz */

/* ============================================================================
 *  一次 Park 变换同时给出 Id 与 Iq
 * ★ 三角函数只算一次: 两个 sinf/cosf 是这条路径上最贵的运算, 而电流环 @1kHz
 *   双轴每拍都要用。分成两个函数各算一遍会把代价翻倍。
 * ============================================================================ */
static void calc_idq(float ia, float ib, float angle_el,
                     float *id_out, float *iq_out)
{
    float i_alpha = ia;
    float i_beta  = (ia + 2.0f * ib) * FOC_1_SQRT3;
    float c = cosf(angle_el);
    float s = sinf(angle_el);

    *id_out = i_alpha * c + i_beta * s;
    *iq_out = i_beta  * c - i_alpha * s;
}

void cur_apply_gains(foc_axis_t *ax)
{
    foc_pid_set_gains(&ax->cur.pid_q, g_kp_cur,    g_ki_cur,    FOC_CUR_KD);
    foc_pid_set_gains(&ax->cur.pid_d, g_kp_cur_id, g_ki_cur_id, 0.0f);

    /* 抗饱和: 积分单独限幅 + 输出饱和时冻结积分, 两条必须同时在 */
    foc_pid_set_i_limit(&ax->cur.pid_q, FOC_CUR_I_FRAC * g_voltage_limit);
    foc_pid_set_i_limit(&ax->cur.pid_d, FOC_CUR_I_FRAC * g_voltage_limit);
    foc_pid_set_anti_windup(&ax->cur.pid_q, FOC_CUR_ANTI_WINDUP);
    foc_pid_set_anti_windup(&ax->cur.pid_d, FOC_CUR_ANTI_WINDUP);

    /* 只改 tf 不动 y: 调过 'T cl' 之后在线生效, 且切换瞬间不产生跳变。
     * ★ d 轴那组也必须同步, 否则 'T ck' 在运行中改完 d 轴还是旧值 */
    if (ax->cur.lpf_q.tf != g_cur_lpf_tf) ax->cur.lpf_q.tf = g_cur_lpf_tf;
    if (ax->cur.lpf_d.tf != g_cur_lpf_tf) ax->cur.lpf_d.tf = g_cur_lpf_tf;
}

/* 电流环的唯一装配点
 *   fresh = 1: 上电首次(时间戳落成"现在", 否则首拍 Ki*Ts 顶满积分)
 *   fresh = 0: 运行中复位(清积分, 保留增益与低通配置)
 * ★ 装配点原来有三处, 各自手写一遍; 加了 Id 轴之后每处要多写四行 —— 漏一处
 *   不会报错, 只会表现为"某个模式切过来以后电流环行为不一样" */
void cur_config(foc_axis_t *ax, uint8_t fresh)
{
    if (fresh)
    {
        foc_pid_init(&ax->cur.pid_q);
        foc_pid_init(&ax->cur.pid_d);
        foc_lpf_init(&ax->cur.lpf_q, g_cur_lpf_tf, 0.0f);
        foc_lpf_init(&ax->cur.lpf_d, g_cur_lpf_tf, 0.0f);
    }
    else
    {
        foc_pid_reset(&ax->cur.pid_q);
        foc_pid_reset(&ax->cur.pid_d);
        foc_lpf_reset(&ax->cur.lpf_q, 0.0f);      /* 保留 tf */
        foc_lpf_reset(&ax->cur.lpf_d, 0.0f);
    }

    cur_apply_gains(ax);

    ax->cur.id_tgt = g_cur_id_ref;
    ax->cur.id_err = 0.0f;
    ax->ud_cmd     = 0.0f;
    ax->ud_out     = 0.0f;
}

/* 本拍相电流 -> Id/Iq。必须在 1kHz 新样本拍上调用。
 * ★ "谁用电流, 谁传进来算": 不在这里重新读 ADC —— ADC 由定时器 16kHz 触发,
 *   隔几十微秒再读一次拿到的可能已经是下一组转换结果。
 * ★ 调用频率必须是 1kHz: 这里含低通 step, 主循环几十 kHz, 每圈调一次等于把
 *   时间常数缩小几十倍 */
void cur_track_idq(foc_axis_t *ax, float ia, float ib)
{
    calc_idq(ia, ib, ax->ang, &ax->cur.id_raw, &ax->cur.iq_raw);
    ax->cur.id = foc_lpf_step(&ax->cur.lpf_d, ax->cur.id_raw);
    ax->cur.iq = foc_lpf_step(&ax->cur.lpf_q, ax->cur.iq_raw);
}

/* 电流环一拍: Iq 目标 -> (Ud,Uq)。唯一调用方是速度环的电流环分支 */
void cur_loop(foc_axis_t *ax, float iq_tgt, uint32_t now_ts, float ia, float ib)
{
    float ud, uq;

    ax->cur.iq_tgt = iq_tgt;
    ax->cur.id_tgt = g_cur_id_ref;

    /* ★ 不加 dir: Iq 用含 dir 的电角度做 Park 得到, 符号已经一致 */
    ax->cur.iq_err = iq_tgt         - ax->cur.iq;
    ax->cur.id_err = ax->cur.id_tgt - ax->cur.id;

    /* 积分限幅每拍重设: 幂等, 换来的是在线改 g_voltage_limit 之后不需要额外的
     * "刷新生效"路径 */
    foc_pid_set_i_limit(&ax->cur.pid_q, FOC_CUR_I_FRAC * g_voltage_limit);
    foc_pid_set_i_limit(&ax->cur.pid_d, FOC_CUR_I_FRAC * g_voltage_limit);

    uq = foc_pid_step(&ax->cur.pid_q, ax->cur.iq_err, g_voltage_limit);
    ud = foc_pid_step(&ax->cur.pid_d, ax->cur.id_err, g_voltage_limit);

    ax->uq_cmd = uq;
    ax->ud_cmd = ud;
    (void)out_drive(ax, ax->ud_cmd, ax->uq_cmd, ax->ang, now_ts, ia, ib);
}

/* ============================================================================
 *  运行态零漂重标
 *
 *  要治的问题: 上电标定(PWM CCR=0, 不开关)与零矢量输出(50%x3, 开关中)的触发点
 *  零点差 ~35mA, 与低速真实转矩电流同量级。
 *  ★ 必须挂在 1kHz 采样路径上: 第一版在主循环里 busy-wait DMA, 抓到的是任意
 *    PWM 相位的样本, 平均出来是"整周期平均", 而控制路径读的是触发点那一拍 ——
 *    所以怎么标都不动。这里复用同一条路径: 1kHz tick -> hw_adc_phase()。
 *  ★ 自动重标: 实测假矢量【每次重新武装】都按原样回来, 靠人记得敲 'T ct' 迟早
 *    漏, 所以武装完成时挂 pending; 引擎等它第一次进入 VEL 空转态就自动采 512 拍。
 *    空转态是唯一"读数均值 = 零漂"的状态; 中途给转速/切模式则作废本轮。
 *    电流环开着永远不采(环会把测到的 iq 压到 0)。
 * ============================================================================ */
void cur_trim_arm(uint8_t id)
{
    if (id >= FOC_AXIS_NUM) return;
    g_axis[id].cur.trim_pend = 1u;
}

static uint8_t trim_idle(const foc_axis_t *ax)
{
    return (uint8_t)(ax->mode == FOC_MODE_VEL && !g_cur_loop_on &&
                     foc_abs(ax->cmd) < 0.001f &&
                     ax->target == 0.0f && ax->uq_cmd == 0.0f);
}

void cur_trim_tick(foc_axis_t *ax)
{
    foc_cur_t  *c = &ax->cur;
    hw_phase_t  ph;

    if (!c->trim_on && !c->trim_pend) return;

    if (c->trim_on)
    {
        if (!trim_idle(ax))
        {
            /* 中途离开空转态 -> 本轮作废。★ 宁可白采一次也不能把真实电流学进
             * 偏置; pending 保留, 等下一次空转自动重采 */
            c->trim_on = 0u;
            return;
        }
    }
    else
    {
        if (!trim_idle(ax)) return;      /* pending: 等它空转 */
        c->trim_n  = 0u;
        c->trim_sa = 0.0f;
        c->trim_sb = 0.0f;
        c->trim_on = 1u;
    }

    /* 读的就是控制路径用的那一份: U = V - offset, 不含增益。
     * 均值即"当前偏置还差多少", 直接加回去 */
    ph = hw_adc_phase(ax->id);
    c->trim_sa += ph.ua;
    c->trim_sb += ph.ub;

    if (++c->trim_n >= CURR_TRIM_TICKS)
    {
        float da = c->trim_sa / (float)CURR_TRIM_TICKS;
        float db = c->trim_sb / (float)CURR_TRIM_TICKS;

        hw_adc_add_offset(ax->id, da, db);
        c->trim_on   = 0u;
        c->trim_pend = 0u;
        /* V -> mA: gain = 1/(0.01R * 50) = 2 A/V, 所以 mA = V*2000;
         * 反过来 1 个 ADC LSB(0.806mV) ≈ 1.6mA */
        hw_uart_printf("[A%d] ctrim auto: offset ia %+.1f mA  ib %+.1f mA"
                       " (1 LSB = 1.6 mA)\r\n", (int)ax->id,
                       (double)(da * 2000.0f), (double)(db * 2000.0f));
    }
}
