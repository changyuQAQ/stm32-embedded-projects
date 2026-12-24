/**
 * @file    foc_output.c
 * @brief   输出级: 逆 Park + SVPWM/SPWM / 逐相限幅 / 热保护 / 斜率
 *
 * ★ 本文件是【唯一真正输出】的地方。所有环(速度/位置/同步/电流/对齐/齿槽)都
 *   通过 out_drive() 施加电压, 因此"任何环都不可能绕过保护直接写 PWM"。
 */

#include <math.h>
#include "foc_internal.h"
#include "foc_time.h"
#include "hw_pwm.h"

/* ============================================================================
 *  三相占空比
 *
 *  ★ 限幅必须逐相做, 而且上限是 Vbus 而不是 voltage_limit:
 *    三相都含 Vbus/2 的偏置, 若把每相限到 voltage_limit(2V), 正半周被削平、
 *    负半周原样保留 -> 绕组上出现净直流分量 -> 不产生转矩, 只在电阻上发热。
 * ============================================================================ */
static void set_pwm(foc_axis_t *ax, float ua, float ub, float uc)
{
    const float hi = (g_bus_voltage > 0.0f) ? g_bus_voltage : FOC_BUS_VOLTAGE;

    /* 相电压先夹到 [0, Vbus] 再折算占空比: 夹在电压域, 一次就够 */
    ax->dc_a = foc_clamp(ua, 0.0f, hi) / hi;
    ax->dc_b = foc_clamp(ub, 0.0f, hi) / hi;
    ax->dc_c = foc_clamp(uc, 0.0f, hi) / hi;

    hw_pwm_set_duty(ax->id, ax->dc_a, ax->dc_b, ax->dc_c);
}

/* 逆 Park: Ualpha = Ud*cos - Uq*sin, Ubeta = Ud*sin + Uq*cos
 * ★ 三相的相位关系只有这一份, SPWM 与 SVPWM 共用 */
static void inv_park(float ud, float uq, float ang,
                     float *ua, float *ub, float *uc)
{
    float c = cosf(ang);
    float s = sinf(ang);
    float alpha = ud * c - uq * s;
    float beta  = ud * s + uq * c;

    *ua =  alpha;
    *ub = (FOC_SQRT3 * beta - alpha) * 0.5f;
    *uc = -(alpha + FOC_SQRT3 * beta) * 0.5f;
}

/* SPWM: 三相正弦 + Vbus/2 偏置。厂家例程原版, 保留作 A/B 对照('T m 1') */
static void mod_spwm(foc_axis_t *ax, float ud, float uq, float ang)
{
    float ua, ub, uc, mid = g_bus_voltage * 0.5f;

    inv_park(ud, uq, ang, &ua, &ub, &uc);
    set_pwm(ax, ua + mid, ub + mid, uc + mid);
}

/* SVPWM(中点注入 min-max): 给三相叠加零序 u0 = -(max+min)/2, 让包络关于
 * Vbus/2 对称, 可用 Uq 上限从 Vbus/2 提到 Vbus/sqrt(3) (+15.5%)。
 * ★ 不用教科书的扇区查表: 两者数学等价, 而 min-max 十分之一的代码、少一半
 *   边界条件(已实测核对同一角度输出一致) */
static void mod_svpwm(foc_axis_t *ax, float ud, float uq, float ang)
{
    float ua, ub, uc, umax, umin, u0, mid;

    inv_park(ud, uq, ang, &ua, &ub, &uc);

    umax = ua; if (ub > umax) umax = ub; if (uc > umax) umax = uc;
    umin = ua; if (ub < umin) umin = ub; if (uc < umin) umin = uc;
    u0   = -(umax + umin) * 0.5f;

    mid = g_bus_voltage * 0.5f;
    set_pwm(ax, ua + u0 + mid, ub + u0 + mid, uc + u0 + mid);
}

void out_modulate(foc_axis_t *ax, float ud, float uq, float ang_elec)
{
    if (g_modulation == 1u) mod_spwm(ax, ud, uq, ang_elec);
    else                    mod_svpwm(ax, ud, uq, ang_elec);
}

/* ============================================================================
 *  热保护 —— 判据是相电流平方的均值(= I_rms^2, 铜损 P = I^2*R),
 *  全程平方域比较, 不在控制环里开方。★ 状态按轴分开: 一个电机堵转不该把
 *  另一个降额。
 * ============================================================================ */
#define THERMAL_DERATE_A2   (FOC_THERMAL_DERATE_A * FOC_THERMAL_DERATE_A)
#define THERMAL_HARD_A2     (FOC_THERMAL_HARD_A   * FOC_THERMAL_HARD_A)

/* 返回【降额系数】而不是"乘好的电压": dq 环有两个分量, 必须同一个 k 作用在
 * Ud/Uq 上; 而 i2 的滤波每拍只能更新一次(第二次 Ts 会是 0)。
 * ★ 三相矢量等效相电流平方(无堵转电角度盲区):
 *   对称三相满足 ia + ib + ic = 0 => ic = -(ia + ib),
 *   (ia^2 + ib^2 + ic^2) / 3 = (2/3) * (ia^2 + ia*ib + ib^2)。
 *   纯正弦稳态下该量恒等于 I_peak^2 / 2 = I_rms^2，与原单相 ia^2 的稳态均值与
 *   阈值(FOC_THERMAL_DERATE_A / FOC_THERMAL_HARD_A)完全同量纲，但在任意电角度
 *   堵转(即便 A 相恰好过零、B/C 相满电流)下都不会出现保护盲区。 */
static float thermal_scale(foc_axis_t *ax, float ts, float ia, float ib)
{
    float a = foc_clamp(ts / (FOC_THERMAL_TAU + ts), 0.0f, 1.0f);
    float i2_inst = (2.0f / 3.0f) * (ia * ia + ia * ib + ib * ib);

    ax->i2 += a * (i2_inst - ax->i2);
    if (ax->i2 < 0.0f) ax->i2 = 0.0f;

    if (ax->i2 >= THERMAL_HARD_A2)
    {
        ax->trips++;
        return 0.0f;
    }
    if (ax->i2 > THERMAL_DERATE_A2)
    {
        return foc_clamp((THERMAL_HARD_A2 - ax->i2) /
                         (THERMAL_HARD_A2 - THERMAL_DERATE_A2), 0.0f, 1.0f);
    }
    return 1.0f;
}

/* ============================================================================
 *  共用输出级: 热保护 -> 斜率限幅 -> 施加矢量
 * ============================================================================ */
float out_drive(foc_axis_t *ax, float ud, float uq, float ang_elec,
                uint32_t now_ts, float ia, float ib)
{
    /* ★ Ts 必须用输出级自己的时间戳: 输出级每轮主循环都跑, 而编码器是 1kHz。
     * 用错会把 Ts 放大几十倍, 斜率与热保护的滤波系数全部失真 */
    float ts = foc_time_dt(now_ts, ax->ts_out);
    float step, k;

    if (ts < 0.0f || ts > 0.05f) ts = 0.001f;
    ax->ts_out = now_ts;

    k = thermal_scale(ax, ts, ia, ib);
    ud *= k;
    uq *= k;

    /* 斜率限制: 避免突加/突卸电压在绕组电感上打尖峰。断电也走这条, 所以是
     * "平稳降到 0"而不是硬切。Ud 用同一个斜率 —— 两个分量在同一个矢量上,
     * 不同步会在电压空间里画出斜的轨迹 */
    step = g_uq_slew * ts;
    foc_slew(&ax->uq_out, uq, step);
    foc_slew(&ax->ud_out, ud, step);

    out_modulate(ax, ax->ud_out, ax->uq_out, ang_elec);
    return ax->uq_out;
}

/* 断电并清输出: Uq=Ud=0 -> 三相都落在 Vbus/2 -> 相间电压 0 -> 绕组无电流。
 * ★ Ud 也要清: 只清 q 会留下一份纯发热的静磁矢量 */
void out_off(foc_axis_t *ax)
{
    ax->uq_cmd = 0.0f;
    ax->uq_out = 0.0f;
    ax->ud_cmd = 0.0f;
    ax->ud_out = 0.0f;
    out_modulate(ax, 0.0f, 0.0f, FOC_3PI_2);
}
