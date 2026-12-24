/**
 * @file    foc_console_tune.c
 * @brief   串口 'T' 在线调参子模块 (26 个子键 + 全量参数转储)
 *
 * ── 分组结构 ────────────────────────────────────────────────────────────
 *   1. 速度环与编码器估计 : k / l / e / w / sf / a
 *   2. 位置环 / 同步 / 前馈 : p / j / s / sd / g / r / bf / h / y
 *   3. dq 电流环          : c / ck / ci / cq / cl / ct / i
 *   4. 硬件调制与诊断      : m / d / f / v
 *
 * ★ 集中成一个 'T' 而不各占一个字母: 与用户层 R/S/P/Y/G 分开(用户只记 5 个动作);
 *   字母是稀缺资源, 已被 R/S/P/Y/G/K/V/M/F/H/D/T/O/C/X/Q 占掉, 散着加迟早会撞。
 * ★ 必须在线可调: 参数之间耦合(改滤波要重看速度环, 换调制要重看电压上限),
 *   现场要能"改一个、立刻看波形、再改下一个", 每次重编译烧录 40 秒。
 */

#include <string.h>
#include "foc_console_internal.h"
#include "foc_axis.h"
#include "foc_service.h"
#include "foc_time.h"
#include "hw_uart.h"
#include "hw_pwm.h"
#include "hw_adc.h"

/* ============================================================================
 *  全量参数转储 & 生效应用
 * ============================================================================ */

/* 参数转储 —— 'T' 不带参数时的输出。
 * ★ 格式是【给现场的人看的】: 每行都要能独立回答"现在是多少、它管什么" */
static void tune_dump(void)
{
    hw_uart_printf("T vel kp=%.3f ki=%.3f kd=%.3f  lpf=%.3f\r\n",
                   (double)g_kp_vel, (double)g_ki_vel, (double)g_kd_vel,
                   (double)g_vel_lpf_tf);
    /* ★ 估计器/窗宽/器件滤波 三件是"低速性能"的一组旋钮, 与 lpf 同一行看最直观:
     *   lpf 之上是【传感器与估计】引入的滞后, lpf 是环里再压一道的那一层 */
    hw_uart_printf("T enc est=%u (0=2pt,1=LSQ,2=PLL)  win=%u ms  pll=%.1f Hz  "
                   "SF A=%d B=%d (0=16x .. 3=2x)  used A=%u B=%u\r\n",
                   (unsigned)g_vel_est, (unsigned)g_vel_win_ms,
                   (double)g_vel_pll_bw_hz,
                   (int)g_axis[FOC_AXIS_A].enc.sf, (int)g_axis[FOC_AXIS_B].enc.sf,
                   (unsigned)g_axis[FOC_AXIS_A].enc.dbg_n,
                   (unsigned)g_axis[FOC_AXIS_B].enc.dbg_n);
    hw_uart_printf("T pos kp=%.3f kd_damp=%.3f\r\n",
                   (double)g_kp_pos, (double)g_kd_pos_damp);
    /* ★ 标明 "VEL only": g_cur_loop_on 的唯一读取点在 ctl_run_velocity(),
     *   POS/SYNC 直接输出 uq, 没有电流环通路 */
    hw_uart_printf("T cur en=%u kp=%.3f ki=%.3f  iq_max=%.3f A  (VEL only)\r\n",
                   (unsigned)g_cur_loop_on,
                   (double)g_kp_cur, (double)g_ki_cur, (double)g_iq_max);
    /* ★ d 轴 + 抗饱和 + 反馈低通, 这三个是"是不是完整电流环"的判据 */
    hw_uart_printf("T cur_d kp=%.3f ki=%.3f  id_ref=%+.3f A  aw=%u  "
                   "clpf=%.1f ms  i_frac=%.2f\r\n",
                   (double)g_kp_cur_id, (double)g_ki_cur_id,
                   (double)g_cur_id_ref,
                   (unsigned)FOC_CUR_ANTI_WINDUP,
                   (double)(g_cur_lpf_tf * 1000.0f),
                   (double)FOC_CUR_I_FRAC);
    hw_uart_printf("T vel_iq kp=%.3f ki=%.3f  (speed loop used only when"
                   " 'T c 1')\r\n", (double)g_kp_vel_iq, (double)g_ki_vel_iq);
    hw_uart_printf("T sync ff=%.4f V/(rad/s)  i_pos=%.3f  i_sync=%.3f\r\n",
                   (double)g_pos_ff_gain, (double)g_pos_i_gain,
                   (double)g_sync_i_gain);
    hw_uart_printf("T sync deadband=%.4f rad (hyst %.2f/%.2f)  soft=%.2f  ff_dz=%.2f rad/s\r\n",
                   (double)FOC_SYNC_DEADBAND_RAD,
                   (double)FOC_SYNC_DB_ENTER_FRAC, (double)FOC_SYNC_DB_EXIT_FRAC,
                   (double)g_sync_soft_db, (double)g_sync_ff_dz);
    hw_uart_printf("T cog scale=%.2f V/rad  gate=%.2f rad/s  vel_on=%u  (scale=0 off)\r\n",
                   (double)g_cog_scale, (double)g_cog_gate, (unsigned)g_cog_vel_on);
    hw_uart_printf("T fric fc=%.2f V  wsign=%.2f  wfade=%.2f  (Coulomb FF,"
                   " low-speed; fc=0 off)\r\n",
                   (double)g_vel_ff_fric, (double)g_vel_ff_wsign,
                   (double)g_vel_ff_wfade);
    /* 反电动势前馈: 每轴一行, 括号里的 @60 电压是判断对错的依据(应 ≈ 实测 uq) */
    {
        uint8_t i;

        for (i = 0u; i < FOC_AXIS_NUM; i++)
        {
            hw_uart_printf("T bemf A%u: k1=%.6f k2=%.6f b=%+.4f  (@60=%.2f V)\r\n",
                           (unsigned)i, (double)g_bemf_ff_k1[i],
                           (double)g_bemf_ff_k2[i], (double)g_bemf_ff_b[i],
                           (double)(g_bemf_ff_k1[i] * 60.0f +
                                    g_bemf_ff_k2[i] * 3600.0f +
                                    g_bemf_ff_b[i]));
        }
    }
    /* ★ 措辞必须与代码一致: 粘性前馈按 ax->mode 只给 SYNC 开(POS 有指令轨迹后它是
     *   纯负担); 写 "BOTH pos/sync" 会让人以为调 T h 能改 POS 手感 */
    hw_uart_printf("T ff_scale=%.3f (x on SYNC feedforwards only;"
                   " 0=no FF; POS ignores it)  uq_slew=%.1f V/s\r\n",
                   (double)g_sync_ff_scale, (double)g_uq_slew);
    hw_uart_printf("T pos_traj=%u (1 = CMD P follows a rate/accel limited ref)"
                   "  vmax=%.2f rad/s  acc=%.2f rad/s^2\r\n",
                   (unsigned)g_pos_traj_on,
                   (double)g_pos_traj_vmax, (double)g_pos_traj_acc);
    hw_uart_printf("T accel=%.2f  mod=%s  Uq_limit=%.2f V  ad_sample=%u cnt\r\n",
                   (double)g_vel_accel,
                   g_modulation ? "SPWM" : "SVPWM",
                   (double)g_voltage_limit,
                   (unsigned)hw_pwm_sample_cnt());
    hw_uart_printf("T fault(fail-read inject ms): A0=%ld A1=%ld\r\n",
                   (long)((int32_t)(g_fault_fail_until_us[FOC_AXIS_A] - foc_time_us()) / 1000),
                   (long)((int32_t)(g_fault_fail_until_us[FOC_AXIS_B] - foc_time_us()) / 1000));
}

/* 把新参数灌进两个轴的已有实例, 免得要等下次武装才生效 */
void con_tune_apply(void)
{
    uint8_t i;

    for (i = 0; i < FOC_AXIS_NUM; i++) foc_axis_apply_gains(&g_axis[i]);
}

/* ---- 各子键的处理函数: 取当前值 -> 解析(没给的保持原值) -> 写回 + 回显 ----
 * ★ 解析失败一律 tune_dump(), 让人立刻看到"现在到底是什么值", 而不是甩一句 usage */

/* ============================================================================
 *  1. 速度环与编码器估计 (k / l / e / w / sf / a)
 * ============================================================================ */

/* k: 速度环增益 */
static void tune_k(const char *p)
{
    float v[3];

    v[0] = g_kp_vel; v[1] = g_ki_vel; v[2] = g_kd_vel;
    if (con_parse_floats(p, v, 3u) == 0u) { tune_dump(); return; }

    g_kp_vel = v[0]; g_ki_vel = v[1]; g_kd_vel = v[2];
    con_tune_apply();
    hw_uart_printf("OK T vel kp=%.3f ki=%.3f kd=%.3f\r\n",
                   (double)g_kp_vel, (double)g_ki_vel, (double)g_kd_vel);
}

/* l: 速度反馈低通 */
static void tune_l(const char *p)
{
    float a;

    if (con_parse_float(p, &a) && a >= 0.0f && a <= 5.0f)
    {
        g_vel_lpf_tf = a;
        con_tune_apply();
        hw_uart_printf("OK T lpf=%.3f s\r\n", (double)a);
        return;
    }
    tune_dump();
}

/* e: 速度估计器(0 = 两端点差分, 1 = 窗内最小二乘, 2 = 临界阻尼跟踪 PLL)
 * ★ 免重烧切换: 同一段代码里三种估计器都编进去, 台架上才能做真正的 A/B */
static void tune_e(const char *p)
{
    float v[2];
    uint8_t n;

    v[0] = (float)g_vel_est;
    v[1] = g_vel_pll_bw_hz;
    n = con_parse_floats(p, v, 2u);
    if (n == 0u || v[0] < 0.0f || v[0] > 2.0f) { tune_dump(); return; }

    g_vel_est = (uint8_t)(v[0] + 0.5f);
    if (n >= 2u)
    {
        if (v[1] < FOC_VEL_PLL_BW_MIN_HZ) v[1] = FOC_VEL_PLL_BW_MIN_HZ;
        if (v[1] > FOC_VEL_PLL_BW_MAX_HZ) v[1] = FOC_VEL_PLL_BW_MAX_HZ;
        g_vel_pll_bw_hz = v[1];
    }
    hw_uart_printf("OK T est=%u (0=2pt, 1=LSQ, 2=PLL)  pll=%.1f Hz\r\n",
                   (unsigned)g_vel_est, (double)g_vel_pll_bw_hz);
}

/* w: 测速窗宽(ms)
 * ★ 上下限写死: 窗宽超过样本环容量就等于"永远凑不满半个窗", 速度环会一直不闭环;
 *   太短(1~2ms)则一端点都落不进窗, 只剩量化噪声 */
static void tune_w(const char *p)
{
    float a;

    if (con_parse_float(p, &a) &&
        a >= (float)FOC_VEL_WIN_MIN_MS && a <= (float)FOC_VEL_WIN_MAX_MS)
    {
        g_vel_win_ms = (uint16_t)(a + 0.5f);
        hw_uart_printf("OK T win=%u ms\r\n", (unsigned)g_vel_win_ms);
        return;
    }
    tune_dump();
}

/* sf: AS5600 慢速滤波档位(0=16x 2.2ms / 1=8x / 2=4x / 3=2x 0.29ms)。不带参数 = 只读
 * ★ 写的是易失配置, 掉电即回出厂值; 命令只在当次上电内有效 */
static void tune_sf(const char *p)
{
    float   a;
    uint8_t i;

    if (!con_parse_float(p, &a))
    {
        for (i = 0u; i < FOC_AXIS_NUM; i++)
        {
            uint8_t sf = enc_sf_read(foc_axis_get(i));

            hw_uart_printf("T sf A%u=%d%s\r\n", (unsigned)i, (int)sf,
                           (sf > 3u) ? "  (read failed)" : "");
        }
        return;
    }

    if (a < 0.0f || a > 3.0f) { tune_dump(); return; }

    for (i = 0u; i < FOC_AXIS_NUM; i++)
    {
        uint8_t r = enc_set_sf(foc_axis_get(i), (uint8_t)(a + 0.5f));

        hw_uart_printf("%s A%u sf=%u%s\r\n", r ? "REJECT" : "OK", (unsigned)i,
                       (unsigned)(a + 0.5f),
                       r ? "  (write/verify failed, original restored)" : "");
    }
}

/* a: 指令加速度 */
static void tune_a(const char *p)
{
    float a;

    if (con_parse_float(p, &a) && a > 0.0f && a <= 200.0f)
    {
        g_vel_accel = a;
        hw_uart_printf("OK T accel=%.2f rad/s^2\r\n", (double)a);
        return;
    }
    tune_dump();
}

/* ============================================================================
 *  2. 位置环 / 同步 / 前馈与斜率 (p / j / s / sd / g / r / bf / h / y)
 * ============================================================================ */

/* p: 位置环 P + 阻尼
 * ★ 阻尼用 x100 的整数下发(kd_damp=0.06 写成 'T p 5 6'): 串口上 0.06 和 0.6 只差
 *   一个小数点, 对抖动的影响却差一个量级 */
static void tune_p(const char *p)
{
    float v[2];

    v[0] = g_kp_pos;
    v[1] = g_kd_pos_damp * 100.0f;
    if (con_parse_floats(p, v, 2u) == 0u) { tune_dump(); return; }

    g_kp_pos      = v[0];
    g_kd_pos_damp = (v[1] < 0.0f ? 0.0f : v[1] / 100.0f);
    con_tune_apply();
    hw_uart_printf("OK T pos kp=%.3f kd_damp=%.3f\r\n",
                   (double)g_kp_pos, (double)g_kd_pos_damp);
}

/* j: POS 指令轨迹(斜坡目标); 'T j' 查询, 'T j 0' 关掉(做 A/B), 'T j 1 6 12' 开并改
 * vmax/acc。★ 只给一个参数时【不动】vmax/acc: 顺手开关不该改掉已标定的上下限 */
static void tune_j(const char *p)
{
    float v[3];

    v[0] = (float)g_pos_traj_on;
    v[1] = g_pos_traj_vmax;
    v[2] = g_pos_traj_acc;

    if (con_parse_floats(p, v, 3u) == 0u) { tune_dump(); return; }

    g_pos_traj_on = (v[0] > 0.5f) ? 1u : 0u;
    if (v[1] >  0.0f) g_pos_traj_vmax = v[1];
    if (v[2] >  0.0f) g_pos_traj_acc  = v[2];
    if (g_pos_traj_vmax <  0.5f) g_pos_traj_vmax =  0.5f;
    if (g_pos_traj_acc  <  0.5f) g_pos_traj_acc  =  0.5f;

    hw_uart_printf("OK T pos_traj=%u  vmax=%.2f rad/s  acc=%.2f rad/s^2\r\n",
                   (unsigned)g_pos_traj_on,
                   (double)g_pos_traj_vmax, (double)g_pos_traj_acc);
}

/* s: 同步跟随质量(速度前馈 + 受限积分)
 * ★ 第三个参数是【同步环自己的】积分(默认 0, 实测关掉它误差小 12~24%); 只给两个
 * 参数时不动它, 免得"顺手改前馈"把积分悄悄打开 */
static void tune_s(const char *p)
{
    float v[3];

    v[0] = g_pos_ff_gain;
    v[1] = g_pos_i_gain;
    v[2] = g_sync_i_gain;
    if (con_parse_floats(p, v, 3u) == 0u) { tune_dump(); return; }

    if (v[0] < 0.0f) v[0] = 0.0f;
    if (v[1] < 0.0f) v[1] = 0.0f;
    if (v[2] < 0.0f) v[2] = 0.0f;

    g_pos_ff_gain = v[0];
    g_pos_i_gain  = v[1];
    g_sync_i_gain = v[2];
    con_tune_apply();
    hw_uart_printf("OK T sync ff=%.4f V/(rad/s)  i_pos=%.3f  i_sync=%.3f\r\n",
                   (double)g_pos_ff_gain, (double)g_pos_i_gain,
                   (double)g_sync_i_gain);
}

/* sd: 同步死区内的刚度系数 + 同步前馈速度连续死区('T sd <k> [<ff_dz>]') */
static void tune_sd(const char *p)
{
    float v[2];
    uint8_t n;

    v[0] = g_sync_soft_db;
    v[1] = g_sync_ff_dz;
    n = con_parse_floats(p, v, 2u);
    if (n == 0u || v[0] < 0.0f || v[0] > 5.0f || v[1] < 0.0f || v[1] > 5.0f)
    {
        tune_dump();
        return;
    }

    g_sync_soft_db = v[0];
    if (n >= 2u) g_sync_ff_dz = v[1];
    hw_uart_printf("OK T soft_deadband=%.2f (in-band Kp = %.2f)  ff_dz=%.2f rad/s\r\n",
                   (double)g_sync_soft_db,
                   (double)(FOC_SYNC_KP * g_sync_soft_db),
                   (double)g_sync_ff_dz);
}

/* g: 齿槽补偿增益/门控/VEL 开关('T g <scale> [<gate>] [<vel_on>]');
 * scale=0 是【完全关掉】补偿(A/B 看这一条就够, 表还在 RAM 里), 未给的参数保持原值 */
static void tune_g(const char *p)
{
    float v[3];
    uint8_t n;

    v[0] = g_cog_scale;
    v[1] = g_cog_gate;
    v[2] = (float)g_cog_vel_on;
    n = con_parse_floats(p, v, 3u);
    if (n == 0u) { tune_dump(); return; }

    if (v[0] < 0.0f) v[0] = 0.0f;
    if (v[1] < 0.0f) v[1] = 0.0f;

    g_cog_scale  = v[0];
    g_cog_gate   = v[1];
    if (n >= 3u) g_cog_vel_on = (v[2] > 0.5f) ? 1u : 0u;
    hw_uart_printf("OK T cog scale=%.2f V/rad  gate=%.2f rad/s  vel_on=%u%s\r\n",
                   (double)g_cog_scale, (double)g_cog_gate,
                   (unsigned)g_cog_vel_on,
                   (g_cog_scale == 0.0f) ? "  (compensation OFF)" : "");
}

/* r: 库仑摩擦前馈(治低速顿挫)
 * ★ Fc 是标定量, 现场要能改一个数立刻看指标, 'T r 0' 一键 A/B。
 * ★ wsign/wfade 给下限而不许 0: 0 会让前馈整体返回 0(那是"关"), 要关请用 fc=0 */
static void tune_r(const char *p)
{
    float v[3];

    v[0] = g_vel_ff_fric;
    v[1] = g_vel_ff_wsign;
    v[2] = g_vel_ff_wfade;
    if (con_parse_floats(p, v, 3u) == 0u) { tune_dump(); return; }

    if (v[0] < 0.0f)  v[0] = 0.0f;
    if (v[0] > 2.0f)  v[0] = 2.0f;    /* 2V = Uq 上限的一半, 够过头了 */
    if (v[1] < 0.05f) v[1] = 0.05f;
    if (v[2] < 0.5f)  v[2] = 0.5f;

    g_vel_ff_fric  = v[0];
    g_vel_ff_wsign = v[1];
    g_vel_ff_wfade = v[2];
    hw_uart_printf("OK T fric fc=%.2f V wsign=%.2f wfade=%.2f\r\n",
                   (double)g_vel_ff_fric, (double)g_vel_ff_wsign,
                   (double)g_vel_ff_wfade);
}

/* bf: 反电动势前馈(每轴一组)
 * ★ 必须带轴号: 两轴的 Ke 与线阻差约 5%, 共用系数会在一轴留下 0.1V 前馈误差, 白做。
 * ★ 三个系数而非单斜率: 实测 uq 对转速超线性, 二次式在 2~64 全段都压在 0.09V 内 */
static void tune_bf(const char *p)
{
    float   v[3];
    uint8_t ax = con_parse_axis(&p);

    if (ax == 0xFFu) { con_reject("usage: T bf <A|B> <k1> [<k2>] [<b>]"); return; }

    v[0] = g_bemf_ff_k1[ax];
    v[1] = g_bemf_ff_k2[ax];
    v[2] = g_bemf_ff_b [ax];
    if (con_parse_floats(p, v, 3u) == 0u) { tune_dump(); return; }

    /* 系数合法性: 斜率必须非负(负斜率 = 正反馈), 常数项可正可负。
     * 上限压在 0.2 V/(rad/s) 与 0.01: 再大手输错了会把前馈变成"满幅电压" */
    if (v[0] < 0.0f)  v[0] = 0.0f;
    if (v[0] > 0.2f)  v[0] = 0.2f;
    if (v[1] < 0.0f)  v[1] = 0.0f;
    if (v[1] > 0.01f) v[1] = 0.01f;
    if (v[2] >  1.0f) v[2] =  1.0f;
    if (v[2] < -1.0f) v[2] = -1.0f;

    g_bemf_ff_k1[ax] = v[0];
    g_bemf_ff_k2[ax] = v[1];
    g_bemf_ff_b [ax] = v[2];
    hw_uart_printf("OK T bemf A%d: k1=%.6f k2=%.6f b=%+.4f (uq_ff@60=%.3f V)\r\n",
                   (int)ax, (double)v[0], (double)v[1], (double)v[2],
                   (double)(v[0] * 60.0f + v[1] * 3600.0f + v[2]));
}

/* h: SYNC 前馈【总】缩放
 * ★ 只管 SYNC(POS 的粘性前馈已按 mode 关掉, 要改 POS 用 'T j'); 两项前馈分两次
 * 标定必然失配, 失配 ÷Kp 就是跟随误差主体。k=0 合法 = "完全没有前馈", 是下界基准 */
static void tune_h(const char *p)
{
    float a;

    if (con_parse_float(p, &a) && a >= 0.0f && a <= 3.0f)
    {
        g_sync_ff_scale = a;
        hw_uart_printf("OK T ff_scale=%.3f (SYNC only; 0=no FF)\r\n",
                       (double)g_sync_ff_scale);
        return;
    }
    tune_dump();
}

/* y: 输出斜率上限 V/s
 * ★ 上限 500(4V 满幅 8ms): 再大就等于取消斜率, 绕组尖峰会回来 */
static void tune_y(const char *p)
{
    float a;

    if (con_parse_float(p, &a) && a >= 1.0f && a <= 500.0f)
    {
        g_uq_slew = a;
        hw_uart_printf("OK T uq_slew=%.1f V/s (4V full swing in %.0f ms)\r\n",
                       (double)g_uq_slew,
                       (double)(4.0f / g_uq_slew * 1000.0f));
        return;
    }
    tune_dump();
}

/* ============================================================================
 *  3. dq 电流环 (c / ck / ci / cq / cl / ct / i)
 * ============================================================================ */

/* c: 电流环开关 */
static void tune_c(const char *p)
{
    float a;

    if (con_parse_float(p, &a))
    {
        uint8_t i, in_run = 0u;

        g_cur_loop_on = (a > 0.5f) ? 1u : 0u;
        con_tune_apply();
        hw_uart_printf("OK T cur en=%u (1=Iq loop, 0=voltage loop)\r\n",
                       (unsigned)g_cur_loop_on);
        /* ★ 必须说清它【只作用于 VEL】: 唯一读取点在 ctl_run_velocity(); POS/SYNC
         *   直接输出 uq。不说的话, 在 POS 下打 'T c 1' 会得到 "OK" 却什么都不变 */
        if (!g_cur_loop_on) return;

        for (i = 0u; i < FOC_AXIS_NUM; i++)
        {
            if (foc_axis_mode_get(i) == FOC_MODE_VEL) in_run = 1u;
        }
        if (!in_run)
        {
            hw_uart_puts("  NOTE: only VEL(R) mode uses the Iq loop."
                         " POS/SYNC output Uq directly -> no effect"
                         " there.\r\n");
        }
        return;
    }
    tune_dump();
}

/* ck: 电流环增益。后两个是 d 轴 —— 只给前两个时 d 轴保持原值, 与 'T s'/'T g'
 * 同一个约定: 顺手调一个环不应该悄悄改掉另一个环的标定值 */
static void tune_ck(const char *p)
{
    float v[4];

    v[0] = g_kp_cur;    v[1] = g_ki_cur;
    v[2] = g_kp_cur_id; v[3] = g_ki_cur_id;
    if (con_parse_floats(p, v, 4u) == 0u) { tune_dump(); return; }

    g_kp_cur = v[0]; g_ki_cur = v[1];
    g_kp_cur_id = v[2]; g_ki_cur_id = v[3];
    con_tune_apply();
    hw_uart_printf("OK T cur kp=%.3f ki=%.3f | d: kp=%.3f ki=%.3f\r\n",
                   (double)g_kp_cur, (double)g_ki_cur,
                   (double)g_kp_cur_id, (double)g_ki_cur_id);
}

/* ci: Id 目标 —— 电流环带宽测试的注入点
 * 空载 iq 只有 0.02A(噪声底); Id 对表贴式 PMSM 不产生平均转矩, 给阶跃可在静止时看
 * 最内环真实上升时间。★ 用完必须 'T ci 0' 复位: 非零 Id 是直流励磁, 只发热不做功 */
static void tune_ci(const char *p)
{
    float a;

    if (con_parse_float(p, &a) && a >= -1.0f && a <= 1.0f)
    {
        g_cur_id_ref = a;
        con_tune_apply();
        hw_uart_printf("OK T id_ref=%+.3f A%s\r\n", (double)g_cur_id_ref,
                       (a != 0.0f) ? "  (DC excitation while nonzero;"
                                     " 'T ci 0' to clear)" : "");
        return;
    }
    tune_dump();
}

/* cq: 电流环模式下【速度环】的增益, 量纲是 A/(rad/s) 而不是 V/(rad/s)
 * ★ 实测电流环模式的速度均值系统性偏低, 正是【纯 P + Ki=0】的静差特征 ——
 *   有这个命令才能把"电流环的问题"和"外面那层没积分"分开判 */
static void tune_cq(const char *p)
{
    float v[2];

    v[0] = g_kp_vel_iq;
    v[1] = g_ki_vel_iq;
    if (con_parse_floats(p, v, 2u) == 0u) { tune_dump(); return; }

    g_kp_vel_iq = v[0];
    g_ki_vel_iq = v[1];
    /* 不必 con_tune_apply: ctl_run_velocity 的电流环分支每拍都会 set_gains */
    hw_uart_printf("OK T vel_iq kp=%.3f ki=%.3f  (A per rad/s)\r\n",
                   (double)g_kp_vel_iq, (double)g_ki_vel_iq);
}

/* cl: 电流反馈低通(ms)。10ms 在 1kHz 环里是 10 拍纯滞后, 是相位裕度的主要消耗项;
 * 扫小它会同时放大噪声(噪声底 20mA rms), 所以这是在"带宽"与"噪声"之间交换 */
static void tune_cl(const char *p)
{
    float a;

    if (con_parse_float(p, &a) && a >= 0.0f && a <= 100.0f)
    {
        g_cur_lpf_tf = a / 1000.0f;
        con_tune_apply();
        hw_uart_printf("OK T cur_lpf=%.1f ms%s\r\n",
                       (double)(g_cur_lpf_tf * 1000.0f),
                       (a == 0.0f) ? "  (0 = no filter: noise goes"
                                     " straight into the loop)" : "");
        return;
    }
    tune_dump();
}

/* ct: 运行态零漂重标 */
static void cmd_cur_trim(const char *arg)
{
    const char *p = con_skip_sep(arg);
    uint8_t ax = con_parse_axis(&p);

    if (ax == 0xFFu) { con_reject("usage: T ct <A|B>"); return; }
    if (!foc_axis_trim_request(ax))
    {
        con_reject("already pending/trimming on this axis");
        return;
    }
    /* ★ 手动请求与自动重标走同一条引擎: 每次武装后自动挂 pending, 轴第一次进入
     *   VEL 空转态就采 512 拍 —— 所以这里不要求"当下"就在空转态, 排队等着即可 */
    hw_uart_printf("OK ctrim A%d queued: averages 512 samples on the 1kHz"
                   " path at next zero-vector idle (~0.5 s)\r\n", (int)ax);
}

/* i: Iq 限幅 */
static void tune_i(const char *p)
{
    float a;

    if (con_parse_float(p, &a) && a > 0.0f && a <= 5.0f)
    {
        g_iq_max = a;
        hw_uart_printf("OK T iq_max=%.3f A\r\n", (double)a);
        return;
    }
    tune_dump();
}

/* ============================================================================
 *  4. 硬件调制与诊断 (m / d / f / v)
 * ============================================================================ */

/* m: 调制方式 */
static void tune_m(const char *p)
{
    float a;

    if (con_parse_float(p, &a)) g_modulation = (a > 0.5f) ? 1u : 0u;
    hw_uart_printf("OK T mod=%s\r\n", g_modulation ? "SPWM" : "SVPWM");
}

/* d: 电流采样点(TIM3 计数)
 * ★ "安静区"随占空比移动, 判据是绝对量(静止时绕组电流必然 0A), 报出来的 ia/ib 峰峰
 * 值完全是采样伪影, 扫一遍取最小即可。给 0 = 回到默认(计数 0 是最吵的点) */
static void tune_d(const char *p)
{
    float a;

    if (con_parse_float(p, &a))
    {
        uint16_t n = (a < 1.0f) ? (uint16_t)HW_ADC_SAMPLE_CNT : (uint16_t)a;

        hw_pwm_set_sample_cnt(n);
        hw_uart_printf("OK T ad_sample=%u cnt (%.2f us into the 62.5us "
                       "period)\r\n",
                       (unsigned)hw_pwm_sample_cnt(),
                       (double)hw_pwm_sample_cnt() * (62.5 / (double)HW_PWM_PERIOD));
        return;
    }
    hw_uart_printf("ad_sample=%u cnt (%.2f us into the 62.5 us PWM period)\r\n",
                   (unsigned)hw_pwm_sample_cnt(),
                   (double)hw_pwm_sample_cnt() * 62.5 / (double)HW_PWM_PERIOD);
    hw_pwm_print_phase_diag();
    hw_uart_puts("  verdict: 'S' then _currentq.py --no-spin -> ia/ib pp"
                 " is pure artifact; pick the minimum\r\n");
}

/* f: 故障注入(台架验证掉线恢复用) */
static void tune_f(const char *p)
{
    uint8_t ax = con_parse_axis(&p);
    float   ms = 0.0f;

    if (ax != 0xFFu && con_parse_float(p, &ms))
    {
        if (ms > 0.0f)
            g_fault_fail_until_us[ax] = foc_time_us() + (uint32_t)(ms * 1000.0f);
        else
            g_fault_fail_until_us[ax] = 0u;      /* 0 = 立刻关闭 */

        hw_uart_printf("OK fault: A%d reads FAIL for %d ms (0 = off)\r\n",
                       (int)ax, (int)ms);
        return;
    }
    hw_uart_printf("fault(ms): A0=%ld A1=%ld (>0 = still injecting)\r\n",
                   (long)((int32_t)(g_fault_fail_until_us[FOC_AXIS_A] - foc_time_us()) / 1000),
                   (long)((int32_t)(g_fault_fail_until_us[FOC_AXIS_B] - foc_time_us()) / 1000));
}

/* v: 编码器闸门自检 */
static void tune_v(const char *p)
{
    uint8_t r;

    (void)p;
    r = foc_encoder_self_test();

    hw_uart_printf("VERIFY encoder gate: %s (mask=0x%02x)\r\n",
                   r == 0u ? "PASS" : "FAIL", (unsigned)r);
    hw_uart_puts("  bit1 short-gap small-delta accepted\r\n");
    hw_uart_puts("  bit2 short-gap big-delta rejected (baseline kept)\r\n");
    hw_uart_puts("  bit4 LONG-gap big-delta REBASED (was: frozen forever)\r\n");
    hw_uart_puts("  bit8 repeated dirty samples rebased (no stuck baseline)\r\n");
    hw_uart_puts("  bit16 dirty sample NEAR THE WRAP EDGE is not treated as\r\n"
                 "        a zero-crossing (used to jump a whole rev: sync slave\r\n"
                 "        followed it -> 'master suddenly reset and rotated')\r\n");
}

/* ============================================================================
 *  子键分派表 & 'T' 入口
 *  ★ 这张表同时是【提示文本的唯一来源】: 未知子键时按它逐项打出可用键,
 *    于是"加了子键忘记更新提示"在结构上不可能发生。表顺序保持与原版逐字节一致。
 * ============================================================================ */
typedef struct
{
    const char *key;
    void (*fn)(const char *p);
} tune_entry_t;

static const tune_entry_t s_tune[] =
{
    { "k",  tune_k       },   /* 速度环 kp/ki/kd */
    { "p",  tune_p       },   /* 位置环 kp + 阻尼 */
    { "c",  tune_c       },   /* 电流环开关 */
    { "ck", tune_ck      },   /* dq 电流环增益 */
    { "ci", tune_ci      },   /* Id 目标(带宽测试) */
    { "cq", tune_cq      },   /* 电流环模式下的速度环增益 */
    { "cl", tune_cl      },   /* 电流反馈低通 */
    { "ct", cmd_cur_trim },   /* 运行态零漂重标 */
    { "i",  tune_i       },   /* Iq 限幅 */
    { "j",  tune_j       },   /* POS 指令轨迹 */
    { "e",  tune_e       },   /* 速度估计器种类 */
    { "w",  tune_w       },   /* 测速窗宽 ms */
    { "sf", tune_sf      },   /* AS5600 慢速滤波档位 */
    { "l",  tune_l       },   /* 速度反馈低通 */
    { "a",  tune_a       },   /* 指令加速度 */
    { "f",  tune_f       },   /* 故障注入 */
    { "s",  tune_s       },   /* 同步/位置前馈 + 受限积分 */
    { "sd", tune_sd      },   /* SYNC 死区内的刚度系数 */
    { "g",  tune_g       },   /* 齿槽补偿 */
    { "r",  tune_r       },   /* 库仑摩擦前馈 */
    { "bf", tune_bf      },   /* 反电动势前馈(每轴) */
    { "h",  tune_h       },   /* SYNC 前馈总缩放 */
    { "y",  tune_y       },   /* 输出斜率 */
    { "v",  tune_v       },   /* 编码器闸门自检 */
    { "m",  tune_m       },   /* 调制方式 */
    { "d",  tune_d       }    /* ADC 采样点 */
};

#define TUNE_COUNT  (sizeof(s_tune) / sizeof(s_tune[0]))

static void tune_keys(void)
{
    uint8_t i;

    hw_uart_puts("T keys:");
    for (i = 0u; i < (uint8_t)TUNE_COUNT; i++)
    {
        hw_uart_puts(" ");
        hw_uart_puts(s_tune[i].key);
    }
    hw_uart_puts("   (T alone = dump)\r\n");
}

/* T 入口: 把子键截出来, 然后查表。★ 截取停在分隔符上: 'T k 0.5' 的 key 是 "k",
 * 'T bf A ...' 是 "bf"; 'T kl' 落到"未知子键"而不是 'k' 加一个坏参数(那会静默改错) */
void con_cmd_tune(const char *arg)
{
    const char *p = con_skip_sep(arg);
    char key[4];
    uint8_t n = 0u;
    uint8_t i;

    if (!*p) { tune_dump(); return; }

    while (*p && !con_is_sep(*p) && n < (uint8_t)(sizeof(key) - 1u))
    {
        key[n++] = *p++;
    }
    key[n] = '\0';
    p = con_skip_sep(p);

    for (i = 0u; i < (uint8_t)TUNE_COUNT; i++)
    {
        if (strcmp(key, s_tune[i].key) == 0)
        {
            s_tune[i].fn(p);
            return;
        }
    }

    tune_keys();
}
