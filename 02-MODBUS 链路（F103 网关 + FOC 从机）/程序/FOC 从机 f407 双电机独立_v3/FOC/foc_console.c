/**
 * @file    foc_console.c
 * @brief   串口命令: 收帧 / 解析 / 分派 / 顶层命令处理
 *
 * 结构: 一条命令 = 一个 cmd_xxx() 函数 + s_cmds[] 里一行; 顺序就是帮助页的顺序。
 *       T 在线调参子模块(26 个子键)独立放在 foc_console_tune.c。
 */

#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <float.h>
#include "foc_console.h"
#include "foc_console_internal.h"
#include "foc_axis.h"
#include "foc_system.h"
#include "foc_service.h"        /* 命令层能碰到的"工具箱": 自检 / 齿槽 / 录波 / SF 档位 */
#include "foc_scope.h"
#include "hw_uart.h"
#include "bl_entry.h"
#include "mb_foc_bridge.h"

#define CMD_LINE_MAX   40

static char    s_line[CMD_LINE_MAX];
static uint8_t s_len     = 0;
static uint8_t s_discard = 0;   /* 1 = 当前超长行残留全部丢弃到换行 */

/* ==== 解析与回显共享工具 (同时供 foc_console_tune.c 复用) ================ */

/** 是否分隔符(空格/逗号/冒号/等号/制表符), 定义只留这一份 */
uint8_t con_is_sep(char c)
{
    return (uint8_t)(c == ' ' || c == ',' || c == ':' || c == '=' || c == '\t');
}

/** 跳过分隔符。
 *  ★ 几种符号都收是为了"命令写错一个符号也能用", 现场不该因用逗号而非空格就静默失败 */
const char *con_skip_sep(const char *p)
{
    while (con_is_sep(*p)) p++;
    return p;
}

/** 解析一个浮点数, 返回它后面第一个位置。失败返回 NULL */
const char *con_parse_float(const char *p, float *out)
{
    char *end = 0;
    double value;

    p = con_skip_sep(p);
    if (!*p) return 0;

    /* strtod 接受 nan/inf; 先验证完整数值, 再写输出, 失败不能改旧参数。 */
    value = strtod(p, &end);
    if (end == p || (*end != '\0' && !con_is_sep(*end)) ||
        value != value || value > FLT_MAX || value < -FLT_MAX) return 0;
    *out = (float)value;
    return end;
}

/** 解析 1~4 个浮点数, 后面没给的【保持原值】 —— 所有"只改一个数"的调参命令的共同
 *  形状。解析与"哪些参数没给"必须一致, 否则会出现"以为改了 Ki, 其实被默认值覆盖"。
 *  @param v     [in,out] 当前值, 没给的保持不动;  @param count 最多解析几个
 *  @return 实际解析到的个数(0 = 一个都没有 -> 调用方决定怎么报错)
 */
uint8_t con_parse_floats(const char *p, float *v, uint8_t count)
{
    float parsed[4];
    uint8_t i;

    if (count > 4u) return 0u;
    for (i = 0u; i < count; i++) parsed[i] = v[i];

    /* 先在临时数组完成整组解析。非法 token 不得留下"前半组已提交"的半状态。 */
    for (i = 0u; i < count; i++)
    {
        const char *next = con_parse_float(p, &parsed[i]);

        if (!next)
        {
            /* 两种"没有更多参数": 后面已经是空的 -> 就用已解析的前 i 个(常见形态:
             * 只改一个数); 后面还有内容 -> 那是个非法 token, 整组拒绝 */
            if (*con_skip_sep(p)) return 0u;
            break;
        }
        p = next;
    }
    {
        uint8_t j;

        for (j = 0u; j < i; j++) v[j] = parsed[j];
    }
    return i;
}

/** 解析轴后缀。返回 0/1, 或 0xFF 表示"没有后缀"。★ 必须是单独的字母 A/B(后接
 *  分隔符或结束); 两轴共用这段判据, 免得出现"A 认、B 不认" */
uint8_t con_parse_axis(const char **pp)
{
    const char *p = con_skip_sep(*pp);
    char letter = p[0];

    if ((letter != 'A' && letter != 'a' && letter != 'B' && letter != 'b') ||
        !(p[1] == '\0' || con_is_sep(p[1])))
    {
        return 0xFFu;
    }

    *pp = p + 1;
    return (uint8_t)((letter == 'A' || letter == 'a') ? FOC_AXIS_A : FOC_AXIS_B);
}

void con_ok(const char *what)
{
    hw_uart_puts("OK ");
    hw_uart_puts(what);
    hw_uart_puts("\r\n");
}

void con_reject(const char *why)
{
    hw_uart_puts("REJECT ");
    hw_uart_puts(why);
    hw_uart_puts("\r\n");
}

/* 把模式层的返回码翻译成一条回显。★ 命令层【不判断】谁能切谁不能切 —— 那张表只
 * 存在于 foc_axis.c, 否则同一规则两份实现, 出现"命令说行、状态机说不行" */
static void reject_mode(uint8_t ax, uint8_t mode, uint8_t rc)
{
    hw_uart_printf("REJECT A%d -> %s: %s\r\n",
                   (int)ax, foc_axis_mode_name(mode), foc_axis_rc_str(rc));
}

/** 回显一个带符号、两位小数的转速
 *
 *  ★ 不能手搓 `(int)v` + `%02d`: 对 |v|<1 的负值会丢掉负号(v=-0.05 打成 0.05),
 *    现场按回显核对方向时会得到相反结论。
 *  ★ 格式保持 "v=<数>" 且不带 '+': 上位机按固定字节数算回显带宽; "both" 必须留着,
 *    _accept.py 按 "OK STOP both" 同步 */
static void echo_axis_speed(const char *action, int axis_id, float v)
{
    const char *sign = (v < 0.0f) ? "-" : "";
    double mag = (double)((v < 0.0f) ? -v : v);

    if (axis_id < 0) hw_uart_printf("OK %s both v=%s%.2f\r\n", action, sign, mag);
    else           hw_uart_printf("OK %s A%d v=%s%.2f\r\n", action, axis_id, sign, mag);
}

/* ============================================================================
 *  R —— Run: 进入运行模式并给转速(带符号 = 方向), 从任何模式都能直接进
 *  R <v> / R A <v> / R B <v> / R A(只切模式, 目标 0)
 * ============================================================================ */
static void cmd_run(const char *arg)
{
    uint8_t ax = con_parse_axis(&arg);
    float   v  = 0.0f;
    uint8_t has_v;
    uint8_t i, rc, nok = 0u, ok_mask = 0u;

    has_v = (con_parse_float(arg, &v) != 0);

    if (ax == 0xFFu)
    {
        /* 两根轴。★ 一根被拒(比如它正处在 SYNC)不影响另一根 —— 两根轴本来就独立。
         * 但真的被拒时改成逐轴回显, 把"哪根切了、哪根没切"说清楚 */
        for (i = 0; i < FOC_AXIS_NUM; i++)
        {
            rc = foc_axis_set_mode(i, FOC_MODE_VEL);
            if (rc != FOC_RC_OK) { reject_mode(i, FOC_MODE_VEL, rc); nok = 1u; continue; }
            if (has_v) foc_axis_set_velocity(i, v);
            ok_mask |= (uint8_t)(1u << i);
        }

        if (!nok)
        {
            echo_axis_speed("RUN", -1, v);
            return;
        }
        for (i = 0; i < FOC_AXIS_NUM; i++)
        {
            if (ok_mask & (uint8_t)(1u << i)) echo_axis_speed("RUN", (int)i, v);
        }
        return;
    }

    rc = foc_axis_set_mode(ax, FOC_MODE_VEL);
    if (rc != FOC_RC_OK) { reject_mode(ax, FOC_MODE_VEL, rc); return; }
    if (has_v) foc_axis_set_velocity(ax, v);

    echo_axis_speed("RUN", (int)ax, v);
}

/* ==== S —— Stop: 停止(撤压, 不锁定, 退出同步) ============================ */
static void cmd_stop(const char *arg)
{
    uint8_t ax = con_parse_axis(&arg);

    if (ax == 0xFFu)
    {
        uint8_t i;
        for (i = 0; i < FOC_AXIS_NUM; i++) foc_axis_stop(i);
        con_ok("STOP both");
        return;
    }

    foc_axis_stop(ax);
    hw_uart_printf("OK STOP A%d\r\n", (int)ax);
}

/* ============================================================================
 *  P —— Position: 位置模式, 从 RUN / POS 直接下都接受
 *  ★ 转动中给 P: 零点就是切过去那一刻的位置, 是一次受电压限幅约束的制动
 *  ★ 唯一可能被拒的是当前在 SYNC, 原因由模式层给出, 命令层只负责转述
 * ============================================================================ */
static void cmd_position(const char *arg)
{
    uint8_t ax = con_parse_axis(&arg);
    float   rad = 0.0f;
    uint8_t has_rad;
    uint8_t rc;

    has_rad = (con_parse_float(arg, &rad) != 0);

    if (ax == 0xFFu)
    {
        con_reject("pos needs an axis (PA / PB)");
        return;
    }

    rc = foc_axis_set_mode(ax, FOC_MODE_POS);
    if (rc != FOC_RC_OK) { reject_mode(ax, FOC_MODE_POS, rc); return; }

    if (has_rad)
    {
        if (foc_axis_set_position(ax, rad) != 0u) { con_reject("pos target"); return; }
    }

    /* ★ 同一个坑: 手搓 "%d.%02d" 对 |rad|<1 的负值会丢负号(曾打成 target=0.05) */
    hw_uart_printf("OK POS A%d target=%s%.2f rad\r\n", (int)ax,
                   (rad < 0.0f) ? "-" : "",
                   (double)((rad < 0.0f) ? -rad : rad));
}

/* ============================================================================
 *  Y —— sYnc: 从机跟随主机      Y A B / Y B A / Y A(跟随另一根) / Y OFF
 *  ★ 进同步不要求从机先停止(偏置在武装完成那一刻建立, 切过去不会"猛冲")
 *  ★ 出同步必须显式: S 或 Y OFF。直接给 R / P 会被拒绝并提示先退出
 * ============================================================================ */
static void cmd_sync(const char *arg)
{
    const char *p = con_skip_sep(arg);
    uint8_t slave, master, rc;

    /* ---- Y OFF ---- */
    if ((p[0] == 'O' || p[0] == 'o') &&
        (p[1] == 'F' || p[1] == 'f') &&
        (p[2] == 'F' || p[2] == 'f'))
    {
        uint8_t i, found = 0;
        for (i = 0; i < FOC_AXIS_NUM; i++)
        {
            if (foc_axis_mode_get(i) == FOC_MODE_SYNC)
            {
                foc_axis_stop(i);
                found = 1u;
            }
        }
        if (found) con_ok("SYNC off");
        else       hw_uart_puts("OK SYNC was not active\r\n");
        return;
    }

    slave = con_parse_axis(&p);
    if (slave == 0xFFu)
    {
        con_reject("sync needs a slave axis (YA / YB)");
        return;
    }

    master = con_parse_axis(&p);
    if (master == 0xFFu)
    {
        /* 只给了一个轴: 默认跟随另一根。这是最常用的形态, 少打一个字母 */
        master = (slave == FOC_AXIS_A) ? FOC_AXIS_B : FOC_AXIS_A;
    }

    if (slave == master)
    {
        con_reject("slave and master must differ");
        return;
    }

    rc = foc_axis_start_sync(slave, master);
    if (rc != FOC_RC_OK) { reject_mode(slave, FOC_MODE_SYNC, rc); return; }

    hw_uart_printf("OK SYNC A%d follows A%d\r\n", (int)slave, (int)master);
}

/* ==== G —— Get: 状态查询 ================================================= */
static void cmd_status(const char *arg)
{
    (void)arg;
    foc_sys_print_status();
}

/* --------------------------------------------------------------------------
 *  B: 串口进 BootLoader
 *    ★ 没有回显: BL_Enter 自己不返回, 它先把"已停止/即将复位"打出去。
 *    ★ 这里是"人要敲字母"的入口; 上位机走的是魔法串 "oottaa"(见 bl_entry.c),
 *      两条路都收敛到同一个 BL_Enter(), 不存在"命令进了、魔法串进了、行为不一样"。
 * -------------------------------------------------------------------------- */
static void cmd_bootloader(const char *arg)
{
    if (*arg != '\0')
    {
        con_reject("usage: B (alone) to enter BootLoader");
        return;
    }
    BL_Enter();                             /* 不返回 */
}

/* ---- H / ? —— 命令速查 ------------------------------------------------
 * ★ 顺序按【你要干什么】排, 不按字母: 现场是"想让它转/停/查为什么不动"
 * ★ 分组标号是 ASCII(字面量不许放中文, armcc #870-D); 本页【只列存在的命令】,
 *   删命令不同时删这里, 就是在把上报的人指错方向
 * ---------------------------------------------------------------------- */
static void print_help(void)
{
    hw_uart_puts("---- commands ----\r\n");
    hw_uart_puts("ACT   R [A|B] <v>     run at v rad/s (+/- = direction)\r\n");
    hw_uart_puts("      S [A|B]         stop (output off, not locked)\r\n");
    hw_uart_puts("      P A|B [rad]     position mode, accepted from any mode\r\n");
    hw_uart_puts("      Y A B | Y OFF   sync: A follows B; leave with S or Y OFF\r\n");
    hw_uart_puts("                      (R/S/P switch freely, no need to stop)\r\n");

    hw_uart_puts("READ  G               status line for both axes\r\n");
    hw_uart_printf("      D [A|B]         capture %u samples @1kHz"
                   " (w,pos,uq,err,id,iq)\r\n", (unsigned)FOC_DBG_N);
    hw_uart_puts("      H  or  ?        this list\r\n");

    hw_uart_puts("TUNE  T               dump every tunable value\r\n");
    hw_uart_puts("      T k <kp> <ki> [kd]          speed loop gains\r\n");
    hw_uart_puts("      T p <kp> <kd>               position gain, damping (kd x100)\r\n");
    hw_uart_puts("      T l <s>                     speed-feedback LPF\r\n"
                 "      T e <0|1|2> [<pll_hz>]      speed est: 2-pt / LSQ / PLL observer\r\n"
                 "      T w <ms>                    speed window (4..40) = lag vs noise\r\n"
                 "      T sf [<0..3>]               AS5600 slow filter (0=16x .. 3=2x)\r\n");
    hw_uart_puts("      T a <rad/s2>                speed command ramp\r\n");
    hw_uart_puts("      T c <0|1>                   dq current loop on/off (VEL only)\r\n");
    hw_uart_puts("      T ck <kp> <ki> [<idk> <idi>]  current-loop gains\r\n");
    hw_uart_puts("      T ci <A>                    Id target (bandwidth test; 0=normal)\r\n");
    hw_uart_puts("      T cl <ms>                   current-feedback LPF\r\n");
    hw_uart_puts("      T cq <kp> <ki>              speed loop used when 'T c 1'\r\n");
    hw_uart_puts("      T i <A>                     Iq limit\r\n");
    hw_uart_puts("      T ct <A|B>                  queue current-offset re-trim\r\n");
    hw_uart_puts("      T s <ff> <i_pos> [<i_sync>] follow: vel FF, POS I, SYNC I\r\n"
                 "      T sd <k> [<ff_dz>]          SYNC soft-DB gain, ff_vel deadzone\r\n");
    hw_uart_puts("      T r <fc> [<ws>] [<wf>]      Coulomb friction FF (low speed)\r\n");
    hw_uart_puts("      T bf <A|B> <k1> [<k2>] [<b>]  back-EMF FF (k1=0 turns it off)\r\n");
    hw_uart_puts("      T h <k>                     scale SYNC feedforwards\r\n");
    hw_uart_puts("      T g <scale> [<gate>] [<vel>]  cogging comp V/rad, gate, VEL on\r\n");
    hw_uart_puts("      T y <V/s>                   output slew limit\r\n");
    hw_uart_puts("      T j <0|1> [<vmax>] [<acc>]  rate-limited CMD P reference\r\n");
    hw_uart_puts("      T m <0|1>                   SVPWM (0) / SPWM (1)\r\n");
    hw_uart_puts("      T d [<cnt>]                 ADC sample point (TIM3_CH4 compare)\r\n");
    hw_uart_puts("      T f <A|B> <ms>              fault inject: encoder reads fail\r\n");
    hw_uart_puts("      T v                         encoder-gate self test (0 = pass)\r\n");

    hw_uart_puts("CAL   C A|B           cogging calibration (rotor turns ~1 rev)\r\n");
    hw_uart_puts("      C 0             abort | C alone = status\r\n");
    hw_uart_puts("      X A|B           dump the LUT as a pasteable int16 array\r\n");

    hw_uart_puts("LINK  Q               Modbus RTU slave status (RS485 channel)\r\n");
    hw_uart_puts("      O 0|A|B|AB [hz] [filt_ms]  VOFA+ ia ib ic w (0 = off)\r\n");

    hw_uart_puts("CONF  M A|B <pp>      pole pairs (forces re-align)\r\n");
    hw_uart_puts("      F A|B           flip direction (forces re-align)\r\n");
    hw_uart_puts("      K <kp> <ki> <kd>  speed gains (same as 'T k')\r\n");
    hw_uart_puts("      V <volt>        Uq amplitude limit\r\n");

    hw_uart_puts("OTA   B               stop motors, reset into BootLoader\r\n");
    hw_uart_puts("                      (or send \"oottaa\"; BL window = 2s,\r\n");
    hw_uart_puts("                       send \"oottaa\" again there for the menu)\r\n");
    hw_uart_puts("      bl?             identity: replies \"APP xxxx\"\r\n");
}

/* ============================================================================
 *  D —— Debug: 采样环      D A / D B 开始记录 320 拍, 录满自动吐出(每拍 6 列)
 * ★★ 这里【不再】接受 'D <数值>' ★★ 历史上 'D 320' 会把位置环阻尼改成 3.20 ——
 *    一个"像录波条数"的输入静默改掉增益, 这种路径不该存在。阻尼入口只有 'T p'。
 * ============================================================================ */
static void cmd_debug(const char *arg)
{
    const char *p = con_skip_sep(arg);
    uint8_t ax = con_parse_axis(&p);

    if (ax != 0xFFu)
    {
        foc_axis_t *a = foc_axis_get(ax);
        if (!a) { con_reject("bad axis"); return; }
        foc_trace_start(a);
        hw_uart_printf("OK DBG A%d capturing %u samples... (auto dump)\r\n",
                       (int)ax, (unsigned)FOC_DBG_N);
        return;
    }

    /* 带了别的东西: 不做任何事, 只说明正确用法。
     * ★ 必须【不动】参数: 输入不认识的东西时, 调试命令最不该做的就是顺手改掉一个增益 */
    if (*p)
    {
        hw_uart_puts("D: usage 'D A|B' = capture 320 samples.\r\n"
                     "   position damping is 'T p <kp> <kd>' (kd x100)\r\n");
        return;
    }

    hw_uart_puts("D: usage 'D A|B' = capture 320 samples"
                 " | 'T p <kp> <kd>' = position damping\r\n");
}

/* ============================================================================
 *  C / X —— 齿槽补偿的标定与导出      C / C A / C B / C 0 / X A
 * ★ 单独给两个字母而不是塞进 'T': 'T' 改的是参数(可逆); 'C' 会让【转子自己转
 *   起来】, 属于"动作" —— 混在一起最容易出事: 以为在调参, 结果电机开环转一圈。
 * ★ 前置条件(对齐过 / 两轴都停着)由 foc_cog_start() 检查并打印, 这里不重复
 * ============================================================================ */
static void cmd_cog(const char *arg)
{
    const char *p = con_skip_sep(arg);
    uint8_t ax = con_parse_axis(&p);
    uint8_t i;

    if (ax != 0xFFu)
    {
        if (foc_cog_busy(0u) || foc_cog_busy(1u))
        {
            con_reject("cog busy (C 0 to abort)");
            return;
        }
        if (foc_cog_start(ax)) hw_uart_puts("OK COG started\r\n");
        else                   con_reject("cog refused (see reason above)");
        return;
    }

    if (p[0] == '0')
    {
        for (i = 0u; i < FOC_AXIS_NUM; i++) foc_cog_abort(foc_axis_get(i));
        hw_uart_puts("OK COG aborted, output off\r\n");
        return;
    }

    for (i = 0u; i < FOC_AXIS_NUM; i++) foc_cog_status(i);
    hw_uart_puts("usage: C A|B  (calibrate)  |  C 0 (abort)  |  X A|B (dump)\r\n");
}

static void cmd_cog_dump(const char *arg)
{
    const char *p = con_skip_sep(arg);
    uint8_t ax = con_parse_axis(&p);
    uint8_t i;

    if (ax != 0xFFu) { foc_cog_dump_table(ax); return; }

    for (i = 0u; i < FOC_AXIS_NUM; i++) foc_cog_dump_table(i);
}

/* ============================================================================
 *  O —— VOFA+ 波形输出      O / O 0 / O A / O B / O AB / O A 200 / O A 400 0
 * ★ 单独一个字母而不塞进 'T': 'T' 是"控制参数"(影响电机行为), 这里是"观测通道"
 *   (只影响串口输出)。混在一起会让人以为"调波形频率"和"调 KP"是一类操作。
 * ============================================================================ */
static void cmd_vofa(const char *arg)
{
    const char *p = con_skip_sep(arg);
    uint8_t  mode;
    float    hz = 0.0f;
    float    filt = -1.0f;           /* <0 = 不改滤波时间常数 */
    uint16_t applied;
    uint16_t filt_ms;

    if (!*p) { foc_scope_print(); return; }

    /* 模式: 0/1/2/3 或 A/B/AB(大小写都收, 现场没人愿意按 Shift) */
    if (p[0] >= '0' && p[0] <= '3')
    {
        mode = (uint8_t)(p[0] - '0');
        p++;
    }
    else if ((p[0] == 'A' || p[0] == 'a') && (p[1] == 'B' || p[1] == 'b'))
    {
        mode = FOC_SCOPE_AB; p += 2;
    }
    else if (p[0] == 'A' || p[0] == 'a') { mode = FOC_SCOPE_A;  p++; }
    else if (p[0] == 'B' || p[0] == 'b') { mode = FOC_SCOPE_B;  p++; }
    else { foc_scope_print(); return; }

    /* 可选频率。没给 = 保持上次的频率(0 表示"不改") */
    p = con_parse_float(p, &hz);
    if (!p) hz = 0.0f;
    if (hz < 0.0f) hz = 0.0f;

    /* 可选第三个参数: ia/ib 的显示用低通(ms)。★ 用 con_parse_float 的返回值续解析,
     * 不要自己扫字符串 —— 两处各写一遍"跳过空格再跳过数字", 早晚会分叉 */
    {
        float tmp;

        if (p && con_parse_float(p, &tmp)) filt = tmp;
    }

    applied = foc_scope_set(mode, (uint16_t)(hz + 0.5f));
    filt_ms = (filt >= 0.0f) ? foc_scope_set_filter((uint16_t)(filt + 0.5f))
                             : foc_scope_set_filter(FOC_SCOPE_FILT_QUERY);

    if (mode == FOC_SCOPE_OFF)
    {
        hw_uart_puts("OK VOFA off\r\n");
        return;
    }

    hw_uart_printf("OK VOFA %s %u Hz, %u channels, filt=%u ms\r\n"
                   "  (A: ia ib ic w | B: ia ib ic w)  set VOFA+ JustFloat\r\n",
                   (mode == FOC_SCOPE_AB) ? "AB" :
                   ((mode == FOC_SCOPE_A) ? "A" : "B"),
                   (unsigned)applied,
                   (unsigned)((mode == FOC_SCOPE_AB)
                              ? (FOC_SCOPE_CH * 2u) : FOC_SCOPE_CH),
                   (unsigned)filt_ms);
}

/* ==== 参数类: V 限压 / M 极对数 / F 翻向 / K 增益 / Q Modbus / H 帮助 ==== */

/* K <kp> <ki> <kd> —— 速度环增益('T k' 的别名, 早期命令) */
static void cmd_gains(const char *arg)
{
    float v[3];

    v[0] = g_kp_vel; v[1] = g_ki_vel; v[2] = g_kd_vel;

    if (con_parse_floats(arg, v, 3u) == 0u)
    {
        hw_uart_puts("K=kp,ki,kd\r\n");
        return;
    }

    g_kp_vel = v[0]; g_ki_vel = v[1]; g_kd_vel = v[2];

    /* ★ 必须把新增益灌进已有实例, 否则要等下一次武装才生效 —— 调参是"改一下 ->
     *   立刻查状态", 中间不切模式 */
    con_tune_apply();
    hw_uart_printf("OK K=%.3f,%.3f,%.3f\r\n",
                   (double)g_kp_vel, (double)g_ki_vel, (double)g_kd_vel);
}

/* Q —— Modbus 从机状态
 * ★ 不复用 'G': 那是"电机状态", 这是"通信通道状态"(485 没通也会不动), 排查方向不同 */
static void cmd_modbus(const char *arg)
{
    (void)arg;
    mb_foc_print_status();
}

/* V —— Uq 幅值上限 */
static void cmd_limit(const char *arg)
{
    float v;

    if (con_parse_float(arg, &v) && v > 0.0f && v <= g_bus_voltage)
    {
        g_voltage_limit = v;
        hw_uart_printf("OK Uq limit=%.2f V\r\n", (double)v);
    }
    else
    {
        hw_uart_printf("Uq limit=%.2f V (bus %.1f)\r\n",
                       (double)g_voltage_limit, (double)g_bus_voltage);
    }
}

/* M —— 极对数(改了必须重新对齐) */
static void cmd_polepairs(const char *arg)
{
    uint8_t ax = con_parse_axis(&arg);
    float   v;

    /* 先做范围和整数校验, 再转换和提交 —— 避免 nan/inf/越界值的未定义转换,
     * 也避免失败时仍然回 "OK"。 */
    if (ax != 0xFFu && con_parse_float(arg, &v))
    {
        if (v < (float)FOC_PP_MIN || v > (float)FOC_PP_MAX || v != (float)(int)v ||
            foc_axis_set_pp(ax, (int)v) != 0u)
        {
            con_reject("pp must be an integer in 1..64");
            return;
        }
        hw_uart_printf("OK A%d pp=%d (re-align required)\r\n",
                       (int)ax, g_axis[ax].pp);
    }
    else
    {
        hw_uart_printf("pp: A=%d B=%d\r\n",
                       g_axis[FOC_AXIS_A].pp, g_axis[FOC_AXIS_B].pp);
    }
}

/* F —— 翻编码器方向(改了必须重新对齐) */
static void cmd_flip(const char *arg)
{
    uint8_t ax = con_parse_axis(&arg);

    if (ax != 0xFFu)
    {
        foc_axis_flip_dir(ax);
        hw_uart_printf("OK A%d dir=%d (re-align required)\r\n",
                       (int)ax, g_axis[ax].dir);
    }
    else
    {
        hw_uart_printf("dir: A=%d B=%d\r\n",
                       g_axis[FOC_AXIS_A].dir, g_axis[FOC_AXIS_B].dir);
    }
}

static void cmd_help(const char *arg)
{
    (void)arg;
    print_help();
}

/* ============================================================================
 *  分派表 —— 加一条命令 = 一个函数 + 这里一行
 * ★ 一张表就是全部命令, 顺序与帮助页一致; 两层 switch 时要改两处, 还要读两个
 *   switch 才知道字母有没有被占用。
 * ============================================================================ */
typedef struct
{
    char letter;
    void (*fn)(const char *arg);
} console_cmd_t;

static const console_cmd_t s_cmds[] =
{
    { 'R', cmd_run        },
    { 'S', cmd_stop       },
    { 'P', cmd_position   },
    { 'Y', cmd_sync       },
    { 'G', cmd_status     },
    { 'D', cmd_debug      },
    { 'T', con_cmd_tune   },
    { 'O', cmd_vofa       },
    { 'C', cmd_cog        },
    { 'X', cmd_cog_dump   },
    { 'V', cmd_limit      },
    { 'M', cmd_polepairs  },
    { 'F', cmd_flip       },
    { 'K', cmd_gains      },
    { 'Q', cmd_modbus     },
    { 'B', cmd_bootloader },
    { 'H', cmd_help       },
    { '?', cmd_help       }
};

#define CMD_COUNT  (sizeof(s_cmds) / sizeof(s_cmds[0]))

static void exec_line(const char *line)
{
    const char *s = con_skip_sep(line);
    char     letter;
    const char *arg;
    uint8_t  i;

    /* ★ 身份探测 "bl?" 已由 BL_Entry_Feed() 逐字节应答 "APP xxxx", 这里必须静默放行,
     *   绝不能落进 'B' 命令(cmd_bootloader)把板子误重启进 BootLoader */
    if ((s[0] == 'b' || s[0] == 'B') &&
        (s[1] == 'l' || s[1] == 'L') &&
        s[2] == '?' && *con_skip_sep(s + 3) == '\0')
    {
        return;
    }

    if (!*s) return;

    letter = (char)toupper((unsigned char)s[0]);
    arg    = con_skip_sep(s + 1);

    for (i = 0u; i < (uint8_t)CMD_COUNT; i++)
    {
        if (letter == s_cmds[i].letter)
        {
            s_cmds[i].fn(arg);
            return;
        }
    }

    hw_uart_puts("unknown cmd, 'H' for list\r\n");
}

/* ==== 对外入口 =========================================================== */

/* 采样环录满后自动吐出来。
 * ★ 为什么自动吐: 人看到"跳跃"再去发命令时, 那一刻早就过去了, 手动掐时间点掐不准 */
static void trace_poll(void)
{
    uint8_t i;

    for (i = 0; i < FOC_AXIS_NUM; i++)
    {
        foc_axis_t *ax = foc_axis_get(i);

        if (ax && ax->trace.on && ax->trace.n >= FOC_DBG_N)
        {
            (void)foc_trace_dump(ax);
        }
    }
}

void foc_console_init(void)
{
    hw_uart_init(115200);
    s_len     = 0;
    s_discard = 0;
    BL_Entry_Init();                        /* 清升级触发串/bl? 的匹配状态 */
}

/* Modbus 文本命令通道的入口。
 * ★ 直接转 exec_line(), 不做任何额外解析 —— 两条通道的行为必须逐字节一致 */
void foc_console_exec_line(const char *line)
{
    if (!line || line[0] == '\0') return;
    exec_line(line);
}

void foc_console_service(void)
{
    /* static: 栈只有 1KB(见 startup 的 Stack_Size) */
    static char buf[64];
    int len;

    trace_poll();

    while ((len = hw_uart_read(buf, (int)sizeof(buf))) > 0)
    {
        int i;

        for (i = 0; i < len; i++)
        {
            char c = buf[i];

            /* ★ 先喂升级触发串: "oottaa" 同时也是非法命令, 先判就不会先回一句
             *   "unknown cmd" 再复位(现场会误以为触发了别的分支)。
             *   命中后 BL_Enter() 内部复位, 不会返回。 */
            BL_Entry_Feed((uint8_t)c);

            if (c == '\n' || c == '\r')
            {
                if (!s_discard && s_len > 0)
                {
                    s_line[s_len] = '\0';
                    exec_line(s_line);
                }
                s_len     = 0;
                s_discard = 0;
            }
            else if (s_discard)
            {
                /* 当前行已确定超长, 后续字符不再组成新命令。 */
            }
            else if (s_len < (CMD_LINE_MAX - 1))
            {
                s_line[s_len++] = c;
            }
            else
            {
                s_len     = 0;
                s_discard = 1;
                con_reject("line too long");
            }
        }
    }
}
