/**
 * @file    foc_system.c
 * @brief   双轴调度 + 同步模式 + 状态上报('G')
 */

#include "foc_system.h"
#include "foc_scope.h"
#include "foc_time.h"
#include "hw_uart.h"

/* 主循环频率统计(300ms 窗口)。★ 这是判断"控制环还在不在转"的宏观指标, 期望值
 * 必须按【闭环轴数】看(实测 0/1/2 轴闭环约 103k/42k/24k Hz) —— 只有一个"正常
 * 范围"是错的。
 * ★ 判据是【跟同配置的期望值比】: 双轴闭环掉到几 kHz = 有东西在长时间阻塞
 *   (典型: I2C 事务卡住不超时, 或总线上根本没接从机)。 */
uint32_t g_loop_hz        = 0;
uint32_t g_loop_ts_max_us = 0;

static uint32_t s_win_start_us = 0;
static uint32_t s_win_cnt      = 0;
static uint32_t s_win_ts_max   = 0;
static uint32_t s_prev_us      = 0;

void foc_sys_init(void)
{
    foc_axis_init();

    s_win_start_us = foc_time_us();
    s_prev_us      = s_win_start_us;
}

/* ============================================================================
 *  同步模式的调度
 * ★★ 必须"先主机、后从机": 从机目标就是主机实时位置, 反序会拿到上一轮的主机位置,
 *   等于给跟随环串了一整轮(几十微秒)的纯延迟。
 * ★★ 主机编码器掉线时 total 不再更新, 从机继续追就是【朝着冻结位置一直顶】, 持续
 *   通电发热 —— 故查 foc_axis_has_position(), 无效时把目标设成从机自己的当前位置。
 * ============================================================================ */
void foc_sys_run(void)
{
    uint8_t  slave, master;
    foc_axis_t *m, *s;
    uint32_t now;

    /* ---- 主循环节奏统计(每轮一次, 与轴数无关) ---- */
    now = foc_time_us();
    {
        uint32_t dt = (uint32_t)(now - s_prev_us);
        s_prev_us = now;
        if (dt > s_win_ts_max) s_win_ts_max = dt;
        s_win_cnt++;
        if ((uint32_t)(now - s_win_start_us) >= 300000u)
        {
            /* ★★ 必须按 64 位算, 不能 s_win_cnt * 1000000u ★★
             * 那个乘法是 uint32: 300ms 窗口下计数过 4294 就溢出, 于是主循环越快、
             * 报出的 Hz 越小, 还和同一行的 Ts_max 互相矛盾。先除后乘同样不行:
             * s_win_cnt/300 只有几十, 精度掉到个位数。64 位乘法每 300ms 一次,
             * 在 M4 上是一条 UMULL, 代价可忽略。 */
            uint32_t us = (uint32_t)(now - s_win_start_us);

            if (us > 0u)
                g_loop_hz = (uint32_t)(((uint64_t)s_win_cnt * 1000000ull) / (uint64_t)us);
            else
                g_loop_hz = 0u;

            g_loop_ts_max_us = s_win_ts_max;
            s_win_start_us   = now;
            s_win_cnt        = 0;
            s_win_ts_max     = 0;
        }
    }

    if (!foc_sys_sync_pair(&slave, &master))
    {
        /* 无同步: 两轴各自独立跑(这就是"完全独立") */
        foc_axis_run(&g_axis[FOC_AXIS_A], 0.0f);
        foc_axis_run(&g_axis[FOC_AXIS_B], 0.0f);
        return;
    }

    m = foc_axis_get(master);
    s = foc_axis_get(slave);

    /* 先跑主机 —— 它可能正在速度环、定位或停止被手拨动。
     * ★ 主机不受任何修改: 只跑它自己那一拍, 不碰它的目标/模式 */
    foc_axis_run(m, 0.0f);

    /* 再跑从机, 用主机本轮最新的位置作目标 */
    if (foc_axis_has_position(m))
    {
        foc_axis_run(s, m->enc.total);
    }
    else
    {
        /* 主机无效: 目标 = 从机自己当前位置 -> 原地不动, 不去追冻结的死目标 */
        foc_axis_run(s, s->enc.total - s->sync.off);
    }
}

uint8_t foc_sys_sync_active(void)
{
    uint8_t slave, master;
    return foc_sys_sync_pair(&slave, &master);
}

uint8_t foc_sys_sync_pair(uint8_t *slave, uint8_t *master)
{
    uint8_t i;

    /* 同步关系是"从机自己记住的"(ax->sync.master), 所以这里遍历找从机。
     * ★ 不另开一份系统级状态: 一份状态一个来源, 不会出现"系统说在同步、轴说不在" */
    for (i = 0; i < FOC_AXIS_NUM; i++)
    {
        if (foc_axis_mode_get(i) == FOC_MODE_SYNC &&
            g_axis[i].sync.master < FOC_AXIS_NUM)
        {
            if (slave)  *slave  = i;
            if (master) *master = g_axis[i].sync.master;
            return 1u;
        }
    }
    return 0u;
}

/* ============================================================================
 *  状态上报('G')
 *
 * ★ 只报【判据需要的量】: pos 是转子坐标系位置, err 是与当前目标的差, w 是转子
 *   坐标系速度(带 dir 修正) —— 三者同一坐标系, 可直接互相核对。
 * ★★ raw/ok/bad/live 是"编码器到底读没读到"的直接证据: 没有它们, "pos 不动"能被
 *   三种原因解释 —— (a) 电机真没转: raw 不变、w=0 但 ok 在涨; (b) 编码器读不到:
 *   bad 涨 / ok 不涨、live=0; (c) 主循环卡住: loop 频率掉下来。处理方式完全不同。
 * ★★★ 打一行 'G' 占主循环约 1.6~2ms, 不是串口慢而是【格式化慢】(约 20 个 %f,
 *   double 格式化每次几十微秒; 字节发送是中断搬的, 所以"非阻塞"只对发送成立)。
 *   => 纪律: 'G' 是【人看的】, 10Hz 以内手敲; 高频遥测读 Modbus 输入寄存器。
 * ============================================================================ */

/** 编码器健康 + 掉线诊断段(只打印字段, 【不换行】)。
 *
 *  ★★ 每个数对应一种"从机为什么会停"的独立原因 ★★
 *    raw 最近原始单圈角(不变 = 电机没转, 不是编码器坏, 后者看 ok/bad); ok/bad
 *    累计成功/失败; live 是否被认作活着; age 距上次【被接受】样本 ms(主机正常
 *    <=1ms, 50/500ms 说明在重探); gap 间隔变长重建基准次数; rec 总线恢复次数
 *    (不涨 = 总线粘死后回不来); failn 当前连续失败次数。
 *  ★ 换行由调用者 sys_print_axis() 负责: "谁开一行, 谁收这一行" */
static void sys_print_axis_enc(foc_axis_t *ax)
{
    hw_uart_printf(" raw=%.3f ok=%lu bad=%lu live=%c",
                   (double)ax->enc.raw,
                   (unsigned long)ax->enc.ok,
                   (unsigned long)ax->enc.fail,
                   ax->enc.live ? 'Y' : 'n');

    hw_uart_printf(" age=%lu gap=%lu rec=%lu failn=%u",
                   (unsigned long)((uint32_t)(foc_time_us() - ax->enc.ok_ts) / 1000u),
                   (unsigned long)ax->enc.gap_resync,
                   (unsigned long)ax->enc.rec_n,
                   (unsigned)ax->enc.fail_run);

    /* 速度估计内部状态: |wraw| 远大于真实转速时, 指出是"窗口取错"(dt 太小)
     * 还是"角度跳了"(d 接近半圈) */
    hw_uart_printf(" vwN=%u rot=%.0f dt=%.4f d=%.4f al=%u ns=%u jmp=%lu",
                   (unsigned)ax->enc.win_cnt, (double)ax->enc.rot,
                   (double)ax->enc.dbg_dt, (double)ax->enc.dbg_d,
                   (unsigned)ax->align_state, (unsigned)ax->new_sample,
                   (unsigned long)ax->enc.jump_drop);
}

/** 一行状态: 标识/坐标/出力 + 模式相关字段
 *  ★ 模式相关的量只在【当前模式真的在用】时才打, 全打会出现"看起来矛盾"的数字 */
static void sys_print_axis(foc_axis_t *ax)
{
    /* ★ 速度一律走 foc_axis_velocity(): 它已含 dir 修正。每处各写一遍 dir*vel 就
     *   等于有多个地方可能漏掉, 症状是"给了正转却报负速度"(只在 dir=-1 的电机现形) */
    float w    = foc_axis_velocity(ax->id);
    float wraw = foc_axis_velocity_raw(ax->id);
    /* ★ err 必须是【当前模式真正在用的那个误差】, 不能一律打 pos_err ——
     *   由模式表自己的 err 钩子给出, 加新模式时这个字段自动跟着走 */
    float err = foc_axis_mode_error(ax);

    hw_uart_printf("A%d %-4s arm=%c pos=%8.3f tgt=%8.3f err=%7.3f "
                   "w=%7.3f wraw=%7.3f uq=%5.2f",
                   (int)ax->id,
                   foc_axis_mode_name(ax->mode),
                   ax->armed ? 'Y' : 'n',
                   (double)foc_axis_position(ax->id),
                   (double)ax->target,
                   (double)err,
                   (double)w, (double)wraw,
                   (double)ax->uq_out);

    /* ★ 斜坡后的指令(cmd)与积分项: 没有这两个数, "减速慢"无法区分是【斜坡太慢】、
     *   【积分拖尾】还是【环跟不上】—— cmd 离 target 还远且 w 紧跟 cmd -> 斜坡;
     *   cmd 到位而 w 还在追 -> 环/反馈滞后; pv 仍很大 -> 积分退饱和拖尾。 */
    if (ax->mode == FOC_MODE_VEL)
        hw_uart_printf(" cmd=%7.3f", (double)ax->cmd);

    if (ax->mode == FOC_MODE_SYNC)
        hw_uart_printf(" src=A%d ff=%.2f/%.3f i=%.3f",
                       (int)ax->sync.master,
                       (double)(g_pos_ff_gain * (float)ax->dir * ax->ff_vel),
                       (double)((float)ax->dir * ax->ff_vel),
                       (double)ax->i_pos);

    if (ax->mode == FOC_MODE_POS && ax->pos.arrived)
        hw_uart_puts(" ARRIVED");

    hw_uart_printf(" dc=%.2f/%.2f/%.2f trip=%lu",
                   (double)ax->dc_a, (double)ax->dc_b, (double)ax->dc_c,
                   (unsigned long)ax->trips);

    /* ★ 电流环: 只有"目标 Iq"与"实际 Iq"同时在, 才看得出最内环有没有真在跟踪。
     * ★ d 轴也报: Id 不出转矩、只发热, 它偏离 0 说明电角度零点有偏差或 d 轴环没
     *   压住 —— 这两种情况从 iq/uq 上都看不出来 */
    hw_uart_printf(" iq=%+.3f/%+.3f", (double)ax->cur.iq, (double)ax->cur.iq_tgt);
    hw_uart_printf(" id=%+.3f/%+.3f", (double)ax->cur.id, (double)ax->cur.id_tgt);

    /* ★ 速度环积分项: 稳态攒到 i_lim(≈1V)顶摩擦, 要减速必须先泄掉这 1V ——
     *   "减速缓慢"的根因就在这个数上 */
    hw_uart_printf(" pv=%+.3f", (double)ax->pid_vel.iterm);

    sys_print_axis_enc(ax);

    /* ★ 行尾在这里收 —— 全行只有这一处换行。字段顺序与格式串被 _accept.py /
     *   _bench.py / _modes.py 解析: "加字段"往中间插, "结束一行"永远在最后一行 */
    hw_uart_puts("\r\n");
}

void foc_sys_print_status(void)
{
    uint8_t  slave, master;
    uint32_t hz = g_loop_hz;      /* 先快照, 打印期间它还在涨 */
    uint8_t  vmode;
    uint16_t vhz;
    uint32_t vframes, vskip;

    hw_uart_puts("---- status ----\r\n");

    if (foc_sys_sync_pair(&slave, &master))
    {
        hw_uart_printf("sync: A%d <- A%d\r\n", (int)slave, (int)master);
    }
    else
    {
        hw_uart_puts("sync: none\r\n");
    }

    /* ★ 主循环频率是"控制环还在不在转"的宏观指标, 期望值随闭环轴数变化 */
    hw_uart_printf("loop=%lu Hz  Ts_max=%lu us  damp_kd=%.3f  mod=%s\r\n",
                   (unsigned long)hz, (unsigned long)g_loop_ts_max_us,
                   (double)g_kd_pos_damp,
                   g_modulation ? "SPWM" : "SVPWM");

    /* ★★ 波形完整性 —— 看波形之前必须先看这一行 ★★
     * skip 在涨 = 实际发出帧数低于设定帧率(VOFA 的时间轴按【设定】画), 波形不
     * 代表固件真正发出去的序列, 后面所有周期读数都作废。 */
    foc_scope_stats(&vmode, &vhz, &vframes, &vskip);
    if (vmode == 0u)
    {
        hw_uart_printf("vofa=OFF frames=%lu skip=%lu\r\n",
                       (unsigned long)vframes, (unsigned long)vskip);
    }
    else
    {
        static const char *kModeName[4] = { "OFF", "A", "B", "AB" };

        hw_uart_printf("vofa=%s@%u frames=%lu skip=%lu%s\r\n",
                       kModeName[vmode & 0x03u], (unsigned)vhz,
                       (unsigned long)vframes, (unsigned long)vskip,
                       (vskip != 0u) ? "  <== WAVEFORM INCOMPLETE" : "");
    }

    sys_print_axis(&g_axis[FOC_AXIS_A]);
    sys_print_axis(&g_axis[FOC_AXIS_B]);
}
