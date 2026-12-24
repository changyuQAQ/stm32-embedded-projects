/**
 * @file    foc_align.c
 * @brief   武装与对齐: 非阻塞 3 步对齐 / 1kHz 编码器采样 / 撤防 / 同步偏置落定
 *
 * 结构: align_begin -> align_tick -> arm_finish; arm_acquire 管通电许可,
 *       arm_sample_tick 管 1kHz 采样与撤防。
 *
 * ── 这一层管的是"什么时候允许通电" ─────────────────────────────────────
 *      未武装 -> 一个电压都不加, 低频重探编码器; 对齐中(约 3 秒) -> 输出归对齐状态机;
 *      已武装 -> 每 1ms 采一次, 交控制层算一拍
 *
 * ★★ 对齐必须是非阻塞的 ★★ 一次对齐通电约 3 秒, Delay_ms 连等就是"给 B 轴对齐时 A 轴
 *   停摆 3 秒"。所以拆成三个 1 秒子步骤, 每次只查"这一秒到了没有"。
 * ★★ 五条安全规则(每条都是实测踩出来的) ★★
 *   (1) 先确认编码器应答, 没应答就不加压; (2) 磁铁必须在位; (3) 中途读失败必须【先断电
 *   再返回】; (4) 不能用"读数有无变化"判断编码器活着; (5) 方向必须【实测】判定。
 */

#include "foc_internal.h"
#include "foc_time.h"
#include "hw_uart.h"

/* align_tick() 的返回值。★ 用名字而不是裸 0/1/2: 调用点要区分"还在跑 / 好了 /
 * 失败"三种, 写成数字时"2 是失败还是完成"每次都要回去数。
 * ★ 前缀 RC_ 而不是直接叫 DONE/FAIL: 状态机里已有 FOC_ALIGN_DONE(一个状态),
 *   两者一个是"状态"、一个是"返回值", 名字太像就会读混。 */
#define ALIGN_RC_RUN    0u
#define ALIGN_RC_DONE   1u
#define ALIGN_RC_FAIL   2u

/* ============================================================================
 *  对齐第一步: 通电前的一次性检查。返回 0 = 可以开始
 * ============================================================================ */
static uint8_t align_begin(foc_axis_t *ax)
{
    uint32_t now;
    float    raw;

    /* (1) 不通电, 先确认编码器活着。此时一个电压都还没加, 任何失败都必须拦住 */
    if (enc_read_raw(ax, &raw) != 0u)
    {
        hw_uart_printf("[A%d] align ABORT: encoder no reply -> no voltage\r\n",
                       (int)ax->id);
        return 1u;
    }

    /* (1b) 磁铁必须在位。这里正要通电, 所以"读不到"也算不通过 */
    if (enc_magnet_state(ax) != FOC_MAG_OK)
    {
        hw_uart_printf("[A%d] align ABORT: no magnet -> no voltage\r\n",
                       (int)ax->id);
        return 4u;
    }

    /* (2) 对齐要重新定义"机械原点": 圈数与基准一起清 —— 全工程【唯一】该调
     *   enc_reset_track() 的地方之一(另一个是上电): 期间转子会被静止矢量搬动 */
    enc_reset_track(&ax->enc);
    (void)enc_read_raw(ax, &ax->align_pre);

    now             = foc_time_us();
    ax->align_state = FOC_ALIGN_SETTLE;
    ax->align_ts    = now;
    ax->ts_out      = now;      /* 否则首拍 Ts 是"对齐前至今" */

    hw_uart_printf("[A%d] align start (3 steps x %ums, non-blocking)\r\n",
                   (int)ax->id, (unsigned)FOC_ALIGN_STEP_MS);
    return 0u;
}

/* 对齐中途读失败/状态非法: 先断电再回 IDLE —— 带 3V 对齐矢量返回会拉住转子并持续发热 */
static uint8_t align_abort(foc_axis_t *ax)
{
    out_off(ax);
    ax->align_state = FOC_ALIGN_IDLE;
    hw_uart_printf("[A%d] align FAIL: encoder read failed -> "
                   "zero_elec NOT updated, voltage removed\r\n", (int)ax->id);
    return ALIGN_RC_FAIL;
}

/* 对齐状态机的一拍
 * @return ALIGN_RC_RUN = 还在进行, ALIGN_RC_DONE = 成功完成, ALIGN_RC_FAIL = 失败(已断电)
 * ★ 只在【步骤到点】时操作输出, 其余轮次只保持当前矢量 -> 另一个轴不受影响 */
static uint8_t align_tick(foc_axis_t *ax, uint32_t now_ts)
{
    const uint32_t step_us = (uint32_t)FOC_ALIGN_STEP_MS * 1000u;
    float   raw_now = 0.0f;
    float   d;

    switch (ax->align_state)
    {
    case FOC_ALIGN_IDLE:
        return ALIGN_RC_FAIL;

    /* ---- A. 停在 3PI/2, 让转子稳住(方向判定的起点) ---- */
    case FOC_ALIGN_SETTLE:
        (void)out_drive(ax, 0.0f, FOC_ALIGN_VOLTAGE, FOC_3PI_2, now_ts, 0.0f, 0.0f);
        if ((uint32_t)(now_ts - ax->align_ts) < step_us) return ALIGN_RC_RUN;

        if (enc_read_raw(ax, &ax->align_r0) != 0u) return align_abort(ax);

        ax->align_state = FOC_ALIGN_STEP;
        ax->align_ts    = now_ts;
        return ALIGN_RC_RUN;

    /* ---- B. 电角度前进 1.5rad, 转子会跟着走一小段机械角 ---- */
    case FOC_ALIGN_STEP:
        (void)out_drive(ax, 0.0f, FOC_ALIGN_VOLTAGE,
                        FOC_3PI_2 + FOC_ALIGN_DIR_STEP, now_ts, 0.0f, 0.0f);
        if ((uint32_t)(now_ts - ax->align_ts) < step_us) return ALIGN_RC_RUN;

        if (enc_read_raw(ax, &ax->align_r1) != 0u) return align_abort(ax);

        d = ax->align_r1 - ax->align_r0;
        if (d >  FOC_PI) d -= FOC_2PI;
        if (d < -FOC_PI) d += FOC_2PI;

        /* ★ 判定方向: 电角度前进 -> 机械角朝哪边走, 就是 dir。
         *   不动(卡住/摩擦过大)时不改 dir, 只告警: 静止矢量拉不动带载转子不代表硬件坏 */
        if (d > FOC_ALIGN_MOVE_EPS)       ax->dir =  1;
        else if (d < -FOC_ALIGN_MOVE_EPS) ax->dir = -1;
        else
        {
            hw_uart_printf("[A%d] align WARN: rotor did not move "
                           "(delta=%.4f) -> keep dir=%d\r\n",
                           (int)ax->id, (double)d, ax->dir);
        }
        hw_uart_printf("[A%d] align dir: raw %.3f -> %.3f (delta %.3f) -> dir=%d\r\n",
                       (int)ax->id, (double)ax->align_r0, (double)ax->align_r1,
                       (double)d, ax->dir);

        ax->align_state = FOC_ALIGN_BACK;
        ax->align_ts    = now_ts;
        return ALIGN_RC_RUN;

    /* ---- C. 用【已修正的 dir】重新停稳, 再取零点 ---- */
    case FOC_ALIGN_BACK:
        (void)out_drive(ax, 0.0f, FOC_ALIGN_VOLTAGE, FOC_3PI_2, now_ts, 0.0f, 0.0f);
        if ((uint32_t)(now_ts - ax->align_ts) < step_us) return ALIGN_RC_RUN;

        if (enc_read_raw(ax, &raw_now) != 0u) return align_abort(ax);

        /* ★ 用【纯表达式】算零点, 不能调 enc_elec_from_raw(): 那等于 zero_new =
         *   norm(raw*pp*dir - zero_old), 每次重新对齐都会漂 */
        ax->zero_ang = enc_zero_from_raw(ax, raw_now);

        /* ★ 零点从现在起【有效】, 之后切模式不必再烧 3 秒重算它 */
        ax->zero_valid = 1u;

        d = raw_now - ax->align_pre;
        if (d >  FOC_PI) d -= FOC_2PI;
        if (d < -FOC_PI) d += FOC_2PI;
        hw_uart_printf("[A%d] align ok: zero_elec=%.3f dir=%d "
                       "(rotor moved %.3f rad; 'no movement' is NOT a fail)\r\n",
                       (int)ax->id, (double)ax->zero_ang, ax->dir, (double)d);

        ax->align_state = FOC_ALIGN_DONE;
        ax->align_ts    = now_ts;
        return ALIGN_RC_RUN;

    /* ---- 完成: 平稳断电, 重建采样基准, 交回给武装流程 ---- */
    case FOC_ALIGN_DONE:
        (void)out_drive(ax, 0.0f, 0.0f, FOC_3PI_2, now_ts, 0.0f, 0.0f);

        /* ★★ 这一步必须有时间上限, 不能只靠"降到 0 就退出" ★★
         *  斜率步长是 SLEW*Ts, 空闲时 Ts 可能只有几微秒, 每轮只降 0.1mV, 3V 要走几万轮
         *  (实测"日志早打完但 al 一直是 4/ok 不涨", 且间歇性)。加 100ms 上限到点硬切:
         *  此时矢量已衰减、电流很小, 而"卡死"不可接受。 */
        if (ax->uq_out > 0.001f || ax->ud_out > 0.001f)
        {
            if ((uint32_t)(now_ts - ax->align_ts) < 100000u) return ALIGN_RC_RUN;

            out_off(ax);
        }

        /* ★ 只清【测速窗口】, 不重置圈数与基准: 对齐期转子的位移是真实位移, 圈数应连续;
         *   在这里调 enc_reset_track() 会让同步从机算错偏置、位置零点跟着漂 */
        enc_win_reset(&ax->enc);

        /* ★ 必须重取时间戳: 对齐已过去 3 秒, 沿用入口 now_ts 会算出无符号回绕的 dt */
        ax->enc.last_ts  = foc_time_us();
        ax->enc.probe_ts = ax->enc.last_ts;
        ax->enc.track_ts = ax->enc.last_ts;
        ax->enc.live     = 1u;
        return ALIGN_RC_DONE;

    default:
        /* 非法状态属于内部一致性错误: 先撤压, 再回到可重试的 IDLE。 */
        out_off(ax);
        ax->align_state = FOC_ALIGN_IDLE;
        ax->armed       = 0u;
        hw_uart_printf("[A%d] align ABORT: invalid state -> output off\r\n",
                       (int)ax->id);
        return ALIGN_RC_FAIL;
    }
}

/* ============================================================================
 *  武装完成那一刻建立同步偏置 —— 只建立【一次】, 掉线重连不许重建
 *
 * ★ 旧行为: 只要这次武装时 pending 置位就重算偏置, 而掉线【撤防 -> 重新武装】时 pending
 *   可能仍是 1, 偏置被重新对齐到"现在", 相位关系被重置。修法: 须"还没有效偏置"才重建。
 * ============================================================================ */
static void arm_sync(foc_axis_t *ax)
{
    foc_axis_t *m;

    if (ax->mode != FOC_MODE_SYNC || !ax->sync.pending) return;

    m = foc_axis_get(ax->sync.master);

    if (!ax->sync.off_valid)
    {
        if (m) ax->sync.off = ax->enc.total - m->enc.total;
        ax->sync.off_valid = 1u;
        hw_uart_printf("[A%d] SYNC offset settled: %.4f rad\r\n",
                       (int)ax->id, (double)ax->sync.off);
    }

    /* ★ 无论是否新建, 起点都必须等于从机当前位置, 否则第一拍用旧目标算出假误差 */
    ax->sync.pending = 0u;
    ax->sync.in_db   = 0u;
    ax->sync.tgt     = ax->enc.total;

    /* ★ 前馈/积分在武装完成时重新起步: 武装期间转子被对齐矢量拉过, 之前攒的都无意义 */
    ax->ff_vel    = 0.0f;
    ax->i_pos     = 0.0f;
    ax->tgt_valid = 0u;
    ax->prev_tgt  = ax->enc.total;
    ax->tgt_ts    = foc_time_us();
    ax->traj_valid = 0u;
    ax->traj_vel   = 0.0f;
    ax->traj_ts    = ax->tgt_ts;
}

/* ============================================================================
 *  武装完成后的收尾: 清环 -> 建位置零点 -> 允许通电(唯一入口: arm_acquire)
 * ============================================================================ */
void arm_finish(foc_axis_t *ax, uint32_t now_ts)
{
    ctl_reset_loops(ax);        /* 与切模式同一套: 增益装配 + 清积分 + 低通归零 */

    /* ★★ 测速窗口必须整个清掉 ★★ 对齐期间转子被静止矢量拉动过, 窗口里还留着那段时间的
     * 角度样本; 不清则武装后第一拍会算出"3 秒平均位移 / 20ms 窗口"—— 实测 -30 rad/s 这种
     * 假速度, 位置环会朝反方向打一记。窗口是纯估计量, 清掉没有副作用。 */
    enc_win_reset(&ax->enc);

    ax->uq_cmd = 0.0f;
    ax->uq_out = 0.0f;
    ax->ud_cmd = 0.0f;
    ax->ud_out = 0.0f;
    ax->ang    = enc_elec_from_raw(ax, ax->enc.last);
    ax->ts_out = now_ts;
    ax->ts_ramp = now_ts;
    ax->new_sample = 1u;         /* 让下一轮立刻算一次, 不用等 1ms */
    ax->enc.fail_run = 0u;
    ax->enc.track_ts = now_ts;
    ax->enc.live     = 1u;

    /* ★★ 武装后必须从 uq=0 重新把指令"爬"上来 ★★ cmd 清 0, 按 FOC_TARGET_ACCEL 爬到
     * target; 否则第一拍 cmd 就等于 target 而 vel 刚清 0, 误差 = 整个目标值, 乘 Kp 立刻
     * 给出大 Uq(实测 w 冲到 11.5 rad/s)。★ 与"停机时 Uq 归零"同一原则: 指令不许突变。 */
    ax->cmd = 0.0f;

    /* ★★ 位置零点只在【首次武装】时建立, 重新武装不能搬它 ★★
     * 编码器偶发坏值 -> 撤防 -> 重新武装; 若把零点重设成"此刻的 total", 后果正是"像重新
     * 上电": 坐标搬到现在、位置目标失效、从机绝对位置平移(foc_axis_reset 会清 zero_set)。 */
    if (!ax->pos.zero_set)
    {
        ax->pos.zero     = ax->enc.total;
        ax->pos.zero_set = 1u;
    }
    ax->pos.arrived  = 0u;
    ax->pos.arrive_n = 0u;
    ax->pos_err      = 0.0f;

    ax->armed = 1u;

    arm_sync(ax);

    /* ★ 每次武装都挂上零漂重标: 首次进入 VEL 空转态时自动采 512 拍, 靠人记得敲 'T ct' 迟早漏 */
    cur_trim_arm(ax->id);

    hw_uart_printf("[A%d] armed (encoder ok + aligned) -> loop active\r\n",
                   (int)ax->id);
}

/* ============================================================================
 *  武装: 1 = 可通电, 0 = 本轮不加电压(编码器未应答 / 正在对齐)
 * ============================================================================ */
uint8_t arm_acquire(foc_axis_t *ax, uint32_t *pnow)
{
    uint32_t now_ts = *pnow;
    float    raw;

    if (ax->armed) return 1u;

    /* ---- 对齐进行中: 不重探, 只推进状态机(不阻塞) ----
     * ★★ 这段【绝对不能在入口把 uq_out 清 0】★★ 对齐靠 out_drive() 给 3V 静止矢量把转子
     *   拉住, 而 uq_out 是带斜率累加上去的; 每轮先清 0 会把累加抹掉(实测占空比恒 0.50,
     *   报 "rotor did not move", 而编码器和电机都是好的)。 */
    if (ax->align_state != FOC_ALIGN_IDLE)
    {
        uint8_t r = align_tick(ax, now_ts);

        if (r == ALIGN_RC_RUN) return 0u;                       /* 还在对齐 */
        if (r == ALIGN_RC_FAIL) { ax->align_state = FOC_ALIGN_IDLE; return 0u; }

        /* ★★ 这里必须把状态机复位成 IDLE ★★ align_tick(DONE) 每次都返回 1, 若状态留着
         * DONE, 每次进来都会重走完成分支 -> arm_finish 反复调用 -> enc.last_ts 被一遍遍刷新
         * -> 编码器再也不采样(实测打了 "armed" 但 ok 不涨、pos 恒 0)。 */
        ax->align_state = FOC_ALIGN_IDLE;
        arm_finish(ax, foc_time_us());
        *pnow = foc_time_us();
        return 1u;
    }

    /* 未武装且不在对齐: 一个电压都不加 */
    ax->uq_cmd = 0.0f;
    ax->uq_out = 0.0f;
    ax->ud_cmd = 0.0f;
    ax->ud_out = 0.0f;

    /* ---- 未武装时不能每轮都读编码器 ----
     * 一次失败读要走满 I2C 超时(~5ms)。重探周期按"有没有人在等这个位置"分级。 */
    {
        uint32_t probe = ctl_is_sync_master(ax) ? FOC_ENC_PROBE_MASTER_US
                                                : FOC_ENC_PROBE_US;

        if ((uint32_t)(now_ts - ax->enc.probe_ts) < probe) return 0u;
        ax->enc.probe_ts = now_ts;
    }

    /* A1. 编码器是否应答(不通电) */
    if (enc_read_raw(ax, &raw) != 0u)
    {
        /* ★ 读失败先【救总线】再等下一轮: F4 的 I2C 卡在 BUSY/AF 是【粘住】的, 不清就一直坏 */
        enc_bus_recover(ax, now_ts);

        if ((uint32_t)(now_ts - ax->enc.notice_ts) > 2000000u)
        {
            ax->enc.notice_ts = now_ts;
            hw_uart_printf("[A%d] waiting: encoder no reply -> this motor "
                           "stays OFF (bus recovered)\r\n", (int)ax->id);
        }
        return 0u;
    }

    /* A2. 编码器应答了: 建立测速窗口基准
     * ★ 这里【不】调 enc_reset_track(): 那会清 total, 而其连续性被同步目标和位置零点依赖 */
    enc_win_reset(&ax->enc);
    ax->enc.total     = enc_angle_from_raw(&ax->enc, raw);
    ax->enc.last_ts   = now_ts;
    ax->enc.notice_ts = now_ts;
    ax->enc.fail_run  = 0u;
    ax->enc.track_ts  = now_ts;
    ax->enc.live      = 1u;
    ax->new_sample    = 0u;

    /* ---- ★★ 零点仍有效 -> 跳过 3 秒对齐(省 3.26s 白等), 直接武装 ★★ ----
     * 换来的只是一个已知数(零点只取决于 pp/dir/磁铁安装)。★ 仍要检查磁铁: 脱落或移位后
     * AS5600 照样读数(读的是别的磁场), 看着正常但电角度错 -> 满压不转/乱抖且不报错。 */
    if (ax->zero_valid)
    {
        uint8_t ms = enc_magnet_state(ax);

        /* ---- 读失败: 【不表态】---- 保持现状(不武装、不加压), 下次重探再看。
         * ★ 绝不在这里作废 zero_valid —— 那会换来一次 3 秒对齐 + total 清零, 现场就是
         *   "突然复位、转子被拉到固定位置、从机跟着转一圈"。 */
        if (ms == FOC_MAG_NOBUS)
        {
            out_off(ax);
            return 0u;
        }

        /* ---- 读到 MD=0: 数够次数才认 ---- 单次 MD=0 也可能来自瞬时错误值;
         * 取 5 次(重探最快 50ms 一次 => 250ms 下结论) */
        if (ms == FOC_MAG_ABSENT)
        {
            if (ax->enc.mag_run < 0xFFFFu) ax->enc.mag_run++;

            if (ax->enc.mag_run >= FOC_MAGNET_FAIL_LIMIT)
            {
                hw_uart_printf("[A%d] re-arm ABORT: no magnet (%u consecutive "
                               "reads) -> zero invalid, no voltage\r\n",
                               (int)ax->id,
                               (unsigned)ax->enc.mag_run);
                ax->zero_valid = 0u;    /* 磁铁真没了: 零点作废, 下次完整对齐 */
            }
            out_off(ax);
            return 0u;
        }

        ax->enc.mag_run = 0u;           /* MD=1: 计数清零(必须连续才有效) */
        arm_finish(ax, now_ts);
        *pnow = foc_time_us();
        return 1u;
    }

    /* 零点无效: 走一次完整对齐(下一轮开始推进状态机) */
    if (align_begin(ax) != 0u)
    {
        out_off(ax);
        return 0u;
    }
    return 0u;
}

/* ============================================================================
 *  1kHz 编码器采样: 1 = 正常, 0 = 已撤防(调用方必须立刻返回且不加电压)
 *
 * ★★ 这里用的是【非阻塞读】★★ 阻塞读在 100kHz 上要 490us, 两轴串起来 980us/ms, 主循环
 *   只剩 ~1kHz; 改成"发起 -> 让出 CPU -> 收结果"后两笔在各自总线同时进行(节拍不变)。
 * ============================================================================ */

/* 一笔采样落地。ok=0 时走失败路径(计数 -> 救总线 -> 连续超限撤防) */
static uint8_t sample_consume(foc_axis_t *ax, uint32_t now_ts, uint8_t ok, float raw)
{
    if (ok)
    {
        ax->enc.fail_run = 0u;
        ax->enc.total    = enc_angle_from_raw(&ax->enc, raw);
        ax->enc.vel_raw  = enc_velocity_windowed(&ax->enc, ax->enc.total, now_ts);
        ax->enc.vel      = foc_lpf_step(&ax->lpf_vel, ax->enc.vel_raw);
        ax->ang          = enc_elec_from_raw(ax, raw);
        ax->new_sample   = 1u;
        ax->trace.tick   = 1u;      /* 新的 1kHz 样本: 录波可以记一笔了 */
        cur_trim_tick(ax);          /* 零漂重标也只认这一拍 */
        return 1u;
    }

    /* ★ 读失败时不能用"角度没变"算速度。按失败次数计数, 连续超限就撤防并停机; 每次失败
     *   都顺手救一次总线(内部限流), 不能等"撤防那一刻"才救 —— 那 8 拍全是白读。 */
    if (enc_fail_tick(ax, now_ts))
    {
        ax->armed = 0u;             /* ★ 不清对齐结果: 掉线不等于零点失效 */
        /* ★★ 让重探【立刻】发生 ★★ 修复前实测: 判掉线后 age 冲到 1.7s */
        ax->enc.probe_ts = now_ts - FOC_ENC_PROBE_US;
        hw_uart_printf("[A%d] encoder read failed -> disarmed, voltage "
                       "removed (will re-check automatically)\r\n", (int)ax->id);
        out_off(ax);
        return 0u;
    }
    return 1u;
}

uint8_t arm_sample_tick(foc_axis_t *ax, uint32_t now_ts)
{
    float   raw = 0.0f;
    uint8_t r;

    /* ---- 1. 有一笔读在总线上: 只收结果, 不发新的 ---- */
    if (ax->enc.rx_pend)
    {
        r = enc_read_poll(ax, &raw);

        /* 还没回来: 本拍沿用上一拍的角度/速度, 主循环继续干别的 */
        if (r == 2u) return 1u;

        ax->enc.rx_pend = 0u;

        /* ★ 用【结果时刻】而非入口时间: 结果晚约 490us 到, 用入口时间会把测速窗 dt 算短 0.5ms */
        return sample_consume(ax, foc_time_us(), (uint8_t)(r == 0u), raw);
    }

    /* ---- 2. 到采样点才发下一笔 ---- */
    if ((uint32_t)(now_ts - ax->enc.last_ts) < FOC_ENC_PERIOD_US)
        return 1u;                  /* 还没到采样点: 沿用上次的角度/速度 */

    ax->enc.last_ts = now_ts;

    if (enc_read_begin(ax) == 0u)
    {
        ax->enc.rx_pend = 1u;
        return 1u;                  /* 请求已发, 下一轮收结果 */
    }

    /* 发起就失败(故障注入 / 总线忙): 当场按失败处理 */
    return sample_consume(ax, now_ts, 0u, 0.0f);
}
