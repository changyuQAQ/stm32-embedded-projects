/**
 * @file    foc_control.c
 * @brief   四个模式的每拍实现: 停止 / 速度 / 位置 / 同步
 *
 * ── 数据流 ──────────────────────────────────────────────────────────────
 *      arm_sample_tick() 每 1ms 给出新的 total / vel / ang (foc_align.c)
 *      本文件: 目标 -> 误差 -> (P / I / 前馈) -> [Ud,] Uq
 *      out_drive()  唯一输出口 (foc_output.c): 热保护 -> 斜率 -> 调制
 *
 * ★★ 采样点之间【不重算任何环】★★
 *   主循环几十 kHz 而控制环 1kHz; 采样点之间若也调 PID/前馈/积分, 积分项会以几十倍
 *   频率累加, 一拍即顶限幅。新样本之间只保持上一拍输出(ctl_hold_output), 热保护与
 *   斜率仍照常(out_drive 内) —— "保持"不等于绕过保护。
 */

#include "foc_internal.h"
#include "foc_time.h"
#include "hw_uart.h"

/* ============================================================================
 *  环增益装配 —— 唯一出口
 *
 * ★ 上电/武装/复位/刷新/切模式都从这里取增益, 别再各抄一遍: 少抄一处不报错, 只表现
 *   为"从某个入口进来以后行为不一样"。
 * ★ 位置环 Ki 恒为 FOC_POS_KI(0): 对象里已有积分器(速度积分得到位置), 再加是双重
 *   积分; 消静摩擦残差走受限积分(pos_integral)。
 * ★ 只 set_gains, 【不清积分】: 在线改增益不该打断环的稳态。
 * ============================================================================ */
void ctl_apply_gains(foc_axis_t *ax)
{
    foc_pid_set_gains(&ax->pid_vel, g_kp_vel, g_ki_vel, g_kd_vel);
    foc_pid_set_gains(&ax->pid_pos, g_kp_pos, FOC_POS_KI, FOC_POS_KD);

    /* 只改 tf, 保留滤波器的当前输出 y, 所以切换瞬间不产生跳变 */
    if (ax->lpf_vel.tf != g_vel_lpf_tf) ax->lpf_vel.tf = g_vel_lpf_tf;
}

/* ============================================================================
 *  环实例复位 —— 切模式 / 武装完成 / 上电 共用的唯一装配点
 *
 * ★ 与 ctl_apply_gains 分工: 那个只"灌增益、不动积分"(在线调参用), 这个连积分
 *   一起清(要开始新的一段控制之前用)。
 * ★ 原先"切模式"(foc_axis_reset)与"武装完成"(arm_finish)各抄一遍这六行。少抄
 *   一处不会报错, 只会表现成"从某个入口进来以后行为不一样" —— 正是本工程反复
 *   强调要消灭的那类缺陷, 所以收敛到一处。
 * ★ 这里【不动】编码器状态 / 位置零点 / 同步偏置: 那三样各有自己的生命周期,
 *   混进来就会变成"切个模式把位置搬走"。
 * ============================================================================ */
void ctl_reset_loops(foc_axis_t *ax)
{
    foc_pid_reset(&ax->pid_vel);
    foc_pid_reset(&ax->pid_pos);
    ctl_apply_gains(ax);
    foc_lpf_reset(&ax->lpf_vel, 0.0f);
    foc_lpf_reset(&ax->lpf_ff,  0.0f);
    cur_config(ax, 0u);
}

/* ============================================================================
 *  POS 指令轨迹(POS 专用, SYNC 不走) —— 限速 + 限加速的参考
 *
 * 阶跃目标 + 纯 P 没有速度上限: 实测 0.1rad 行程峰值 5.16 rad/s, 加轨迹后 1.56。
 *   ① 按剩余距离提前减速 v_allow = sqrt(2*a*|剩余|): 任何行程都"以 a 减到 0 时正好
 *      停在目标上"(短行程退化成三角形, 长行程出现匀速段)。
 *   ② 每拍速度只按 ±a*Ts 逼近目标速度, 故加速度永不超过 a —— 含目标反号那一刻。
 *   ③ 按真实时间积分(主循环会被 I2C/串口拉长); 固定 1ms 等于偷偷放大加速度上限。
 * ★ 到达时把参考【钉】在目标上, 否则规划会以 a 的步长在目标附近来回蹭。
 * ★ traj_valid=0 时从【当前实际位置】起步、速度归零。
 * ============================================================================ */
static float traj_step(foc_axis_t *ax, float goal, uint32_t now_ts)
{
    float ts, err, v_allow, v_des, dv, astep, a;

    ts = foc_time_dt(now_ts, ax->traj_ts);
    if (ts < 0.0f || ts > 0.05f) ts = 0.001f;
    ax->traj_ts = now_ts;

    if (!ax->traj_valid)
    {
        ax->traj_pos   = ax->enc.total;     /* 从脚下起步, 不制造跳变 */
        ax->traj_vel   = 0.0f;
        ax->traj_valid = 1u;
    }

    a = g_pos_traj_acc;
    if (a < 0.1f) a = 0.1f;

    err = goal - ax->traj_pos;

    if (err < 1e-4f && err > -1e-4f &&
        ax->traj_vel < 0.02f && ax->traj_vel > -0.02f)
    {
        ax->traj_pos = goal;
        ax->traj_vel = 0.0f;
        return goal;
    }

    v_allow = sqrtf(2.0f * a * ((err < 0.0f) ? -err : err));
    if (v_allow > g_pos_traj_vmax) v_allow = g_pos_traj_vmax;
    v_des = (err >= 0.0f) ? v_allow : -v_allow;

    dv    = v_des - ax->traj_vel;
    astep = a * ts;
    if (dv >  astep) dv =  astep;
    if (dv < -astep) dv = -astep;
    ax->traj_vel += dv;

    ax->traj_pos += ax->traj_vel * ts;
    return ax->traj_pos;
}

/* ============================================================================
 *  目标速度(前馈用)的差分估计 —— POS / SYNC 共用
 *
 * 必须由【目标位置】差分得到, 不能用实测速度: 实测带 ±0.077rad/s 量化抖动又在闭环
 * 内, 会形成噪声通路。按真实时间算; 第一拍只落基准; 单拍限幅 + 一阶低通。
 * ============================================================================ */
static void track_target_vel(foc_axis_t *ax, float tgt, uint32_t now_ts)
{
    float dt, v;

    if (!ax->tgt_valid)
    {
        ax->ff_vel    = 0.0f;
        ax->prev_tgt  = tgt;
        ax->tgt_ts    = now_ts;
        ax->tgt_valid = 1u;
        return;
    }

    dt = foc_time_dt(now_ts, ax->tgt_ts);
    if (dt > 0.0001f && dt < 0.05f)
    {
        v = (tgt - ax->prev_tgt) / dt;
        v = foc_clamp(v, -FOC_FF_VMAX, FOC_FF_VMAX);
        ax->ff_vel += (v - ax->ff_vel) * FOC_FF_ALPHA;
    }
    else
    {
        /* 间隔异常(掉线恢复/阻塞): 这一拍的速度不可信, 衰减而不是沿用旧值 */
        ax->ff_vel *= 0.5f;
    }

    ax->prev_tgt = tgt;
    ax->tgt_ts   = now_ts;
}

/* ============================================================================
 *  受限积分(消静摩擦残差) —— POS / SYNC 共用
 *
 * 前馈解决"动起来时的滞后", 停下后还剩固定偏移: 静摩擦让转子差一点才动, P 项的小电
 * 压不足以克服, 于是停在 err ≈ friction/Kp 处。
 * ★ 这里敢加 I(而位置环 PID 的 Ki 必须是 0)是结构不同: 那是【串级内环】, 对象里已有
 *   积分器; 这里是【单环纯 P + 一个限幅很小的积分项】。
 * ★ 限幅是安全阀: 只够"消掉摩擦那一截", 主导不了输出, 也顶不住转子(顶住=直流励磁)。
 * ★★ 死区内必须【把积分泄放掉】(不能清 0 —— 那会丢掉静摩擦补偿) ★★
 *   根因: 死区内误差当 0, 积分冻住, 但冻住的电压照样加在电机上; 超过静摩擦后转子被推出
 *   死区 -> P 接手 -> 冲过目标 -> 误差反号 -> 再进死区, 积分又冻在新值(实测 9 次里 6 次
 *   |i| 卡在 0.05~0.240V)。修法: 死区内每拍衰减 + 输出侧夹到 3%, 持续出力降到 0.12V 以
 *   下(维持转动要 0.25V), 极限环的充电通路被切断。
 * @param is_sync 1 = 同步环: 死区外上限也只有 3%(0.12V) —— 同步必须靠库仑前馈出力,
 *                积分只留着啃最后的静摩擦残差; POS 是 6%(0.24V), 它没有前馈可借。
 * ============================================================================ */
static float pos_integral(foc_axis_t *ax, float err, float i_gain,
                          uint8_t is_sync, uint8_t in_deadband)
{
    const float ilim = (is_sync ? FOC_POS_I_DEAD_FRAC : FOC_POS_I_FRAC)
                       * g_voltage_limit;
    const float dlim = FOC_POS_I_DEAD_FRAC * g_voltage_limit;

    if (i_gain <= 0.0f) return 0.0f;

    if (in_deadband)
    {
        ax->i_pos *= FOC_POS_I_HOLD_DECAY;
        ax->i_pos  = foc_clamp(ax->i_pos, -dlim, dlim);
    }
    else
    {
        ax->i_pos += i_gain * err;
        ax->i_pos  = foc_clamp(ax->i_pos, -ilim, ilim);

        /* ★ 误差反号时积分必须能【退】, 否则退饱和慢, 表现为过冲拖尾 */
        if ((err > 0.0f && ax->i_pos < 0.0f) ||
            (err < 0.0f && ax->i_pos > 0.0f))
        {
            ax->i_pos *= 0.9f;
        }
    }

    return ax->i_pos;
}

/* ============================================================================
 *  库仑摩擦前馈 —— 治"低速顿挫/跳跃"的那一份出力
 *
 * 纯 P 要出力必须先有误差, 而 |err| < 摩擦/Kp ≈ 0.6~0.8 rad/s 时 P 项推不动
 * -> 积分攒够 -> 挪一下 -> 过头 -> 再攒, 就是顿挫。细节都是实测逼出来的:
 *   ① 定向取【指令】: 取实测时低速段前馈斜率 Fc/WSIGN(1.0) > 速度环 Kp(0.4),
 *      净速度反馈变正 -> 反阻尼 -> 极限环放大。
 *   ② 淡出项只看【慢】速度: VEL 传 lpf_ff(固定 0.15s), SYNC 传目标速度 ff_vel。
 *      两个来源都看不见低速纹波 —— 这条前馈因此没有"快速度"反馈通路, 不会变成
 *      负阻尼支路。★ 曾经直接拿反馈当淡出输入(0.15s 低通时代的遗留): 反馈一快
 *      就与制动项反相, 台架直接甩到 ±39 rad/s。
 *   ③ 线性斜坡而非 sign(): 过零连续。④ 高速段归零。
 * ★ 无状态: 模式切换/武装时无需重置, 也就没有"残留旧值"那类坑。
 * ============================================================================ */
static float friction_ff(float w_cmd, float w_fade)
{
    float aw, bump, sgn;

    /* 任一参数为 0 都让这一项失去意义(wsign=0 还会除零), 整体关掉 */
    if (g_vel_ff_fric  <= 0.0f ||
        g_vel_ff_wsign <= 0.0f ||
        g_vel_ff_wfade <= 0.0f) return 0.0f;

    sgn = foc_clamp(w_cmd / g_vel_ff_wsign, -1.0f, 1.0f);
    if (sgn == 0.0f) return 0.0f;           /* 指令为 0(停机/过零中): 不出力 */

    aw = foc_abs(w_fade);
    if (aw >= g_vel_ff_wfade) return 0.0f;
    bump = 1.0f - aw / g_vel_ff_wfade;

    return g_vel_ff_fric * bump * sgn;
}

/* ============================================================================
 *  反电动势前馈: uq += k1*w + k2*w|w| + b*sgn(w) —— 治"转速设定值追不上"
 *
 *   ① 取 cmd 不取实测 w: 取实测等于又接一条反馈, 低速段斜率超过 Kp 会放大极限环。
 *   ② 二次项写 |w|*w 而非 w*w: 必须保持【奇函数】, 否则反转时前馈方向不跟着翻。
 *   ③ 0~MIN_W 线性淡入防直流励磁; ★ 开环量不过 PID, 不改环路增益/相位(故在限幅之外)。
 * ============================================================================ */
static float bemf_ff(uint8_t id, float w_cmd)
{
    float aw, gate, sgn;

    aw = foc_abs(w_cmd);
    if (aw < 1e-4f) return 0.0f;

    sgn  = (w_cmd < 0.0f) ? -1.0f : 1.0f;
    gate = (aw < FOC_BEMF_FF_MIN_W) ? (aw / FOC_BEMF_FF_MIN_W) : 1.0f;

    return gate * (g_bemf_ff_k1[id] * w_cmd
                 + g_bemf_ff_k2[id] * aw * w_cmd
                 + g_bemf_ff_b[id]  * sgn);
}

/* ============================================================================
 *  位置/同步共用的【单环纯 P】
 *
 * 串级实测会在目标附近持续来回晃、Uq 顶 -1.44V 不放: 速度内环的 0.15s 低通让阻尼来
 * 得太晚; 内环 Ki 在"目标速度≈0 但实测有量化噪声"时慢慢攒成持续电压; 外环还要过一
 * 道路径更长的斜率限制。
 * @param pos_target 最终目标(到位判据/上报用)
 * @param loop_tgt   环实际跟的参考(【超前】于转子, 用它判到位会停半路)
 * @param deadband   POS 传 0(目标明确); SYNC 传死区
 * @param i_gain     POS 用 g_pos_i_gain, SYNC 用 g_sync_i_gain(默认 0)
 *
 * ★★ 三处 SYNC 专属前馈(速度/库仑/齿槽)统一由 is_sync 门控, 判据只取【模式】 ★★
 *   曾经用 deadband>0 兼职判断: 后果是现场把死区改成 0 时, 速度前馈那一条留了下来、
 *   另外两条被静默关掉 —— 用户只是不想设死区, 却顺手废掉了两个前馈, 且没有任何提示。
 */
static void run_position_p(foc_axis_t *ax, float pos_target,
                           float loop_tgt, float deadband, float i_gain,
                           uint32_t now_ts)
{
    hw_phase_t ph = hw_adc_phase(ax->id);
    float   err, uq, damp;
    float   ff_vel = (float)ax->dir * ax->ff_vel;   /* 用户坐标系的目标速度 */
    uint8_t in_deadband = 0u;
    const uint8_t is_sync = (uint8_t)((ax->mode == FOC_MODE_SYNC) ? 1u : 0u);

    /* Iq/Id 读数(诊断/上报用, 不参与本环控制): 位置环是纯电压环, 算它只为让上位机
     * 在 POS/SYNC 下看到真实电流; 没有电流目标, 故 iq_tgt 记 0(界面显示 "--") */
    cur_track_idq(ax, ph.ia, ph.ib);
    ax->cur.iq_tgt = 0.0f;

    /* 位置误差: 先算传感器坐标系, 再乘 dir 换到用户坐标系 —— 上报的 pos/target 都是
     * 用户坐标系, 口径不一致会让"误差"的符号和幅值都失去意义 */
    err         = (float)ax->dir * (loop_tgt   - ax->enc.total);
    ax->pos_err = (float)ax->dir * (pos_target - ax->enc.total);

    /* 死区 + 施密特滞回(防边界抖动): 进入门限 = db * 0.85, 退出门限 = db * 1.15。
     * 硬死区把误差当 0(不是切断输出); g_sync_soft_db > 0 时改成【软死区】。
     * ★ in_deadband 单独留标志而不是靠 err==0 事后判断: POS(deadband=0) 时 err 也
     *   可能恰好为 0, 那【不是】"在死区内"(它还要决定积分是"衰减"还是"累加")。 */
    if (deadband > 0.0f)
    {
        float aerr     = foc_abs(err);
        float enter_th = deadband * FOC_SYNC_DB_ENTER_FRAC;
        float exit_th  = deadband * FOC_SYNC_DB_EXIT_FRAC;

        if (ax->sync.in_db)
        {
            if (aerr >= exit_th) ax->sync.in_db = 0u;
        }
        else
        {
            if (aerr <= enter_th) ax->sync.in_db = 1u;
        }

        if (ax->sync.in_db)
        {
            in_deadband = 1u;

            if (g_sync_soft_db > 0.0f) err *= g_sync_soft_db;   /* 软死区: 保留刚度 */
            else                       err  = 0.0f;             /* 硬死区: 原行为 */
        }
    }
    else
    {
        ax->sync.in_db = 0u;
    }

    /* ① P 项 */
    uq = foc_pid_step(&ax->pid_pos, err, g_voltage_limit);

    /* ② D 项(阻尼): 与转速反向, 压低速跳跃与到位来回抖(低速时位置误差是量化台阶,
     * 出力是一串脉冲)。★ 用【未滤波】的 20ms 加窗速度: 再低通只会让阻尼滞后 */
    if (g_kd_pos_damp > 0.0f)
    {
        damp = -g_kd_pos_damp * ((float)ax->dir * ax->enc.vel_raw);
        uq  += damp;
    }

    /* ③ 速度前馈 + ③b 库仑摩擦前馈 —— ★ 只给 SYNC 开 ★
     * ★ 同步前馈速度连续死区(g_sync_ff_dz): 主机静止时 ±1 码差分经 0.2 低通仍可达 ±0.31 rad/s,
     *   先减去噪声底后再送入粘性/库仑前馈, 消除静止锁定期间的误触发震颤。 */
    if (is_sync)
    {
        float ff_v = ff_vel;

        if (g_sync_ff_dz > 0.0f)
        {
            if (ff_v > g_sync_ff_dz)       ff_v -= g_sync_ff_dz;
            else if (ff_v < -g_sync_ff_dz) ff_v += g_sync_ff_dz;
            else                           ff_v  = 0.0f;
        }

        if (g_sync_ff_scale > 0.0f && g_pos_ff_gain > 0.0f && ff_v != 0.0f)
        {
            uq += g_sync_ff_scale * g_pos_ff_gain * ff_v;
        }

        uq += g_sync_ff_scale * friction_ff(ff_v, ff_v);
    }

    /* ④ 受限积分 */
    if (i_gain > 0.0f)
    {
        uq += pos_integral(ax, err, i_gain, is_sync, in_deadband);
    }

    /* ⑤ 齿槽补偿(按机械角前馈) —— 只给 SYNC: 齿槽是转角的函数, 位置反馈天生滞后,
     * 这份扰动只能靠前馈抵消; 表未装/未标定时本项恒为 0。
     * ★ POS 暂不开: POS 是"冲到一点再原地保持", 增益/门控都要重标, 且到位本身有概率
     *   性粘滑, 会把这个小效应完全盖住。 */
    if (is_sync)
    {
        uq += cog_comp(ax);
    }

    ax->uq_cmd = foc_clamp(uq, -g_voltage_limit, g_voltage_limit);
    (void)out_drive(ax, 0.0f, ax->uq_cmd, ax->ang, now_ts, ph.ia, ph.ib);
}

/* ============================================================================
 *  非采样拍: 用当前相电流把上一拍的输出再施加一次(不重算环)
 * ============================================================================ */
void ctl_hold_output(foc_axis_t *ax, uint32_t now_ts, float uq)
{
    hw_phase_t ph = hw_adc_phase(ax->id);

    /* ★ 只有"VEL 模式 + 电流环开着"才保持 d 轴分量: 别的路径上 ud_cmd 可能是上一个模
     *   式留下的残值, 而这里每轮都被调用, 任其施压就是"切模式后莫名发热"; 判据集中于此。
     * ★★ 必须把 ud 一起保持 ★★ 原来这里 ud ≡ 0, 接上 d 轴后是【静默失效】: 主循环
     *   几十 kHz、电流环 1kHz, 两次样本之间几十次保持都在把 ud_out 往 0 拉, 而新样本
     *   每 1ms 才推回同样量级的一步 —— ud_out 永远到不了 PID 要的值(id_ref 设 0.1A,
     *   Id 稳在 0.005A 且不报错)。 */
    float ud = (ax->mode == FOC_MODE_VEL && g_cur_loop_on) ? ax->ud_cmd : 0.0f;

    (void)out_drive(ax, ud, uq, ax->ang, now_ts, ph.ia, ph.ib);
    trace_capture(ax);
}

/* ============================================================================
 *  该轴是否正在给别的轴当同步主机 —— 决定停止态要不要 1kHz 跟踪位置(它的位置就是
 *  从机的目标)。"一份状态一个来源": 查 sync.master, 不另开系统级状态。
 * ============================================================================ */
uint8_t ctl_is_sync_master(const foc_axis_t *ax)
{
    uint8_t i;

    for (i = 0u; i < FOC_AXIS_NUM; i++)
    {
        if (g_axis[i].mode == FOC_MODE_SYNC && g_axis[i].sync.master == ax->id)
            return 1u;
    }
    return 0u;
}

/* ============================================================================
 *  STOP: 不闭环, 不锁定, 也不加电压
 *
 * ★ 停止态仍读编码器位置, 但【频率按用途分级】(实测调出来的): 两轴都按 1kHz 读会把
 *   主循环压到 3.8kHz; 分级依据是"这个位置有没有人在等": 当【同步主机】时从机的目标
 *   就是它的实时位置, 必须 1kHz; 否则(纯显示)50Hz 足够。
 * ★★ 掉线恢复: 读失败 -> 立刻救总线(限流) -> 连续 8 次才判 live=0 -> 按【主机 50ms /
 *   其它 500ms】重探 -> 读到即 live=1 并清计数。与 arm_sample_tick 走同一段失败处理。
 * ============================================================================ */
void ctl_run_stop(foc_axis_t *ax, uint32_t now_ts)
{
    uint32_t period;
    float    raw;
    uint8_t  is_master = ctl_is_sync_master(ax);

    /* ---- 输出保持断电(零矢量): ★ 判据看 |uq_out| 而不是 > 0 —— 停机时 uq_out 是【负
     * 的】, 只判正向会让收尾永不执行, 最后一次矢量挂在 CCR 上(纯发热静磁矢量) */
    if (foc_abs(ax->uq_out) > 1e-4f || foc_abs(ax->ud_out) > 1e-4f ||
        ax->uq_cmd != 0.0f || ax->ud_cmd != 0.0f)
    {
        ax->uq_cmd = 0.0f;
        ax->ud_cmd = 0.0f;
        (void)out_drive(ax, 0.0f, 0.0f, FOC_3PI_2, now_ts, 0.0f, 0.0f);
    }

    /* ★ 停止态把 dq 读数清零(本模式不采电流), 否则界面显示"已停机但 iq 0.3A"的幽灵数据 */
    ax->cur.iq_raw = 0.0f;
    ax->cur.iq     = 0.0f;
    ax->cur.iq_tgt = 0.0f;
    ax->cur.iq_err = 0.0f;
    ax->cur.id_raw = 0.0f;
    ax->cur.id     = 0.0f;
    ax->cur.id_tgt = 0.0f;
    ax->cur.id_err = 0.0f;

    if (!ax->enc.live)                    period = is_master ? FOC_ENC_PROBE_MASTER_US
                                                            : FOC_ENC_PROBE_US;
    else if (is_master)                   period = FOC_ENC_PERIOD_US;
    else                                  period = FOC_ENC_IDLE_TRACK_US;

    if ((uint32_t)(now_ts - ax->enc.track_ts) < period) return;
    ax->enc.track_ts = now_ts;

    if (enc_read_raw(ax, &raw) == 0u)
    {
        ax->enc.live     = 1u;
        ax->enc.fail_run = 0u;      /* ★ 成功一次就清零: 失败计数必须【连续】,
                                     *   否则偶尔掉一次会慢慢累加到 8 */
        ax->enc.total    = enc_angle_from_raw(&ax->enc, raw);

        /* ★ 顺手更新速度: 从机跟随由位置环做, 但上报的 w 要有意义(否则"手拨主机->从机动了"无法核对) */
        ax->enc.vel_raw = enc_velocity_windowed(&ax->enc, ax->enc.total, now_ts);
        ax->enc.vel     = foc_lpf_step(&ax->lpf_vel, ax->enc.vel_raw);
    }
    else
    {
        if (enc_fail_tick(ax, now_ts))
        {
            /* 判掉线: 之后按更快周期重探, 读通即恢复。★ 不清 total / 零点 / 对齐结果 */
            ax->enc.live = 0u;
        }
    }
}

/* ============================================================================
 *  速度环: 目标 -> Uq(电压环) 或 Iq 目标(电流环模式)
 * ============================================================================ */

/* ★★ 减速前馈: 减速时先把积分项【提前泄掉】★★
 * 实测(9 -> 1 rad/s): 稳态 uq=0.46V 几乎全来自积分, 减速全程积分只从 +0.46 缓慢降
 * 到 +0.32、一直保持"正"0.47s, 而 uq 从未饱和 —— 不是力矩不够, 是"往前推"的积分必
 * 须先被泄掉, 环才能开始刹车。
 * ★ 不能简单加大 Ki(稳态精度的唯一来源, 加大换来低速抖动); 三条同时成立才削, 每拍 12%。
 */
static void vel_unwind(foc_axis_t *ax)
{
    float   a_tgt, a_cmd, eb;
    uint8_t slowing, opposed;

    if (ax->pid_vel.iterm == 0.0f) return;

    a_tgt = foc_abs(ax->target);
    a_cmd = foc_abs(ax->cmd);

    slowing = (uint8_t)((a_tgt < a_cmd - 0.02f) ? 1u : 0u);
    opposed = (uint8_t)((((ax->pid_vel.iterm > 0.0f) && (ax->vel_err < 0.0f)) ||
                         ((ax->pid_vel.iterm < 0.0f) && (ax->vel_err > 0.0f)))
                        ? 1u : 0u);
    eb = foc_abs(ax->vel_err);

    if (slowing && opposed && eb > FOC_VEL_UNWIND_EB)
    {
        ax->pid_vel.iterm *= FOC_VEL_UNWIND_K;
    }
}

void ctl_run_velocity(foc_axis_t *ax, uint32_t now_ts)
{
    hw_phase_t ph;
    float ts, uq;

    if (!arm_acquire(ax, &now_ts)) return;
    if (!arm_sample_tick(ax, now_ts)) return;

    /* 目标走斜率限制, 每轮都要走(不只是新样本时): 否则采样点之间目标不变,
     * 斜率限制就变成"只在 1kHz 节拍上跳一步" */
    ts = foc_time_dt(now_ts, ax->ts_ramp);
    if (ts < 0.0f || ts > 0.05f) ts = 0.001f;
    ax->ts_ramp = now_ts;
    foc_slew(&ax->cmd, ax->target, g_vel_accel * ts);

    /* ★★ 测速窗口没填满之前【不闭环】★★ 刚武装时窗口空、vel 恒为 0, 误差 = 整个
     * 目标值, 速度环会给出满幅 Uq(实测 w 冲到目标的 11 倍)。代价只是起步晚 20ms。 */
    if (ax->enc.win_cnt < FOC_VEL_WIN_N)
    {
        ax->uq_cmd = 0.0f;
        ax->ud_cmd = 0.0f;      /* ★ d 轴也要清: 保持路径会把它继续施加 */
        ctl_hold_output(ax, now_ts, 0.0f);
        return;
    }

    if (!ax->new_sample)
    {
        ctl_hold_output(ax, now_ts, ax->uq_cmd);
        return;
    }
    ax->new_sample = 0u;

    ph = hw_adc_phase(ax->id);

    /* vel / vel_raw 已由 arm_sample_tick() 更新好, 这里【不要】再低通一次(同一反馈滤两遍)。
     * ★★ 速度反馈用【滤波后】的 vel, 不要改成 vel_raw ★★ 试过: R=1 时 w pp 从 1.30
     * 涨到 5.18(超调 1.5 -> 3.4 倍)。@1rad/s 一个样本间隔只走 0.65 码, 窗口两端的量化
     * 台阶仍 ±0.077 rad/s; 低速要的是【平滑】而不是低滞后。 */
    ax->vel_err = ax->cmd - (float)ax->dir * ax->enc.vel;

    /* ★★ 静止死区 —— 必须把误差【当 0】, 而不是只把输出盖成 0 ★★
     * 只对"目标就是 0"生效, 不对"目标很小"生效: 否则 'R A 0.1' 会被吃掉, 用户以为命
     * 令没生效。★ 加了 Ki 之后这一步是必需的: 停机时只剩 ±0.1 rad/s 量化噪声, 积分会
     * 一路累到限幅, 然后输出【静止的】电压矢量顶住转子 —— 不产生转矩, 只按 I=U/R 发热。 */
    if (ax->target == 0.0f &&
        ax->vel_err <  FOC_VEL_DEADBAND &&
        ax->vel_err > -FOC_VEL_DEADBAND)
    {
        ax->vel_err = 0.0f;
    }

    /* Iq 无论开不开电流环都要算: 它是"实际流了多少电流"的唯一直接读数 */
    cur_track_idq(ax, ph.ia, ph.ib);
    ax->cur.iq_tgt = 0.0f;

    /* ★★ 速度环的输出单位随"有没有电流环"而变 ★★
     *  电压环: 输出 Uq(V) -> 直接施加     电流环: 输出 Iq(A) -> 交给最内环 */
    if (g_cur_loop_on)
    {
        float iq_tgt;

        /* 换成电流环模式的速度增益(量纲 A/(rad/s), 沿用电压环那组会从第一拍就
         * 顶满限幅)。积分限幅按 Iq 上限折算 */
        foc_pid_set_gains(&ax->pid_vel, g_kp_vel_iq, g_ki_vel_iq, 0.0f);
        foc_pid_set_i_limit(&ax->pid_vel, FOC_VEL_I_FRAC * g_iq_max);

        iq_tgt = foc_pid_step(&ax->pid_vel, ax->vel_err, g_iq_max);

        /* ★★ 这里【不要】再乘 dir ★★ 试过: 从"先正常后发散"变成"立刻发散到 -60 rad/s、
         * uq 打满 -4V", 说明 Iq 与 iq_tgt 的符号本来就一致(电角度里已含 dir)。 */
        cur_loop(ax, iq_tgt, now_ts, ph.ia, ph.ib);
        trace_capture(ax);
        return;
    }

    /* 电压环模式: 恢复电压增益(两种模式来回切, 不能把对方的值留在实例里) */
    foc_pid_set_gains(&ax->pid_vel, g_kp_vel, g_ki_vel, g_kd_vel);

    /* ★ 电压环模式下 d 轴必须【关掉】: 不清的话, 从 'T c 1' 切回 'T c 0' 会把
     *   最后一拍的 Ud 一直施加下去(ctl_hold_output 会保持 ud_cmd)—— 纯发热 */
    ax->ud_cmd     = 0.0f;
    ax->cur.id_tgt = 0.0f;
    ax->cur.id_err = 0.0f;

    /* 积分项单独限幅: 只允许它消静差。每拍设一次是幂等的, 换来的是 'K' 在线改
     * Ki 之后不需要额外的"刷新生效"路径 */
    foc_pid_set_i_limit(&ax->pid_vel, FOC_VEL_I_FRAC * g_voltage_limit);

    vel_unwind(ax);

    uq = foc_pid_step(&ax->pid_vel, ax->vel_err, g_voltage_limit);

    /* ★ 库仑摩擦前馈: 加在 PID 之后、停机覆盖之前 —— 停机那条 if 会把 uq 整个
     *   盖回 0, 前馈不可能把停住的转子顶着走(直流励磁防护的优先级不变)。
     * ★★ 淡出项必须看一条【慢】速度, 不能看反馈本身 ★★ friction_ff 的斜率是
     *   -Fc/WFADE = -0.109 V/(rad/s), 本身就是一条【负阻尼】支路。反馈还压着
     *   0.15s 低通时这一点被滤平了; 一旦把反馈滞后压到 40~60ms, 它就在低速纹波
     *   频率上与制动项反相 —— 台架实测(win=12ms / lpf=40ms / kp=0.4): 1rad/s 的
     *   pp 从 0.81 涨到 39 rad/s(整机来回甩), 3rad/s 同样失稳。
     * ★ 取【指令】也能稳住, 但冲高那一段它仍按满量出力, 起步更冲; 所以改成看一条
     *   独立的慢通道 lpf_ff(固定 0.15s) —— 既能看见"已经冲过头了", 又看不见纹波。 */
    uq += friction_ff(ax->cmd,
                      foc_lpf_step(&ax->lpf_ff, (float)ax->dir * ax->enc.vel_raw));

    /* ★★ 反电动势前馈 —— 位置必须在【PID 之后、总限幅之前】★★
     *   ① 在 PID step 的限幅之外, 否则和积分一样被 25% 限幅吃掉; ② 在下面那次总限幅
     *   之内, 否则能绕过 g_voltage_limit 打到母线外面。实测目标 60: 54.46 -> 60.12。 */
    uq += bemf_ff(ax->id, ax->cmd);

    /* ★ 齿槽补偿前馈(VEL 低速段, g_cog_vel_on=1 时生效; 在停机覆盖之前, 停机仍归 0) */
    uq += cog_comp(ax);

    uq = foc_clamp(uq, -g_voltage_limit, g_voltage_limit);

    /* 停机: Uq 覆盖为 0(直流励磁防护)。★ 这是对【输出】的覆盖, 不是对 PID 的旁路 ——
     * PID 继续跑, 所以重新给目标时它是从零积分平滑起来的 */
    if (ax->cmd > -0.001f && ax->cmd < 0.001f && ax->target == 0.0f)
    {
        uq = 0.0f;
    }

    ax->uq_cmd = uq;
    (void)out_drive(ax, 0.0f, ax->uq_cmd, ax->ang, now_ts, ph.ia, ph.ib);
    trace_capture(ax);
}

/* ============================================================================
 *  位置环: 到位即撤压, 不做锁定
 * ============================================================================ */
void ctl_run_position(foc_axis_t *ax, uint32_t now_ts)
{
    float tgt_abs;              /* 最终目标, 换算到绝对累计角坐标系 */
    float loop_tgt;             /* 环实际跟的参考(= 目标, 或轨迹规划出的点) */

    if (!arm_acquire(ax, &now_ts)) return;
    if (!arm_sample_tick(ax, now_ts)) return;

    if (!ax->new_sample)
    {
        ctl_hold_output(ax, now_ts, ax->uq_cmd);
        return;
    }
    ax->new_sample = 0u;

    /* ---- 已到位: 撤压并保持。★ 不锁定 = 不再出力拉住转子 ---- */
    if (ax->pos.arrived)
    {
        hw_phase_t ph = hw_adc_phase(ax->id);

        ax->uq_cmd = 0.0f;
        ax->cmd    = 0.0f;
        foc_pid_reset(&ax->pid_vel);
        foc_pid_reset(&ax->pid_pos);

        /* ★ 到位后仍更新 iq 读数: 本分支会长时间驻留, 不更新则上位机的 iq 冻结在
         *   "停下前最后一拍", 看起来像"到位了还在通电" */
        cur_track_idq(ax, ph.ia, ph.ib);
        ax->cur.iq_tgt = 0.0f;

        ctl_hold_output(ax, now_ts, 0.0f);
        return;
    }

    /* 目标转到绝对累计角坐标系: 用户给的 rad 是"相对位置零点"的位移, 换算回 total 才
     * 能和编码器读数直接相减。★ 位置模式【没有死区】: 用户给的是明确目标点 */
    tgt_abs = ax->pos.zero + (float)ax->dir * ax->target;

    ctl_apply_gains(ax);

    /* ---- ★ 指令轨迹(POS 专用): 阶跃目标先变成"有速度/加速度上限的参考" ----
     * 必须在这里做: track_target_vel 要差分【参考】才能得到前馈速度; 对阶跃目标差分只在
     * "目标刚改"那一拍给出巨大值。★ 'T j 0' 时 loop_tgt 就是目标 */
    loop_tgt = tgt_abs;
    if (g_pos_traj_on)
    {
        loop_tgt = traj_step(ax, tgt_abs, now_ts);
    }

    track_target_vel(ax, loop_tgt, now_ts);
    run_position_p(ax, tgt_abs, loop_tgt, 0.0f, g_pos_i_gain, now_ts);

    /* ---- 到位判据: 连续 200 拍都在阈值内才判到位(避免"恰好穿过"); 看【误差】不看速度
     * —— 到位瞬间速度本就≈0, 用速度会把起步误判成到位 */
    if (ax->pos_err < FOC_POS_ARRIVE_RAD && ax->pos_err > -FOC_POS_ARRIVE_RAD)
    {
        if (ax->pos.arrive_n < 255u) ax->pos.arrive_n++;

        if (ax->pos.arrive_n >= FOC_POS_ARRIVE_N)
        {
            ax->pos.arrived = 1u;
            ax->uq_cmd      = 0.0f;
            ax->cmd         = 0.0f;
            hw_uart_printf("[A%d] pos reached (err=%.4f rad) -> output off, "
                           "not locked\r\n", (int)ax->id, (double)ax->pos_err);
        }
    }
    else
    {
        ax->pos.arrive_n = 0u;
    }

    trace_capture(ax);
}

/* ============================================================================
 *  同步: 从机跟随主机实时位置 —— 与位置模式【完全同一套】单环 P, 只差两点:
 *   (1) 目标来源是主机位置; (2) 带死区(目标是另一根轴的实时读数, 一直有 ±1 码抖动)。
 * ★ 同步【不做】指令轨迹规划: 目标本身在动, 再套限速等于凭空加滞后, 而判据(err_pp)
 *   对滞后极敏感。
 * ★ 已删除"按主机速度收窄死区": 真因是摩擦死区, 由库仑前馈 + 受限积分解决。
 * ============================================================================ */
void ctl_run_sync(foc_axis_t *ax, uint32_t now_ts, float master_pos)
{
    float tgt;

    if (!arm_acquire(ax, &now_ts)) return;
    if (!arm_sample_tick(ax, now_ts)) return;

    /* 目标 = 主机实时位置 + 武装那一刻建立的偏置。
     * ★ 偏置保持不变: 所以之后主机转多少从机就跟多少 */
    tgt = master_pos + ax->sync.off;

    if (!ax->new_sample)
    {
        ctl_hold_output(ax, now_ts, ax->uq_cmd);
        return;
    }
    ax->new_sample = 0u;

    track_target_vel(ax, tgt, now_ts);
    ax->sync.tgt = tgt;

    /* 同步用自己的一组纯 P 增益(g_kp_pos 留给位置模式)。
     * ★ 曾把同步 Kp 提到 8 想压滞后, 结果从机以 2~3s 周期自持振荡 —— 宁可留
     *   一点匀速跟踪滞后, 也不能振荡。压滞后用前馈。 */
    foc_pid_set_gains(&ax->pid_pos, FOC_SYNC_KP, 0.0f, 0.0f);

    run_position_p(ax, ax->sync.tgt, ax->sync.tgt, FOC_SYNC_DEADBAND_RAD,
                   g_sync_i_gain, now_ts);
    trace_capture(ax);
}

/* ============================================================================
 *  上报用的位置(rad) —— 唯一出口
 *
 * ★★ 同步从机必须换算到【主机坐标系】再报 ★★
 * 从机目标是主机的【原始 total】, 两轴 total 天然可比; 但 pos.zero 是各轴自己武装完成
 * 那一刻取的, 两轴不同时就差一个常数偏置(实测"主机定位 1 rad 显示 1.0, 从机显示 100
 * 多" —— 不是没跟上, 是两个数不在同一坐标系)。★ 只影响【上报】, 不进任何控制律。
 * ============================================================================ */
float ctl_position_report(const foc_axis_t *ax)
{
    if (ax->mode == FOC_MODE_SYNC && ax->sync.off_valid)
    {
        const foc_axis_t *m = foc_axis_get(ax->sync.master);

        /* 主机还没建立零点(未武装)时没有可对齐的系, 退回自己的 */
        if (m && m->pos.zero_set)
            return (float)m->dir * (ax->enc.total - ax->sync.off - m->pos.zero);
    }

    if (ax->pos.zero_set) return (float)ax->dir * (ax->enc.total - ax->pos.zero);
    return (float)ax->dir * ax->enc.total;
}
