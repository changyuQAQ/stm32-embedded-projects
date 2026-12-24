/**
 * @file    foc_axis.c
 * @brief   单轴: 全局参数 / 模式表 / 每拍分派 / 对外 API / 生命周期
 *
 * 本层只做四件事: 唯一的可调量定义、模式许可表 + 唯一切换入口
 * foc_axis_set_mode()、每拍查表分派、对外 API 与上电初始化。算法一律不在这里
 * (编码器/输出/武装对齐/四个模式/电流环/齿槽/录波各有其文件)。
 *
 * ── 九条硬结论(改代码前先确认没有违反其中任何一条) ────────────────────
 *   (1) 任何环都必须通过 out_drive() 施加电压 —— 热保护与斜率只在那里。
 *   (2) 新样本之间不重算环(主循环几十 kHz, 环是 1kHz, 否则积分被放大几十倍)。
 *   (3) 读失败必须"不表态": 一次总线抖动不允许被当成"磁铁没了"。
 *   (4) 掉线重连不许搬位置零点、不许重建同步偏置。
 *   (5) 过零判定必须用"上一拍被接受的原始角", 不能用 total 反推。
 *   (6) 脏样本闸门必须能从粘滞里爬出来, 且间隔过长按"重建基准"处理。
 *   (7) 速度环误差 = cmd - dir*vel, 【不是】dir*(cmd - vel)(dir=-1 时后者是正反馈)。
 *   (8) 位置环是单环纯 P + 受限积分, 【不能】做成串级。
 *   (9) 指令永远不许突变: 武装后 cmd 从 0 爬, 轨迹从脚下起步, 斜率也在管这件事。
 */

#include "foc_internal.h"
#include "foc_service.h"
#include "foc_time.h"
#include "hw_i2c.h"
#include "hw_pwm.h"
#include "hw_uart.h"

/* =========================== 全局参数 —— 唯一来源 ===========================
 * ★ 串口可改的量全部在这里; 每个量的生效时机(立刻 / 下次武装)都写在注释里 ——
 *   "改了没反应"是本工程反复记录的调参陷阱。 */

/* 母线电压(Uq 幅值上限之外, 相电压的限幅上限)。
 * ★ 相电压要限到 Vbus 而不是 voltage_limit: 三相都含 Vbus/2 的偏置, 每相限到
 *   voltage_limit 会削平正半周 -> 绕组出现净直流分量, 只发热不出转矩。 */
float g_bus_voltage   = FOC_BUS_VOLTAGE;
float g_voltage_limit = FOC_VOLTAGE_LIMIT;

/* 速度环 / 位置环增益。环实例要 set_gains 才生效 -> 改完必须调
 * foc_axis_apply_gains('K' 命令已经代劳)。
 * ★ 这里【没有】g_ki_pos / g_kd_pos: 位置环的 Ki/Kd 结构上必须是 0(被控对象已含
 *   积分器), 一个"能改但改了就会坏"的变量只会诱人犯错; 消静摩擦残差用 g_pos_i_gain。 */
float g_kp_vel = FOC_VEL_KP, g_ki_vel = FOC_VEL_KI, g_kd_vel = FOC_VEL_KD;
float g_kp_pos = FOC_POS_KP;

float g_kd_pos_damp = FOC_POS_KD_DAMP;     /* 位置环阻尼(治低速跳跃/来回抖) */
float g_vel_accel   = FOC_TARGET_ACCEL;
float g_vel_lpf_tf  = FOC_VEL_LPF_TF;

/* 速度估计器('T e' / 'T w')。★ 生效时机 = 下一次编码器采样, 不需要重新武装。
 * ★ 窗宽有硬上限 FOC_VEL_WIN_MAX_MS: 样本环只有 FOC_VEL_WIN_N 个位置, 窗比它长
 *   等于永远凑不满 "_" 一半窗口" 那个保底判据, 环会一直不闭环。 */
uint8_t  g_vel_est       = FOC_VEL_EST;
uint16_t g_vel_win_ms    = (uint16_t)(FOC_VEL_WIN_US / 1000u);
float    g_vel_pll_bw_hz = FOC_VEL_PLL_BW_HZ;

/* AS5600 慢速滤波档位: 0xFF = 上电不去改器件(保持出厂值)。
 * ★ 只有 0..3 才真的写 —— 写进的是易失配置, 掉电恢复出厂 */
uint8_t  g_enc_sf     = FOC_ENC_SF;

/* 位置/同步共用的跟随质量(速度前馈 + 受限积分)。'T s <ff> <i>' 在线改, 立刻生效 */
float g_pos_ff_gain = FOC_POS_FF_GAIN;
float g_pos_i_gain  = FOC_POS_I_GAIN;
float g_sync_i_gain = FOC_SYNC_I_GAIN;
float g_sync_soft_db = FOC_SYNC_SOFT_DB;
float g_sync_ff_dz   = FOC_SYNC_FF_DEADZONE;

/* 库仑摩擦前馈(治低速顿挫/跳跃)。fc = 0 即整个关掉, 现场 A/B 用 */
float g_vel_ff_fric  = FOC_VEL_FF_FRIC;
float g_vel_ff_wsign = FOC_VEL_FF_WSIGN;
float g_vel_ff_wfade = FOC_VEL_FF_WFADE;

/* 反电动势前馈。每轴一组: 两颗电机的 Ke/线阻差约 5%。'T bf' 在线标定, 全 0 即关掉 */
float g_bemf_ff_k1[FOC_AXIS_NUM] = { FOC_BEMF_FF_K1_A, FOC_BEMF_FF_K1_B };
float g_bemf_ff_k2[FOC_AXIS_NUM] = { FOC_BEMF_FF_K2_A, FOC_BEMF_FF_K2_B };
float g_bemf_ff_b [FOC_AXIS_NUM] = { FOC_BEMF_FF_B_A,  FOC_BEMF_FF_B_B  };

/* 位置/同步前馈的【总】缩放: 粘性+库仑之和的公共倍数, 不含速度环; 总量只扫这一个数 */
float g_sync_ff_scale = FOC_FF_SCALE;

/* 输出级斜率(V/s)。20 时满幅 4V 要 200ms, 比电机慢 -> 锯齿; 80 在平台区偏稳一侧。
 * ★ 上限 500: 再大等于取消斜率, 换向尖峰会回来 */
float g_uq_slew = FOC_UQ_SLEW_V_PER_S;

/* POS 指令轨迹('T j <on> [<vmax>] [<acc>]') */
uint8_t g_pos_traj_on   = FOC_POS_TRAJ_ON;
float   g_pos_traj_vmax = FOC_POS_TRAJ_VMAX;
float   g_pos_traj_acc  = FOC_POS_TRAJ_ACC;

/* 调制方式: 0 = SVPWM(默认), 1 = SPWM(厂家原版, 只作 A/B 对照) */
uint8_t g_modulation = 0u;

/* 电流环参数
 * ★ 这里【没有】g_kd_cur: q/d 电流环的 Kd 恒为 0(pi_q 传 FOC_CUR_KD, pi_d 传 0);
 *   曾留过的 g_kd_cur 全工程零读取, 与 g_ki_pos 同属"看着能调、调了没反应"。 */
float   g_kp_cur = FOC_CUR_KP, g_ki_cur = FOC_CUR_KI;
float   g_iq_max = FOC_CUR_IQ_MAX;
uint8_t g_cur_loop_on = FOC_CUR_ENABLE;

/* d 轴: 正常运行 Id 目标恒 0。g_cur_id_ref 非 0 只用于带宽测试 —— 表贴式 PMSM 的
 * d 轴电流不产生平均转矩, 可在【静止】状态给阶跃看 Id 怎么跟, 完全不动机械。
 * ★ 不复用 g_iq_max 限幅: Id 的安全边界是发热, 由 out_drive 的热保护兜底 */
float g_kp_cur_id  = FOC_CUR_ID_KP, g_ki_cur_id = FOC_CUR_ID_KI;
float g_cur_id_ref = FOC_CUR_ID_REF;
float g_cur_lpf_tf = FOC_CUR_LPF_TF;

/* 电流环模式专用的速度环增益(A/(rad/s), 量纲与电压环不同) */
float g_kp_vel_iq = FOC_VEL_KP_IQ;
float g_ki_vel_iq = FOC_VEL_KI_IQ;

foc_axis_t g_axis[FOC_AXIS_NUM];

/* ================================ 对外小接口 ================================ */
foc_axis_t *foc_axis_get(uint8_t id)
{
    if (id >= FOC_AXIS_NUM) return 0;
    return &g_axis[id];
}

uint8_t foc_axis_mode_get(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    return ax ? ax->mode : 0xFFu;
}

float foc_axis_position(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return 0.0f;
    /* 转子坐标系位置。同步从机会换算到主机坐标系 —— 见 ctl_position_report() */
    return ctl_position_report(ax);
}

float foc_axis_velocity(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return 0.0f;
    /* ★ 与速度环同一坐标系: w_rotor = dir * vel。直接报原始 vel 会在 dir=-1 时让
     *   "给了正转"看起来像"跑反了"。状态/遥测/波形/误差/录波五处都用这一个出口。 */
    return (float)ax->dir * ax->enc.vel;
}

float foc_axis_velocity_raw(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return 0.0f;
    /* 未滤波速度, 只给诊断与阻尼用: 低速偏差可达 -48% */
    return (float)ax->dir * ax->enc.vel_raw;
}

uint8_t foc_axis_has_position(foc_axis_t *ax)
{
    return ax ? ax->enc.live : 0u;
}

/* =================== 模式描述符表: "加一个模式"要动的全部都在这里 ===================
 * ★ 用表而不是 switch: 名字/每拍分派/切换规则原是三处 switch + if, 漏一处就是
 *   "能编译、但那模式永远跑不到"或"名字报成 ?"; 四项挂在同一行上。
 * ★ enter/exit/err 用 NULL 表示"本模式没有这个动作"(调用点已判空)。不写空函数:
 *   空函数会让"谁有生命周期、谁没有"看不出来, 也白占四个符号。
 * ★ enter/exit 只管本模式自己的状态: 卸压/清环/清 target 由 mode_apply() 统一做。 */
typedef struct
{
    const char *name;
    void  (*enter)(foc_axis_t *ax);
    void  (*exit )(foc_axis_t *ax);
    void  (*run  )(foc_axis_t *ax, uint32_t now_ts, float target);
    float (*err  )(foc_axis_t *ax);
} foc_mode_ops_t;

static float mode_err_vel(foc_axis_t *ax) { return ax->vel_err; }
static float mode_err_pos(foc_axis_t *ax) { return ax->pos_err; }

/* 进入 SYNC: 只挂"待建立偏置"标记。
 * ★ 偏置【不在这里】算死: 切模式后还要重新武装, 对齐期间转子被静止矢量搬动, 那时
 *   算的"从机 - 主机"已不是切换瞬间的关系。偏置在 arm_finish()->arm_sync() 建立。 */
static void mode_enter_sync(foc_axis_t *ax)
{
    ax->sync.pending   = 1u;
    ax->sync.off_valid = 0u;
    ax->sync.in_db     = 0u;
    ax->sync.off       = 0.0f;
    ax->sync.tgt       = ax->enc.total;
}

/* 离开 SYNC: 把整条配对关系清掉。
 * ★ "sync mode left" 是脚本判断"已退出同步"的唯一凭据(_accept.py 的 settle()), 别删 */
static void mode_exit_sync(foc_axis_t *ax)
{
    ax->sync.master    = 0xFFu;
    ax->sync.off       = 0.0f;
    ax->sync.tgt       = 0.0f;
    ax->sync.pending   = 0u;
    ax->sync.off_valid = 0u;
    ax->sync.in_db     = 0u;
    hw_uart_printf("[A%d] sync mode left\r\n", (int)ax->id);
}

/* 三种模式用不到"同步目标", 用薄适配器统一签名: 不给运行函数加永不使用的形参
 * (那会带来 (void)target 噪音, 也误示它会用别人的位置) */
static void mode_run_stop(foc_axis_t *ax, uint32_t now_ts, float target)
{ (void)target; ctl_run_stop(ax, now_ts); }

static void mode_run_vel(foc_axis_t *ax, uint32_t now_ts, float target)
{ (void)target; ctl_run_velocity(ax, now_ts); }

static void mode_run_pos(foc_axis_t *ax, uint32_t now_ts, float target)
{ (void)target; ctl_run_position(ax, now_ts); }

/* 行 = 从哪个模式, 列 = 切到哪个模式, 1 = 允许。加新模式 = 加一行 + 一列。
 * ★ 只有 SYNC -> VEL / POS 是 0: 同步成对, 单方面切走会留半个配对; 显式出口是 S / Y OFF。 */
static const uint8_t s_mode_allow[FOC_MODE_NUM][FOC_MODE_NUM] =
{
    /*  from \ to   STOP  VEL   POS   SYNC */
    /* STOP */     { 1u,   1u,   1u,   1u },
    /* VEL  */     { 1u,   1u,   1u,   1u },
    /* POS  */     { 1u,   1u,   1u,   1u },
    /* SYNC */     { 1u,   0u,   0u,   1u }
};

/* 下标必须与 FOC_MODE_xxx 一一对应: 写错会让"名字/分派"整体错位, 且编译能过、
 * 只在某个模式下才现形, 编译期断言兜住表长。 */
static const foc_mode_ops_t s_modes[FOC_MODE_NUM] =
{
    /* STOP */ { "STOP", 0,              0,              mode_run_stop, 0            },
    /* VEL  */ { "RUN",  0,              0,              mode_run_vel,  mode_err_vel },
    /* POS  */ { "POS",  0,              0,              mode_run_pos,  mode_err_pos },
    /* SYNC */ { "SYNC", mode_enter_sync, mode_exit_sync, ctl_run_sync,  mode_err_pos }
};

typedef char foc_mode_table_size_check[(sizeof(s_modes) / sizeof(s_modes[0])
                                       == FOC_MODE_NUM) ? 1 : -1];

const char *foc_axis_mode_name(uint8_t mode)
{
    /* 名字只有 s_modes[] 一份来源: 加模式不用回来改 switch */
    if (mode >= FOC_MODE_NUM) return "?";
    return s_modes[mode].name;
}

float foc_axis_mode_error(foc_axis_t *ax)
{
    if (!ax || ax->mode >= FOC_MODE_NUM) return 0.0f;
    return s_modes[ax->mode].err ? s_modes[ax->mode].err(ax) : 0.0f;
}

const char *foc_axis_rc_str(uint8_t rc)
{
    switch (rc)
    {
    case FOC_RC_OK:          return "ok";
    case FOC_RC_BAD_AXIS:    return "bad axis id";
    case FOC_RC_BAD_MODE:    return "bad mode id";
    case FOC_RC_TRANSITION:  return "sync must be exited first (S / Y OFF)";
    case FOC_RC_SYNC_LOOP:   return "sync chain would form a loop";
    default:                 return "unknown error";
    }
}

/* =================== 清一个轴的全部环状态与输出(切模式/停机时用) ===================
 * ★ 头等大事是"让下一轮立刻允许重新探编码器": FOC_ENC_PROBE_US(500ms) 是给"编码器
 *   不应答时别每轮啃 I2C 超时"用的, 不是"刚停机也等半秒"; 若留着 probe_ts, 从 R 到
 *   第一次读编码器会凭空多出最多 500ms 无输出期 —— 用户看到的就是没反应。 */
void foc_axis_reset(foc_axis_t *ax)
{
    if (!ax) return;

    /* ★ 丢掉正在飞的那笔读: 否则下一次读会以"总线忙"失败一次 —— 自己造的假故障 */
    if (ax->enc.rx_pend)
    {
        hw_i2c_abort((uint8_t)ax->id);
        ax->enc.rx_pend = 0u;
    }

    ctl_reset_loops(ax);        /* 增益装配 + 清积分 + 电流环复位 + 低通归零 */

    ax->armed      = 0u;        /* ★ 任何模式切换都要重新确认编码器 */
    ax->new_sample = 0u;
    ax->enc.fail_run = 0u;

    ax->uq_cmd = 0.0f;
    ax->uq_out = 0.0f;
    ax->cmd    = 0.0f;

    ax->enc.vel_raw = 0.0f;
    ax->enc.vel     = 0.0f;

    ax->pos.zero_set = 0u;
    ax->pos.zero     = 0.0f;
    ax->pos.arrived  = 0u;
    ax->pos.arrive_n = 0u;
    ax->pos_err      = 0.0f;
    ax->vel_err      = 0.0f;

    /* ★ 前馈/积分一起清: 否则第一拍会带着上个模式攒下的出力起跳(积分尤其明显) */
    ax->ff_vel    = 0.0f;
    ax->i_pos     = 0.0f;
    ax->prev_tgt  = 0.0f;
    ax->tgt_valid = 0u;
    ax->sync.in_db = 0u;

    /* ★ 指令轨迹重新起步: 从【当前实际位置】规划, 否则参考停在上一段终点, 切进 POS
     *   的那一拍就是跳变目标 */
    ax->traj_valid = 0u;
    ax->traj_pos   = 0.0f;
    ax->traj_vel   = 0.0f;
    ax->traj_ts    = foc_time_us();
    ax->ts_ramp    = ax->traj_ts;
    ax->ts_out     = ax->traj_ts;

    ax->enc.probe_ts = ax->ts_ramp - FOC_ENC_PROBE_US;

    out_off(ax);
}

/* 真正落地一次模式切换: 旧模式收尾 -> 清环 -> 新模式初始化 -> 通报。
 * ★ 这里【不做许可判断】(那是 foc_axis_set_mode 的事): 分开只为让 S / Y OFF 能绕过
 *   "离开 SYNC 需显式退出"—— 它们本身就是那个显式退出, 规则只写在许可表一处。
 * ★ old == new 时只复位环状态(重复 S 仍是"停"): 不打印 mode 行, 也不动 sync 字段。 */
static void mode_apply(foc_axis_t *ax, uint8_t mode)
{
    uint8_t old_mode = ax->mode;

    if (old_mode == mode)
    {
        foc_axis_reset(ax);
        ax->target = 0.0f;
        return;
    }

    /* 1) 旧模式先收拾自己的状态(如 SYNC 的配对关系), 此时 mode 还是旧的 */
    if (old_mode < FOC_MODE_NUM && s_modes[old_mode].exit)
        s_modes[old_mode].exit(ax);

    /* 2) 共通动作: 卸压 + 清环 + 清目标 + 允许立刻重新武装 */
    foc_axis_reset(ax);
    ax->target = 0.0f;

    /* 3) 切模式, 再让新模式建自己的状态 */
    ax->mode = mode;
    if (s_modes[mode].enter) s_modes[mode].enter(ax);

    hw_uart_printf("[A%d] mode %s -> %s\r\n", (int)ax->id,
                   foc_axis_mode_name(old_mode), foc_axis_mode_name(mode));
}

uint8_t foc_axis_set_mode(uint8_t id, uint8_t mode)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return FOC_RC_BAD_AXIS;
    if (mode >= FOC_MODE_NUM) return FOC_RC_BAD_MODE;

    /* 幂等: 已经在目标模式 -> 不动环状态(连续给同一个目标不该引起重新武装) */
    if (ax->mode == mode) return FOC_RC_OK;

    /* ★ 唯一的限制就是这张表: 除 SYNC -> VEL/POS 外全放行, "运行中直接给 P" 也合法 */
    if (!s_mode_allow[ax->mode][mode])
    {
        hw_uart_printf("[A%d] mode %s -> %s rejected: %s\r\n", (int)id,
                       foc_axis_mode_name(ax->mode), foc_axis_mode_name(mode),
                       foc_axis_rc_str(FOC_RC_TRANSITION));
        return FOC_RC_TRANSITION;
    }

    mode_apply(ax, mode);
    return FOC_RC_OK;
}

void foc_axis_stop(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return;

    /* ★ 停止是"退出同步"的显式出口: 直接落地 STOP(绕过许可表), 由 mode_exit_sync 清配对 */
    mode_apply(ax, FOC_MODE_STOP);

    hw_uart_printf("[A%d] STOP: output off, not locked\r\n", (int)id);
}

/* ================================= 目标设定 ================================= */
uint8_t foc_axis_set_velocity(uint8_t id, float rad_per_s)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return 1u;
    if (ax->mode != FOC_MODE_VEL)
    {
        hw_uart_printf("[A%d] rejected: not in RUN mode (now %s)\r\n",
                       (int)id, foc_axis_mode_name(ax->mode));
        return 3u;
    }
    ax->target = rad_per_s;
    return 0u;
}

uint8_t foc_axis_set_position(uint8_t id, float rad)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return 1u;
    if (ax->mode != FOC_MODE_POS)
    {
        hw_uart_printf("[A%d] rejected: not in POS mode (now %s)\r\n",
                       (int)id, foc_axis_mode_name(ax->mode));
        return 3u;
    }
    ax->target = rad;

    /* ★ 已到位后给新目标: 参考必须从【当前实际位置】重新起步 —— 到位是"撤压不锁定",
     *   转子可能被手拨走; 沿用旧终点当起点会凭空多出一段位移。
     * ★ 运动【中】改目标则不动轨迹(平滑再规划), 否则参考瞬间倒回脚下, 等于反向踢一脚 */
    if (ax->pos.arrived) ax->traj_valid = 0u;

    ax->pos.arrived  = 0u;
    ax->pos.arrive_n = 0u;

    if (ax->armed)
    {
        foc_pid_reset(&ax->pid_pos);
        foc_pid_reset(&ax->pid_vel);
        ax->cmd = 0.0f;
    }
    return 0u;
}

uint8_t foc_axis_start_sync(uint8_t slave, uint8_t master)
{
    foc_axis_t *sax = foc_axis_get(slave);
    foc_axis_t *max = foc_axis_get(master);
    uint8_t rc, m, guard;

    if (!sax || !max) return FOC_RC_BAD_AXIS;
    if (slave == master) return FOC_RC_BAD_AXIS;

    /* ---- ★ 同步链不能成环 ----
     * 两轴下就是"A 跟 B 同时 B 跟 A": 两个都成从机、谁都不产生目标位置, 系统层
     * 只会挑一个跑, 它的目标变成 "0 + 偏置", 电机朝固定相位使劲(持续发热)。
     * 沿主机往上看, 走回从机自己就是环; 三段以上同样适用 */
    m     = master;
    guard = 0u;
    while (m < FOC_AXIS_NUM && guard <= FOC_AXIS_NUM)
    {
        if (m == slave) return FOC_RC_SYNC_LOOP;
        if (foc_axis_mode_get(m) != FOC_MODE_SYNC) break;
        m = g_axis[m].sync.master;
        guard++;
    }

    /* 从任何模式都能直接进(不用先 S) */
    rc = foc_axis_set_mode(slave, FOC_MODE_SYNC);
    if (rc != FOC_RC_OK) return rc;

    sax->sync.master = master;

    /* ---- 偏置: 让切换瞬间从机不跳 ----
     * 两个编码器绝对零点不同, 不能直接拿 total 相比。取 偏置 = 从机当前位置 -
     * 主机当前位置, 于是本轮目标(主机位置 + 偏置)恰等于从机当前位置 -> 不跳。
     * ★★ 但计算必须【延后】到真正武装完成 ★★
     *   紧接着 foc_axis_reset 会清 armed, 下一拍走对齐(3 秒, 转子被静止矢量拉动),
     *   结束时从机 total 已变; 在这里算死偏置, 武装后第一拍就是假误差(从机反冲)。
     * ★ 从机本就在 SYNC 时 set_mode 幂等、enter 不跑, 所以下面"重建偏置"的赋值仍
     *   必须留着 —— 重复下发 Y A B 的语义就是"重新取一次偏置"; 偏置由 arm_sync() 建立。 */
    sax->sync.off       = 0.0f;     /* 占位, 待武装完成后由 arm_sync 计算 */
    sax->sync.off_valid = 0u;       /* ★ 重新进同步: 允许武装时建立一次新偏置 */
    sax->sync.pending   = 1u;       /* 标记"武装完成后要重新对齐偏置" */
    sax->sync.in_db     = 0u;
    sax->sync.tgt       = sax->enc.total;
    sax->ff_vel         = 0.0f;     /* ★ 前馈/积分一起重新起步 */
    sax->i_pos          = 0.0f;
    sax->tgt_valid      = 0u;

    hw_uart_printf("[A%d] SYNC: slave follows A%d (offset settles when armed)\r\n",
                   (int)slave, (int)master);
    return FOC_RC_OK;
}

/* ================================= 每拍运行 ================================= */
void foc_axis_run(foc_axis_t *ax, float sync_target_rad)
{
    uint32_t now_ts;
    uint8_t  mode;

    if (!ax) return;
    now_ts = foc_time_us();

    /* ★★ 齿槽标定期间【整轴由标定状态机接管】★★
     * 标定是开环拖动: 若同时让速度/位置环跑, P 项会把要测的角偏当误差去"纠正",
     * 测出来一定是 0。这一条必须放在模式分派之前 */
    if (ax->cog.cal != 0u)
    {
        cog_tick(ax, now_ts);
        return;
    }

    /* ★ 分派只查表。mode 越界按 STOP 跑(最安全的默认动作), 不静默地什么都不做 */
    mode = ax->mode;
    if (mode >= FOC_MODE_NUM) mode = FOC_MODE_STOP;

    if (s_modes[mode].run) s_modes[mode].run(ax, now_ts, sync_target_rad);
}

/* ================================= 机械参数 ================================= */

/* 机械参数一变, 旧电角度零点就失效: 必须走 mode_apply(STOP) 才能同时退出 SYNC 与
 * 清配对/环状态; 直接改 ax->mode 会留下半个同步关系。 */
static void axis_require_realign(foc_axis_t *ax)
{
    mode_apply(ax, FOC_MODE_STOP);
    ax->align_state = FOC_ALIGN_IDLE;
    ax->zero_valid  = 0u;
    ax->armed       = 0u;
    out_off(ax);
}

uint8_t foc_axis_set_pp(uint8_t id, int pp)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax || pp < FOC_PP_MIN || pp > FOC_PP_MAX) return 1u;
    if (ax->pp == pp) return 0u;

    ax->pp = pp;
    /* total 是机械角, 与 pp 无关, 不清 */
    axis_require_realign(ax);
    hw_uart_printf("[A%d] pp=%d -> must re-align (output off)\r\n", (int)id, pp);
    return 0u;
}

void foc_axis_flip_dir(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return;

    ax->dir = -ax->dir;
    axis_require_realign(ax);
    hw_uart_printf("[A%d] dir=%d -> must re-align (output off)\r\n", (int)id, ax->dir);
}

/* 把可调参数灌进环实例(只 set_gains, 不清积分)。★ 在线调参不切模式, 必须立即生效 */
void foc_axis_apply_gains(foc_axis_t *ax)
{
    if (!ax) return;
    ctl_apply_gains(ax);
    cur_apply_gains(ax);
}

uint8_t foc_axis_trim_request(uint8_t id)
{
    foc_axis_t *ax = foc_axis_get(id);

    if (!ax) return 0u;
    if (ax->cur.trim_pend || ax->cur.trim_on) return 0u;

    ax->cur.trim_pend = 1u;
    return 1u;
}

/* =================== 上电初始化 —— 只配硬件与环实例, 全程不通电 ===================
 * ★ 逐字段赋 0 是纯噪音(静态存储区本来就是全 0), 还掩盖了真正要显式写的东西:
 *   哨兵值、"必须是现在"的时间戳、环实例初始化、内核默认值(pp/dir/mode)。 */
void foc_axis_init(void)
{
    uint8_t  i;
    uint32_t now = foc_time_us();

    for (i = 0u; i < FOC_AXIS_NUM; i++)
    {
        foc_axis_t *ax = &g_axis[i];

        /* ---- 身份与机械默认值 ---- */
        ax->id             = i;
        ax->mode           = FOC_MODE_STOP;
        ax->pp             = FOC_DEFAULT_PP;    /* 2208 云台电机 */
        ax->dir            = 1;                 /* 占位, 对齐时实测覆盖 */
        ax->align_state    = FOC_ALIGN_IDLE;
        ax->zero_valid     = 0u;                /* 上电: 零点未标定, 必须走一次对齐 */

        /* ---- 哨兵值与"必须是现在"的时间戳 ---- */
        ax->enc.ok_ts      = now;               /* 否则首次采样算出巨大的 gap */
        ax->enc.track_ts   = now;
        ax->enc.rec_ts     = 0u;
        ax->sync.master    = 0xFFu;             /* 0xFF = 没有主机 */
        ax->cog.last       = 0xFFFFu;
        ax->cog.ts         = now;
        ax->cog.start_ts   = now;
        ax->traj_ts        = now;
        ax->ts_ramp        = now;
        ax->ts_out         = now;

        /* ---- 环实例: last_us 必须落成"现在", 否则首次 step 的 Ts 是"上电至今",
         *      Ki*Ts 一次就把积分顶满 ---- */
        foc_pid_init(&ax->pid_vel);
        foc_pid_init(&ax->pid_pos);
        foc_lpf_init(&ax->lpf_vel, g_vel_lpf_tf, 0.0f);
        foc_lpf_init(&ax->lpf_ff,  FOC_VEL_FF_TAU, 0.0f);
        ctl_apply_gains(ax);

        /* 电流环同一理由。tf 用 g_cur_lpf_tf, 不跟随 g_vel_lpf_tf(那是速度反馈的) */
        cur_config(ax, 1u);

        enc_reset_track(&ax->enc);

        /* 齿槽: 装上电静态表(未标定时什么都不做, 表全 0) */
        cog_load_static(ax);
    }

    /* ---- 硬件: PWM(内部先禁外部 SRAM) -> B 轴 I2C -> ADC+零漂标定 -> A 轴 I2C ----
     * ★ 零漂标定必须在 PWM 还没开始开关时做, 且必须走与运行期同一条采样路径(内部等 DMA)
     * ★ A 轴 I2C(I2C1) 放最后: 前面的 hw_adc_init 会重配 GPIOB, 若 I2C1 先配好,
     *   后续任何 GPIO 重初始化都可能把它留在非预期状态(与参考工程顺序一致)。 */
    hw_pwm_init();
    hw_i2c_init(HW_I2C_BUS_B);
    hw_adc_init();
    hw_adc_calibrate();
    hw_i2c_init(HW_I2C_BUS_A);

    /* 编码器器件配置: 读回 SF 档位(人看), g_enc_sf 给了 0..3 才改写。
     * ★ 必须【每次上电】都做: 写进去的是易失配置, 掉电即回出厂值 */
    enc_conf_init(&g_axis[FOC_AXIS_A]);
    enc_conf_init(&g_axis[FOC_AXIS_B]);

    /* 两个轴都先落在"断电"状态 */
    out_off(&g_axis[FOC_AXIS_A]);
    out_off(&g_axis[FOC_AXIS_B]);

    /* ★ 运行态零漂重标【不放这里】: 上电时 PWM 还在 CCR=0, 此刻标的偏置与"零矢量
     *   输出中"的触发点差 ~35mA。重标放在武装后的空转态自动做 —— 见 cur_trim_tick() */
}
