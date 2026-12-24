/**
 * @file    foc_axis.h
 * @brief   一根电机轴: 状态对象 + 模式 + 对外接口 + 可调参数
 *
 * 分层(改代码前先确认自己该在哪一层): foc_axis.c 生命周期/模式表/分派/API,
 *   foc_encoder.c 读取与测速, foc_align.c 武装对齐, foc_control.c 三个环,
 *   foc_current.c 电流环, foc_output.c 调制与保护, foc_cog.c 齿槽, foc_trace.c 录波。
 *
 * 四种模式: STOP 不加压不锁定(仍采样位置, 同步主机常处于此态); VEL 速度环;
 *   POS 位置环(单环纯 P, 到位撤压不锁定); SYNC 从机跟主机实时位置 + 武装时偏置。
 *
 * 切换规则只有一张表(foc_axis.c 的 s_mode_allow)和一个入口 foc_axis_set_mode:
 *   STOP/VEL/POS 自由互切, 不必先 S; SYNC -> VEL/POS 拒绝(同步成对, 须显式 S 或
 *   Y OFF); 同步链不能成环。★ 命令层只翻译返回码, 不重复判模式 —— 否则两份规则。
 *   加新模式 = 加 FOC_MODE_xxx 并 +1 -> 写 run/enter/exit -> s_modes[] 加一行 ->
 *   s_mode_allow[][] 加一行一列, 命令层一行都不用动。
 */
#ifndef FOC_AXIS_H
#define FOC_AXIS_H

#include "stm32f4xx.h"
#include "foc_config.h"
#include "foc_common.h"
#include "foc_pid.h"
#include "foc_filter.h"

/* ★ 数值是【对外】的(Modbus 命令/遥测直接用它), 不要重排 */
#define FOC_MODE_STOP   0u
#define FOC_MODE_VEL    1u
#define FOC_MODE_POS    2u
#define FOC_MODE_SYNC   3u
#define FOC_MODE_NUM    4u

/* foc_axis_set_mode() 的返回码 */
#define FOC_RC_OK           0u
#define FOC_RC_BAD_AXIS     1u
#define FOC_RC_BAD_MODE     2u
#define FOC_RC_TRANSITION   3u   /* 当前模式不允许直接切过去(如离开 SYNC) */
#define FOC_RC_SYNC_LOOP    4u   /* 同步链成环 */

/* 对齐子状态机 */
#define FOC_ALIGN_IDLE      0u
#define FOC_ALIGN_SETTLE    1u   /* 停在 3PI/2 让转子稳住 */
#define FOC_ALIGN_STEP      2u   /* 电角度前进 1.5rad, 判方向 */
#define FOC_ALIGN_BACK      3u   /* 用修正后的方向重新停稳, 取零点 */
#define FOC_ALIGN_DONE      4u

/* ===== 编码器子系统(单独成结构体: 'T v' 自检只需 ~450B, 位置跟踪口径只一处) ===== */
typedef struct
{
    float    raw;            /* 最近一次原始单圈角(0~2PI), 上报用 */
    float    last;           /* 上一拍【被接受】的原始角 —— 判过零的基准 */
    float    total;          /* 累计机械角(可多圈, 传感器坐标系) */
    float    rot;            /* 过零累计圈数 */
    float    vel;            /* 低通后的速度(控制环用) */
    float    vel_raw;        /* 20ms 加窗速度(未滤波, 安全判据/阻尼用) */

    uint8_t  valid;          /* 1 = 已有基准样本, 可以判过零 */
    uint8_t  live;           /* 1 = 这个轴的编码器现在被认作活着 */
    uint8_t  win_cnt;        /* 测速窗口样本数 */
    uint8_t  win_head;       /* 窗口写指针 */
    float    win_ang[FOC_VEL_WIN_N];
    uint32_t win_ts [FOC_VEL_WIN_N];

    float    dbg_dt;         /* 最近一个测速窗的 dt(诊断用, 不参与控制) */
    float    dbg_d;          /* 同上角差: 拆 "窗口取错" 还是 "角度本身跳了" */
    uint8_t  dbg_n;          /* 本次估计实际用了几个样本(2 = 退化成了两端点差分) */
    uint8_t  sf;             /* AS5600 的 SF 档位(读回来的实测值, 0xFF = 没读到) */

    /* ---- 临界阻尼跟踪 PLL 速度观测器('T e 2 [<bw_hz>]') ---- */
    float    pll_pos;        /* PLL 跟踪位置估计 (rad) */
    float    pll_vel;        /* PLL 跟踪速度估计 (rad/s) */
    uint32_t pll_ts;         /* PLL 上次更新时间戳 (us) */
    uint8_t  pll_init;       /* 1 = PLL 已初始化 */

    /* ---- 异步读(非阻塞 I2C): rx_pend=1 时有一笔读在总线上飞, 结果回来前不能发
     * 下一笔; rxbuf 是那一笔的落地缓冲(2 字节原始角), 必须每轴一份, 不能共用 ---- */
    uint8_t  rx_pend;
    uint8_t  rxbuf[2];

    uint16_t fail_run;       /* 连续读失败次数 */
    uint16_t mag_run;        /* 连续读成功但 MD=0 的次数(磁铁去抖) */
    uint32_t ok;             /* 累计读成功 */
    uint32_t fail;           /* 累计读失败 */
    uint32_t jump_drop;      /* 因"跳变不合理"丢弃的样本数 */
    uint32_t gap_resync;     /* 因"间隔过长"重建基准的次数 */
    uint32_t jump_run;       /* 连续判脏拍数(粘滞自恢复用) */
    uint32_t rec_n;          /* 总线恢复次数 */

    uint32_t ok_ts;          /* 上次【被接受】样本的时间戳(算 age / 判间隔) */
    uint32_t last_ts;        /* 上次【尝试】采样的时间戳(1kHz 闸门) */
    uint32_t probe_ts;       /* 未武装时的重探时间戳 */
    uint32_t notice_ts;      /* "等待编码器"提示的节流 */
    uint32_t track_ts;       /* 停止态跟踪时间戳 */
    uint32_t rec_ts;         /* 上次总线恢复的时间戳(限流) */
} foc_enc_t;

/* ---- dq 电流 ---- */
typedef struct
{
    float    iq_raw;         /* 本拍 Park 变换得到的 Iq(未滤波) A */
    float    iq;             /* 滤波后的 Iq A */
    float    iq_tgt;         /* Iq 目标(速度环给) A */
    float    iq_err;         /* iq_tgt - iq, 不带 dir */
    float    id_raw;
    float    id;
    float    id_tgt;         /* Id 目标, 正常恒 0 */
    float    id_err;
    foc_pid_t pid_q;
    foc_pid_t pid_d;
    foc_lpf_t lpf_q;         /* 两个独立实例: 同一实例两次 step 会互相踩 */
    foc_lpf_t lpf_d;

    /* 运行态零漂重标 */
    uint8_t  trim_pend;      /* 排队等空转态 */
    uint8_t  trim_on;        /* 正在采 */
    uint16_t trim_n;
    float    trim_sa, trim_sb;
} foc_cur_t;

/* ---- 同步模式 ---- */
typedef struct
{
    uint8_t  master;         /* 主机轴号 */
    uint8_t  pending;        /* 1 = 武装完成后要建立偏置 */
    uint8_t  off_valid;      /* 1 = 偏置已建立过; 掉线重连不许重建 */
    uint8_t  in_db;          /* 1 = 当前处于死区施密特滞回锁存态 */
    float    off;            /* 从机相对主机的角度偏置(传感器系) */
    float    tgt;            /* 当前目标(主机无效时保持不变) */
} foc_sync_t;

/* ---- 位置模式 ---- */
typedef struct
{
    uint8_t  zero_set;       /* 位置零点已建立 */
    uint8_t  arrived;        /* 已到位: 电压已撤 */
    uint8_t  arrive_n;       /* 连续命中到位判据的拍数 */
    float    zero;           /* 位置零点(= 首次武装那一刻的 total) */
} foc_pos_t;

/* ---- 齿槽补偿 ---- */
typedef struct
{
    int16_t  lut[FOC_COG_LUT_N];   /* 存的【角偏】(1LSB = FOC_COG_LUT_LSB_RAD) */
    uint8_t  valid, cal, pass;
    uint16_t bin, last;            /* bin 计数 / 上一个 bin(512 > 255, 不能用 u8) */
    float    pred;                 /* 标定时的虚拟机械角 */
    float    peak;                 /* 本次标定的 max|角偏|(报告用) */
    uint32_t ts, start_ts;
} foc_cog_t;

/* ---- 'D' 调试采样环 ---- */
typedef struct
{
    uint8_t  on, tick;
    uint16_t n;                    /* 已记录(必须 16 位: 8 位在 256 处回绕) */
    uint16_t out;                  /* 已吐出 */
    uint8_t  dumping;
    float    w  [FOC_DBG_N];
    float    pos[FOC_DBG_N];
    float    uq [FOC_DBG_N];
    float    err[FOC_DBG_N];       /* 当前模式真正在用的误差 */
    float    id [FOC_DBG_N];       /* dq 电流【原始】读数 */
    float    iq [FOC_DBG_N];
} foc_trace_t;

/* ===================================== 轴对象 ===================================== */
typedef struct
{
    /* ---- 身份与机械参数 ---- */
    uint8_t  id;                 /* 0 = A, 1 = B */
    uint8_t  mode;               /* FOC_MODE_xxx */
    int      pp;                 /* 极对数(两轴可不同) */
    int      dir;                /* 编码器方向(+1/-1), 对齐时实测判定 */

    /* ---- 子系统 ---- */
    foc_enc_t   enc;
    foc_cur_t   cur;
    foc_sync_t  sync;
    foc_pos_t   pos;
    foc_cog_t   cog;
    foc_trace_t trace;

    /* ---- 武装 / 对齐 ---- */
    uint8_t  armed;              /* 1 = 编码器在线且已对齐, 允许通电 */
    uint8_t  align_state;        /* FOC_ALIGN_xxx */
    uint8_t  new_sample;         /* 本轮有新样本 -> 调用方跑一次控制环 */
    uint8_t  zero_valid;         /* 电角度零点仍有效(与模式无关) */
    uint32_t align_ts;           /* 本次对齐步骤的起始时间戳 */
    float    align_pre, align_r0, align_r1;
    float    zero_ang;           /* 对齐得到的零电角度 */

    /* ---- 指令与输出 ----
     * target: 当前模式原始目标(rad/s | rad); cmd: 经加速度限制后真正执行的指令
     * uq/ud : 期望值(1kHz 更新) / 经斜率限制后真正施加的值 */
    float    target, cmd;
    float    uq_cmd, uq_out;
    float    ud_cmd, ud_out;
    float    ang;                /* 本次施加用的电角度 */
    float    dc_a, dc_b, dc_c;   /* 三相占空比(诊断) */
    float    i2;                 /* mean(Ia^2) = I_rms^2, 热保护用 */
    uint32_t trips;              /* 硬保护触发次数 */
    uint32_t ts_out;             /* 输出级上次时间戳(算 Ts) */
    uint32_t ts_ramp;            /* 速度指令斜坡上次时间戳 */

    /* ---- 环实例与误差 ---- */
    float      pos_err;          /* 位置误差 rad(用户坐标系) */
    float      vel_err;          /* 速度误差 rad/s */
    foc_pid_t  pid_vel;
    foc_pid_t  pid_pos;
    foc_lpf_t  lpf_vel;
    foc_lpf_t  lpf_ff;           /* 库仑前馈淡出专用(慢, 固定 FOC_VEL_FF_TAU) */

    /* ---- 位置/同步环共用的参考与受限积分 ---- */
    float    ff_vel;             /* 目标速度(由目标差分得到, rad/s 传感器系) */
    float    i_pos;              /* 受限积分累加值(带限幅) */
    float    prev_tgt;           /* 上一拍目标(差分用) */
    uint32_t tgt_ts;
    uint8_t  tgt_valid;          /* 0 = 下一拍只落基准, 不产出速度 */

    /* ---- POS 指令轨迹(POS 专用, SYNC 不走) ---- */
    float    traj_pos;
    float    traj_vel;
    uint32_t traj_ts;
    uint8_t  traj_valid;
} foc_axis_t;

extern foc_axis_t g_axis[FOC_AXIS_NUM];

/* ===================================== 生命周期 ===================================== */
/* 配好两个轴的 PWM / 编码器 / 电流通路, 把环实例落到已知状态。全程不通电 */
void          foc_axis_init(void);

/* 取轴实例(越界返回 NULL) */
foc_axis_t   *foc_axis_get(uint8_t id);

/* 模式名 / 模式号 / 当前模式误差 / 返回码翻译 */
const char   *foc_axis_mode_name(uint8_t mode);
uint8_t       foc_axis_mode_get(uint8_t id);
float         foc_axis_mode_error(foc_axis_t *ax);
const char   *foc_axis_rc_str(uint8_t rc);

/* ================================ 模式切换(唯一的仲裁入口) ================================ */
/* 返回 FOC_RC_*; 失败时轴保持原状; 已在目标模式则幂等返回 OK 且不动环状态。
 * 接受切换时一律先卸压 + 清环 + 清目标, 之后重新需要武装。 */
uint8_t  foc_axis_set_mode(uint8_t id, uint8_t mode);

/* 停止: 卸压 + 退出同步 + 清目标, 不做位置锁定。
 * ★ 也是"退出同步"的显式出口之一(另一个是 Y OFF), 从任何模式都接受 */
void     foc_axis_stop(uint8_t id);

/* 清一个轴的全部环状态与输出(切模式/停机时用), 并让下一轮立刻允许重新探编码器 */
void     foc_axis_reset(foc_axis_t *ax);

/* ===================================== 目标设定 ===================================== */
/* 设速度目标(rad/s)。仅在 FOC_MODE_VEL 下被接受。返回 0 = 接受 */
uint8_t  foc_axis_set_velocity(uint8_t id, float rad_per_s);

/* 设位置目标(rad, 相对位置零点)。仅在 FOC_MODE_POS 下被接受 */
uint8_t  foc_axis_set_position(uint8_t id, float rad);

/* 进入同步: 从机跟随主机实时位置, 返回 FOC_RC_*。
 * 偏置不在这一刻算死, 在武装完成那一刻建立(见 foc_align.c) */
uint8_t  foc_axis_start_sync(uint8_t slave, uint8_t master);

/* ===================================== 每拍运行 ===================================== */
/* 跑一拍。sync_target_rad 是【主机本轮的实时位置】, 由系统层先跑完主机再传 */
void     foc_axis_run(foc_axis_t *ax, float sync_target_rad);

/* 该轴是否已提供有效位置(同步的前提) */
uint8_t  foc_axis_has_position(foc_axis_t *ax);

/* ================================== 参数 / 状态出口 ================================== */
/* 改 pp 会作废旧零点。返回 0 = 已接受, 1 = 轴号或极对数非法 */
uint8_t  foc_axis_set_pp(uint8_t id, int pp);
void     foc_axis_flip_dir(uint8_t id);          /* 翻方向, 同样作废零点 */

/* 转子坐标系位置(rad) —— 上层看到的"位置"唯一出口。
 * ★ 同步从机在这里换算到【主机坐标系】, 两轴读数可直接相减 */
float    foc_axis_position(uint8_t id);

/* 转子坐标系速度(rad/s) = dir*vel —— "用户看到的转速"唯一出口 */
float    foc_axis_velocity(uint8_t id);

/* 未滤波速度(rad/s) = dir*vel_raw。只给诊断与阻尼用: 低速偏差可达 -48%,
 * 不能当"准不准"的判据 */
float    foc_axis_velocity_raw(uint8_t id);

/* 把可调参数重新灌进该轴的环实例。只 set_gains, 不清积分 */
void     foc_axis_apply_gains(foc_axis_t *ax);

/* ======= 可在线调的量('T' / 'K' / 'V' / 'D') —— 全是全局, 反电动势前馈每轴一组 ======= */
extern float    g_bus_voltage;
extern float    g_voltage_limit;

extern float    g_kp_vel, g_ki_vel, g_kd_vel;
extern float    g_kp_pos;
extern float    g_kd_pos_damp;      /* 位置环阻尼('D <n>' = n/100) */
extern float    g_vel_accel;        /* 速度指令加速度 rad/s^2 */
extern float    g_vel_lpf_tf;       /* 速度反馈低通 s */

/* 速度估计: 估计器种类(0 = 两端点差分 / 1 = 窗内最小二乘 / 2 = 临界阻尼 PLL) + 窗宽(ms)。
 * ★ 这些是"低速性能"的主旋钮: 窗宽同时决定噪声和滞后, 估计器决定同样的窗宽下噪声与
 *   群延迟的折中。改完立刻生效(下一次采样就用新值)。 */
extern uint8_t  g_vel_est;
extern uint16_t g_vel_win_ms;
extern float    g_vel_pll_bw_hz;    /* PLL 观测器带宽 Hz (g_vel_est == 2) */
extern uint8_t  g_enc_sf;           /* AS5600 SF 档位: 0xFF = 不碰器件 */

extern float    g_pos_ff_gain;      /* 速度前馈 V/(rad/s) */
extern float    g_pos_i_gain;       /* POS 受限积分增益 */
extern float    g_sync_i_gain;      /* SYNC 受限积分增益(默认 0) */
extern float    g_sync_soft_db;     /* SYNC 死区内的等效增益倍数(0 = 硬死区) */
extern float    g_sync_ff_dz;       /* SYNC 前馈速度连续死区 rad/s */

extern float    g_vel_ff_fric;      /* 库仑摩擦前馈 V */
extern float    g_vel_ff_wsign;
extern float    g_vel_ff_wfade;

extern float    g_bemf_ff_k1[FOC_AXIS_NUM];
extern float    g_bemf_ff_k2[FOC_AXIS_NUM];
extern float    g_bemf_ff_b [FOC_AXIS_NUM];

extern float    g_sync_ff_scale;    /* SYNC 两个前馈的公共倍数 */
extern float    g_uq_slew;          /* 输出斜率 V/s */

extern uint8_t  g_modulation;       /* 0 = SVPWM(默认), 1 = SPWM */
extern uint8_t  g_pos_traj_on;      /* POS 指令轨迹 */
extern float    g_pos_traj_vmax;
extern float    g_pos_traj_acc;

extern float    g_kp_cur, g_ki_cur;
extern float    g_kp_cur_id, g_ki_cur_id;
extern float    g_cur_id_ref;       /* Id 目标, 只用于带宽测试 */
extern float    g_cur_lpf_tf;
extern float    g_iq_max;
extern uint8_t  g_cur_loop_on;
extern float    g_kp_vel_iq, g_ki_vel_iq;   /* 'T c 1' 时速度环的另一组增益 */

/* 故障注入('T f A|B <ms>'): 该轴接下来 <ms> 内编码器读全部失败, 0 = 关闭。
 * 把"偶发掉线 -> 从机停跟"变成可复现的台架实验 */
extern uint32_t g_fault_fail_until_us[FOC_AXIS_NUM];

#endif /* FOC_AXIS_H */
