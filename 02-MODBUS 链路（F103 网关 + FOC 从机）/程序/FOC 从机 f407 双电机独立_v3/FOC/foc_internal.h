/**
 * @file    foc_internal.h
 * @brief   FOC 内部模块之间共享的接口 (不对外, 只在 FOC/ 内部使用)
 *
 * 为什么单独一个头: 轴被拆成 7 个模块, 但调用关系是固定的
 *     encoder <- align <- control -> output, cog/trace 挂在分派点上。
 * 把这些声明集中一处, 谁调谁一眼能看出来; 若散在各 .c 里各自 extern,
 * 模块边界就会重新长成一张网。
 *
 * 命名规则(全工程一致):
 *     跨模块函数 = <模块>_<动词>_<宾语>()   小写蛇形
 *     模块内 static = <动词>_<宾语>()        不加模块前缀
 */
#ifndef FOC_INTERNAL_H
#define FOC_INTERNAL_H

#include "foc_axis.h"
#include "hw_adc.h"

/* ============================================================================
 *  foc_encoder.c
 * ============================================================================ */
#define FOC_MAG_OK      0u    /* 读成功 && MD=1 */
#define FOC_MAG_ABSENT  1u    /* 读成功 && MD=0 —— 磁铁真的不在 */
#define FOC_MAG_NOBUS   2u    /* 读失败 —— 信息不可用, 不要下任何结论 */

/* 读一次原始单圈角: 0 = 成功。唯一读入口(含故障注入与成功/失败计数) */
uint8_t  enc_read_raw(foc_axis_t *ax, float *out);

/* 同一件事的非阻塞版本 —— 1 kHz 采样路径用它, 等总线的 490us 让给主循环。
 *   enc_read_begin(): 发起一笔, 0 = 已发起, 1 = 立即失败(注入/总线忙)
 *   enc_read_poll() : 0 = 成功(角度写进 *out), 1 = 失败, 2 = 还在读
 * ★ 计数(ok/fail)在这两个函数里各记一次, 与阻塞版口径一致 */
uint8_t  enc_read_begin(foc_axis_t *ax);
uint8_t  enc_read_poll(foc_axis_t *ax, float *out);

/* 把该轴的 I2C 拉回干净态(全工程唯一的恢复出口, 内部限流) */
void     enc_bus_recover(foc_axis_t *ax, uint32_t now_ts);

/* 磁铁在位: 三态。★ 读失败必须"不表态" —— 一次总线抖动不该等于"磁铁没了" */
uint8_t  enc_magnet_state(foc_axis_t *ax);

/* 由原始角得到累计角(过零判定 + 脏样本闸门 + 间隔重建) */
float    enc_angle_from_raw(foc_enc_t *e, float raw);

/* 加窗测速(窗口按【时间】选, 不按样本数) */
float    enc_velocity_windowed(foc_enc_t *e, float total, uint32_t now_ts);

/* 清测速窗口(纯估计量, 清掉无副作用)。四个字段必须一起清 */
void     enc_win_reset(foc_enc_t *e);

/* 复位跟踪状态(圈数/基准角)。★ 只在"位置基准本来就没有意义"时用 */
void     enc_reset_track(foc_enc_t *e);

/* 电角度 = norm(raw*pp*dir - zero) */
float    enc_elec_from_raw(const foc_axis_t *ax, float raw);

/* 由原始角算【零点】本身(纯表达式)。★ 不能拿 enc_elec_from_raw 给自己赋值:
 * 那等于 zero_new = norm(raw*pp*dir - zero_old), 每次重新对齐零点都会漂 */
float    enc_zero_from_raw(const foc_axis_t *ax, float raw);

/* AS5600 器件配置(CONF)。★ 只碰 SF(慢速滤波档位), 其余位原样写回 ——
 * 动到 PM 会把器件送进低功耗模式(那里 SF 被强制成 16x) */
uint8_t  enc_conf_read(foc_axis_t *ax, uint8_t *hi, uint8_t *lo);
void     enc_conf_init(foc_axis_t *ax);                 /* 上电: 读回 + 按 g_enc_sf 改写 */
/* ★ enc_sf_read / enc_set_sf 见 foc_service.h —— 命令层('T sf')也要用, 那两条走
 *   对外工具箱, 不必让命令层看见整个 FOC 内部接口 */

/* 读失败后的公共处理: 救总线 + 连续失败计数。返回 1 = 已到掉线门限。
 * ★ "武装轴"与"停止态跟踪"必须走同一段, 否则会出现"某条路径从不救总线" */
uint8_t  enc_fail_tick(foc_axis_t *ax, uint32_t now_ts);

/* ============================================================================
 *  foc_output.c
 * ============================================================================ */
/* 由 Ud/Uq 与电角度给出三相电压(按 g_modulation 选 SVPWM/SPWM), 逐相限幅后写 CCR */
void     out_modulate(foc_axis_t *ax, float ud, float uq, float ang_elec);

/* 唯一的"真正输出"出口: 热保护 -> 斜率限制 -> 调制。
 * ★ 任何环都不能绕过它直接写 PWM —— 保护与斜率只在这里 */
float    out_drive(foc_axis_t *ax, float ud, float uq, float ang_elec,
                   uint32_t now_ts, float ia, float ib);

/* 断电并清输出(零矢量) */
void     out_off(foc_axis_t *ax);

/* ============================================================================
 *  foc_current.c
 * ============================================================================ */
/* 电流环的唯一装配点。
 *   fresh = 1: 上电首次(时间戳落成"现在", 否则首拍 Ki*Ts 顶满积分)
 *   fresh = 0: 运行中复位(清积分, 保留增益与低通配置) */
void     cur_config(foc_axis_t *ax, uint8_t fresh);

/* 只灌增益/限幅/低通 Tf, 【不动积分】—— 在线调参用 */
void     cur_apply_gains(foc_axis_t *ax);

/* 本拍相电流 -> Id/Iq(原始值 + 滤波值)。必须在 1kHz 新样本拍上调用。
 * ★ "谁用电流, 谁传进来算": 不在这里重新读 ADC, 否则读数与本拍 Park 变换用的
 *   那一份不是同一时刻 */
void     cur_track_idq(foc_axis_t *ax, float ia, float ib);

/* 电流环一拍: Iq 目标 -> (Ud,Uq)。唯一调用方是速度环的电流环分支 */
void     cur_loop(foc_axis_t *ax, float iq_tgt, uint32_t now_ts, float ia, float ib);

/* 运行态零漂重标。挂在 1kHz 采样路径上: 平均 512 拍后把均值加回偏置 */
void     cur_trim_arm(uint8_t id);
void     cur_trim_tick(foc_axis_t *ax);

/* ============================================================================
 *  foc_align.c
 * ============================================================================ */
/* 武装: 1 = 可通电, 0 = 本轮不加电压(编码器未应答 / 正在对齐) */
uint8_t  arm_acquire(foc_axis_t *ax, uint32_t *pnow);

/* 1kHz 编码器采样: 1 = 正常, 0 = 已撤防(调用方必须立刻返回) */
uint8_t  arm_sample_tick(foc_axis_t *ax, uint32_t now_ts);

/* 武装完成后的收尾(唯一入口: 对齐状态机的 DONE 与 zero_valid 快路径) */
void     arm_finish(foc_axis_t *ax, uint32_t now_ts);

/* ============================================================================
 *  foc_control.c
 * ============================================================================ */
/* 把速度/位置环增益与速度反馈低通 Tf 灌进实例。只 set_gains, 不清积分。
 * ★ 原来散在 5 处各抄一遍, 少抄一处不会报错, 只会表现为"某个入口进来以后
 *   行为不一样" —— 这正是最难查的那类缺陷 */
void     ctl_apply_gains (foc_axis_t *ax);

/* 环实例复位: 增益重新装配 + 清积分/微分/微分基准 + 电流环复位 + 两个低通归零。
 * ★ 切模式(foc_axis_reset)与武装完成(arm_finish)都走这里: 原先两处各抄一遍六行,
 *   属于"少抄一处不报错"的典型。不碰编码器状态 / 位置零点 / 同步偏置 */
void     ctl_reset_loops (foc_axis_t *ax);

void     ctl_run_stop    (foc_axis_t *ax, uint32_t now_ts);
void     ctl_run_velocity(foc_axis_t *ax, uint32_t now_ts);
void     ctl_run_position(foc_axis_t *ax, uint32_t now_ts);
void     ctl_run_sync    (foc_axis_t *ax, uint32_t now_ts, float master_pos);

/* 非采样拍: 用当前相电流把上一拍的 uq/ud 再施加一次(不重算环) */
void     ctl_hold_output(foc_axis_t *ax, uint32_t now_ts, float uq);

/* 上报用位置 —— 同步从机在此换算到主机坐标系 */
float    ctl_position_report(const foc_axis_t *ax);

/* 该轴是否正在给别的轴当同步主机。★ 决定"停止态"要不要按 1kHz 采位置 */
uint8_t  ctl_is_sync_master(const foc_axis_t *ax);

/* ============================================================================
 *  foc_cog.c
 * ============================================================================ */
void     cog_load_static(foc_axis_t *ax);            /* 上电装静态表 */
void     cog_tick(foc_axis_t *ax, uint32_t now_ts);  /* 标定状态机(接管整轴) */
float    cog_comp(foc_axis_t *ax);                   /* 本拍补偿电压 V */

/* ============================================================================
 *  foc_trace.c
 * ============================================================================ */
void     trace_capture(foc_axis_t *ax);

#endif /* FOC_INTERNAL_H */
