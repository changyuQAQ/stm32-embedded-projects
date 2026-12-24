/**
 * @file    foc_encoder.c
 * @brief   编码器: AS5600 读取 / 累计角 / 加窗测速 / 总线恢复 / 磁铁判据 / 自检
 *
 * 结构: raw 读取(begin/poll) -> 累计角 -> 加窗测速; 另有总线恢复、磁铁三态和
 *       'T v' 生产函数自检。
 *
 * 这一层不碰输出、不碰控制环 —— 只回答三个问题: 角度(total) / 速度(vel, vel_raw) /
 * 编码器还活着吗(v3 只保留闭环这一套角度解算, 厂家双套并存已删)。
 */

#include <math.h>
#include <string.h>
#include "foc_internal.h"
#include "foc_service.h"
#include "foc_time.h"
#include "hw_i2c.h"
#include "hw_uart.h"

/* ============================================================================
 *  读原始角 —— 唯一的读入口。故障注入('T f A|B <ms>')放在总线下游最后一刻, 使计数/退避/
 * 总线恢复/粘滞自恢复都走真实故障路径; 按【时间】而非次数注入(真实故障有持续时间)。
 * ============================================================================ */
uint32_t g_fault_fail_until_us[FOC_AXIS_NUM] = { 0u, 0u };

/* 故障注入是否生效(两个读入口共用同一判据) */
static uint8_t fault_active(const foc_axis_t *ax)
{
    return (uint8_t)((g_fault_fail_until_us[ax->id] != 0u &&
                      (int32_t)(g_fault_fail_until_us[ax->id] - foc_time_us()) > 0)
                     ? 1u : 0u);
}

/* 两字节原始角 -> 弧度。★ 一次突发读两个字节: 两次独立读之间角度会变 */
static float raw_to_rad(const uint8_t *d)
{
    uint16_t raw = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);

    return ((float)raw / 4096.0f) * FOC_2PI;
}

uint8_t enc_read_raw(foc_axis_t *ax, float *out)
{
    uint8_t d[2] = { 0u, 0u };
    uint8_t r;

    if (fault_active(ax))
    {
        ax->enc.fail++;
        return 1u;                          /* 注入: 当成读失败, 不碰真实总线 */
    }

    /* ★ 阻塞读之前先把可能还在飞的异步读丢掉, 否则这笔会被它挡在门外 */
    if (ax->enc.rx_pend)
    {
        hw_i2c_abort(ax->id);
        ax->enc.rx_pend = 0u;
    }

    r = hw_i2c_read(ax->id, FOC_ENC_ADDR8, FOC_ENC_REG_RAW_H, d, 2u);

    if (r == 0u) ax->enc.ok++;
    else         ax->enc.fail++;

    if (r != 0u) return 1u;

    *out = raw_to_rad(d);
    return 0u;
}

/* ============================================================================
 *  非阻塞读 —— 1 kHz 采样路径专用
 * ★ 阻塞读在 100kHz 上要 490us, 两轴串起来 980us/ms, 主循环被压到 ~1kHz(实测 975Hz);
 *   改成"发起 -> 让出 CPU -> 收结果"后两笔事务在各自总线上【同时】进行, 节拍不变。
 * ============================================================================ */
uint8_t enc_read_begin(foc_axis_t *ax)
{
    if (fault_active(ax))
    {
        ax->enc.fail++;
        return 1u;
    }

    if (hw_i2c_start(ax->id, FOC_ENC_ADDR8, FOC_ENC_REG_RAW_H,
                     ax->enc.rxbuf, 2u, foc_time_us()) != 0u)
    {
        ax->enc.fail++;
        return 1u;
    }
    return 0u;
}

uint8_t enc_read_poll(foc_axis_t *ax, float *out)
{
    uint8_t r = hw_i2c_poll(ax->id, foc_time_us());

    if (r == 2u) return 2u;                 /* 还在总线上, 这一拍不处理 */

    if (r != 0u)
    {
        ax->enc.fail++;
        return 1u;
    }

    ax->enc.ok++;
    *out = raw_to_rad(ax->enc.rxbuf);
    return 0u;
}

/* ============================================================================
 *  I2C 总线恢复 —— 全工程唯一的恢复出口
 *
 * F4 的 I2C 会【粘死】在 BUSY/AF 残留态: 一旦坏了之后每次 START 都失败, 只能重初始化外设
 * 拉回来。停止态跟踪曾经漏了这一步(只计数、从不救), 而同步主机走的恰是它 —— 手拨一段
 * 时间后主机位置冻结。现在两条路径共用 enc_fail_tick(), 结构上不会再分叉。
 * ★ 限流 FOC_ENC_RECOVER_US: 重初始化要几十微秒且会打断同总线上的读写。
 * ============================================================================ */
void enc_bus_recover(foc_axis_t *ax, uint32_t now_ts)
{
    if ((uint32_t)(now_ts - ax->enc.rec_ts) < FOC_ENC_RECOVER_US) return;
    ax->enc.rec_ts = now_ts;

    hw_i2c_reinit(ax->id);
    ax->enc.rec_n++;
}

/* 读失败后的公共处理: 救总线 + 连续失败计数。返回 1 = 已到掉线门限 */
uint8_t enc_fail_tick(foc_axis_t *ax, uint32_t now_ts)
{
    enc_bus_recover(ax, now_ts);

    if (ax->enc.fail_run < 0xFFFFu) ax->enc.fail_run++;

    return (uint8_t)((ax->enc.fail_run >= FOC_ENC_FAIL_LIMIT) ? 1u : 0u);
}

/* ============================================================================
 *  磁铁在位判据 —— 必须是三态
 * ★ 一次性读失败返回的 MD 位恰好是"不在位", 于是【一次总线抖动】与【磁铁真的拔了】在调用
 *   方看来一样, zero_valid 会被误作废 -> 白走一次完整对齐(3 秒 + total 清零); 故必须"不表态"。
 * ============================================================================ */
uint8_t enc_magnet_state(foc_axis_t *ax)
{
    uint8_t st = 0u;

    if (hw_i2c_read(ax->id, FOC_ENC_ADDR8, FOC_ENC_REG_STATUS, &st, 1u) != 0u)
        return FOC_MAG_NOBUS;

    return (uint8_t)((st & FOC_ENC_STATUS_MD) ? FOC_MAG_OK : FOC_MAG_ABSENT);
}

/* ============================================================================
 *  AS5600 器件配置(CONF) —— 工程里只读/写一项: SF(慢速滤波档位)
 *
 *  CONF 是 16 位: 高字节 0x07 = {WD, FTH[2:0], SF[1:0]}, 低字节 0x08 =
 *  {PWMF[1:0], OUTS[1:0], HYST[1:0], PM[1:0]}。
 *      SF: 00 = 16x(建立 2.2ms, 噪声 0.015°)   01 = 8x(1.1ms)
 *          10 = 4x (0.55ms)                    11 = 2x(0.29ms, 0.043°)
 *
 *  ★★ 只改 SF 那两位, 其余原样写回 ★★ 动到 PM 会把器件送进低功耗模式(而低功耗
 *    模式下 SF 被强制成 16x), 动到 OUTS 会改输出级 —— 都属于"读回来看着对,
 *    行为已经不是原来那个器件"。
 *  ★★ 绝不写 0xFF(BURN) ★★ 那是 OTP 固化, 写错永久回不来。这里写的是易失
 *    配置, 掉电即回出厂值 —— 所以【每次上电都要重做】, 也因此不会留下永久伤害。
 *  ★ 只有"一次性配置"用阻塞写; 1kHz 采样路径上一律走非阻塞读。
 * ============================================================================ */
uint8_t enc_conf_read(foc_axis_t *ax, uint8_t *hi, uint8_t *lo)
{
    uint8_t d[2] = { 0u, 0u };

    if (hw_i2c_read(ax->id, FOC_ENC_ADDR8, FOC_ENC_REG_CONF, d, 2u) != 0u)
        return 1u;

    *hi = d[0];
    *lo = d[1];
    return 0u;
}

/* 读回 SF 档位。★ 读不到返回 0xFF 而不是 0: 0 是合法档位(16x) */
uint8_t enc_sf_read(foc_axis_t *ax)
{
    uint8_t hi, lo;

    if (enc_conf_read(ax, &hi, &lo) != 0u) return 0xFFu;

    return (uint8_t)(hi & FOC_ENC_SF_MASK);
}

/* 设定 SF 档位: 读-改-写 + 读回校验。返回 0 = 已生效, 1 = 失败(器件保持原值) */
uint8_t enc_set_sf(foc_axis_t *ax, uint8_t sf)
{
    uint8_t hi, lo, orig, want;

    if (sf > 3u) return 1u;
    if (enc_conf_read(ax, &hi, &lo) != 0u) return 1u;

    orig = hi;
    want = (uint8_t)((hi & (uint8_t)(~FOC_ENC_SF_MASK)) | sf);

    if (want != orig)
    {
        if (hw_i2c_write(ax->id, FOC_ENC_ADDR8, FOC_ENC_REG_CONF, want) != 0u)
            return 1u;                  /* 写失败: 器件值没动, 不需要恢复 */

        if (enc_conf_read(ax, &hi, &lo) != 0u) return 1u;

        if ((hi & FOC_ENC_SF_MASK) != sf)
        {
            /* 器件没接受(或顺手改到了别的位): 写回原值, 不留半改状态 */
            (void)hw_i2c_write(ax->id, FOC_ENC_ADDR8, FOC_ENC_REG_CONF, orig);
            ax->enc.sf = enc_sf_read(ax);
            return 1u;
        }
    }

    ax->enc.sf = (uint8_t)(hi & FOC_ENC_SF_MASK);
    return 0u;
}

/* 上电调用一次: 先读回(人要看), g_enc_sf 给了 0..3 才改写并校验 */
void enc_conf_init(foc_axis_t *ax)
{
    ax->enc.sf = enc_sf_read(ax);

    if (g_enc_sf <= 3u && enc_set_sf(ax, g_enc_sf) != 0u)
        ax->enc.sf = enc_sf_read(ax);   /* 写失败: 回到"实测值", 不假装知道 */
}

/* ============================================================================
 *  角度 / 测速(纯计算, 不碰 I2C)
 * ============================================================================ */

/** 由原始单圈角得到累计角
 *
 *  ★★ 两条铁律 ★★
 *  (1) 过零判定用【上一拍被接受的原始角】(e->last), 不能用 e->total 反推: 混用后只要某处
 *      把基准清 0, 下一拍就算出 d≈6.2rad 的假过零, 位置瞬间跳 -6.28rad。
 *  (2) 脏样本闸门必须【按间隔】判且要能从粘滞里爬出来: 丢弃分支不更新基准, 基准一旦过期,
 *      之后每拍都算出同一个大增量被同样丢掉 —— 位置永久冻结且不报错。修法两层: 间隔 >=
 *      FOC_ENC_GAP_MIN_US 重建基准; 连续 FOC_ENC_JUMP_RUN_MAX 拍判脏也强制重建。
 *  两层只影响 total, 不影响电角度(由 raw 直接算), 所以重建基准不会让矢量跑错相位。
 */
float enc_angle_from_raw(foc_enc_t *e, float raw)
{
    float    d, thr;
    float    prev = e->last;
    uint32_t now  = foc_time_us();
    uint32_t gap  = (uint32_t)(now - e->ok_ts);

    /* 第一次采样(或刚复位跟踪): 只落基准, 不判过零 */
    if (!e->valid)
    {
        e->valid    = 1u;
        e->last     = raw;
        e->raw      = raw;
        e->total    = e->rot * FOC_2PI + raw;
        e->ok_ts    = now;
        e->jump_run = 0u;
        return e->total;
    }

    d = raw - prev;

    /* 过零门限按间隔缩放: thr = 2pi - 100rad/s*gap; 1kHz 下 6.23rad, 比 0.8*2pi 严 12 倍 */
    {
        float dmax = FOC_ENC_WRAP_MAX_RAD_S * (float)gap * 1e-6f;

        if (dmax < FOC_ENC_WRAP_MIN_RAD) dmax = FOC_ENC_WRAP_MIN_RAD;
        if (dmax > FOC_ENC_WRAP_MAX_RAD) dmax = FOC_ENC_WRAP_MAX_RAD;
        thr = FOC_2PI - dmax;
    }

    if (d > thr)
    {
        e->rot -= 1.0f;                     /* 从 ~2PI 跳到 ~0: 正向跨零 */
    }
    else if (d < -thr)
    {
        e->rot += 1.0f;                     /* 反向跨零 */
    }
    else if (d > FOC_ENC_JUMP_MAX || d < -FOC_ENC_JUMP_MAX)
    {
        /* 既非过零又大得不合理: 短间隔下只能是脏样本; 间隔是唯一能区分"脏样本/基准过期"的信息 */
        e->jump_run++;

        if (gap >= FOC_ENC_GAP_MIN_US || e->jump_run >= FOC_ENC_JUMP_RUN_MAX)
        {
            e->gap_resync++;                /* 基准过期/粘滞: 重建, 不丢 */
            e->jump_run = 0u;
            /* 落到下面的正常接受路径, 把基准更新掉 */
        }
        else
        {
            e->jump_drop++;
            return e->total;                /* 真脏样本: 不动基准 */
        }
    }
    else
    {
        e->jump_run = 0u;
    }

    e->last  = raw;
    e->raw   = raw;
    e->total = e->rot * FOC_2PI + e->last;
    e->ok_ts = now;
    return e->total;
}

/** 窗内最小二乘斜率 —— 用上窗口里【每一个】样本, 而不是只取首尾两个
 *
 *  y = a + v*t 的 v。相比两端点差分:
 *    · 同样的窗宽, 随机噪声小约 √(n(n-1)/12) 倍(n=20 时 1.8 倍);
 *    · 用【真实时间戳】而不是名义 1ms, 非阻塞 I2C 造成的间隔抖动不再变成速度纹波;
 *    · 单个异常样本只影响 1/n, 不会像两端点那样让整个窗口跟着错。
 *  群延迟两者一样(都≈窗宽/2), 但同样的噪声水平下最小二乘能用【更短的窗】——
 *  低速"降滞后"的全部来源就在这里。
 *
 *  ★ t 用【秒】而不是毫秒: 毫秒尺度下 Σt² 与 (Σt)² 同量级, 相减白丢有效位。
 *  ★ 角度先减 ref(本拍累计角): 多圈运行后 total 能到几百 rad, 直接代入会掉精度。
 *  ★ 只读, 不改 e 的任何状态 —— 调用方按需把 used 记进 dbg_n。
 */
static float win_slope_lsq(const foc_enc_t *e, uint8_t start, uint8_t cnt,
                           float ref, uint32_t now_ts)
{
    float   st = 0.0f, sy = 0.0f, stt = 0.0f, sty = 0.0f, den, n = (float)cnt;
    uint8_t k;

    for (k = 0u; k < cnt; k++)
    {
        uint8_t i = (uint8_t)((start + k) % FOC_VEL_WIN_N);
        /* t: 相对"现在"秒数, 负值 = 过去。★ 必须带负号: 用正 age 时时间轴是倒着走的,
         *    拟合出来的斜率正好反号(离线用合成数据核过: 1 rad/s 会算成 -1) */
        float   t = -(float)(uint32_t)(now_ts - e->win_ts[i]) * 1e-6f;
        float   y = e->win_ang[i] - ref;

        st  += t;
        sy  += y;
        stt += t * t;
        sty += t * y;
    }

    den = n * stt - st * st;
    if (den > -1e-9f && den < 1e-9f) return 0.0f;   /* 样本全挤在同一时刻: 定不出斜率 */

    return (n * sty - st * sy) / den;
}

/** 临界阻尼 2 阶跟踪 PLL 速度观测器 ('T e 2 [<bw_hz>]')
 *
 *  自然频率 wn = 2*pi*bw, 阻尼比 zeta = 1.0 -> Kp = 2*wn, Ki = wn^2。
 *  等效群延迟 = 2/wn = 1/(pi*bw): 18Hz ~ 17.7ms, 35Hz ~ 9.1ms。
 *  采用半隐式欧拉更新(先更新速度再更新位置), 在 1kHz / 80Hz 下仍绝对稳定。 */
static float enc_vel_pll_step(foc_enc_t *e, float total_angle, uint32_t now_ts)
{
    float dt, err, wn, kp, ki;

    if (!e->pll_init)
    {
        e->pll_pos  = total_angle;
        e->pll_vel  = 0.0f;
        e->pll_ts   = now_ts;
        e->pll_init = 1u;
        return 0.0f;
    }

    dt = foc_time_dt(now_ts, e->pll_ts);
    e->pll_ts = now_ts;

    if (dt <= 0.0f || dt > 0.05f)
    {
        e->pll_pos = total_angle;
        e->pll_vel = 0.0f;
        return 0.0f;
    }

    err = total_angle - e->pll_pos;
    if (err > FOC_PI || err < -FOC_PI)
    {
        e->pll_pos = total_angle;
        e->pll_vel = 0.0f;
        return 0.0f;
    }

    wn = FOC_2PI * g_vel_pll_bw_hz;
    kp = 2.0f * wn;
    ki = wn * wn;

    e->pll_vel += ki * err * dt;
    e->pll_pos += (e->pll_vel + kp * err) * dt;
    return e->pll_vel;
}

/** 加窗测速: 用一段【固定时间窗口】求平均速度
 *  ★ 必须加窗: @1ms 采样、1rad/s 时一个周期只走 0.65 个码, 1 码量化误差折算成速度就是
 *    1.53 rad/s —— 比目标还大。★ 窗口按【时间】选而非"凑够 20 个样本"(停止态 50Hz 时
 *    20 样本 = 400ms, 会混进对齐期的运动 -> ±31 rad/s 假速度)。
 *  ★ 索引只用绝对下标顺序遍历, 不掺"最新往回数 k 个"(写指针已前进, 叠加偏移会取错位置)。
 *  两道保险: dt 不足半个窗口、角差超半圈都不产出(假速度会让位置环朝反方向打一记)。
 *  估计器由 g_vel_est 选: 0 = 两端点差分, 1 = 窗内最小二乘, 2 = 临界阻尼跟踪 PLL。
 *  窗宽由 g_vel_win_ms 给, 在线可调('T e' / 'T w')。
 */
float enc_velocity_windowed(foc_enc_t *e, float total_angle, uint32_t now_ts)
{
    const uint8_t  N = (uint8_t)FOC_VEL_WIN_N;
    const uint32_t W = (uint32_t)g_vel_win_ms * 1000u;
    uint8_t  n, oldest, k, idx, cnt = 0u, start = 0u;
    float    dt, d, vel;

    /* 先写新样本 */
    e->win_ang[e->win_head] = total_angle;
    e->win_ts [e->win_head] = now_ts;
    e->win_head = (uint8_t)((e->win_head + 1u) % N);
    if (e->win_cnt < N) e->win_cnt++;

    if (g_vel_est == 2u)
    {
        vel = enc_vel_pll_step(e, total_angle, now_ts);
        e->dbg_n = 1u;
        return vel;
    }

    n = e->win_cnt;
    if (n < 2u)
    {
        e->pll_pos  = total_angle;
        e->pll_vel  = 0.0f;
        e->pll_ts   = now_ts;
        e->pll_init = 1u;
        return 0.0f;
    }

    oldest = (n < N) ? 0u : e->win_head;    /* 未满从 0 开始, 满了 head 就是最老 */

    /* 顺序扫: 取最后一个"距今 >= 窗口时间"的样本, 一个都没有就退回最旧的 */
    idx = oldest;
    for (k = 0u; k < n; k++)
    {
        uint8_t  cand = (uint8_t)((oldest + k) % N);
        uint32_t age  = (uint32_t)(now_ts - e->win_ts[cand]);

        if (age >= W) idx = cand;
        else break;
    }

    /* 同一趟再数"窗内(age <= 窗口时间)的样本": 最小二乘要用它们。环形缓冲按写入
     * 顺序连续存放, 所以窗内样本一定是 [start, start+cnt) 这一段连续下标 */
    for (k = 0u; k < n; k++)
    {
        uint8_t cand = (uint8_t)((oldest + k) % N);

        if ((uint32_t)(now_ts - e->win_ts[cand]) > W) continue;
        if (cnt == 0u) start = cand;
        cnt++;
    }

    dt = foc_time_dt(now_ts, e->win_ts[idx]);
    d  = total_angle - e->win_ang[idx];

    e->dbg_dt = dt;
    e->dbg_d  = d;

    /* 窗还在填 / 间隔异常: 这两个判据对两个估计器都成立, 放在分流之前 */
    if (dt < (0.5f * (float)W * 1e-6f)) return 0.0f;
    if (d >  (0.5f * FOC_2PI)) return 0.0f;
    if (d < (-0.5f * FOC_2PI)) return 0.0f;

    /* 窗内样本少于 4 个(采样被卡长/窗比采样周期还短): 退回两端点差分,
     * 别拿 2~3 个点去拟合 —— 那时的斜率方差比差分还大 */
    if (g_vel_est == 0u || cnt < 4u)
    {
        e->dbg_n = 2u;
        vel = d / dt;
    }
    else
    {
        e->dbg_n = cnt;
        vel = win_slope_lsq(e, start, cnt, total_angle, now_ts);
    }

    /* 同步跟随 PLL 状态, 保证在线切到 'T e 2' 时无冲击 */
    e->pll_pos  = total_angle;
    e->pll_vel  = vel;
    e->pll_ts   = now_ts;
    e->pll_init = 1u;
    return vel;
}

/** 清测速窗口。★ 全部估计量一起清: 只清 cnt 留着 vel/pll, 下一拍会拿旧速度当反馈 */
void enc_win_reset(foc_enc_t *e)
{
    e->win_cnt  = 0u;
    e->win_head = 0u;
    e->vel_raw  = 0.0f;
    e->vel      = 0.0f;
    e->dbg_n    = 0u;
    e->pll_pos  = 0.0f;
    e->pll_vel  = 0.0f;
    e->pll_init = 0u;
}

/** 复位跟踪状态(圈数/基准角)。valid=0 要求"下一个样本只当基准"。
 *  ★ 只在基准本无意义时调(上电、对齐开始); 停机/切模式/对齐完成【不要】调, total 要连续 */
void enc_reset_track(foc_enc_t *e)
{
    e->rot      = 0.0f;
    e->last     = 0.0f;
    e->total    = 0.0f;
    e->raw      = 0.0f;
    e->valid    = 0u;
    e->jump_run = 0u;
    e->ok_ts    = foc_time_us();
    enc_win_reset(e);
}

float enc_elec_from_raw(const foc_axis_t *ax, float raw)
{
    float a = (raw * (float)ax->pp * (float)ax->dir) - ax->zero_ang;

    a = fmodf(a, FOC_2PI);
    return (a >= 0.0f) ? a : (a + FOC_2PI);
}

float enc_zero_from_raw(const foc_axis_t *ax, float raw)
{
    float a = fmodf(raw * (float)ax->pp * (float)ax->dir, FOC_2PI);

    return (a >= 0.0f) ? a : (a + FOC_2PI);
}

/* ============================================================================
 *  自检('T v') —— 把生产函数喂进它平时见不到的输入组合
 * "停止态长时间手拨后从机停跟"的触发条件是"基准过期 + 真实转动 >1rad", 台架上让转子转起来
 * 只能进 RUN, 那样又被 1kHz 正常采样, 间隔不会变长 —— 不可重复。所以直接调
 * enc_angle_from_raw() 并伪造间隔, 把概率性故障变成确定性判据(与生产代码同源, 不会漂)。
 * ★ 用独立实例(s_selftest_enc), 绝不碰 g_axis[]: 自检不能扰动正在同步的两轴。
 * ============================================================================ */
static foc_enc_t s_selftest_enc;

uint8_t foc_encoder_self_test(void)
{
    foc_enc_t *e = &s_selftest_enc;
    uint8_t    bad = 0u;

    /* 1: 短间隔 + 小增量 -> 必须接受 */
    memset(e, 0, sizeof(*e));
    e->ok_ts = foc_time_us();
    (void)enc_angle_from_raw(e, 0.0f);
    e->ok_ts = foc_time_us() - 500u;
    (void)enc_angle_from_raw(e, 0.01f);
    if (e->total < 0.005f || e->total > 0.015f) bad |= 0x01u;

    /* 2: 短间隔 + 大增量 -> 必须丢, 且不动基准 */
    memset(e, 0, sizeof(*e));
    e->ok_ts = foc_time_us();
    (void)enc_angle_from_raw(e, 0.0f);
    e->ok_ts = foc_time_us() - 500u;
    {
        float before = e->total;

        (void)enc_angle_from_raw(e, 2.0f);          /* 1ms 走 2rad 不可能 */
        if (e->total != before)  bad |= 0x02u;
        if (e->jump_drop != 1u)  bad |= 0x02u;
    }

    /* 3: 长间隔 + 大增量 -> 必须重建, 不能丢(否则位置冻结) */
    memset(e, 0, sizeof(*e));
    e->ok_ts = foc_time_us();
    (void)enc_angle_from_raw(e, 0.0f);
    e->ok_ts = foc_time_us() - (FOC_ENC_GAP_MIN_US + 27000u);   /* 30ms 间隔 */
    {
        float before = e->total;

        (void)enc_angle_from_raw(e, 2.0f);
        if (e->total <= before)  bad |= 0x04u;
        if (e->gap_resync != 1u) bad |= 0x04u;
        if (e->jump_drop != 0u)  bad |= 0x04u;
    }

    /* 4: 连续短间隔脏样本 -> 粘滞后必须强制重建(否则基准卡死) */
    memset(e, 0, sizeof(*e));
    e->ok_ts = foc_time_us();
    (void)enc_angle_from_raw(e, 0.0f);
    {
        uint8_t i;

        for (i = 0u; i < FOC_ENC_JUMP_RUN_MAX; i++)
        {
            e->ok_ts = foc_time_us() - 500u;
            (void)enc_angle_from_raw(e, 2.0f + (float)i * 0.01f);
        }
        if (e->gap_resync == 0u) bad |= 0x08u;
        if (e->total < 1.0f)     bad |= 0x08u;
    }

    /* 5: 过零边界上的脏样本【不能】被当成跨零
     * 构造: 基准 0.2rad, 下一拍被干扰成 6.0rad, 1ms 内 d=+5.8rad。旧实现 5.8 > 0.8*2pi 会
     * 判成跨零 -> total 少一整圈 -> 同步从机跟着转一圈("主机突然复位") */
    memset(e, 0, sizeof(*e));
    e->ok_ts = foc_time_us();
    (void)enc_angle_from_raw(e, 0.2f);
    e->ok_ts = foc_time_us() - 500u;
    {
        float before = e->total;
        float rot0   = e->rot;

        (void)enc_angle_from_raw(e, 6.0f);
        if (e->rot != rot0)     bad |= 0x10u;
        if (e->total != before) bad |= 0x10u;
        if (e->jump_drop != 1u) bad |= 0x10u;
    }

    return bad;
}
