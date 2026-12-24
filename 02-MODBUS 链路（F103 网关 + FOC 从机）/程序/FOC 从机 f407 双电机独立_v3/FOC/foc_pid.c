/**
 * @file    foc_pid.c
 * @brief   增量式 PID
 *
 * 相对厂家 F103 例程改了三处, 每条都是踩出来的:
 *   (1) 限幅从写死的 6.3 变成传入参数: 本工程 voltage_limit=4.0V, 若仍按 6.3
 *       限幅, 输出能到意图上限的 1.6 倍, 等于把所有降发热工作推翻。
 *   (2) 新增 reset: 模式切换/故障停机必须清积分, 否则重进闭环第一拍会带着旧
 *       积分输出一个凭空的大电压。
 *   (3) 状态从全局改成实例(见头文件)。
 */
#include "foc_pid.h"
#include "foc_time.h"
#include "foc_common.h"

#define PID_LIMIT_DEFAULT   6.3f

void foc_pid_init(foc_pid_t *p)
{
    p->kp       = 0.0f;
    p->ki       = 0.0f;
    p->kd       = 0.0f;
    p->iterm    = 0.0f;
    p->last_err = 0.0f;
    p->out      = 0.0f;
    p->i_limit  = 0.0f;
    p->aw_en    = 0u;
    /* 时间戳必须落成"现在", 否则首次 step 的 Ts 是"上电至今", 一次顶满积分 */
    p->last_us  = foc_time_us();
}

void foc_pid_reset(foc_pid_t *p)
{
    p->iterm    = 0.0f;
    p->last_err = 0.0f;
    p->out      = 0.0f;
    p->last_us  = foc_time_us();
}

void foc_pid_set_gains(foc_pid_t *p, float kp, float ki, float kd)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
}

void foc_pid_set_i_limit(foc_pid_t *p, float i_limit)
{
    p->i_limit = i_limit;
}

void foc_pid_set_anti_windup(foc_pid_t *p, uint8_t en)
{
    p->aw_en = (uint8_t)(en ? 1u : 0u);
}

float foc_pid_step(foc_pid_t *p, float err, float limit)
{
    uint32_t ts_us = foc_time_us();
    float    ts, p_term, i_term, d_term, out, i_lim;

    if (!(limit > 0.0f)) limit = PID_LIMIT_DEFAULT;

    i_lim = (p->i_limit > 0.0f) ? p->i_limit : limit;

    ts = foc_time_dt(ts_us, p->last_us);
    if (ts <= 0.0f || ts > 0.05f) ts = 0.001f;   /* 首次/阻塞: 退回 1ms */

    p_term = p->kp * err;
    i_term = foc_clamp(p->iterm + p->ki * 0.5f * ts * err, -i_lim, i_lim);
    d_term = p->kd * (err - p->last_err) / ts;

    out = p_term + i_term + d_term;

    /* 条件积分: 本拍输出已越界, 且误差还在往同侧推 -> 本拍冻结积分。
     * 冻结(而不是清零)是因为清零会在限幅边界上制造跳变; 误差反向时照常积分,
     * 所以退饱和是即时的。 */
    if (p->aw_en &&
        ((out > limit && err > 0.0f) || (out < -limit && err < 0.0f)))
    {
        i_term = p->iterm;
        out = p_term + i_term + d_term;
    }

    out = foc_clamp(out, -limit, limit);

    p->last_err = err;
    p->iterm    = i_term;
    p->out      = out;
    p->last_us  = ts_us;

    return out;
}
