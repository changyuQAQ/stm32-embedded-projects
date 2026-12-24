/**
 * @file    foc_trace.c
 * @brief   'D' 调试采样环: 在 1kHz 采样点上记账, 由主循环分块吐出
 *
 * ── 六列数据的分工(w, pos, uq, err, id, iq) ─────────────────────────────
 *   前三列 = "环做了什么": 转速 / 位置 / 控制环这一拍要了多少电压
 *   第四列 = "环还差多少": 当前模式真正在用的误差
 *   后两列 = "转矩从哪来": dq 电流的【原始】读数
 *
 * ★ 判"跟得平不平"必须看第四列: 从机的转速会被主机的慢摆污染, 用 w 去判同步
 *   质量是错的。
 * ★ 判"速度起伏是被转矩推出来的还是机械自己的极限环"要看第五/六列: 判据是 iq
 *   与 dw/dt 的互相关(见 tools/_idqattr.py 的文件头)。
 */

#include "foc_internal.h"
#include "foc_service.h"
#include "hw_uart.h"

/* 在【编码器采样节拍】上把六列记进环里。
 *
 * ★ 必须只在 1kHz 采样点记录, 不能每个主循环轮次都记:
 *   主循环约 30kHz, 控制环 1kHz。若逐轮记, "N 拍"其实只有 N/30 ms —— 采到的是
 *   同一次控制输出的重复值(w 恒定、pos 几乎不动), 看起来"完全没有跳跃", 实际
 *   是采样窗口太短, 把要观察的现象整个漏掉了。只记 1kHz 点, 320 拍 = 320ms,
 *   才能覆盖若干次跳跃周期。 */
void trace_capture(foc_axis_t *ax)
{
    if (!ax->trace.on) return;                    /* 关闭时只多一次判断 */
    if (ax->trace.n >= FOC_DBG_N) return;         /* 已录满, 等自动吐出 */
    if (!ax->trace.tick) return;                  /* 只在新的编码器样本上记 */

    ax->trace.tick = 0u;
    ax->trace.w  [ax->trace.n] = (float)ax->dir * ax->enc.vel_raw;
    ax->trace.pos[ax->trace.n] = ctl_position_report(ax);

    /* ★ 记 uq_cmd(PID 输出)而不是 uq_out(斜率后的实际值): 排查"跳跃"时最想
     *   知道的是"控制环这一拍要了多少电压", 后者会把问题掩盖成"电压缓慢变化" */
    ax->trace.uq [ax->trace.n] = ax->uq_cmd;

    /* ★ 第 4 列: 位置误差(POS/SYNC)。速度模式下 pos_err 不是这个意思, 记 0
     *   而不是留一个会被误读的旧值 —— "同一列在不同模式下含义不同"正是本工程
     *   反复强调的诊断陷阱 */
    ax->trace.err[ax->trace.n] = (ax->mode == FOC_MODE_POS || ax->mode == FOC_MODE_SYNC)
                                 ? ax->pos_err : 0.0f;

    /* ★ 第 5/6 列: dq 电流原始读数。四条通路都会在本拍先调 cur_track_idq()
     *   一次, 所以这里拿到的是【本拍同一份 Park 变换】算出来的值, 没有错拍 */
    ax->trace.id [ax->trace.n] = ax->cur.id_raw;
    ax->trace.iq [ax->trace.n] = ax->cur.iq_raw;

    ax->trace.n++;
}

void foc_trace_start(foc_axis_t *ax)
{
    if (!ax) return;
    ax->trace.n       = 0u;
    ax->trace.out     = 0u;
    ax->trace.dumping = 0u;
    ax->trace.tick    = 0u;
    ax->trace.on      = 1u;
}

/* 一列样本的极小/极大值。
 * ★ 六列各写一遍 "if (<) if (>)" 就是 24 行纯噪音, 还会把"哪一列是什么"埋掉 ——
 *   统计行只关心峰峰值, 用一个工具把六次调用摊平。 */
static void col_minmax(const float *v, uint16_t n, float *lo, float *hi)
{
    uint16_t i;

    *lo = *hi = v[0];
    for (i = 1u; i < n; i++)
    {
        if (v[i] < *lo) *lo = v[i];
        if (v[i] > *hi) *hi = v[i];
    }
}

/* 把采样环里的样本吐出来, 一行一拍。
 * @return 实际输出的样本数(截到 255)
 *
 * ★★ 必须【分块吐出】★★
 *  320 行 ≈ 8.3KB, 而发送环只有 4KB。缓冲满时是【静默丢字节】的, 于是 dump 从
 *  中途开始就变成缺头少尾的碎行 —— 实测 tools 侧解析出 0 个样本, 看起来像"环没
 *  录到东西", 其实是吐不出去。
 *  更关键的是: 一口气打完会【占住主循环】约 0.7s, 若此时另一个轴还在跑, 控制输出
 *  就停在那里 0.7s —— 那是失控。做法: 每次只吐缓冲放得下的那么多行。
 * ★ 表头(统计行)只在开头打一次, 用 trace.dumping 记状态。
 * ★ 统计行与样本行之间那条 "i:w,pos,uq,err,id,iq" 是 tools 的解析锚点, 不要改。
 */
uint8_t foc_trace_dump(foc_axis_t *ax)
{
    uint16_t i, n;
    float    w_lo, w_hi, p_lo, p_hi, u_lo, u_hi;
    float    e_lo, e_hi, id_lo, id_hi, iq_lo, iq_hi;

    if (!ax) return 0u;
    if (!ax->trace.on) return 0u;

    n = ax->trace.n;
    if (n > FOC_DBG_N) n = FOC_DBG_N;

    if (!ax->trace.dumping)
    {
        if (n == 0u)
        {
            ax->trace.on = 0u;
            hw_uart_printf("[A%d dbg] no samples (issue 'D' right after moving)\r\n",
                           (int)ax->id);
            return 0u;
        }
        if (hw_uart_tx_free() < 300u) return 0u;   /* 等空间放表头 */

        /* 峰峰值是最能说明"抖不抖"的量, 比逐行读几十个数快得多 */
        col_minmax(ax->trace.w,   n, &w_lo,  &w_hi);
        col_minmax(ax->trace.pos, n, &p_lo,  &p_hi);
        col_minmax(ax->trace.uq,  n, &u_lo,  &u_hi);
        col_minmax(ax->trace.err, n, &e_lo,  &e_hi);
        col_minmax(ax->trace.id,  n, &id_lo, &id_hi);
        col_minmax(ax->trace.iq,  n, &iq_lo, &iq_hi);

        hw_uart_printf("[A%d dbg] n=%u  w pp=%.3f (%.3f..%.3f)  pos span=%.4f  "
                       "uq pp=%.2f (%.2f..%.2f)  err %.4f..%.4f (pp %.4f)\r\n",
                       (int)ax->id, (unsigned)n, (double)(w_hi - w_lo),
                       (double)w_lo, (double)w_hi,
                       (double)(p_hi - p_lo), (double)(u_hi - u_lo),
                       (double)u_lo, (double)u_hi,
                       (double)e_lo, (double)e_hi, (double)(e_hi - e_lo));

        /* ★ id/iq 的统计另起一行: _bench.parse_dump 用正则匹配上面那一行的固定
         *   前缀, 把新字段插在中间会静默解析失败(工具报 0 样本)。只在末尾追加 */
        hw_uart_printf("[A%d dbg] id pp=%.4f (%.4f..%.4f)  iq pp=%.4f (%.4f..%.4f)\r\n",
                       (int)ax->id,
                       (double)(id_hi - id_lo), (double)id_lo, (double)id_hi,
                       (double)(iq_hi - iq_lo), (double)iq_lo, (double)iq_hi);
        hw_uart_puts("[A dbg] i:w,pos,uq,err,id,iq\r\n");

        ax->trace.dumping = 1u;
        ax->trace.out     = 0u;
    }

    /* 一行约 36~44 字节(含 id/iq 两列), 留 80 字节余量给别的输出 */
    while (ax->trace.out < n)
    {
        if (hw_uart_tx_free() < 80u) return n;   /* 没空间了, 下一轮继续 */

        i = ax->trace.out;
        hw_uart_printf("%u:%.3f,%.4f,%.2f,%.4f,%.3f,%.3f\r\n", (unsigned)i,
                       (double)ax->trace.w[i],
                       (double)ax->trace.pos[i],
                       (double)ax->trace.uq[i],
                       (double)ax->trace.err[i],
                       (double)ax->trace.id[i],
                       (double)ax->trace.iq[i]);
        ax->trace.out++;
    }

    ax->trace.dumping = 0u;
    ax->trace.on      = 0u;      /* 吐完才关: 边吐边记会把刚吐的样本覆盖掉 */
    return (uint8_t)((n > 255u) ? 255u : n);
}
