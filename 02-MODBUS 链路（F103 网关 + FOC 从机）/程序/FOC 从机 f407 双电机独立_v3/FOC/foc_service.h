/**
 * @file    foc_service.h
 * @brief   调试 / 标定 / 诊断 服务入口(给命令层用的"工具箱")
 *
 * 这些入口都不在控制路径上: 由串口命令(或上位机脚本)显式触发, 因此在
 * foc_axis.h 的"每拍接口"之外单独成一篇, 读控制代码时不会被它们打断。
 */
#ifndef FOC_SERVICE_H
#define FOC_SERVICE_H

#include "foc_axis.h"

/* ---- 编码器闸门自检('T v')
 * 把生产函数 enc_angle_from_raw() 喂进它平时见不到的输入组合(伪造采样间隔),
 * 于是"停止态长时间手拨后位置冻结"这类 bug 可以被确定性验证。
 * @return 0 = 全部通过; 否则失败位掩码:
 *         0x01 短间隔小增量被误丢        0x02 短间隔大增量没被丢/动了基准
 *         0x04 长间隔大增量被丢掉        0x08 连续脏样本没强制重建
 *         0x10 过零边界脏样本被当成跨零 */
uint8_t foc_encoder_self_test(void);

/* ---- AS5600 慢速滤波档位('T sf')
 * 读回 0..3 的档位(0=16x 2.2ms .. 3=2x 0.29ms), 0xFF = 读不到。
 * 写: 读-改-写 + 读回校验, 返回 0 = 已生效且读回一致(失败时器件保持原值)。
 * ★ 这两条放在"对外工具箱"而不是 foc_internal.h: 命令层只需要这两个器件配置
 *   入口, 不该为了它们把整个 FOC 内部接口拉进可见范围。 */
uint8_t enc_sf_read(foc_axis_t *ax);
uint8_t enc_set_sf (foc_axis_t *ax, uint8_t sf);

/* ---- 运行态零漂重标('T ct')
 * 排队, 该轴第一次进入 VEL 空转态时在 1kHz 路径上采 512 拍。
 * 返回 0 = 拒绝(轴号越界或已在队列里) */
uint8_t foc_axis_trim_request(uint8_t id);

/* ---- 'D' 调试录波 */
void    foc_trace_start(foc_axis_t *ax);
/* 分块吐出(缓冲放得下多少就吐多少), 由主循环每轮调一次。返回样本数 */
uint8_t foc_trace_dump(foc_axis_t *ax);

/* ---- 齿槽补偿('C' / 'X') */
uint8_t foc_cog_start(uint8_t id);        /* 0 = 拒绝(已打印原因) */
uint8_t foc_cog_busy(uint8_t id);
void    foc_cog_abort(foc_axis_t *ax);
void    foc_cog_status(uint8_t id);
void    foc_cog_dump_table(uint8_t id);

extern float   g_cog_scale;               /* V/rad, 0 = 关掉补偿 */
extern float   g_cog_gate;                /* rad/s, 高于它不补偿 */
extern uint8_t g_cog_vel_on;              /* 1 = 速度环(VEL)也叠加齿槽前馈 */

#endif /* FOC_SERVICE_H */
