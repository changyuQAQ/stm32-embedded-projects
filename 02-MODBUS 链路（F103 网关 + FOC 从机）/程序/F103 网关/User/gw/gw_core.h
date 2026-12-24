#ifndef __GW_CORE_H
#define __GW_CORE_H

#include "sys.h"
#include "gw_proto.h"

/* ==========================================================================
 * 网关核心：把 PC 的 CAN 请求翻译成 Modbus RTU 事务，再把结果编码回 CAN
 *
 * 数据流：
 *   PC --0x181--> F103 --485--> F407(从机) --485--> F103 --0x182--> PC
 *                                  ↑
 *                      后台轮询：每 500ms 读 4 个保持寄存器做镜像缓存
 *
 * 设计约束（都是踩过的坑）：
 *   1. 主循环绝不能因为 485 超时停摆 —— 所有 485 交互走 mb_master 状态机。
 *   2. 应答可能超过 CAN 单帧 8 字节上限 -> 统一走 ISO-TP (ISO 15765-2)
 *      单帧(SF) / 首帧+连续帧(FF+CF) 传输，应用层不再手写分片。
 *   3. 后台轮询和 PC 请求会抢同一条 485 总线，
 *      优先级：PC 请求 > 后台轮询。轮询发现总线忙就跳过这一轮，绝不等。
 * ==========================================================================*/

/* 缓存：后台轮询保持寄存器的镜像 */
#define GW_CACHE_REGS       4

typedef struct {
    u16 val[GW_CACHE_REGS];
    u8  valid;              /* 至少成功读到过一次 */
    u32 last_ok_ms;
    u32 poll_ok;
    u32 poll_err;
} gw_cache_t;

extern gw_cache_t gw_cache;

/* 网关自身统计 */
typedef struct {
    u32 can_req_rx;         /* 收到的 0x181 请求数 */
    u32 can_rsp_tx;         /* 发出的 0x182 应答包数（已递交给 ISO-TP） */
    u32 can_bad_frame;      /* 格式不对的请求 */
    u32 can_unknown_cmd;    /* 未知命令 */
    u32 can_busy_drop;      /* 因为事务队列满而丢掉的请求 */
    u32 can_tx_evict;       /* 发送环满时被挤掉的旧帧 */
    u32 loop_req;           /* 内部自检注入的请求数 */
    u32 loop_ok;            /* 自检成功的次数 */
    u32 loop_fail;          /* 自检失败的次数 */
    u32 uptime_s;
} gw_stats_t;

extern gw_stats_t gw_stats;

/* 初始化：绑定 mb 回调、初始化缓存 */
void gw_init(u32 rs485_baud, u8 slave_addr);

/* 主循环每圈调用：处理 CAN 请求 + 后台轮询 + 状态帧节拍 */
void gw_poll(void);

/* PC 侧调试口（USART1）人可读的计数打印，每 5 秒一次 */
void gw_print_stats(void);

/*
 * 内部自检（self-test）：在没有 CAN 收发器 / 没有 PC 的情况下，
 * 直接把一条请求喂给同一套解析逻辑，走完整的 485 事务，并校验结果。
 *
 * 这是本工程唯一能在"只有板子 + USB-485"的条件下证明网关整体正确的方法：
 *   请求解析 -> 485 组帧 -> CRC -> 收应答 -> 应答数据校验
 * 全程除了最后一步"上 CAN 总线"之外，和真实链路完全一致。
 *
 * 开关：main.c 里的 GW_SELFTEST（默认 0，可串口输入 "st" 按需触发，或置 1 开启周期自检）
 */
void gw_selftest(void);

/* 按需立即触发一次板内 485 自检（供调试串口 "st" 命令调用） */
void gw_selftest_trigger(void);

/* 自检结果（供 gw_print_stats 和串口命令读取） */
extern u8 gw_selftest_stage;    /* 0=未开始 1=已发请求 2=已完成 */

/*
 * CAN 环回全链路自检 —— 手上没有 CAN 收发器时唯一能证明 CAN 侧正确的方法。
 *
 * 原理：把 CAN1 切到 LoopBack 模式（芯片内部把 TX 直接接到自己的 RX，
 * 不需要外部收发器，也不需要 ACK）。然后：
 *   1. 往发送队列塞一帧真正的 0x181 请求
 *   2. 它经过 CAN 控制器 -> 内部环回 -> RX FIFO -> 接收中断 -> 网关解析
 *   3. 网关照常做 485 事务，把结果编码成 0x182 再发出去
 *   4. 0x182 同样被环回，我们在接收队列里看到它，就说明整条链路通了
 *
 * 这一步验证的东西和真实总线完全一样：
 *   发送队列 / 邮箱 / 过滤器 / 接收中断 / ISO-TP / 帧解析
 * 唯一没覆盖的是"收发器 + 双绞线 + 终端电阻"，那是纯硬件。
 *
 * 返回：0=通过  1=没有收到自己的请求  2=收到请求但没收到应答
 * 整个测试超时上限 600ms，期间会临时改 CAN 模式，结束后恢复 Normal。
 */
u8 gw_can_loopback_test(void);

#endif /* __GW_CORE_H */
