#ifndef __MB_MASTER_H
#define __MB_MASTER_H

#include "sys.h"

/* ==========================================================================
 * Modbus RTU 主站（非阻塞状态机）
 *
 * 为什么不写成阻塞函数：
 *   老版本 mb_read_holding() 一次事务要 while 等 100ms 超时，
 *   期间主循环停摆 —— CAN 状态帧发不出去，实测 10 秒只收到 11 帧。
 *   这里改成状态机：主循环每圈调一次 mb_poll()，事务在后台推进，
 *   CAN 收发完全不受影响。
 *
 * 一次只允许一个事务在飞（RTU 是半双工总线，这是硬要求）。
 * 事务队列深度 3，PC 连发请求时不会因为 BUSY 全部丢掉。
 *
 * ---------------------------------------------------------------------
 * 帧格式（Modbus RTU，大端）：
 *   请求  从机地址(1) 功能码(1) 数据(N) CRC16(2, 低字节先)
 *   应答  ...
 *   帧间静默：3.5 个字符时间。115200 下 1 字符 ≈ 87us -> 3.5 字符 ≈ 0.3ms，
 *   实际按 2ms 处理（够用且更抗抖动）。
 * ==========================================================================*/

/* ---------------------------- 功能码 ---------------------------- */
#define MB_FC_READ_HOLDING   0x03
#define MB_FC_READ_INPUT     0x04
#define MB_FC_WRITE_SINGLE   0x06
#define MB_FC_WRITE_MULTIPLE 0x10

/* ---------------------------- 参数 ---------------------------- */
#define MB_SLAVE_ADDR_DEFAULT   0x01
#define MB_TXN_QUEUE_SIZE       3       /* 事务队列深度 */
#define MB_PDU_MAX              256     /* 收发缓冲大小 */
#define MB_WRITE_MAX_REGS       16      /* 单次写多寄存器的上限 */
#define MB_WRITE_MAX_BYTES      (MB_WRITE_MAX_REGS * 2)
#define MB_TIMEOUT_MS           200     /* 单次事务超时（115200 下很宽松） */
#define MB_GAP_MS               2       /* 帧间静默 */

/* 发送回显丢弃（适配"发送时会把 TX 回显到 RX"的自动流向 485 模块）。
 *
 *   1 = 先把刚发出去的 req_len 个回显字节逐字节比对丢弃，再从后面的字节里
 *       解析应答（适用于会回显的自动流向模块；实测 2026-12-16 早段接线）
 *   0 = 接收流里没有回显，收到的就是应答（2026-12-16 晚段最终接线实测：
 *       抓网关 485 接收环是连续的 9 字节应答 `01 04 04 ..`，没有 8 字节请求
 *       回显 —— 当前硬件用这个；误置 1 会把应答的前 2 个字节当回显吃掉，
 *       表现为 [MB] bad 狂涨、ok 恒 0）
 *
 * 判据：置 1 后若 `[MB] bad` 涨而 `ok` 不涨，说明实际没有回显，改回 0。 */
#define MB_RX_ECHO_CANCEL       0

/* 事务结果 */
typedef enum {
    MB_RES_OK = 0,
    MB_RES_PENDING,         /* 还在飞 */
    MB_RES_TIMEOUT,         /* 从机没应答 */
    MB_RES_CRC,             /* CRC 校验失败 */
    MB_RES_EXCEPTION,       /* 从机返回异常码 0x80|FC */
    MB_RES_BADFRAME,        /* 帧格式不对（长度/地址/功能码） */
    MB_RES_NO_QUEUE         /* 队列满 */
} mb_result_t;

/* 事务来源（彻底隔离 PC / 后台轮询 / 板内自检，避免 seq 碰撞） */
typedef enum {
    MB_ORIG_PC = 0,
    MB_ORIG_BG,
    MB_ORIG_SELFTEST
} mb_origin_t;

/* 事务描述 */
typedef struct {
    u8   slave;                     /* 从机地址，0 表示用默认地址 */
    u8   fc;                        /* 功能码 */
    u8   seq;                       /* 调用方序号，原样带回 */
    u8   gw_cmd;                    /* 原始网关命令字（随事务绑定，避免队列并发覆盖） */
    u8   origin;                    /* 事务来源：mb_origin_t */
    u16  reg;                       /* 起始寄存器 */
    u16  cnt;                       /* 寄存器数量 */
    u16  value;                     /* 写单个时的值 */
    u8   dlen;                      /* 写多个时的数据字节数 */
    u8   data[MB_WRITE_MAX_BYTES];  /* 写多个时的数据（大端，原样上线） */
} mb_txn_t;

/* ---------------------------- 统计 ---------------------------- */
typedef struct {
    u32 poll_calls;         /* mb_poll 调用次数 */
    u32 txn_started;        /* 发起的事务数 */
    u32 txn_ok;             /* 成功事务数 */
    u32 txn_timeout;        /* 超时次数 */
    u32 txn_crc;            /* CRC 错次数 */
    u32 txn_exception;      /* 从机异常次数 */
    u32 txn_badframe;       /* 帧格式错次数 */
    u32 tx_bytes;           /* 485 发字节 */
    u32 last_err_ms;        /* 最近一次出错的时间戳 */
    u32 last_ok_ms;         /* 最近一次成功的时间戳 */
    u32 last_rx_len;        /* 最近一次收到多少字节 */
} mb_stats_t;

extern mb_stats_t mb_stats;

/* 初始化（bound 波特率，slave 默认从机地址） */
void mb_master_init(u32 bound, u8 slave);

/* 主循环每圈调用一次：推进状态机。非阻塞 */
void mb_poll(void);

/*
 * 提交一个事务（立刻返回，不等总线）：
 *   返回 MB_RES_PENDING 表示已入队
 *   返回 MB_RES_NO_QUEUE 表示队列满
 * 结果通过回调拿到。
 */
mb_result_t mb_submit(const mb_txn_t *txn);

/* 事务完成回调（在 mb_poll 里被调用，注意不要在里面做长耗时操作） */
typedef void (*mb_done_cb_t)(const mb_txn_t *txn, mb_result_t res,
                             const u8 *data, u16 len);

void mb_set_done_callback(mb_done_cb_t cb);

/* 总线事务是否全部完成 */
u8   mb_is_idle(void);

/* CRC16/MODBUS 工具（PC 侧 Python 实现与此一致） */
u16  mb_crc16(const u8 *buf, u16 len);

#endif /* __MB_MASTER_H */
