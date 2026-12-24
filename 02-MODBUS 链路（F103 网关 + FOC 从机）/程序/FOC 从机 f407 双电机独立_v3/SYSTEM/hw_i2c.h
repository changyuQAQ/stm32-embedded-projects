/**
 * @file    hw_i2c.h
 * @brief   两条编码器 I2C 总线(I2C1 = A 轴 / I2C2 = B 轴)的唯一传输层
 *
 * 为什么需要两条: 两颗 AS5600 都是固定地址 0x36, 无法挂在同一条总线上。
 *   A 轴: I2C1  PB8=SCL / PB9=SDA   (冠军板上是共享 IIC 总线, 已有 4.7K 上拉)
 *   B 轴: I2C2  PB10=SCL / PB11=SDA (V3P 那两条通道自带上拉)
 *
 * ★ 原工程这里有两份几乎相同的驱动(AS5600.c / AS5600_I2C2.c), 同一套时序抄了
 *   两遍, 各带一套超时与计数。现在只有一份: 外设/引脚/时钟做成表, 传输函数
 *   与总线操作只有一处实现。
 *
 * ★★ 两种用法, 别混 ★★
 *   hw_i2c_start() + hw_i2c_poll()   非阻塞。1 kHz 采样路径用这个 —— 等总线
 *                                    的 490us 让给主循环, 双轴才能重叠。
 *   hw_i2c_read()                    阻塞 = 上面两个的组合。一次性读(磁铁在位、
 *                                    对齐取点)用, 那些地方不在环里。
 */
#ifndef HW_I2C_H
#define HW_I2C_H

#include "stm32f4xx.h"

#define HW_I2C_BUS_NUM   2u
#define HW_I2C_BUS_A     0u
#define HW_I2C_BUS_B     1u

/* 阻塞读的自旋上限(只在 hw_i2c_read 里用)。
 * 一次事件等待约 90us/字节, 整笔事务最坏 ~1ms; 这里放到 ~5ms, 只当"总线粘死"
 * 的兜底。非阻塞路径不用它 —— 那条路的超时由 FOC_I2C_TIMEOUT_US 按时间判。 */
#define HW_I2C_TIMEOUT_SPINS   100000u

/* 发 START 前等 BUSY 落下的自旋上限。
 * 上一笔的 STOP 要等最后一个字节移完(100kHz 下 ~10us)才真正发出, 期间 BUSY 为 1。
 * 这里给到约 100us(= 正常值的 10 倍), 超了才认为是真粘死。 */
#define HW_I2C_BUSY_SPINS      2000u

/* 同一状态最多连续进多少次中断。
 * 正常推进时每个字节约 90us, 中断会因 TXE 连进几十次; 4000 相当于 ~4ms,
 * 只有"总线上根本没有回应"才会走到。超了就放弃这笔, 把 CPU 还给主循环。 */
#define HW_I2C_ISR_SPINS       4000u

void     hw_i2c_init(uint8_t bus);        /* 幂等 */

/* 发起一笔读(不阻塞)。返回 0 = 已发起, 1 = 参数非法/总线忙 */
uint8_t  hw_i2c_start(uint8_t bus, uint8_t addr8, uint8_t reg,
                      uint8_t *buf, uint8_t len, uint32_t now_us);

/* 收结果: 0 = 成功, 1 = 失败, 2 = 还在读。
 * now_us 传调用方的时间戳: 超过 FOC_I2C_TIMEOUT_US 就中止并报失败。
 * 传 0 表示不判超时(阻塞读用自旋计数) */
uint8_t  hw_i2c_poll(uint8_t bus, uint32_t now_us);

/* 从寄存器 reg 起突发读 len 字节(阻塞)。返回 0 = 成功, 1 = 失败(已清总线) */
uint8_t  hw_i2c_read(uint8_t bus, uint8_t addr8, uint8_t reg,
                     uint8_t *buf, uint8_t len);

/* 写一个字节(寄存器 + 1 字节数据), 阻塞。
 * ★ 只给"一次性器件配置"用(AS5600 CONF)。控制路径上不要调 —— 它会等总线 */
uint8_t  hw_i2c_write(uint8_t bus, uint8_t addr8, uint8_t reg, uint8_t data);

/* 丢弃进行中的事务并把总线放回干净态(不产生失败计数) */
void     hw_i2c_abort(uint8_t bus);

/* 轻量清理: 清 AF/STOP 残留 + 重新使能 ACK。每次事务失败都调 */
void     hw_i2c_clear(uint8_t bus);

/* 整个外设 DeInit + 重配。给"总线粘死"用 —— F4 的 I2C 会粘在 BUSY/AF, 且是粘住
 * 的(重试多少次都一样), 只能重初始化。
 * ★ 限流由调用方负责: 重初始化要几十微秒且会打断同总线上的读写 */
void     hw_i2c_reinit(uint8_t bus);

#endif /* HW_I2C_H */
