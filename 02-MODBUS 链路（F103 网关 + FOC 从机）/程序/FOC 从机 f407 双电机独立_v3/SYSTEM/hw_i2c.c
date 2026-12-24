/**
 * @file    hw_i2c.c
 * @brief   两条编码器 I2C 总线: 初始化 / 读事务(中断状态机) / 粘死恢复
 *
 * ★★ 为什么读事务要做成"发起 + 轮询"而不是一次阻塞到底 ★★
 *   一次 2 字节读在 100 kHz 上约 490 µs, 全部是【等总线】, CPU 什么也干不了。
 *   两条总线是独立的硬件, 本来可以同时跑; 但阻塞写法则把它们串成 980 µs,
 *   双轴闭环时主循环只剩 ~1 kHz(实测 975 Hz), 采样余量为零。
 *
 *   现在: callers 用 hw_i2c_start() 发起, 立刻返回; 中断里推进状态机;
 *   主循环用 hw_i2c_poll() 收结果。两轴的两笔事务在时间上重叠, 主循环
 *   在等待期间照常跑(实测双轴闭环从 975 Hz 回到 ~30 kHz)。
 *
 * ★ 阻塞接口 hw_i2c_read() 保留: 它是上面两个函数的"发起+自旋"组合,
 *   给一次性读(磁铁在位、对齐取点)用 —— 那些地方不在环里, 阻塞无所谓。
 *
 * ★ 状态机只用【事件标志】推进, 不用延时; 超时由 poll() 按调用方给的时间戳判,
 *   这样 hw 层不需要知道任何时间源。
 */

#include "hw_i2c.h"
#include "foc_config.h"          /* FOC_I2C_CLOCK_HZ / FOC_I2C_TIMEOUT_US */

/* 一笔事务的状态 */
#define I2C_ST_IDLE    0u    /* 空闲(用上次的 res 汇报结果) */
#define I2C_ST_START   1u    /* 已发 START, 等 SB */
#define I2C_ST_ADDR_W  2u    /* 已发 addr+W, 等 ADDR */
#define I2C_ST_REG     3u    /* 已写寄存器号, 等 BTF */
#define I2C_ST_START2  4u    /* 已发重复 START, 等 SB */
#define I2C_ST_ADDR_R  5u    /* 已发 addr+R, 等 ADDR */
#define I2C_ST_DATA    6u    /* 等数据(BTF / RXNE) */
#define I2C_ST_WDATA   7u    /* 已写数据字节, 等 BTF -> STOP(只走写路径) */

#define I2C_RES_BUSY   2u    /* poll 的"还没完"返回值 */

typedef struct
{
    /* ---- 静态配置: 表里写死 ---- */
    I2C_TypeDef  *i2c;
    GPIO_TypeDef *port;
    uint16_t      scl_pin;
    uint16_t      sda_pin;
    uint8_t       scl_src;
    uint8_t       sda_src;
    uint8_t       irqn_ev;
    uint8_t       irqn_er;
    uint8_t       idx;           /* HW_I2C_BUS_x, 给 ISR 里回调带 bus 参数的接口用 */

    /* ---- 运行时: 全部从 0 开始, 不显式赋 ---- */
    volatile uint8_t  st;        /* I2C_ST_xxx */
    volatile uint8_t  res;       /* 0 = 成功, 1 = 失败, 2 = 进行中 */
    uint8_t      *buf;           /* 接收缓冲(调用方持有) */
    uint8_t       len;           /* 1 或 2 字节 */
    uint8_t       n;             /* 本次已收字节数 */
    uint16_t      spin;          /* 同一状态连续进入次数(防中断风暴) */
    uint8_t       reg;
    uint8_t       addr8;
    uint8_t       wr;            /* 1 = 写事务(寄存器 + 1 个数据字节), 0 = 读事务 */
    uint8_t       wdata;         /* 写事务要送出去的那一个字节 */
    uint32_t      t_start;       /* 发起时间(调用方时间戳, 0 = 不判超时) */

    uint32_t      ops;
    uint32_t      errs;
} i2c_bus_t;

static i2c_bus_t s_bus[HW_I2C_BUS_NUM] =
{
    { I2C1, GPIOB, GPIO_Pin_8,  GPIO_Pin_9,  GPIO_PinSource8,  GPIO_PinSource9,
      I2C1_EV_IRQn, I2C1_ER_IRQn, HW_I2C_BUS_A },
    { I2C2, GPIOB, GPIO_Pin_10, GPIO_Pin_11, GPIO_PinSource10, GPIO_PinSource11,
      I2C2_EV_IRQn, I2C2_ER_IRQn, HW_I2C_BUS_B }
};

/* 事件中断开起来(事务一开始就开, 结束就关)
 * ★ 必须带 BUF: BTF/TXE/RXNE 三个事件都要求 ITBUFEN=1, 而 REG 那一步要等 BTF。
 *   代价是 TXE 在"没有下一个字节要送"的时候会一直有效 —— 中断会连续进。
 *   这本身只是短时占用 CPU(几十微秒), 但【一旦某一笔卡在等一个不会来的事件,
 *   主循环就再也拿不回 CPU】(实测: 串口不再响应, 只能复位)。
 *   所以 ev_isr 里有 spin 限流: 同一个状态连续进太多次就放弃这笔。 */
static void it_on (i2c_bus_t *b)
{
    I2C_ITConfig(b->i2c, I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR, ENABLE);
}

static void it_off(i2c_bus_t *b)
{
    I2C_ITConfig(b->i2c, I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR, DISABLE);
}

/* 事务结束(成功或失败)的统一收尾 */
static void finish(i2c_bus_t *b, uint8_t res)
{
    it_off(b);
    I2C_AcknowledgeConfig(b->i2c, ENABLE);      /* 给下一笔留干净状态 */
    b->res = res;
    b->st  = I2C_ST_IDLE;
}

void hw_i2c_init(uint8_t bus)
{
    i2c_bus_t *b = &s_bus[bus & 1u];
    GPIO_InitTypeDef g;
    I2C_InitTypeDef  i;
    NVIC_InitTypeDef n;

    if (bus == HW_I2C_BUS_A) RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    else                     RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    g.GPIO_Pin   = b->scl_pin | b->sda_pin;
    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_OType = GPIO_OType_OD;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(b->port, &g);

    if (bus == HW_I2C_BUS_A)
    {
        GPIO_PinAFConfig(b->port, b->scl_src, GPIO_AF_I2C1);
        GPIO_PinAFConfig(b->port, b->sda_src, GPIO_AF_I2C1);
    }
    else
    {
        GPIO_PinAFConfig(b->port, b->scl_src, GPIO_AF_I2C2);
        GPIO_PinAFConfig(b->port, b->sda_src, GPIO_AF_I2C2);
    }

    /* 速率不是"外设细节": 读事务在总线上占的时间直接决定主循环能跑多快。
     * 100kHz 时一次 2 字节读约 490us。详见 foc_config.h 的 FOC_I2C_CLOCK_HZ。 */
    I2C_DeInit(b->i2c);
    i.I2C_Mode                = I2C_Mode_I2C;
    i.I2C_DutyCycle           = I2C_DutyCycle_2;      /* 快速模式 2:1 */
    i.I2C_OwnAddress1         = 0x00;
    i.I2C_Ack                 = I2C_Ack_Enable;
    i.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i.I2C_ClockSpeed          = FOC_I2C_CLOCK_HZ;
    I2C_Init(b->i2c, &i);

    I2C_Cmd(b->i2c, ENABLE);
    I2C_AcknowledgeConfig(b->i2c, ENABLE);

    /* 中断优先级低于 USART1(2): 串口字节不能因为 I2C 事件被推迟。
     * I2C 事件本身只做几次寄存器读写, 100kHz 下每字节有 ~90us 余量 */
    n.NVIC_IRQChannel                   = b->irqn_ev;
    n.NVIC_IRQChannelPreemptionPriority = 3;
    n.NVIC_IRQChannelSubPriority        = 0;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);

    n.NVIC_IRQChannel                   = b->irqn_er;
    n.NVIC_IRQChannelPreemptionPriority = 3;
    n.NVIC_IRQChannelSubPriority        = 0;
    NVIC_Init(&n);

    b->st = I2C_ST_IDLE;
}

/* 轻量清理: 每次事务失败都调, 只清 AF/STOP 残留。
 * ★ 必须清 AF: 从机不应答时硬件会置 AF, 而 AF 一旦置位, 状态机连 START 都发不出
 *   去 —— 一个从机读失败会把整条总线拖死。 */
void hw_i2c_clear(uint8_t bus)
{
    i2c_bus_t *b = &s_bus[bus & 1u];

    I2C_GenerateSTOP(b->i2c, ENABLE);
    I2C_ClearFlag(b->i2c, I2C_FLAG_AF);
    (void)I2C_ReadRegister(b->i2c, I2C_Register_SR1);
    I2C_AcknowledgeConfig(b->i2c, ENABLE);
}

/* 丢掉一笔进行中的事务(不产生"失败"计数, 只把总线放回干净态)。
 * ★ 由恢复路径与阻塞读入口调用: 状态机可能正停在半路, 不清就会挡住下一笔 */
void hw_i2c_abort(uint8_t bus)
{
    i2c_bus_t *b = &s_bus[bus & 1u];

    it_off(b);
    hw_i2c_clear(bus);
    b->res = 1u;
    b->st  = I2C_ST_IDLE;
}

/* 重量级: 整个外设 DeInit + 重配。给"总线真的粘死了"用, 由调用方限流
 * (enc_bus_recover 里的 FOC_ENC_RECOVER_US)。 */
void hw_i2c_reinit(uint8_t bus)
{
    hw_i2c_abort(bus);
    hw_i2c_init(bus);
}

/* ============================================================================
 *  发起一笔事务: 不阻塞。返回 0 = 已发起, 1 = 总线忙/参数非法
 *  ★ 读与写共用这一段(只有 wr 与 wdata 不同): 等 BUSY 落下、清状态、开中断、
 *    发 START 的次序只在【一处】, 两条路径不会各自走样。
 * ============================================================================ */
static uint8_t xfer_start(uint8_t bus, uint8_t addr8, uint8_t reg,
                          uint8_t *buf, uint8_t len, uint32_t now_us,
                          uint8_t wr, uint8_t wdata)
{
    i2c_bus_t *b = &s_bus[bus & 1u];
    I2C_TypeDef *x = b->i2c;

    if (b->st != I2C_ST_IDLE)   return 1u;

    /* ★ 等 BUSY 落下再发 START。
     *   上一笔的 STOP 是"请求"而不是"完成": STOP 条件要等最后一个字节移完
     *   (~1 bit, 100kHz 下 10us) 才真正发出去, 在此之前 BUSY 一直为 1。
     *   如果不在这里等, 紧接着的下一笔就会以"总线忙"失败 —— 实测表现为
     *   【一成一败交替】, 在 1kHz 采样里是隔一拍照样拿到数, 很难看出来。
     *   上限 HW_I2C_BUSY_SPINS(约 100us, 是正常值的 10 倍)。 */
    {
        uint32_t t = 0u;

        while (I2C_GetFlagStatus(x, I2C_FLAG_BUSY) != RESET)
        {
            if (++t > HW_I2C_BUSY_SPINS)
            {
                hw_i2c_clear(bus);      /* 真的粘住了: 清一次, 让调用方重试 */
                return 1u;
            }
        }
    }

    b->ops++;
    b->addr8   = addr8;
    b->reg     = reg;
    b->buf     = buf;
    b->len     = len;
    b->wr      = wr;
    b->wdata   = wdata;
    b->res     = I2C_RES_BUSY;
    b->t_start = now_us;
    b->spin    = 0u;

    /* ★ 顺序: 先落状态再开中断再发 START。反过来会在 START 后、ISR 前留一个
     *   窗口, 让中断看到 st 还是上一个值(或 IDLE) */
    b->st = I2C_ST_START;
    it_on(b);
    I2C_GenerateSTART(x, ENABLE);
    return 0u;
}

/* 读: len 只能是 1 或 2(AS5600 的 STATUS / RAW 两种读) */
uint8_t hw_i2c_start(uint8_t bus, uint8_t addr8, uint8_t reg,
                     uint8_t *buf, uint8_t len, uint32_t now_us)
{
    if (len != 1u && len != 2u) return 1u;

    return xfer_start(bus, addr8, reg, buf, len, now_us, 0u, 0u);
}

/* 写一个字节(寄存器 + 数据), 阻塞版。
 * ★ 用途只有一个: 改 AS5600 的 CONF(慢速滤波档位)。它是【一次性配置】, 不在环
 *   里, 所以允许阻塞 —— 1kHz 采样路径上不允许出现"等总线"的写事务。
 * ★ 与读共用 xfer_start/ev_isr, 区别只在 I2C_ST_REG 之后走 I2C_ST_WDATA 而不是
 *   重复 START: 写事务没有第二个地址阶段。 */
uint8_t hw_i2c_write(uint8_t bus, uint8_t addr8, uint8_t reg, uint8_t data)
{
    i2c_bus_t *b = &s_bus[bus & 1u];
    uint32_t   t = 0u;
    uint8_t    r;

    if (b->st != I2C_ST_IDLE) hw_i2c_abort(bus);

    if (xfer_start(bus, addr8, reg, (uint8_t *)0, 0u, 0u, 1u, data) != 0u)
    {
        b->errs++;
        return 1u;
    }

    while ((r = hw_i2c_poll(bus, 0u)) == I2C_RES_BUSY)
    {
        if (++t > HW_I2C_TIMEOUT_SPINS)
        {
            b->errs++;
            hw_i2c_abort(bus);
            return 1u;
        }
    }
    if (r != 0u) b->errs++;
    return r;
}

/* ============================================================================
 *  收结果: 0 = 成功, 1 = 失败, 2 = 还在读(调用方继续干别的)
 *  超时按调用方时间戳判: now_us - t_start > FOC_I2C_TIMEOUT_US
 *  (now_us 传 0 表示不判超时, 由阻塞读的自旋计数负责)
 * ============================================================================ */
uint8_t hw_i2c_poll(uint8_t bus, uint32_t now_us)
{
    i2c_bus_t *b = &s_bus[bus & 1u];

    if (b->st == I2C_ST_IDLE) return b->res;

    if (now_us != 0u && b->t_start != 0u &&
        (uint32_t)(now_us - b->t_start) > FOC_I2C_TIMEOUT_US)
    {
        b->errs++;
        hw_i2c_abort(bus);
        return 1u;
    }
    return I2C_RES_BUSY;
}

/* ============================================================================
 *  阻塞读 = 发起 + 自旋等(给一次性读用)
 *
 * ★ 入口先 abort: 上一次的异步事务若还挂在那里, 不清掉会把这一笔挡在门外 */
uint8_t hw_i2c_read(uint8_t bus, uint8_t addr8, uint8_t reg,
                    uint8_t *buf, uint8_t len)
{
    i2c_bus_t *b = &s_bus[bus & 1u];
    uint32_t t = 0u;
    uint8_t  r;

    if (b->st != I2C_ST_IDLE) hw_i2c_abort(bus);

    if (hw_i2c_start(bus, addr8, reg, buf, len, 0u) != 0u)
    {
        b->errs++;
        return 1u;
    }

    while ((r = hw_i2c_poll(bus, 0u)) == I2C_RES_BUSY)
    {
        if (++t > HW_I2C_TIMEOUT_SPINS)
        {
            b->errs++;
            hw_i2c_abort(bus);
            return 1u;
        }
    }
    if (r != 0u) b->errs++;
    return r;
}

/* ============================================================================
 *  中断: 事件状态机
 *
 * ★ 每个 state 只做"标志到了没有"的判断, 没到就返回 —— 同一个 ISR 会被
 *   START/ADDR/TXE/RXNE/BTF 反复进来, 不能假设顺序。
 * ============================================================================ */
static void ev_isr(i2c_bus_t *b)
{
    I2C_TypeDef *x = b->i2c;

    /* ★ 防中断风暴: TXE 在"DR 空且没有下一个字节可送"时一直有效, 中断会连进。
     *   正常推进时每进一个状态就把计数清零; 连续进太多次 = 总线根本没在动
     *   (从机不应答/时钟被拉死), 直接放弃这笔, 把 CPU 还给主循环。 */
    if (++b->spin > HW_I2C_ISR_SPINS)
    {
        b->errs++;
        hw_i2c_abort(b->idx);
        return;
    }

    switch (b->st)
    {
    /* SB: 起始条件已发出 -> 送 addr+W */
    case I2C_ST_START:
        if (!(x->SR1 & I2C_FLAG_SB)) return;
        I2C_Send7bitAddress(x, b->addr8, I2C_Direction_Transmitter);
        b->spin = 0u;
        b->st = I2C_ST_ADDR_W;
        return;

    /* ADDR + 发送态: 从机应答了 -> 写寄存器号 */
    case I2C_ST_ADDR_W:
        if (!(x->SR1 & I2C_FLAG_ADDR)) return;
        (void)x->SR1;                       /* 清 ADDR: 读 SR1 再读 SR2 */
        (void)x->SR2;
        I2C_SendData(x, b->reg);
        b->spin = 0u;
        b->st = I2C_ST_REG;
        return;

    /* BTF: 寄存器号已完整移出 -> 读: 发重复 START / 写: 送数据字节 */
    case I2C_ST_REG:
        if (!(x->SR1 & I2C_FLAG_BTF)) return;

        if (b->wr)
        {
            I2C_SendData(x, b->wdata);
            b->spin = 0u;
            b->st = I2C_ST_WDATA;
            return;
        }

        I2C_GenerateSTART(x, ENABLE);
        b->spin = 0u;
        b->st = I2C_ST_START2;
        return;

    /* 写: BTF = 数据字节已移完(DR 与移位寄存器都空) -> STOP, 事务成功 */
    case I2C_ST_WDATA:
        if (!(x->SR1 & I2C_FLAG_BTF)) return;
        I2C_GenerateSTOP(x, ENABLE);
        finish(b, 0u);
        return;

    /* 重复 START 的 SB -> 送 addr+R */
    case I2C_ST_START2:
        if (!(x->SR1 & I2C_FLAG_SB)) return;
        I2C_Send7bitAddress(x, b->addr8, I2C_Direction_Receiver);
        b->spin = 0u;
        b->st = I2C_ST_ADDR_R;
        return;

    /* ADDR + 接收态: 清 ADDR 让时钟跑起来。
     * ★ 单字节要在这里就关 ACK(唯一那一字节后直接 NACK) */
    case I2C_ST_ADDR_R:
        if (!(x->SR1 & I2C_FLAG_ADDR)) return;

        if (b->len == 1u) I2C_AcknowledgeConfig(x, DISABLE);

        (void)x->SR1;
        (void)x->SR2;
        b->n = 0u;
        b->spin = 0u;
        b->st = I2C_ST_DATA;
        return;

    /* 数据: 逐字节收, 与原来那段轮询时序完全一致 ——
     *   收到第 1 字节 -> 立刻关 ACK + 提前发 STOP -> 再收第 2 字节。
     * ★ 曾经用过 POS(POS=1 一次读两字节)省几次中断, 但这块板子上事务结束后
     *   BUSY 位永远不落(实测后续每次 START 都因总线忙失败)。逐字节这条路是
     *   原轮询驱动验证过的, 不再改。 */
    case I2C_ST_DATA:
        if (!(x->SR1 & I2C_FLAG_RXNE)) return;

        if (b->len == 1u)
        {
            I2C_GenerateSTOP(x, ENABLE);
            b->buf[0] = I2C_ReceiveData(x);
            finish(b, 0u);
            return;
        }

        if (b->n == 0u)
        {
            b->buf[0] = I2C_ReceiveData(x);
            b->n = 1u;
            I2C_AcknowledgeConfig(x, DISABLE);   /* 最后一字节 -> NACK */
            I2C_GenerateSTOP(x, ENABLE);
            return;
        }

        b->buf[1] = I2C_ReceiveData(x);
        finish(b, 0u);
        return;

    default:
        finish(b, 1u);
        return;
    }
}

/* 错误中断: AF(不应答) / BERR / ARLO。三种都只能"停 + 清 + 报失败" */
static void er_isr(i2c_bus_t *b)
{
    I2C_TypeDef *x = b->i2c;

    if (!(x->SR1 & (I2C_FLAG_AF | I2C_FLAG_BERR | I2C_FLAG_ARLO))) return;

    b->errs++;
    it_off(b);
    hw_i2c_clear(b->idx);
    b->res = 1u;
    b->st  = I2C_ST_IDLE;
}

void I2C1_EV_IRQHandler(void) { ev_isr(&s_bus[HW_I2C_BUS_A]); }
void I2C1_ER_IRQHandler(void) { er_isr(&s_bus[HW_I2C_BUS_A]); }
void I2C2_EV_IRQHandler(void) { ev_isr(&s_bus[HW_I2C_BUS_B]); }
void I2C2_ER_IRQHandler(void) { er_isr(&s_bus[HW_I2C_BUS_B]); }
