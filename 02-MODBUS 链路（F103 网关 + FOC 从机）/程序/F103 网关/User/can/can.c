#include "can.h"

/* ==========================================================================
 * CAN1：PB8(RX) / PB9(TX)，部分重映射，500 Kbps，扩展帧
 *
 * 波特率（APB1 = 36 MHz）：
 *   位时间 = 1 + BS1 + BS2 = 1 + 8 + 3 = 12 tq
 *   500K = 36M / (12 * BRP)  => BRP = 6
 *   采样点 = (1+8)/12 = 75%
 *
 * 收发都用环形队列：
 *   收：FMP0 中断入队
 *   发：CAN1_TxPoll() 每次只尝试一个空闲邮箱，硬件忙就下一轮再来，
 *       绝不 while 等发送完成（老工程就是死等，把 485 事务拖到超时）。
 * ==========================================================================*/

/* --------------------------- 接收队列 --------------------------- */
volatile can_msg_t can_rx_queue[CAN_RX_QUEUE_SIZE];
volatile u8 can_rx_head = 0;
volatile u8 can_rx_tail = 0;

/* --------------------------- 发送队列 --------------------------- */
volatile can_msg_t can_tx_queue[CAN_TX_QUEUE_SIZE];
volatile u8 can_tx_head = 0;
volatile u8 can_tx_tail = 0;

volatile u32 can_rx_overflow = 0;
volatile u32 can_tx_dropped  = 0;
volatile u32 can_tx_error    = 0;

/* ---- 发送结果的【只读】结算状态 ----
 * s_pending_rqcp : 当前这一帧的"请求已完成"标志位（RQCPx）
 * s_pending_terr : 同邮箱的"发送失败"标志位（TERRx）
 * 两者都是 0 表示没有待结算的帧。
 *
 * ★ 只读 TSR 比对，绝不写 TSR。原因见 CAN1_TxPoll() 的注释。 */
static u32 s_pending_rqcp = 0;
static u32 s_pending_terr = 0;
static u32 s_pending_t0   = 0;   /* 等上一帧确认的起始时间戳(ms)，防无 ACK 死等 */

#define CAN_TX_MBOX_TIMEOUT_MS  20u

u8 CAN1_Mode_Init(u8 tsjw, u8 tbs2, u8 tbs1, u16 brp, u8 mode)
{
    GPIO_InitTypeDef      GPIO_InitStructure;
    CAN_InitTypeDef       CAN_InitStructure;
    CAN_FilterInitTypeDef CAN_FilterInitStructure;
    NVIC_InitTypeDef      NVIC_InitStructure;

    /* 时钟：GPIOB(APB2) + CAN1(APB1) + AFIO(重映射) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

    /* CAN1_RX/CAN1_TX 从 PA11/PA12 重映射到 PB8/PB9（部分重映射） */
    GPIO_PinRemapConfig(GPIO_Remap1_CAN1, ENABLE);

    /* PB8 = CAN_RX，上拉输入（收发器 RXD 是推挽输出，上拉只是兜底） */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* PB9 = CAN_TX，复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* CAN 单元：自动离线恢复，NART（不等重传，避免卡死通道） */
    CAN_InitStructure.CAN_TTCM = DISABLE;
    CAN_InitStructure.CAN_ABOM = ENABLE;
    CAN_InitStructure.CAN_AWUM = DISABLE;
    CAN_InitStructure.CAN_NART = ENABLE;
    CAN_InitStructure.CAN_RFLM = DISABLE;   /* 不锁定，新帧覆盖，避免 FIFO 卡满 */
    CAN_InitStructure.CAN_TXFP = DISABLE;
    CAN_InitStructure.CAN_Mode = mode;
    CAN_InitStructure.CAN_SJW  = tsjw;
    CAN_InitStructure.CAN_BS1  = tbs1;
    CAN_InitStructure.CAN_BS2  = tbs2;
    CAN_InitStructure.CAN_Prescaler = brp;
    CAN_Init(CAN1, &CAN_InitStructure);

    /*
     * 过滤器：32 位掩码模式，"只校验 IDE=扩展帧"，ID 位全放行。
     *   FR1 = 0x00000004 -> IDE=1
     *   FR2 = 0x00000004 -> 掩码只在 IDE 位有效
     * 注意 IDE 位在 low half-word 的 bit2（RM0008 26.4）。
     * 网关要收 0x181/0x183 等扩展帧，绝不能把 ID 写死。
     */
    CAN_FilterInitStructure.CAN_FilterNumber         = 0;
    CAN_FilterInitStructure.CAN_FilterMode           = CAN_FilterMode_IdMask;
    CAN_FilterInitStructure.CAN_FilterScale          = CAN_FilterScale_32bit;
    CAN_FilterInitStructure.CAN_FilterIdHigh         = 0x0000;
    CAN_FilterInitStructure.CAN_FilterIdLow          = 0x0004;   /* IDE=1 */
    CAN_FilterInitStructure.CAN_FilterMaskIdHigh     = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdLow      = 0x0004;   /* 只比 IDE */
    CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;
    CAN_FilterInitStructure.CAN_FilterActivation     = ENABLE;
    CAN_FilterInit(&CAN_FilterInitStructure);

    /* FIFO0 挂号中断 */
    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USB_LP_CAN1_RX0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    return 0;
}

/*
 * CAN1 RX0 中断：FIFO 里有帧就全部取空（只读一帧会让 FMP0 一直挂着刷中断）
 */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    CanRxMsg rx;

    while (CAN_MessagePending(CAN1, CAN_FIFO0) > 0)
    {
        u8 next;

        CAN_Receive(CAN1, CAN_FIFO0, &rx);

        next = CAN_RX_QUEUE_NEXT(can_rx_head);
        if (next == can_rx_tail)
        {
            can_rx_overflow++;
            continue;                       /* 环满：丢这一帧，但不能停 */
        }

        can_rx_queue[can_rx_head].id  = (rx.IDE == CAN_Id_Extended) ? rx.ExtId : rx.StdId;
        can_rx_queue[can_rx_head].ide = rx.IDE;
        can_rx_queue[can_rx_head].len = (u8)(rx.DLC & 0x0F);
        {
            u8 i;
            for (i = 0; i < can_rx_queue[can_rx_head].len && i < 8; i++)
                can_rx_queue[can_rx_head].data[i] = rx.Data[i];
        }
        can_rx_head = next;
    }
}

/*
 * 非阻塞发送：只入队。真正的写邮箱在 CAN1_TxPoll()。
 * 返回 0=已入队，1=队列满（丢弃）
 */
u8 CAN1_Post(u32 id, u8 ide, const u8 *data, u8 len)
{
    u8 next;
    u8 i;

    next = CAN_TX_QUEUE_NEXT(can_tx_head);
    if (next == can_tx_tail)
    {
        can_tx_dropped++;
        return 1;
    }

    can_tx_queue[can_tx_head].id  = id;
    can_tx_queue[can_tx_head].ide = ide;
    can_tx_queue[can_tx_head].len = (len > 8) ? 8 : len;
    for (i = 0; i < can_tx_queue[can_tx_head].len; i++)
        can_tx_queue[can_tx_head].data[i] = data[i];

    can_tx_head = next;
    return 0;
}

/*
 * 主循环调用：最多推 1 帧（其实有 3 个邮箱，但一次推一帧足以跟上 500K）。
 *
 * 关键点：
 *   - 不用 CAN_Transmit() 的返回值死等，只看它有没有给到邮箱
 *   - 没有空闲邮箱就直接返回，下一轮再来
 *   - 抢到邮箱即出队
 *
 * ★★ 2026-10-20：为什么【不】在这里做"失败重发"（实测记录，别重犯）★★
 *
 *   曾试过：用 TSR 的 TXOKx/TERRx 给每一帧结账，失败就把 tail 留下重发。
 *   上板结果：
 *
 *       [CAN] lec=5 tec=0 rec=49 boff=1      <- 直接 bus-off
 *       [CANQ] drop=34 txerr=196816          <- 计数器疯长
 *
 *   两个原因，都很致命：
 *
 *   1) NART=1 且总线上没有别的节点给 ACK 时，"发送失败"本来就是常态。
 *      软件重发只会立刻再失败，把主循环时间全烧在重试上，吞吐掉到 0，
 *      还把 TEC 顶进 bus-off（ABOM=1 会自动恢复，于是反复 bus-off）。
 *
 *   2) ★ TSR 是【整寄存器】读写不安全的 ★
 *      它里面混着只读状态位（TME0..2、LOW0..2、ABRQ）和粘滞标志位。
 *      给 TERRx 写 1 清除时如果写成 `CAN1->TSR = bit_terr`，
 *      等于把读到的整个值按位覆盖回去，只读位被一起改写，
 *      发送邮箱状态当场错乱。
 *
 *   => 出队节奏保持原样。发送成功/失败只作为【诊断信息】收集，
 *      交给 [CANQ] txerr 打印。真正要修的是物理层
 *      （ACK 缺失 / 终端电阻 / 收发器供电 / PB9 到收发器 TXD 的连通性），
 *      不是应用层重试。
 *
 *   ★ 结算用 RQCPx（Request Completed）判"这一帧有结论了"，
 *     再看同邮箱的 TERRx 区分成功/失败。
 *     全程只读 TSR，不写 —— 这是和第一版失败的做法的本质区别。
 */
void CAN1_TxPoll(void)
{
    CanTxMsg tx;
    u8 mbox;
    u8 i;
    volatile can_msg_t *m;
    u32 tsr;

    /* ---- 结算上一帧：RQCP 置位才算这次发送有了结论 ---- */
    if (s_pending_rqcp)
    {
        tsr = CAN1->TSR;
        if (tsr & s_pending_rqcp)            /* 该邮箱请求已完成 */
        {
            if (tsr & s_pending_terr)        /* 其中失败的那一个 */
                can_tx_error++;
            s_pending_rqcp = 0;              /* 只清软件标记，不碰硬件 */
            s_pending_terr = 0;
            s_pending_t0   = 0;
        }
        else
        {
            /* 上一帧还在总线上（或正在自动重传），这一拍不塞新帧。
             * ★ 使用 sys_tick_ms 真实毫秒计时(20ms)，不再依赖主循环空转次数，
             *   避免负载变化导致超时时长漂移。 */
            if ((u32)(sys_tick_ms - s_pending_t0) >= CAN_TX_MBOX_TIMEOUT_MS)
            {
                s_pending_rqcp = 0;
                s_pending_terr = 0;
                s_pending_t0   = 0;
                can_tx_error++;
            }
            return;
        }
    }

    if (can_tx_head == can_tx_tail) return;

    /* 3 个邮箱都占着说明总线没在走，先别塞，避免排队越积越多 */
    if ((CAN1->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0)
        return;

    m = &can_tx_queue[can_tx_tail];

    if (m->ide == CAN_Id_Extended)
    {
        tx.ExtId = m->id & 0x1FFFFFFF;
        tx.StdId = 0;
        tx.IDE   = CAN_Id_Extended;
    }
    else
    {
        tx.StdId = m->id & 0x7FF;
        tx.ExtId = 0;
        tx.IDE   = CAN_Id_Standard;
    }
    tx.RTR = CAN_RTR_Data;
    tx.DLC = m->len;
    for (i = 0; i < m->len; i++) tx.Data[i] = m->data[i];
    for (; i < 8; i++)           tx.Data[i] = 0;

    mbox = CAN_Transmit(CAN1, &tx);

    if (mbox == CAN_TxStatus_NoMailBox)
    {
        return;                             /* 没抢到邮箱，这一帧留在队里 */
    }

    /* 出队（行为与改动前完全一致） */
    can_tx_tail = CAN_TX_QUEUE_NEXT(can_tx_tail);

    /* 记下这一帧的 RQCP / TERR 位与起始时间戳，下一拍只读比对 */
    s_pending_rqcp = (CAN_TSR_RQCP0 << (mbox * 8));
    s_pending_terr = (CAN_TSR_TERR0 << (mbox * 8));
    s_pending_t0   = sys_tick_ms;
}

/* 查询方式接收（调试用，会绕过中断队列，正常路径不要用） */
u8 CAN1_Receive_Msg(u8 *buf)
{
    u32 i;
    CanRxMsg RxMessage;

    if (CAN_MessagePending(CAN1, CAN_FIFO0) == 0) return 0;
    CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);

    for (i = 0; i < RxMessage.DLC && i < 8; i++)
        buf[i] = RxMessage.Data[i];

    return RxMessage.DLC;
}

/*
 * 总线状态：LEC 是最后一次错误码，TEC/REC 是发送/接收错误计数。
 *   LEC=0 无错；TEC>127 进 error-passive；BOFF=1 已经 bus-off。
 * 这两个数比"收到了几帧"更能说明链路到底通没通。
 */
void CAN1_GetBusStatus(u8 *lec, u8 *tec, u8 *rec, u8 *boff)
{
    u32 esr = CAN1->ESR;

    if (lec)  *lec  = (u8)((esr >> 4) & 0x07);
    if (tec)  *tec  = (u8)((esr >> 16) & 0xFF);
    if (rec)  *rec  = (u8)((esr >> 24) & 0xFF);
    if (boff) *boff = (u8)((esr >> 2) & 0x01);
}

/* 切 CAN1 到环回/正常模式（只动 BTR 的 LBKM 位） */
void CAN1_SetLoopback(u8 on)
{
    /* 进入初始化模式 */
    CAN1->MCR |= CAN_MCR_INRQ;
    {
        u32 guard = 0;
        while ((CAN1->MSR & CAN_MSR_INAK) == 0)
        {
            if (++guard > 1000000u) return;
        }
    }

    if (on)
        CAN1->BTR |= CAN_BTR_LBKM;      /* 环回：TX 内部接回 RX */
    else
        CAN1->BTR &= ~CAN_BTR_LBKM;

    CAN1->MCR &= ~CAN_MCR_INRQ;

    {
        u32 guard = 0;
        while ((CAN1->MSR & CAN_MSR_INAK) != 0)
        {
            if (++guard > 1000000u) return;
        }
    }
}

void CAN1_ResetQueues(void)
{
    can_rx_tail    = can_rx_head;
    can_tx_tail    = can_tx_head;
    s_pending_rqcp = 0;
    s_pending_terr = 0;
    s_pending_t0   = 0;
}
