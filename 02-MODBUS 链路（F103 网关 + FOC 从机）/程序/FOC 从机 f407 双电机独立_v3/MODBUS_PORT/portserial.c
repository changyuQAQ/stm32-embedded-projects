#include "stm32f4xx.h"
#include "mb.h"
#include "mbport.h"
#include "port.h"

/* ==========================================================================
 *  串口移植层 —— USART2 + RS485（SP3485，DE/RE = PG8）
 *
 *  硬件（与 MODBUS\F407 从机 完全一致，同一块 KF56-10 冠军板）：
 *      PA2 = USART2_TX -> SP3485 DI
 *      PA3 = USART2_RX <- SP3485 RO
 *      PG8 = DE/RE     -> 1=发送 0=接收
 *      115200 8-N-1
 *
 *  ==========================================================================
 *  ★★ 与从机工程 portserial.c 的唯一实质差异：DE 收尾的驱动方式 ★★
 *  ==========================================================================
 *  从机的做法（它是对的，但只适用于"Modbus 是唯一任务"的场合）：
 *      vMBPortSerialEnable(TRUE, FALSE)
 *        -> 在 USART2 ISR 里 busy-wait 等 TC，最多一个字节时间（87us）
 *        -> 然后拉低 DE
 *
 *  本工程不能这么写。FOC 的控制环是 1kHz（每 1ms 一拍），PWM 16kHz。
 *  在 USART2 ISR 里空转 87us 的后果是：
 *      - 这一拍的 Ts 被拉长 8.7%，速度环的 Ts 补偿失真；
 *      - 期间 TIM7（同级抢占）与其它中断被压住，3.5 字符超时窗口被推迟。
 *  所以这里改成【事件驱动】：
 *
 *      发送进入：拉 DE -> 关 RXNE -> 开 TXE
 *      发送退出：关 TXE -> 开 TC 中断 -> 立即返回（不等）
 *      TC 中断：  最后一个停止位真正上完 -> 拉低 DE -> 关 TC 中断
 *
 *  ★ 为什么这样在功能上等价（这是本文件最需要被理解的一点）：
 *
 *    1) 从机在"usSndBufferCount 归零"那一刻等 TC。此时最后一个字节刚被
 *       写入 DR、正在移位，TC=0，等它变 1 就说明停止位走完了。
 *    2) 本实现把同一个等待点交给 TC 中断：TC 置位 = 同一个物理事件，
 *       只是从"空转轮询"改成"中断通知"。二者对 DE 的拉低时机【逐周期相同】。
 *    3) 因此不会出现从机工程注释里警告的"末字节截断"（提前拉 DE ->
 *       收发器变高阻 -> 从站发出的帧少尾巴 -> 主站永远 CRC 错）。
 *
 *  ★ 另一个必须按顺序做的点（从机也强调了，这里保持）：
 *      进发送：必须先拉 DE，再开 TXE。
 *      反过来的话第一个字节会在 DE 还是接收态时就被塞进 DR，
 *      收发器高阻，那一位直接丢在空气里。
 * ==========================================================================
 */

/* RX 方向控制状态：1 = 允许把收到的字节交给协议栈 */
static volatile BOOL s_rx_enabled  = FALSE;
/* TX 进行中：1 = 已拉 DE，正在发送，等 TC 才能释放总线 */
static volatile BOOL s_tx_active   = FALSE;

/* ==========================================================================
 *  诊断计数器（'Q' 命令打印）
 *
 *  ★ 为什么需要它们：RS485 的发送方向控制有三条独立的失败路径，
 *    从外部（上位机）看全是"没有应答"：
 *      (a) TXE 中断没进来        -> tx_txe_irq 不涨
 *      (b) 最后一字节发完但 TC 中断没进来 -> tx_tc_irq 不涨, DE 永久拉高
 *      (c) DE 时序对了但数据没上总线 -> 两个都涨, 仍然没应答
 *    没有这几个计数，只能猜；有了就能一眼分开。这是本工程反复强调的
 *    "诊断字段必须能证伪"的落实。
 * ========================================================================== */
volatile uint32_t g_mb_tx_enter   = 0;   /* 进入发送次数（拉 DE） */
volatile uint32_t g_mb_tx_txe_irq = 0;   /* TXE 中断次数 */
volatile uint32_t g_mb_tx_tc_irq  = 0;   /* TC 中断次数（释放 DE） */
volatile uint32_t g_mb_tx_leave   = 0;   /* 协议栈要求退出发送次数 */
volatile uint8_t  g_mb_de_level   = 0;   /* 当前 DE 电平快照 */

/* ★ 接收侧错误计数 —— 这是"偶发 CRC 错"的判决性证据。
 *   ORE（溢出）：中断被关太久，硬件收到的字节没被及时取走 -> 丢一个字节
 *                -> 整帧错位 -> 主站算 CRC 必错。
 *   FE/NE      ：波特率或电气问题。
 * 若 ore 在涨，说明【某个临界区或高优先级中断】把 USART2 ISR 压住了；
 * 若 ore == 0 而主站仍报 CRC 错，那就是主站侧的问题（缓冲残留/接线）。 */
volatile uint32_t g_mb_rx_ore = 0;
volatile uint32_t g_mb_rx_fe  = 0;
volatile uint32_t g_mb_rx_ne  = 0;
volatile uint32_t g_mb_rx_byte = 0;      /* 交给协议栈的字节总数 */

static void mb_de_tx(void)
{
    MB_DE_TX();
    g_mb_de_level = 1;
    g_mb_tx_enter++;
}

static void mb_de_rx(void)
{
    MB_DE_RX();
    g_mb_de_level = 0;
}

/* ============================ 初始化 ============================ */
BOOL xMBPortSerialInit(UCHAR ucPort, ULONG ulBaudRate,
                       UCHAR ucDataBits, eMBParity eParity,
                       UCHAR ucStopBits)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    (void)ucPort;

    if (ucDataBits != 8) return FALSE;

    /* ---------------- 时钟 ---------------- */
    RCC_AHB1PeriphClockCmd(MB_GPIO_CLK | MB_DE_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(MB_USART_CLK, ENABLE);

    /* ---------------- PA2/PA3 复用为 USART2 ---------------- */
    GPIO_PinAFConfig(MB_GPIO_PORT, MB_TX_PIN_SOURCE, MB_GPIO_AF);
    GPIO_PinAFConfig(MB_GPIO_PORT, MB_RX_PIN_SOURCE, MB_GPIO_AF);

    GPIO_InitStructure.GPIO_Pin   = MB_TX_PIN | MB_RX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(MB_GPIO_PORT, &GPIO_InitStructure);

    /* ---------------- PG8 = DE/RE，推挽输出，默认接收态 ---------------- */
    GPIO_InitStructure.GPIO_Pin   = MB_DE_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(MB_DE_PORT, &GPIO_InitStructure);
    mb_de_rx();

    /* ---------------- USART2：8 数据位 / 1 停止位 ---------------- */
    USART_InitStructure.USART_BaudRate            = ulBaudRate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = (eParity == MB_PAR_EVEN) ?
                                                    USART_Parity_Even :
                                                    (eParity == MB_PAR_ODD) ?
                                                    USART_Parity_Odd :
                                                    USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(MB_USART, &USART_InitStructure);

    /* 中断先全关，等 eMBEnable() 之后由 vMBPortSerialEnable 打开 */
    USART_ITConfig(MB_USART, USART_IT_RXNE, DISABLE);
    USART_ITConfig(MB_USART, USART_IT_TXE,  DISABLE);
    USART_ITConfig(MB_USART, USART_IT_TC,   DISABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = MB_USART_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = MB_USART_PREEMPT_PRIO;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = MB_USART_SUB_PRIO;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = DISABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(MB_USART, ENABLE);

    s_rx_enabled = FALSE;
    s_tx_active  = FALSE;
    return TRUE;
}

/* ==========================================================================
 *  vMBPortSerialEnable —— RS485 方向的唯一收口点
 *
 *  FreeModbus 的调用顺序（mbrtu.c）：
 *      开始发送：xMBRTUTransmitFSM 进入 STATE_TX_XMIT -> 由 eMBRTUSend 侧
 *                调 vMBPortSerialEnable(FALSE, TRUE)
 *      发完最后：xMBRTUTransmitFSM 里 usSndBufferCount == 0
 *                -> vMBPortSerialEnable(TRUE, FALSE)
 *
 *  ★ 这里【不做任何等待】。等 TC 的活交给 TC 中断（见 ISR）。
 * ========================================================================== */
void vMBPortSerialEnable(BOOL xRxEnable, BOOL xTxEnable)
{
    s_rx_enabled = xRxEnable;

    if (xTxEnable)
    {
        /* ---------------- 进入发送 ---------------- */
        mb_de_tx();                                     /* ① 先抢总线 */
        USART_ITConfig(MB_USART, USART_IT_RXNE, DISABLE);
        USART_ITConfig(MB_USART, USART_IT_TC,   DISABLE);
        USART_ITConfig(MB_USART, USART_IT_TXE,  ENABLE);/* ② 再开中断 */
        s_tx_active = TRUE;

        NVIC_EnableIRQ(MB_USART_IRQn);
    }
    else
    {
        /* ---------------- 退出发送 ----------------
         * ★ 关键：不在这里等 TC，只把 TC 中断打开就返回。 */
        g_mb_tx_leave++;
        USART_ITConfig(MB_USART, USART_IT_TXE, DISABLE);

        if (s_tx_active)
        {
            /* ★ 清掉可能残留的 TC，避免"开中断就立刻误触发"。
             *
             * ★★ 这里【不能】用 USART_ClearFlag(MB_USART, USART_FLAG_TC) ★★
             *    库的实现是 `USARTx->SR = (uint16_t)~USART_FLAG`，
             *    会把 SR 里所有可写位（RXNE/ORE/FE/NE/IDLE/LBD/CTS）
             *    一起清掉 —— 会顺手吃掉一个刚到的接收字节，表现成
             *    "偶发丢一个字节 -> CRC 错"，而且极难复现。
             *    F4 的 SR 是 rc_w0，所以【读一次 DR 再读一次 SR】就够。
             *    注意本函数运行在发送路径上，此时 RXNE 已关，读 DR 无害。 */
            (void)MB_USART->DR;
            (void)MB_USART->SR;
            USART_ITConfig(MB_USART, USART_IT_TC, ENABLE);
        }
        else
        {
            /* 没在发送就别拖着 DE 不放 */
            mb_de_rx();
        }
    }

    if (xRxEnable)
        USART_ITConfig(MB_USART, USART_IT_RXNE, ENABLE);
    else
        USART_ITConfig(MB_USART, USART_IT_RXNE, DISABLE);

    if (xRxEnable || xTxEnable)
        NVIC_EnableIRQ(MB_USART_IRQn);
}

BOOL xMBPortSerialPutByte(CHAR ucByte)
{
    MB_USART->DR = (uint8_t)ucByte;
    return TRUE;
}

BOOL xMBPortSerialGetByte(CHAR *pucByte)
{
    *pucByte = (CHAR)(MB_USART->DR & 0xFF);
    return TRUE;
}

void xMBPortSerialClose(void)
{
    USART_ITConfig(MB_USART, USART_IT_RXNE, DISABLE);
    USART_ITConfig(MB_USART, USART_IT_TXE,  DISABLE);
    USART_ITConfig(MB_USART, USART_IT_TC,   DISABLE);
    NVIC_DisableIRQ(MB_USART_IRQn);
    USART_Cmd(MB_USART, DISABLE);
    mb_de_rx();

    s_rx_enabled = FALSE;
    s_tx_active  = FALSE;
}

/* ==========================================================================
 *  USART2 中断
 *
 *  RXNE -> 有新字节：交给协议栈的字节回调（它内部会重启 3.5 字符定时器）
 *  TXE  -> 发送寄存器空：从协议栈取下一个字节
 *  TC   -> 最后一个字节的停止位已发完：★ 在这里拉低 DE，释放 485 总线
 *
 *  ★ TXE 分支里【不要】再做 DE 收尾。
 *    xMBRTUTransmitFSM() 在 usSndBufferCount 归零时会自己调
 *    vMBPortSerialEnable(TRUE, FALSE)，那里会打开 TC 中断；
 *    DE 的物理拉低只在这个 ISR 的 TC 分支里做，一处收口才不会出现
 *    "两条路径各自拉一次 DE"的竞态。
 * ========================================================================== */
void MB_USART_IRQHandler(void)
{
    /* ------------------------- 接收 ------------------------- */
    if (USART_GetITStatus(MB_USART, USART_IT_RXNE) != RESET)
    {
        if (s_rx_enabled)
        {
            g_mb_rx_byte++;
            pxMBFrameCBByteReceived();
        }
        else
        {
            /* 没在接收却被触发（方向切换瞬间），读掉避免 ORE 累积 */
            (void)MB_USART->DR;
        }
    }

    /* ------------------------- 发送寄存器空 ------------------------- */
    if (USART_GetITStatus(MB_USART, USART_IT_TXE) != RESET)
    {
        g_mb_tx_txe_irq++;
        /* 取不到下一个字节 -> 一帧发完，协议栈内部会把 TXE 关掉并调用
         * vMBPortSerialEnable(TRUE, FALSE) 打开 TC 中断 */
        (void)pxMBFrameCBTransmitterEmpty();
    }

    /* ------------------------- ★ 发送完成：释放 485 总线 -------------------------
     * 这是整个移植里时序最敏感的三行。
     *   - USART_GetITStatus 已经包含了标志+使能的判断，退出时清了标志；
     *   - 先拉 RX 方向再清 s_tx_active，保证下一次发送不会看到脏状态；
     *   - 这里【必须】在 s_tx_active 为真时才动 DE，否则 (xRxEnable==FALSE)
     *     的非发送场景会把刚拉高的 DE 又拉低。
     * ---------------------------------------------------------------- */
    if (USART_GetITStatus(MB_USART, USART_IT_TC) != RESET)
    {
        g_mb_tx_tc_irq++;
        USART_ITConfig(MB_USART, USART_IT_TC, DISABLE);

        if (s_tx_active)
        {
            mb_de_rx();                 /* ★ 末字节已完整上总线，释放 */
            s_tx_active = FALSE;
        }
    }

    /* ------------------------- 错误标志 -------------------------
     * ORE 必须读 DR 才能清，否则 RXNE 会永久失效（从站"装死"）。
     * FE/NE 同理。这里只在真有错时才读 DR，避免吃掉正常字节。
     * ---------------------------------------------------------- */
    if (USART_GetFlagStatus(MB_USART, USART_FLAG_ORE) != RESET)
    {
        g_mb_rx_ore++;
        (void)MB_USART->DR;
    }
    if (USART_GetFlagStatus(MB_USART, USART_FLAG_FE) != RESET)
    {
        g_mb_rx_fe++;
        (void)MB_USART->SR;
        (void)MB_USART->DR;
    }
    if (USART_GetFlagStatus(MB_USART, USART_FLAG_NE) != RESET)
    {
        g_mb_rx_ne++;
        (void)MB_USART->SR;
        (void)MB_USART->DR;
    }
}
