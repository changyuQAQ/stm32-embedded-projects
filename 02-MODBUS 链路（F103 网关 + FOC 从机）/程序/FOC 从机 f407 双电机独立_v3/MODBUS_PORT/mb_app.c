#include "mb_app.h"
#include "mb.h"
#include "port.h"
#include "foc_axis.h"
#include "foc_system.h"
#include "foc_config.h"
#include "foc_console.h"
#include "hw_uart.h"
#include "foc_time.h"
#include "hw_board.h"

/* ==========================================================================
 *  双电机 FOC 的 Modbus RTU 从机 —— 应用层实现
 *
 * 结构: 命令槽 -> commit -> apply_pending; 遥测快照 -> 输入寄存器; 文本命令区
 *       与串口共用 foc_console_exec_line()。
 *
 * 寄存器布局/语义/单位写在下面各节里。
 *  ==========================================================================
 *  这个文件要做对的三件事
 *  ==========================================================================
 *  1) 【原子性】一个事务只能写连续寄存器, 而"切模式 + 给目标"必须一起生效,
 *     否则电机会朝上一轮的旧目标抽一下。见 MB_H_x_COMMIT。
 *  2) 【不阻塞】所有函数都在主循环里跑, 主循环同时是 1kHz 控制节拍 —— 写命令只
 *     存进命令槽, 真正的 FOC 调用在 mb_app_poll 里; 遥测快照也限速。
 *  3) 【不撒谎】遥测影子寄存器在【同一个时间点】整体快照, 保证"一次读 8 个寄存器"
 *     拿到一致状态; 分别读 pos_lo/pos_hi 会拼出跨时刻的值 —— 看起来正常但是错的。
 *
 *  ==========================================================================
 *  ★ 与 F103 网关的兼容性(重要, 别踩)
 *  ==========================================================================
 *  F103 网关的 [SELFTEST] 硬编码 "寄存器 3 == 0xA5A5", 而本工程 0x0003 是
 *  uptime_hi, 语义完全不同。走网关联调要二选一:
 *    (a) 网关判据改读 MB_H_PATTERN(0) 比 0xF0C0(本工程方向, 语义正确优先);
 *    (b) 把 MB_PATTERN_VALUE 改回 0xA5A5 并让 0x0003 也回 0xA5A5。
 *  ★ 这里【不】为通过网关自检而把 uptime_hi 伪造成 0xA5A5 —— 为自检牺牲真数据不划算。
 * ========================================================================== */

/* ---- 影子寄存器 ---- */
static uint16_t s_holding[MB_HOLDING_COUNT];
static uint16_t s_input[MB_INPUT_COUNT];

/* ---- 统计 ---- */
volatile uint32_t mb_app_req_count   = 0;
volatile uint32_t mb_app_err_count   = 0;
volatile uint16_t mb_app_last_status = MB_ST_OK;
volatile uint16_t mb_app_cmd_seq     = 0;

/* ---- 时基 ---- */
static uint32_t s_boot_ms      = 0;
static uint32_t s_last_slow_ms = 0;     /* 100ms：uptime / 心跳 */
static uint32_t s_last_fast_us = 0;     /* 1ms  ：遥测快照 */
static uint32_t s_hb           = 0;

/* ==========================================================================
 *  命令槽 —— 上位机写进来的原始 16 位字 + 一个 commit 标志
 *  ★ 存原始字而不是解析后的 int16: 写单个寄存器(06)分两次写 vel_lo/vel_hi,
 *    中间读出来的是拼了一半的值; 解析推迟到 commit 那一刻, 一次成型。
 * ========================================================================== */
typedef struct {
    uint16_t w[6];          /* mode, vel_lo, vel_hi, pos_lo, pos_hi, sync */
    uint8_t  commit;        /* 1 = 本事务写了 commit，可以执行 */
} mb_cmd_t;

static mb_cmd_t s_cmd[FOC_AXIS_NUM];

/* ==========================================================================
 *  文本命令通道 —— 寄存器里拼一条命令行，最后一次提交时执行
 *  ★ 缓冲区是【暂存区】: 字符寄存器只改 s_cmdline[], 真正调
 *    foc_console_exec_line() 只发生在写 MB_H_CMD_TOTAL 那一刻(在 mb_app_poll 里),
 *    所以"只写了半条命令"在结构上不可能被误执行。
 *  ★ 提交时【显式给出有效长度】并按长度补 '\0': 上一轮的长命令会在缓冲区后部留
 *    残字符, 只靠 '\0' 截断不可靠。
 *  ★ 与串口通道共用同一个 exec_line(), 不存在两份参数表不同步的问题。
 * ========================================================================== */
static char    s_cmdline[MB_H_CMD_MAXLEN + 1];
static uint8_t s_cmd_len     = 0;
static uint8_t s_cmd_pending = 0;

/* ==========================================================================
 *  定点换算 —— int32 毫单位(×1000), 跨两个寄存器(低字在前)
 *  ★ 用"毫"而不是 Q8: 人可读(0x1F4 -> 0.500 rad), 范围 ±2.1e6 rad 够用, 1mrad
 *    的精度已高于测速量化底(1 码 = 1.53 mrad), 不会成为误差源。
 *  ★ 用两个寄存器: 单个 int16 即使 Q8 也只有 ±128, 多圈累计会溢出; "低字在前"
 *    与 F103 网关 / F407 从机的 uptime_lo/hi 约定一致。
 * ========================================================================== */
#define MB_SCALE_F   1000.0f

static int32_t f_to_milli(float v)
{
    float s = v * MB_SCALE_F;

    if (s >  2147483000.0f) s =  2147483000.0f;
    if (s < -2147483000.0f) s = -2147483000.0f;
    return (int32_t)s;
}

static float milli_to_f(int32_t m)
{
    return (float)m / MB_SCALE_F;
}

/* 两个 16 位字 -> int32（低字在前） */
static int32_t words_to_i32(uint16_t lo, uint16_t hi)
{
    return (int32_t)((uint32_t)lo | ((uint32_t)hi << 16));
}

/* int32 -> 两个 16 位寄存器（低字在前） */
static void put_i32(uint16_t *p, int32_t v)
{
    p[0] = (uint16_t)((uint32_t)v & 0xFFFFu);
    p[1] = (uint16_t)(((uint32_t)v >> 16) & 0xFFFFu);
}

/* ==========================================================================
 *  遥测快照 —— 在 1kHz 主循环里整体刷一次
 * ========================================================================== */
static void snapshot_axis(uint8_t id, uint16_t base)
{
    foc_axis_t *ax = foc_axis_get(id);
    uint16_t f = 0;

    if (!ax)
    {
        s_input[base + 0] = 0xFFFFu;
        return;
    }

    s_input[base + 0] = (uint16_t)ax->mode;

    /* 速度: 转子坐标系(带 dir), 单位 mrad/s, int32 拆两个寄存器。★ 走
     * foc_axis_velocity() 而不是自己写 dir*vel: 上位机要靠它核 'G' 的 w, 必须同源 */
    put_i32(&s_input[base + 1], f_to_milli(foc_axis_velocity(id)));

    /* 位置：转子坐标系，单位 = 毫弧度（mrad），int32 拆两个寄存器。 */
    put_i32(&s_input[base + 3], f_to_milli(foc_axis_position(id)));

    s_input[base + 5] = (uint16_t)(int16_t)f_to_milli(ax->uq_out);   /* 毫伏 */

    if (ax->armed)                  f |= MB_AXF_ARMED;
    if (foc_axis_has_position(ax))    f |= MB_AXF_POS_VALID;
    if (ax->enc.live)               f |= MB_AXF_ENC_LIVE;
    if (ax->pos.arrived)            f |= MB_AXF_POS_ARRIVED;
    if (ax->trips != 0u)            f |= MB_AXF_TRIP;
    s_input[base + 6] = f;

    s_input[base + 7] = (uint16_t)(ax->enc.ok & 0xFFFFu);
}

static void snapshot_common(void)
{
    uint16_t f = MB_FL_RUNNING;

    if (g_axis[FOC_AXIS_A].armed)  f |= MB_FL_A_ARMED;
    if (g_axis[FOC_AXIS_B].armed)  f |= MB_FL_B_ARMED;
    if (foc_sys_sync_active())   f |= MB_FL_SYNC;
    if (g_axis[FOC_AXIS_A].trips || g_axis[FOC_AXIS_B].trips) f |= MB_FL_FAULT;

    s_input[MB_I_STATUS_FLAGS - MB_INPUT_BASE] = f;

    /* 主循环频率（kHz）。★★ 必须"保持上一次非 0 的值", 不能每拍无条件覆盖 ★★
     * g_loop_hz 在 foc_system.c 里每 300ms 结算一次, 上电后第一次结算前一直是 0 ——
     * 抄进寄存器就是一个假的 0, 看起来像"主循环卡死了"。只在非 0 时更新即可;
     * 真卡死时算出来是"非 0 的低值", 仍能反映问题。 */
    if (g_loop_hz != 0u)
    {
        s_input[MB_I_LOOP_KHZ - MB_INPUT_BASE] = (uint16_t)(g_loop_hz / 1000u);
    }
}

/* ==========================================================================
 *  电流（Iq）快照 —— 0x1004..0x1007, 单位 mA, int16 有符号
 *  ★ 单独一段、不并进 snapshot_axis(): 布局上这四个【不在】每轴 8 个的轴块里
 *    (见 mb_app.h: 要让一笔 2 寄存器的读正好等于"一轴的实测+目标"), 搬进去等于
 *    废掉上位机成对读的设计。
 *  ★ 先算到局部变量再连写: 单字写入本身原子, 但"实测/目标"逻辑上成对, 中间被
 *    协议栈读走就是跨拍拼凑值; 真正的保证是下面 100ms 段里的临界区。
 *  ★ ⚠ 别把 0 当"无数据": 位置/同步是纯电压环, 没有 Iq 目标, 固件如实写 0, 那是
 *    【真实值】。上位机要区分"老固件没这个寄存器"(非法地址)与"有寄存器但值为 0"。
 * ========================================================================== */
static void snapshot_current(void)
{
    /* 先转成 int16 mA 落到局部变量，再一次性写影子寄存器 */
    int16_t a_iq  = (int16_t)f_to_milli(g_axis[FOC_AXIS_A].cur.iq);
    int16_t a_ref = (int16_t)f_to_milli(g_axis[FOC_AXIS_A].cur.iq_tgt);
    int16_t b_iq  = (int16_t)f_to_milli(g_axis[FOC_AXIS_B].cur.iq);
    int16_t b_ref = (int16_t)f_to_milli(g_axis[FOC_AXIS_B].cur.iq_tgt);

    s_input[MB_I_A_IQ     - MB_INPUT_BASE] = (uint16_t)a_iq;
    s_input[MB_I_A_IQ_REF - MB_INPUT_BASE] = (uint16_t)a_ref;
    s_input[MB_I_B_IQ     - MB_INPUT_BASE] = (uint16_t)b_iq;
    s_input[MB_I_B_IQ_REF - MB_INPUT_BASE] = (uint16_t)b_ref;
}

/* ==========================================================================
 *  命令执行 —— 一次 commit 一个原子动作
 *  ★ 顺序: 先切模式(会卸压 + 清环状态 + 清目标), 再设目标 ——
 *    foc_axis_set_mode 会清掉 target, 目标必须在它之后设。
 *  ★ 返回的状态码就是现场能看到的东西, 不要"失败也报 OK"。
 * ========================================================================== */
static uint16_t apply_axis_cmd(uint8_t id)
{
    mb_cmd_t *c = &s_cmd[id];
    foc_axis_t *ax = foc_axis_get(id);
    uint16_t mode;
    uint8_t  rc;

    if (!ax) return MB_ST_BAD_MODE;

    mode = (uint16_t)(c->w[0] & 0x00FFu);
    if (mode > FOC_MODE_SYNC) return MB_ST_BAD_MODE;

    /* ---------------- 停止：永远接受 ---------------- */
    if (mode == FOC_MODE_STOP)
    {
        foc_axis_stop(id);
        return MB_ST_OK;
    }

    /* ---------------- 同步 ----------------
     * ★ 不再"先停再进": 模式层允许从任何模式直接进同步(偏置在武装完成那一刻
     *   建立, 不会猛冲)。提前 Stop 会让 Modbus 通道的语义和串口通道不一致,
     *   现场只会觉得是玄学 —— 同一个命令两条通道必须同一语义。 */
    if (mode == FOC_MODE_SYNC)
    {
        uint16_t m = c->w[5];

        /* w[5] 是"主机轴号"(0=A, 1=B)。等于自己 = 写错, 越界 = 非法, 两者都拒绝
         * —— 比"跟着自己转"或"跟着不存在的轴"安全。 */
        if (m >= FOC_AXIS_NUM || m == id) return MB_ST_BAD_SYNC;

        rc = foc_axis_start_sync(id, (uint8_t)m);
        return rc ? MB_ST_REJECT_MODE : MB_ST_OK;
    }

    /* ---------------- VEL / POS ----------------
     * ★ 幂等由 foc_axis_set_mode 自己保证(同模式直接返回 OK 且不重置环), 这里
     *   不再预判 ax->mode —— 那是第二份状态判断, 迟早和模式层不一致。 */
    rc = foc_axis_set_mode(id, (uint8_t)mode);
    if (rc) return MB_ST_REJECT_MODE;

    /* 设目标。★ 这两个函数在"刚切完还没武装好"时会返回非 0, 那是正常时序而不是
     * 参数错 —— 所以不报错, 只把目标记下来, 武装后 ctl_run_* 会用到它。 */
    if (mode == FOC_MODE_VEL)
    {
        (void)foc_axis_set_velocity(id, milli_to_f(words_to_i32(c->w[1], c->w[2])));
    }
    else /* FOC_MODE_POS */
    {
        (void)foc_axis_set_position(id, milli_to_f(words_to_i32(c->w[3], c->w[4])));
    }

    return MB_ST_OK;
}

/* 应用本事务里所有 commit 过的轴。
 * ★ 先消费 commit 再执行, 保证每个提交只执行一次; A 失败也不能让 B 留到下一轮
 *   偷偷执行 —— 双轴是独立执行体, 不是可回滚事务。状态上报本批第一个错误。 */
static void apply_pending(void)
{
    uint8_t  i;
    uint8_t  any = 0;
    uint16_t st  = MB_ST_OK;

    for (i = 0; i < FOC_AXIS_NUM; i++)
    {
        uint16_t axis_st;

        if (!s_cmd[i].commit) continue;

        s_cmd[i].commit = 0;
        any = 1u;
        axis_st = apply_axis_cmd(i);

        if (st == MB_ST_OK && axis_st != MB_ST_OK) st = axis_st;
    }

    if (!any) return;               /* 没提交就不动序号，上位机据此判"未生效" */

    mb_app_last_status = st;
    if (mb_app_cmd_seq < 0xFFFFu) mb_app_cmd_seq++;
}

/* 执行一条待提交的文本命令（如果在等着）。
 * ★ 在 mb_app_poll 里跑, 与串口命令走【同一个】exec_line()（foc_console.c）。
 * ★ 回显里带上命令原文: 现场"点了一下没反应"时, 第一件要确认的就是"板子到底
 *   收到了什么", 少了这行就只能靠猜。
 * ★ 执行完把提交寄存器写成 0x8000|len 作为"已执行"回执: 写 len -> 读回 0 = 排队中
 *   -> 读回 bit15=1 = 已执行。不用再占一个寄存器做 ack, 也不会"写完不知道有没有生效"。
 */
static void apply_cmdline(void)
{
    uint8_t len;

    if (!s_cmd_pending) return;

    s_cmd_pending = 0;
    len = s_cmd_len;

    hw_uart_printf("[MB] cmd> %s\r\n", s_cmdline);

    (void)foc_console_exec_line(s_cmdline);

    s_holding[MB_H_CMD_TOTAL] = (uint16_t)(0x8000u | (uint16_t)len);
}

/* ==========================================================================
 *  初始化
 * ========================================================================== */
uint8_t mb_app_init(void)
{
    uint8_t i;

    for (i = 0; i < MB_HOLDING_COUNT; i++) s_holding[i] = 0;
    for (i = 0; i < MB_INPUT_COUNT;   i++) s_input[i]   = 0;

    s_holding[MB_H_PATTERN] = MB_PATTERN_VALUE;
    s_holding[MB_H_VERSION] = MB_FW_VERSION;

    s_boot_ms      = hw_board_ms();
    s_last_slow_ms = hw_board_ms();
    s_last_fast_us = foc_time_us();

    s_hb = 0;

    mb_app_req_count   = 0;
    mb_app_err_count   = 0;
    mb_app_last_status = MB_ST_OK;
    mb_app_cmd_seq     = 0;

    for (i = 0; i < FOC_AXIS_NUM; i++)
    {
        uint8_t k;
        for (k = 0; k < 6u; k++) s_cmd[i].w[k] = 0;
        s_cmd[i].commit = 0;
    }

    /* 文本命令暂存区: 清空并置空串。
     * ★ 必须清: 否则上电后第一次提交短命令时, [MB] cmd> 回显会把 '\0' 之后的
     *   未初始化 RAM 残字符打出来, 现场看着像"板子收到了别的命令"。 */
    for (i = 0; i <= MB_H_CMD_MAXLEN; i++) s_cmdline[i] = '\0';
    s_cmd_len     = 0;
    s_cmd_pending = 0;

    return 0;
}

/* ==== 主循环节拍 ========================================================= */
void mb_app_poll(void)
{
    uint32_t now_us = foc_time_us();
    uint32_t now_ms = hw_board_ms();

    /* ---------------- 1. 命令执行（不等，每圈看一次） ---------------- */
    apply_pending();
    apply_cmdline();

    /* ---------------- 2. 遥测快照：1kHz ---------------- */
    if ((uint32_t)(now_us - s_last_fast_us) >= 1000u)
    {
        s_last_fast_us = now_us;

        snapshot_common();
        snapshot_current();
        snapshot_axis(FOC_AXIS_A, (uint16_t)(MB_I_A_BASE - MB_INPUT_BASE));
        snapshot_axis(FOC_AXIS_B, (uint16_t)(MB_I_B_BASE - MB_INPUT_BASE));
    }

    /* ---------------- 3. 慢速量：100ms ---------------- */
    if ((uint32_t)(now_ms - s_last_slow_ms) >= 100u)
    {
        uint32_t primask;

        s_last_slow_ms = now_ms;
        s_hb++;

        /* ★ 影子寄存器是 16 位的, 协议栈可能正读到一半: 临界区只包几个赋值
         *   (<1us), 不影响 1kHz 节拍。 */
        primask = mb_enter_critical();

        put_i32(&s_holding[MB_H_UPTIME_LO], (int32_t)((now_ms - s_boot_ms) / 1000u));
        s_holding[MB_H_REQ_COUNT]   = (uint16_t)(mb_app_req_count & 0xFFFFu);
        s_holding[MB_H_CMD_SEQ]     = mb_app_cmd_seq;
        s_holding[MB_H_LAST_STATUS] = mb_app_last_status;
        s_holding[MB_H_ERR_COUNT]   = (uint16_t)(mb_app_err_count & 0xFFFFu);

        s_input[MB_I_HB_COUNTER - MB_INPUT_BASE] = (uint16_t)(s_hb & 0xFFFFu);

        mb_exit_critical(primask);
    }
}

/* ==========================================================================
 *  FreeModbus 回调：保持寄存器
 *  ★ 写路径只进"命令槽", 不直接改遥测; 读路径回影子寄存器。
 *  ★ 读命令槽时回的是【上位机写了什么】而不是实际状态 —— 实际状态去输入寄存器
 *    看, 这两个不能混。
 * ========================================================================== */
eMBErrorCode eMBRegHoldingCB(UCHAR *pucRegBuffer, USHORT usAddress,
                             USHORT usNRegs, eMBRegisterMode eMode)
{
    USHORT i;
    USHORT reg;

    /* ★★ 这里必须减 1 ★★ FreeModbus 调用本回调前做过 usRegAddress++(见 mb_app.h
     *   的地址约定), 传进来的 usAddress 是"线上地址 + 1"。减 1 之后本文件里所有
     *   下标和 MB_H_* / MB_I_* 宏都是线上地址, 与文档表格、上位机同一套数字。 */
    if (usAddress == 0) return MB_ENOREG;

    usAddress--;

    /* ★ MB_HOLDING_BASE 是 0，下界判断恒为假，只判上界就够
     *   （armcc 会为恒假比较报 #186-D）。 */
    if ((uint32_t)(usAddress - MB_HOLDING_BASE) + usNRegs > MB_HOLDING_COUNT)
    {
        return MB_ENOREG;
    }

    reg = (USHORT)(usAddress - MB_HOLDING_BASE);

    if (eMode == MB_REG_READ)
    {
        uint32_t primask = mb_enter_critical();

        for (i = 0; i < usNRegs; i++)
        {
            uint16_t v = s_holding[reg + i];
            *pucRegBuffer++ = (UCHAR)(v >> 8);      /* Modbus 是大端 */
            *pucRegBuffer++ = (UCHAR)(v & 0xFF);
        }

        mb_exit_critical(primask);

        mb_app_req_count++;
    }
    else    /* MB_REG_WRITE */
    {
        /* ★ 逐个处理, 不做"先全部暂存再统一生效": 写命令槽本身无副作用(不动电机),
         *   有副作用的只有 commit, 而 commit 是循环里最后才置位的 —— 所以"写到
         *   一半被 poll 看到"不可能发生, poll 执行的是 s_cmd[].commit。 */
        for (i = 0; i < usNRegs; i++)
        {
            uint16_t v = (uint16_t)(((uint16_t)pucRegBuffer[0] << 8) |
                                     (uint16_t)pucRegBuffer[1]);
            USHORT a = (USHORT)(reg + i);

            pucRegBuffer += 2;

            /* ---- 只读区: 静默忽略(不报异常)。★ 误写遥测不该让整个事务失败,
             *      否则上位机"一次写 0x0000..0x001F"的批量写永远进不来。 */
            if (a <= MB_H_ERR_COUNT) continue;

            /* ---- 轴命令槽 ---- */
            if (a >= MB_H_A_BASE && a < MB_H_A_BASE + 8u)
            {
                uint16_t off = (uint16_t)(a - MB_H_A_BASE);

                if (off < 6u) s_cmd[FOC_AXIS_A].w[off] = v;
                else if (off == 6u && v != 0u) { s_cmd[FOC_AXIS_A].commit = 1; }

                s_holding[a]  = v;          /* 回读：上位机写了什么 */
                continue;
            }

            if (a >= MB_H_B_BASE && a < MB_H_B_BASE + 8u)
            {
                uint16_t off = (uint16_t)(a - MB_H_B_BASE);

                if (off < 6u) s_cmd[FOC_AXIS_B].w[off] = v;
                else if (off == 6u && v != 0u) { s_cmd[FOC_AXIS_B].commit = 1; }

                s_holding[a]  = v;
                continue;
            }

            /* ---- ★ 文本命令通道：字符区（只改暂存缓冲，无副作用） ---- */
            if (a >= MB_H_CMD_BASE && a < MB_H_CMD_BASE + MB_H_CMD_WORDS)
            {
                uint16_t off = (uint16_t)((a - MB_H_CMD_BASE) * 2u);

                /* 大端拆两个字符。★ 非可见字符换成空格而不是拒绝整个事务: 界面/
                 * 网关可能在 padding 里塞 0x00 或 0xFF, 为它返回异常的话用户看到
                 * 的是"这条命令下不去", 而原因只是一个填充字节。 */
                char c0 = (char)(v >> 8);
                char c1 = (char)(v & 0xFF);

                if (c0 < 0x20 || c0 > 0x7E) c0 = ' ';
                if (c1 < 0x20 || c1 > 0x7E) c1 = ' ';

                s_cmdline[off + 0] = c0;
                s_cmdline[off + 1] = c1;

                s_holding[a] = v;           /* 回读：上位机写了什么 */
                continue;
            }

            /* ---- ★ 文本命令通道：提交（长度 + 触发执行） ---- */
            if (a == MB_H_CMD_TOTAL)
            {
                /* bit15 = 固件写的"已执行"回执位, 主站不要写它; 写了也静默忽略 ——
                 * 否则上位机把读回的 0x8000|len 原样写回去会"再执行一次"。 */
                if (v & 0x8000u) continue;

                if (v == 0u) continue;      /* 写 0 = 空操作，不清回执 */

                if (v > MB_H_CMD_MAXLEN)
                {
                    mb_app_last_status = MB_ST_BAD_CMD;
                    s_holding[a] = 0x8000u; /* 回执：已处理（但是失败） */
                    continue;
                }

                s_cmd_len     = (uint8_t)v;
                s_cmdline[v]  = '\0';
                s_cmd_pending = 1u;
                s_holding[a]  = 0u;         /* 回执：排队中，执行完变 0x8000|len */
                continue;
            }

            /* 保留区：可读可写，但不驱动任何东西 */
            s_holding[a] = v;
        }

        /* ★ 写了目标却没写 commit: 本轮不动作(安全空操作)。上位机可以先写目标再
         *   单独写 commit(两次事务), 也可以一次写整块, 两条路径都正确 ——
         *   因为 commit 是最后置位的。 */
        mb_app_req_count++;
    }

    return MB_ENOERR;
}

/* ==== 输入寄存器回调(只读): 纯拷贝影子寄存器, 不现算(见"不撒谎") ============ */
eMBErrorCode eMBRegInputCB(UCHAR *pucRegBuffer, USHORT usAddress,
                           USHORT usNRegs)
{
    USHORT i;
    USHORT reg;

    /* ★★ 同样减 1：见 eMBRegHoldingCB 与 mb_app.h 的地址约定 ★★ */
    if (usAddress == 0) return MB_ENOREG;

    usAddress--;

    if (usAddress < MB_INPUT_BASE ||
        (uint32_t)(usAddress - MB_INPUT_BASE) + usNRegs > MB_INPUT_COUNT)
    {
        return MB_ENOREG;
    }

    reg = (USHORT)(usAddress - MB_INPUT_BASE);

    {
        uint32_t primask = mb_enter_critical();

        for (i = 0; i < usNRegs; i++)
        {
            uint16_t v = s_input[reg + i];
            *pucRegBuffer++ = (UCHAR)(v >> 8);
            *pucRegBuffer++ = (UCHAR)(v & 0xFF);
        }

        mb_exit_critical(primask);
    }

    mb_app_req_count++;

    return MB_ENOERR;
}

/* ==== 线圈 / 离散量: 本工程不使用; 函数必须存在否则链接不过 ============== */
eMBErrorCode eMBRegCoilsCB(UCHAR *pucRegBuffer, USHORT usAddress,
                           USHORT usNCoils, eMBRegisterMode eMode)
{
    (void)pucRegBuffer; (void)usAddress; (void)usNCoils; (void)eMode;
    return MB_ENOREG;
}

eMBErrorCode eMBRegDiscreteCB(UCHAR *pucRegBuffer, USHORT usAddress,
                              USHORT usNDiscrete)
{
    (void)pucRegBuffer; (void)usAddress; (void)usNDiscrete;
    return MB_ENOREG;
}
