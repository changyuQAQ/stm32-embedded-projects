#ifndef __MB_APP_H
#define __MB_APP_H

#include "stm32f4xx.h"
#include "mb.h"

/* ==========================================================================
 *  双电机 FOC 的 Modbus RTU 从机 —— 应用层寄存器表
 *
 *  ==========================================================================
 *  设计目标：让 F103 网关 / PC 直连都能"读到电机状态、并且能下令转动"
 *  ==========================================================================
 *  两张表：
 *
 *    【保持寄存器 0x0000..0x001F】可读可写，写 = 下令
 *    【输入寄存器 0x1000..0x101F】只读，读 = 遥测
 *
 *  ★★ 为什么不把"状态"和"命令"放在同一张表里 ★★
 *    保持寄存器是唯一的可写区。如果状态和命令混在一起，那么"写一次状态
 *    回读"就会变成"把自己的状态写回去覆盖命令" —— 联调时这种事故很难看出来。
 *    所以：写只进"命令槽"，读只出"遥测影子"。
 *
 *  ★★ 为什么每轴一套，而不是全局一套 ★★
 *    本工程的卖点就是【双电机完全独立】（见 AGENT-交接.md）。
 *    寄存器表必须能表达"A 在转、B 停着"，所以每轴各占一段。
 *
 *  ==========================================================================
 *  保持寄存器（03 读 / 06 单写 / 16 多写）
 *  ==========================================================================
 *    ---- 公共 ----
 *    0x0000  pattern          固定 0xF0C0（联调锚点，与 F103 网关自检兼容）
 *    0x0001  fw_version       0x0200 = v2.0
 *    0x0002  uptime_lo        上电秒数 低 16 位      只读
 *    0x0003  uptime_hi        上电秒数 高 16 位      只读
 *    0x0004  req_count        收到的有效请求数        只读
 *    0x0005  cmd_seq          最近一次生效的命令序号  只读
 *    0x0006  last_status      最近一次命令的执行结果  只读，见 MB_ST_*
 *    0x0007  mb_error_count   协议层错误累计（CRC/异常）只读
 *
 *    ---- 轴 A：命令 ----
 *    0x0010  A_mode           写：目标模式 0=OFF 1=VEL 2=POS 3=SYNC
 *    0x0011  A_vel_lo         VEL 目标，单位 mrad/s，int32 低字
 *    0x0012  A_vel_hi                                    高字
 *    0x0013  A_pos_lo         POS 目标，单位 mrad，int32 低字
 *    0x0014  A_pos_hi                                    高字
 *    0x0015  A_sync_master    写主机轴号：0=A 1=B（SYNC 模式下有效）
 *    0x0016  A_commit         写任意非 0 = 应用上面这一组命令（事务提交）
 *    0x0017  A_reserved
 *
 *    ---- 轴 B：命令 ----（同构，+8）
 *    0x0018  B_mode
 *    0x0019  B_vel_lo
 *    0x001A  B_vel_hi
 *    0x001B  B_pos_lo
 *    0x001C  B_pos_hi
 *    0x001D  B_sync_master
 *    0x001E  B_commit
 *    0x001F  B_reserved
 *
 *  ★★ 为什么要 A_commit 这一拍，而不是"写了 target 就动" ★★
 *    一个 Modbus 事务只能写【连续的】寄存器。如果写 mode 的那一帧和写
 *    target 的那一帧被电机执行了中间态（先切 VEL、目标还是上一轮的旧值），
 *    电机会朝旧目标冲一下再被纠正 —— 现场表现为"一给命令就抽一下"。
 *    加一个 commit 寄存器，把"模式 + 目标"作为一个原子动作生效，
 *    这个中间态就不存在了。
 *
 *  ★ 定点格式：int32，单位"毫"（×1000），拆成低字/高字两个保持寄存器，
 *    低字在前（与 F103 网关的 uptime_lo/hi 约定一致）。
 *    人可读：0x000001F4 = 500 = 0.500 rad。范围 ±2147483 rad 不可能溢出。
 *    精度 1 mrad，高于本工程测速量化底 1.53 mrad，所以不会成为误差源。
 *    （对照：单个 int16 即使 Q8 也只有 ±128，多圈位置会溢出。）
 *
 *   ==========================================================================
 *   输入寄存器（04 读）
 *   ==========================================================================
 *    ---- 公共 ----
 *    0x1000  reserved          ★ 保留，固件恒写 0（详见下方 MB_I_TEMP 的说明）
 *    0x1001  status_flags     bit0 = Modbus 从机在跑
 *                             bit1 = A 已武装  bit2 = B 已武装
 *                             bit3 = 同步生效  bit4 = 任一轴故障跳闸
 *    0x1002  hb_counter       心跳计数（每 100ms +1）
 *    0x1003  loop_khz         主循环频率 kHz（本工程主循环 = 控制节拍）
 *
 *    ---- 轴 A 遥测 ----（每轴 8 个，+8 一组）
 *    0x1010  A_mode           当前模式（回读实际状态，不是命令槽）
 *    0x1011  A_vel_lo         实测速度，mrad/s，int32 低字
 *    0x1012  A_vel_hi                                        高字
 *    0x1013  A_pos_lo         转子坐标系位置，mrad，int32 低字
 *    0x1014  A_pos_hi                                         高字
 *    0x1015  A_uq             Uq 出力，毫伏（mV），int16 有符号
 *    0x1016  A_flags          bit0 armed  bit1 pos 有效  bit2 编码器活
 *                             bit3 pos 已到位  bit4 过热/失控跳闸
 *    0x1017  A_enc_ok         编码器读成功次数 低 16 位
 *
 *    ---- 轴 B 遥测 ----（同构，+8）
 *    0x1018  B_mode
 *    0x1019  B_vel_lo
 *    0x101A  B_vel_hi
 *    0x101B  B_pos_lo
 *    0x101C  B_pos_hi
 *    0x101D  B_uq
 *    0x101E  B_flags
 *    0x101F  B_enc_ok
 *
 *  ★★ 遥测为什么用"影子寄存器"而不是在回调里现算 ★★
 *    eMBRegInputCB 是在【协议栈的上下文】里被调用的，可能打断任何东西。
 *    在里面读 ax->pos / ax->vel 这类会被主循环不断改写的 float，会读到
 *    "一半新一半旧"的值（32 位读在 Cortex-M4 上是原子的，但一组 8 个
 *    寄存器不是）。所以在 1kHz 主循环里统一快地快照一次，
 *    回调只做纯拷贝 —— 一次事务里拿到的 8 个值保证是同一时刻的。
 * ==========================================================================*/

/* ==========================================================================
 *  ★★ 地址约定：FreeModbus 的寄存器地址是"从 1 开始"的 ★★
 *
 *  这一点必须先讲清楚，否则会踩一个非常隐蔽的 off-by-one：
 *
 *    FreeModbus 的内部函数（mbfuncholding.c / mbfuncinput.c）在调用
 *    eMBReg*CB 之前都会做一次 `usRegAddress++`：
 *
 *        usRegAddress = (pucFrame[...] << 8) | pucFrame[...+1];
 *        usRegAddress++;                                  // ★ 这里
 *        eMBRegHoldingCB(..., usRegAddress, ...);
 *
 *  也就是说，线上（wire）地址 0x0000 传到回调里是 0x0001。
 *  这是 FreeModbus 的历史约定（源自 Modbus 的 "40001" 式 1-based 编号）。
 *
 *  ★ 本工程的统一做法（两层各归各位，不用心算 ±1）：
 *
 *      影子数组 s_holding[] / s_input[] 的下标 = 线上地址（0 起）
 *      MB_H_* / MB_I_* 宏                    = 线上地址（和文档表格一字不差）
 *      回调入口第一件事                       = usAddress - 1 转成线上地址
 *
 *    于是上位机、文档、代码三处用的是同一套数字。上面那个 ++ 只影响
 *    回调的入参，就地减掉即可，不会渗到别处。
 *
 *  ★ 踩过的现场症状（记下来，免得以后又查一遍）：
 *    第一次上板时回调里没减 1，结果"每个值都往前挪了一个寄存器" ——
 *    读 0x0000 的 pattern 拿到 0x0000、读 0x0001 的 fw_version 拿到 0xF0C0。
 *    CRC 全对、地址也不报异常，非常像"数据算错了"，实际是地址偏了 1。
 * ==========================================================================*/

/* ---- 保持寄存器地址（★ 线上地址，0 起） ---- */
#define MB_HOLDING_BASE       0x0000
/* ★ 32 -> 64：新增 0x0020..0x002F 的"文本命令通道"（见下面的 MB_H_CMD_*）。
 *   0x0000..0x001F 的含义与位置一个字节都没动，所以老上位机/网关不受影响
 *   （它们只读自己关心的地址）。 */
#define MB_HOLDING_COUNT      64

/* 公共 */
#define MB_H_PATTERN          0x0000
#define MB_H_VERSION          0x0001
#define MB_H_UPTIME_LO        0x0002
#define MB_H_UPTIME_HI        0x0003
#define MB_H_REQ_COUNT        0x0004
#define MB_H_CMD_SEQ          0x0005
#define MB_H_LAST_STATUS      0x0006
#define MB_H_ERR_COUNT        0x0007

/* 轴 A 命令块 */
#define MB_H_A_BASE           0x0010
#define MB_H_A_MODE           (MB_H_A_BASE + 0)
#define MB_H_A_VEL_LO         (MB_H_A_BASE + 1)
#define MB_H_A_VEL_HI         (MB_H_A_BASE + 2)
#define MB_H_A_POS_LO         (MB_H_A_BASE + 3)
#define MB_H_A_POS_HI         (MB_H_A_BASE + 4)
#define MB_H_A_SYNC_MASTER    (MB_H_A_BASE + 5)
#define MB_H_A_COMMIT         (MB_H_A_BASE + 6)

/* 轴 B 命令块（线上 0x0018 -> 这里 0x0019） */
#define MB_H_B_BASE           0x0018
#define MB_H_B_MODE           (MB_H_B_BASE + 0)
#define MB_H_B_VEL_LO         (MB_H_B_BASE + 1)
#define MB_H_B_VEL_HI         (MB_H_B_BASE + 2)
#define MB_H_B_POS_LO         (MB_H_B_BASE + 3)
#define MB_H_B_POS_HI         (MB_H_B_BASE + 4)
#define MB_H_B_SYNC_MASTER    (MB_H_B_BASE + 5)
#define MB_H_B_COMMIT         (MB_H_B_BASE + 6)

/* ==========================================================================
 *  ★★ 文本命令通道（0x0020..0x002F）—— 把串口那套调试命令原样搬到 Modbus ★★
 *
 *  ==========================================================================
 *  为什么是"文本"而不是"一个参数一个寄存器"
 *  ==========================================================================
 *  串口那边已经有 15 个命令首字母 + 几十个子参数（`T kp_pos`、`T j 1 20 20`、
 *  `O A 100 10`、`D A`、`H` ……）。如果每个参数都给一个寄存器，就要在固件里
 *  再抄一份参数表（名字、量纲、上下限、默认值），两份表迟早会不一致 ——
 *  而"改了一个参数但没生效"这种故障在现场最难查。
 *  所以这里不做第二份表：直接传字符串，进固件后走【同一个】exec_line()。
 *  串口能敲的，这里就能敲；串口改了什么，这里自动也改了什么。
 *
 *  ==========================================================================
 *  协议（因为"一次只能写一个寄存器"，所以字符按寄存器流式拼）
 *  ==========================================================================
 *    0x0020..0x002E   命令缓冲区，30 个字符，每个寄存器装 2 个字符：
 *                       高字节 = 第 (2n)   个字符
 *                       低字节 = 第 (2n+1) 个字符
 *                     例："T kp_pos 5"  -> 0x0020='T '、0x0021='kp'、0x0022='_p'
 *                        0x0023='os'、0x0024=' 5'
 *    0x002F           提交寄存器：写非 0 = 执行缓冲区，值本身是【有效字节数】
 *
 *  ★ 为什么最后才写长度：写字符的过程没有副作用（只改缓冲），真正的执行
 *    发生在最后一个事务。这样"命令只写了一半"在结构上就不可能被误执行 ——
 *    与轴命令槽的 A_commit/B_commit 是同一个道理。
 *
 *  ★ 为什么长度要上位机自己报，而不是固件"扫到 \0 为止"：
 *    缓冲区是复用的，上一轮的长命令会留下尾巴。如果不给长度，短命令就会被
 *    接上半截旧字符（"S" 变成 "S 20 20"），表现出来的故障是"某个命令偶尔
 *    行为不对"，几乎无法复现。传长度就没有这个可能。
 *
 *  ★ 长度上限 30（字节）。串口的行缓冲 CMD_LINE_MAX=40，所以 30 足够放下
 *    全部既有命令（最长的 'T cur 1 2.0 200 0.35' 也只有 21）。多字符会被
 *    当作非法长度直接拒绝，不会截断执行。
 *
 *  ★ 阻塞类命令（'M' 识别、'X' 齿槽表吐 512 条、'T v' 自检）会长时间占用
 *    主循环 —— 它们本来就是"停机调试"用的，别在电机转的时候从界面点。
 * ========================================================================== */
#define MB_H_CMD_BASE         0x0020
#define MB_H_CMD_WORDS        15                  /* 15 个寄存器 = 30 字符 */
#define MB_H_CMD_TOTAL        0x002F              /* 提交 + 长度 */
#define MB_H_CMD_MAXLEN       (MB_H_CMD_WORDS * 2)

/* ---- 输入寄存器地址（线上地址） ---- */
#define MB_INPUT_BASE         0x1000
#define MB_INPUT_COUNT        32

/* ★ 0x1000 【保留，固件恒写 0】。
 *   它曾经规划成"F407 内部温度传感器原始值", 但取内部温度要在 ADC1 的扫描
 *   序列里加一路通道 16 —— 而现在的四路电流采样点(由 TIM3_CH4 触发、落在
 *   PWM 安静区)是逐点扫出来的, 动扫描序列等于把那个结论作废。
 *   收益(一个没人拿来判据的温度)远小于风险, 所以这里【如实标注保留】,
 *   而不是让上位机读到 0 再去猜"是传感器坏了还是没实现"。 */
#define MB_I_TEMP             0x1000    /* 保留，恒 0 */
#define MB_I_STATUS_FLAGS     0x1001
#define MB_I_HB_COUNTER       0x1002
#define MB_I_LOOP_KHZ         0x1003

/* ---- ★ 电流（Iq）遥测：0x1004..0x1007，两轴一组，int16 有符号，单位 mA ----
 *
 *  ★ 放在 0x1004 起、而不是"每轴 8 个"的轴块里，是为了让【一次 2 寄存器的
 *    读事务】刚好等于"一轴的 iq 实测 + iq 目标"（链路实测：一笔读 2 个寄存器
 *    零丢帧，读 16 个丢 27%）。上位机一个事务就能拿到成对的两个数，
 *    不会出现"实测是新的、目标是旧的"这种拼凑值。
 *
 *  ★ 单位选 mA（int16）而不是 A（float）：
 *    本工程电流范围 ±0.5A 量级，mA 下是 ±500，int16 到 ±32767 绰绰有余，
 *    精度 1mA —— 而 1 LSB 的 ADC 分辨率是 1.6mA，所以寄存器精度不低于
 *    传感器分辨率，不构成误差源。int16 也刚好塞进一个 16 位寄存器，
 *    不需要 int32 那样拆两个寄存器（那会打乱上面的"成对"设计）。
 *
 *  ★ iq_ref = 0 是一个【真实的合法值】，不是"无数据"：
 *    只有电流环（'T c 1'，且只在 VEL 模式）才有 Iq 目标；
 *    位置/同步模式是纯电压环，没有电流目标，固件会把 iq_ref 写 0。
 *    所以上位机不能把 0 当作"读不到" —— 判断"读不到"要看整个读事务是否
 *    超时/失败（旧固件根本没有这几个寄存器，会返回非法地址异常）。
 */
#define MB_I_A_IQ             0x1004
#define MB_I_A_IQ_REF         0x1005
#define MB_I_B_IQ             0x1006
#define MB_I_B_IQ_REF         0x1007

#define MB_I_A_BASE           0x1010
#define MB_I_A_MODE           (MB_I_A_BASE + 0)
#define MB_I_A_VEL_LO         (MB_I_A_BASE + 1)
#define MB_I_A_VEL_HI         (MB_I_A_BASE + 2)
#define MB_I_A_POS_LO         (MB_I_A_BASE + 3)
#define MB_I_A_POS_HI         (MB_I_A_BASE + 4)
#define MB_I_A_UQ             (MB_I_A_BASE + 5)
#define MB_I_A_FLAGS          (MB_I_A_BASE + 6)
#define MB_I_A_ENC_OK         (MB_I_A_BASE + 7)

#define MB_I_B_BASE           0x1018
#define MB_I_B_MODE           (MB_I_B_BASE + 0)
#define MB_I_B_VEL_LO         (MB_I_B_BASE + 1)
#define MB_I_B_VEL_HI         (MB_I_B_BASE + 2)
#define MB_I_B_POS_LO         (MB_I_B_BASE + 3)
#define MB_I_B_POS_HI         (MB_I_B_BASE + 4)
#define MB_I_B_UQ             (MB_I_B_BASE + 5)
#define MB_I_B_FLAGS          (MB_I_B_BASE + 6)
#define MB_I_B_ENC_OK         (MB_I_B_BASE + 7)

/* ---- 常量 ---- */
/* ★ 联调锚点。F103 网关的自检判据是"读到常量寄存器"],
 *   从机工程用 0xA5A5。本工程改 0xF0C0 是为了让日志里一眼能分清
 *   "这是 FOC 板在应答"还是"PC 模拟器/老从机在应答"——
 *   值不同但语义相同（固定常量），两侧协议完全兼容。
 *   ★ 若要让 F103 网关的 [SELFTEST] 判 PASS，需要把网关的
 *     gw_core.c 判据改成 0xF0C0，或者把这里改回 0xA5A5。见交接文档。 */
#define MB_PATTERN_VALUE     0xF0C0
#define MB_FW_VERSION         0x0200

/* 从机地址 / 通信参数
 *
 * ★ MB_BAUDRATE 可改，用于实测链路吞吐上限（tools\bench_link.py）。
 *   实测结论（COM19 / CH340，2026-10-19）：
 *      115200 -> 固定开销 3.59ms + 0.082ms/字节，8 寄存器帧 5.97ms -> 167 帧/s
 *      波特率提到 921600 后固定开销【不变】，因为瓶颈是 USB 1ms 轮询帧，
 *      不是线上时间。所以单纯提波特率只能把 167 -> ~270 帧/s，到不了 1kHz。
 *
 *   ★ FreeModbus 的约束（mbrtu.c:99）：波特率 > 19200 时 t3.5 固定 1750us，
 *     在 921600 下仍远大于 3.5 字符（42us），所以高波特率是安全的。
 *   ★ 改这里之后必须同步改上位机（tools 里所有脚本的 --baud，以及
 *     modbus_test.py 的默认波特率），否则表现为"完全没应答"。 */
#define MB_SLAVE_ADDRESS      0x01

#ifndef MB_BAUDRATE
#define MB_BAUDRATE           115200
#endif

#define MB_PARITY             MB_PAR_NONE

/* ---- 状态码（last_status） ----
 *
 * ★★ 这张表必须与 mb_app.c 里【真正会写进去的值】逐条对齐 ★★
 *   一张"允许返回但永不发生"的状态表, 比没有这张表更糟: 上位机作者会为它写
 *   一个分支, 然后在现场永远等不到, 于是把"没生效"误判成别的故障。
 *   所以下面两个标注了"当前固件不产生"的码, 保留编号(不重排、不回收)是为了
 *   兼容已经按老表实现的上位机 —— 它们最多是死分支, 不会指错方向。
 */
#define MB_ST_OK              0x0000    /* 命令已接受 */
#define MB_ST_REJECT_MODE     0x0001    /* 状态不允许（例如 POS 要求先停） */
#define MB_ST_BAD_MODE        0x0002    /* mode 值越界 */
#define MB_ST_BAD_SYNC        0x0003    /* sync_master 值非法 */
#define MB_ST_NO_COMMIT       0x0004    /* ★ 当前固件不产生: 只写目标不写 commit 时
                                         *   apply_pending() 直接跳过, 不改 last_status
                                         *   (见 mb_app.c 的"安全空操作") */
#define MB_ST_ARM_FAIL        0x0005    /* ★ 当前固件不产生: 武装失败由 status_flags /
                                         *   每轴 flags 的 armed 位表达, 不占状态码 */
#define MB_ST_BAD_CMD         0x0006    /* 文本命令长度非法（0 或 > 30） */

/* ---- status_flags 位 ---- */
#define MB_FL_RUNNING         0x0001
#define MB_FL_A_ARMED         0x0002
#define MB_FL_B_ARMED         0x0004
#define MB_FL_SYNC            0x0008
#define MB_FL_FAULT           0x0010

/* ---- 每轴 flags 位 ---- */
#define MB_AXF_ARMED          0x0001
#define MB_AXF_POS_VALID      0x0002
#define MB_AXF_ENC_LIVE       0x0004
#define MB_AXF_POS_ARRIVED    0x0008
#define MB_AXF_TRIP           0x0010

/* ==========================================================================
 *  接口
 * ========================================================================== */

/* 初始化寄存器表与应用层状态。必须在 eMBEnable() 之前调用。
 * 返回 0 = 成功，非 0 = FreeModbus 错误码。 */
uint8_t mb_app_init(void);

/* 主循环节拍：刷新 uptime / 心跳 / 遥测影子 / 执行待提交的命令。
 * ★ 本函数【非阻塞】，每圈调用一次，内部自己限速到 1kHz 快照。 */
void    mb_app_poll(void);

/* FreeModbus 要求的四个回调 */
eMBErrorCode eMBRegHoldingCB(UCHAR *pucRegBuffer, USHORT usAddress,
                             USHORT usNRegs, eMBRegisterMode eMode);
eMBErrorCode eMBRegInputCB(UCHAR *pucRegBuffer, USHORT usAddress,
                           USHORT usNRegs);
eMBErrorCode eMBRegCoilsCB(UCHAR *pucRegBuffer, USHORT usAddress,
                           USHORT usNCoils, eMBRegisterMode eMode);
eMBErrorCode eMBRegDiscreteCB(UCHAR *pucRegBuffer, USHORT usAddress,
                              USHORT usNDiscrete);

/* 统计（'Q' 命令会打印） */
extern volatile uint32_t mb_app_req_count;
extern volatile uint32_t mb_app_err_count;
extern volatile uint16_t mb_app_last_status;
extern volatile uint16_t mb_app_cmd_seq;

/* TIM7 累计 tick 数(单调递增)，porttimer.c 维护。
 * ★ 是"累计数"不是"频率": FreeModbus 只在超时窗口内开 TIM7,
 *   任何"每秒 20000 次"的期望都不成立(详见 porttimer.c 的说明)。
 *   判据: 用过总线之后必须【在涨】; 恒 0 = 时基没进中断。 */
extern volatile uint32_t g_mb_tim_ticks;
/* 事件队列丢事件计数，portevent.c 维护 */
extern volatile uint32_t g_mb_ev_dropped;

/* ---- 485 发送方向诊断（portserial.c 维护） ----
 * 这三条是"没有应答"的三种独立原因，必须能分开看：
 *   tx_enter  拉 DE 次数（协议栈要发）
 *   tx_txe    TXE 中断次数（字节真的在往外搬）
 *   tx_tc     TC 中断次数（末字节走完，DE 已释放）
 * 正常情况下 tx_txe > tx_enter，tx_tc == tx_enter（一帧一次）。
 * 若 tx_enter 在涨而 tx_tc 不涨 -> TC 中断没进来，DE 会永久卡在发送态，
 * 总线被本机霸占，主站再也收不到任何东西（正是曾经踩过的现象）。 */
extern volatile uint32_t g_mb_tx_enter;
extern volatile uint32_t g_mb_tx_txe_irq;
extern volatile uint32_t g_mb_tx_tc_irq;
extern volatile uint32_t g_mb_tx_leave;
extern volatile uint8_t  g_mb_de_level;

/* ---- 485 接收侧诊断 ----
 * ★ ore 是最关键的那个：它非 0 = 中断被压住导致硬件丢字节，
 *   整帧错位 -> 主站 CRC 必错。ore == 0 而主站仍报 CRC 错，
 *   就说明问题在主站侧（缓冲残留 / 接线 / 没有 120Ω 终端）。 */
extern volatile uint32_t g_mb_rx_ore;
extern volatile uint32_t g_mb_rx_fe;
extern volatile uint32_t g_mb_rx_ne;
extern volatile uint32_t g_mb_rx_byte;

#endif /* __MB_APP_H */
