/**
 * @file    foc_console.h
 * @brief   串口命令层: 解析 + 分派 + 回显
 *
 * ── 命令形状 ────────────────────────────────────────────────────────────
 * 每条命令 = 【动作字母】 + 可选轴后缀 + 参数
 *
 *   动作(固定)              轴后缀(可选)
 *   R = Run, 进运行模式      A = 轴 A, B = 轴 B, 省略 = 两根轴
 *   S = Stop, 停止           A / B / 省略 = 两根轴
 *   P = Position, 位置模式   A / B (必填, 不支持省略)
 *   Y = sYnc, 同步           SA / SB ... 见下
 *   G = Get status, 查状态   (无后缀)
 *
 *   参数直接跟在后面, 空格/逗号/冒号/等号/制表符都算分隔:
 *      R A 5       轴 A 运行, +5 rad/s         R 5       两根轴 +5 rad/s
 *      R B -5      轴 B 反转                   S A       轴 A 停止
 *      P A 1.57    轴 A 位置目标 +1.57 rad     Y A B     轴 A 跟随轴 B
 *      Y OFF       退出同步                    G         状态查询
 *
 * ★★ 模式切换规则只有一份, 在 foc_axis.c 的 s_mode_allow 表里 ★★
 *   STOP/VEL/POS 自由互切, 一条命令即可; SYNC 是成对的, 必须显式 S 或 Y OFF 退出。
 *   命令层不做任何模式前提判断, 只把模式层返回的码翻译成回显 —— 所以"命令层认为
 *   行、状态机认为不行"这种矛盾不会出现。
 *
 * ★★ 为什么"动作在前、轴在后" ★★
 *   操作的对象是【动作】, 轴只是限定词。于是"对两根轴做同一件事"天然就是省略
 *   后缀: `S` 比 `SA`+`SB` 更直接, 而 `R A 5` 与 `R B -5` 又保留每轴独立参数。
 *
 * ★★ 回显字符串是对外契约 ★★
 *   tools/_accept.py 等脚本按 "OK RUN" / "OK STOP both" / "REJECT" / "mode STOP
 *   -> RUN" / "pos reached" / "sync mode left" 这些串同步等待。改措辞 = 破坏上位机。
 *   同理所有回显必须走非阻塞发送(115200 下 30 字符阻塞 = 2.6ms, 而主循环一轮
 *   才 ~12us —— 那是一次电角度跳变)。
 */
#ifndef FOC_CONSOLE_H
#define FOC_CONSOLE_H

#include "stm32f4xx.h"

/* 初始化(USART1 + 接收中断) */
void foc_console_init(void);

/* 主循环调用: 取字节 -> 拼行 -> 解析执行 */
void foc_console_service(void);

/* 供非串口通道(Modbus 文本命令寄存器)调用: 把一整行命令当串口敲的一样执行。
 *
 * ★ 必须复用这一条入口, 而不是在 mb_app.c 里另写一份解析: 命令层有十几条命令
 *   与几十个子键, 另写一份就是"两份参数表" —— 迟早出现"串口改了、Modbus 通道
 *   还是旧行为", 现场表现为"同样一条命令从哪儿发结果不一样"。
 * ★ 调用者保证: line 以 '\0' 结尾、长度 < 40、不含 '\r'/'\n'。
 * ★ 'C'(齿槽标定)这类命令会长时间占用主循环, 它们本来就是停机调试用的。 */
void foc_console_exec_line(const char *line);

#endif /* FOC_CONSOLE_H */
