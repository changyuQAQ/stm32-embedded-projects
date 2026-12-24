/**
 * @file    mb_foc_bridge.h
 * @brief   Modbus 从机 <-> FOC 主循环 的桥接
 *
 * ── 为什么单独一层, 而不是把 eMBPoll() 塞进 main ────────────────────────
 * 1) 主循环的每一圈就是 FOC 的控制节拍。Modbus 的初始化、错误处理、统计打印都是
 *    "只在特定时刻做一次"的事, 混进主循环会让 main.c 变成一团条件编译。
 * 2) 本文件的 public 函数保证【非阻塞、无 while 等待】。
 *
 * ── 主循环里的调用顺序(顺序错了会掉帧或卡拍) ────────────────────────────
 *      foc_sys_run();          // ① 先跑控制环(实时性最高)
 *      mb_foc_service();       // ② 再跑 Modbus(低优先级)
 *      foc_console_service();  // ③ 串口命令
 *      hw_uart_flush();        // ④ 非阻塞吐日志
 *
 * ① 在 ② 前面不是可选的: Modbus 一帧事务要跑若干次 eMBPoll, 如果放在控制环之前,
 * 控制环的 Ts 会被它的处理时间抖一下。放后面则"控制环总是先拿到它那一拍"。
 */
#ifndef MB_FOC_BRIDGE_H
#define MB_FOC_BRIDGE_H

#include "stm32f4xx.h"

/* 启动 Modbus 从机。返回 0 = 成功, 非 0 = FreeModbus 错误码。
 * ★ 必须在 foc_sys_init() 之后调用(mb_app_init 要读 g_axis 的初始状态),
 *   但要在主循环开始之前 */
uint8_t mb_foc_start(void);

/* 主循环每圈调用一次。非阻塞 */
void    mb_foc_service(void);

/* 状态摘要('Q' 命令用)。走非阻塞发送 */
void    mb_foc_print_status(void);

#endif /* MB_FOC_BRIDGE_H */
