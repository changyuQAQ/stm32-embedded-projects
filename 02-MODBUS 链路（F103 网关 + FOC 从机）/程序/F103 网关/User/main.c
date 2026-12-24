/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32F103C8T6 —— CAN <-> RS485/Modbus RTU 网关
  *
  * 拓扑：
  *
  *     PC (CANalyst-II)                F103C8T6 (本机)              F407 (Modbus 从机)
  *     ┌──────────┐   500kbps   ┌──────────────────┐  115200 8N1  ┌──────────┐
  *     │ 0x181 请求│ ─────────> │ CAN1 PB8/PB9     │              │ 从机地址 1│
  *     │ 0x182 应答│ <───────── │                  │              │          │
  *     │ 0x180 状态│ <───────── │ USART2 PA2/PA3   │ ───────────> │ SP3485   │
  *     └──────────┘             │ DE = PB10        │ <─────────── │          │
  *                              └──────────────────┘              └──────────┘
  *
  * 硬件接口（实测确认）：
  *   CAN1_RX  = PB8   (部分重映射，接收发器 RXD)
  *   CAN1_TX  = PB9   (部分重映射，接收发器 TXD)
  *   USART1   = PA9/PA10  115200  -> PC 的 COM16（ST-Link 虚拟串口，日志）
  *   USART2   = PA2/PA3   115200  -> RS485 收发器 DI/RO
  *   RS485 DE = PB10      -> 收发器 DE/RE（1=发送 0=接收）
  *   LED      = PC13       -> 500ms 翻转
  *
  * CAN 参数：500 Kbps，扩展帧
  *   36MHz / ((1+8+3) * 6) = 500K，采样点 75%
  *
  * ★ 本版最重要的改动：
  *   485 事务改成非阻塞状态机。以前一次读要死等 100ms 超时，
  *   主循环停摆导致 CAN 状态帧丢一半。现在 CAN 收发和 485 完全解耦。
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "sys.h"
#include "usart.h"
#include "bsp_led.h"
#include "can.h"
#include "rs485.h"
#include "mb_master.h"
#include "gw_core.h"
#include "gw_proto.h"
#include <stdio.h>
#include <string.h>

/* 硬件独立看门狗 (~4.0s @ 40kHz LSI, Prescaler=64 -> 625Hz, Reload=2500) */
static void gw_iwdg_init(void)
{
    DBGMCU_Config(DBGMCU_IWDG_STOP, ENABLE);
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(2500u);
    IWDG_ReloadCounter();
    IWDG_Enable();
}

/* 调试口（COM16）命令处理：支持 stat（打印统计）、st（按需触发一次 485 自检） */
static void debug_console(void)
{
    static u8  line[32];
    static u8  n = 0;
    u8 ch;

    while (dbg_rx_available())
    {
        ch = dbg_rx_get();

        if (ch == '\r' || ch == '\n')
        {
            if (n > 0)
            {
                line[n] = 0;
                if (strcmp((char *)line, "stat") == 0)
                {
                    gw_print_stats();
                }
                else if (strcmp((char *)line, "st") == 0)
                {
                    gw_selftest_trigger();
                }
                else
                {
                    printf("[CON] cmd: %s (use: stat | st)\r\n", (char *)line);
                }
            }
            n = 0;
            continue;
        }

        if (n < sizeof(line) - 1)
        {
            line[n++] = ch;
        }
        else
        {
            n = 0;      /* 太长，丢弃整行 */
        }
    }
}

/* 默认关闭周期自检（0），避免运行时每 10s 主动抢占 485 总线；
 * 需要单板验 485 时可在调试串口输入 "st" 按需触发一次，或编译期改为 1。 */
#define GW_SELFTEST     0

/* 置 1 时启动阶段做一次 CAN 环回全链路自检（不需要收发器）。
 * 这是验证 CAN 侧软件路径的关键手段：请求经内部环回进入接收中断，
 * 网关照常做 485 事务，应答再环回，全部对上才算通过。 */
#define GW_CAN_LOOPBACK_TEST   1

int main(void)
{
    u32 last_blink = 0;

    /* ---------------- 1. 基础外设 ---------------- */
    delay_init();               /* SysTick 1ms */
    uart_init(115200);          /* USART1 -> COM16，printf 走这里 */
    LED_GPIO_Config();          /* PC13 */

    /* ---------------- 2. CAN：500Kbps，扩展帧 ---------------- */
    CAN1_Mode_Init(CAN_SJW_1tq, CAN_BS2_3tq, CAN_BS1_8tq, 6, CAN_Mode_Normal);

    /* ---------------- 3. 网关（内部会初始化 USART2 + 485 + Modbus 主站） ------------- */
    gw_init(115200, MB_SLAVE_ADDR_DEFAULT);

    /* ---------------- 4. 启动横幅 ---------------- */
    printf("\r\n");
    printf("==============================================\r\n");
    printf("  F103 CAN <-> RS485/Modbus Gateway  v1.1\r\n");
    printf("  CAN : PB8/PB9 @500Kbps extended\r\n");
    printf("  RS485: PA2/PA3 @115200 8N1  DE=PB10\r\n");
    printf("  PC  : 0x181 req / 0x182 rsp / 0x180 status\r\n");
    printf("  Slave: addr=%u  cache regs=%u\r\n",
           (unsigned)MB_SLAVE_ADDR_DEFAULT, (unsigned)GW_CACHE_REGS);
    printf("==============================================\r\n");
    printf("BOOT OK\r\n");

    /* ---------------- 5. 启动后先做一次 CAN 环回全链路自检 ----------------
     * 没有 CAN 收发器时，这是唯一能证明"CAN 发送队列 / 邮箱 / 环回 /
     * 接收中断 / 帧解析 / 应答分片编码"全都正确的方法。
     * 它不碰外部总线，跑完把 CAN 恢复成 Normal 模式。
     * ---------------------------------------------------------------- */
#if GW_CAN_LOOPBACK_TEST
    {
        u8 rc = gw_can_loopback_test();
        if (rc == 0)
        {
            printf("CAN loopback PASS -> switching to Normal mode\r\n\r\n");
        }
        else
        {
            printf("CAN loopback FAIL (rc=%u) -> continuing anyway\r\n\r\n",
                   (unsigned)rc);
        }
    }
#endif

    /* ---------------- 5b. 启动 F103 硬件独立看门狗 (~4s) ---------------- */
    gw_iwdg_init();

    /* ---------------- 6. 主循环 ----------------
     * 顺序有讲究：
     *   CAN 队列 -> 485 状态机 -> 应答投递 -> 后台/状态节拍
     * 任何一步都不能阻塞，否则下一圈就漏帧。
     * ------------------------------------------- */
    while (1)
    {
        IWDG_ReloadCounter();

        /* 5.1 网关主逻辑（CAN 请求解析 + 485 推进 + 状态帧） */
        gw_poll();

        /* 5.2 CAN 发送队列推送（非阻塞，没空邮箱就直接返回） */
        CAN1_TxPoll();

        /* 5.3 调试口命令（只打印，不改变运行参数，避免误操作锁死总线） */
        debug_console();

        /* 5.4 心跳灯：500ms 翻转 */
        if ((sys_tick_ms - last_blink) >= 500)
        {
            last_blink = sys_tick_ms;
            LED1_TOGGLE;
        }

        /* 5.5 板内自检：没有 CAN 对端时也能验证整条 485 链路 */
#if GW_SELFTEST
        gw_selftest();
#endif
    }
}
