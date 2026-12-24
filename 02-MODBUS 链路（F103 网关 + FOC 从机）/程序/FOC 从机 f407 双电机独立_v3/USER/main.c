/**
 ******************************************************************************
 * @file    main.c
 * @brief   双电机 FOC —— 完全独立控制 + 同步跟随
 *
 * ── 接线 (V3P 驱动板 <-> KF56-10 STM32F407 冠军板) ──────────────────────
 *    A 轴(M0):  PC6/PC7/PC8  TIM3_CH1/2/3      PB0/PB1    ADC1_IN8/IN9
 *               PB8/PB9     I2C1 SCL/SDA
 *    B 轴(M1):  PD12/PD13/PD14 TIM4_CH1/2/3    PA6/PC3    ADC1_IN6/IN13
 *               PB10/PB11   I2C2 SCL/SDA
 *    PA8 -> H3-12 MOTOR_EN(输出高)   PA9/PA10 -> USART1 115200
 *    ★ 两颗 AS5600 同为 0x36, 【不能挂同一条 I2C】—— 这正是 B 轴必须走 I2C2 的原因。
 *
 * ── 两件必须做对的事(错一处就"能编译、一进中断就死") ─────────────────────
 *    1) 本工程是 A 区 APP, 起始 0x08008000:
 *       system_stm32f4xx.c 的 VECT_TAB_OFFSET 必须是 0x8000(已改好);
 *       main 里在开中断之前再显式写一次 SCB->VTOR。
 *    2) 源码里的中文只放注释, 字符串字面量一律 ASCII,
 *       否则 armcc 会刷 #870-D: invalid multibyte character sequence。
 *
 * ── 主循环结构 ───────────────────────────────────────────────────────────
 *    每轮:
 *      1. foc_sys_run()          两个轴各跑一拍(先主机后从机)  ← 实时性最高
 *      2. mb_foc_service()       Modbus 从机推进一拍(非阻塞)
 *      3. foc_console_service()  收串口命令
 *      4. foc_scope_service()    VOFA+ 波形帧(默认关闭, 'O' 打开)
 *      5. hw_uart_flush()        把后台缓冲的日志吐一点出去(非阻塞)
 *
 *    ★ 顺序不是随意的: foc_sys_run 必须排第一 —— 控制节拍在这里,
 *      Modbus 的处理时间要落在它之后的空闲里, 而不是把 Ts 抖一下。
 ******************************************************************************
 */

#include "foc_config.h"
#include "foc_axis.h"
#include "foc_system.h"
#include "foc_console.h"
#include "foc_scope.h"
#include "foc_time.h"
#include "hw_board.h"
#include "hw_i2c.h"
#include "hw_uart.h"
#include "bl_entry.h"
#include "mb_foc_bridge.h"

int main(void)
{
    hw_board_clock_init();                  /* SYSCLK = 168MHz */

    /* ★ 向量表必须指向 A 区, 且要在开中断之前设置好 */
    SCB->VTOR = FOC_APP_START;

    hw_board_tick_init();                   /* 1ms 心跳 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    foc_console_init();                     /* USART1 115200 + 接收中断 */
    foc_time_init();                        /* TIM2 @1MHz, 给 FOC 算 Ts */
    hw_board_motor_enable();                /* PA8 = 1 -> 驱动板 MOTOR_EN */

    /* ★ 两个轴的 PWM / 编码器 / 电流通路全部配好, 全程【不通电】。
     *   对齐在进入运行模式时按需做(非阻塞状态机)。 */
    foc_sys_init();

    /* ★ Modbus RTU 从机(USART2 PA2/PA3 + PG8 DE + TIM7 时基)。
     *   必须在 foc_sys_init 之后 —— mb_app_init 要读 g_axis[] 的初始状态。
     *   ★ 失败不锁死: 电机控制是主功能, Modbus 只是附加通道, 485 没接不应该让
     *     整个固件拒绝启动。 */
    mb_foc_start();

    /* ★ 读取 AT24C02 试运行计数器(必须在 foc_sys_init 配好 I2C1 之后) */
    BL_Entry_TrialInit();

    hw_uart_puts("\r\n=== STM32F407 dual-FOC: independent + sync ===\r\n");
    hw_uart_puts("[FOC] modes: STOP / RUN / POS / SYNC  (both motors independent)\r\n");
    hw_uart_puts("[FOC] cmds : R/S/P/Y/G, 'H' for the full list\r\n");
    hw_uart_puts("[FOC] switch freely: R/P go direct; leave SYNC with S or Y OFF\r\n");
    /* ★ 这一行必须与命令表一致: Modbus 状态是 'Q'。'M' 是极对数, 报成 'M' 会让
     *   人敲 M 得到一个 pp 回显, 然后以为"Modbus 没起来" */
    hw_uart_puts("[FOC] 'Q' = Modbus slave status (485) | 'T' = all tuning values\r\n");
    /* ★ 这一行是"固件版本指纹": 老固件没有 OTA 入口, 打 'oottaa' 会被当成 'O' 命令
     *   打一串 [VOFA] usage —— 现场第一反应是"命令坏了", 实际是没烧新固件。
     *   有这一行, 上电三秒就能判断手上这块板跑的是哪一版。 */
    hw_uart_puts("[FOC] OTA: send \"oottaa\" or 'B' -> write serial-OTA flag, reset into BL\r\n");

    while (1)
    {
        /* 1. 高频: 两个轴各跑一拍。★ 必须排在 Modbus 之前 —— 这是控制节拍 */
        foc_sys_run();

        /* 2. Modbus 从机: 推进协议栈 + 刷遥测 + 执行命令。非阻塞 */
        mb_foc_service();

        /* 3. 每次循环都收串口 */
        foc_console_service();

        /* 4. VOFA+ 波形帧(默认关闭, 'O AB 200' 打开)。
         * ★ 必须在 flush 之前: 本拍组好的帧当拍就能往外吐, 否则波形时间戳会抖 */
        foc_scope_service();

        /* 5. 把后台缓冲的日志吐一点出去(非阻塞, 不等 TXE) */
        hw_uart_flush();

        /* 6. IWDG 喂狗 + 试运行确认(正常态零 I2C 开销) */
        BL_Entry_Poll();
    }
}
