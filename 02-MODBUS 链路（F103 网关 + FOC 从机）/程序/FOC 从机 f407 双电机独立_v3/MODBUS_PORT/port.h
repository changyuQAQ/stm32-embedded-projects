#ifndef _PORT_H
#define _PORT_H

/* ==========================================================================
 *  FreeModbus 移植层基础类型 —— STM32F407 + 标准外设库（Keil armcc）
 *
 *  ==========================================================================
 *  这份文件从 MODBUS\F407 从机\PORT\port.h 移植而来
 *  ==========================================================================
 *  与从机工程的差异只有【中断驱动方式】和 MB_* 的优先级（见文件末尾），
 *  类型定义部分完全一致 —— 因为类型定义踩过的坑是一样的：
 *
 *  1) 不要用 <inttypes.h>：armcc + microlib 下会牵进一批用不到的格式化支持。
 *  2) 不要用 <assert.h>：FreeModbus 源码里散落着 assert(...)，而 microlib 的
 *     assert 会去调 __aeabi_assert，链接时 L6218E 找不到符号。
 *     本文件自己提供 assert 宏（发布配置直接编译掉，不留符号）。
 *
 *  ==========================================================================
 *  ★★ FOC 工程的特殊约束：ISR 里不许有任何阻塞/长等待 ★★
 *  ==========================================================================
 *  FOC 的控制环是 1kHz 主循环 + 16kHz PWM，任何"在中断里等一会儿"的写法
 *  都会把控制节拍打乱。所以本移植层有两条硬规矩：
 *
 *    a) 串口 ISR 只做"取一个字节 / 塞一个字节"，其它什么都不做。
 *    b) RS485 的 DE 收尾【不在 ISR 里等 TC】，而是把 TC 中断打开，
 *       由 TC 中断（事件驱动，不是空转）去拉低 DE。见 portserial.c。
 *
 *  这也正是本工程与从机工程 vMBPortSerialEnable() 的实质区别：从机那边
 *  在 ISR 里 busy-wait 等 TC（它只有 Modbus 一个任务，等 87us 无所谓），
 *  在本工程里那 87us 会让 1kHz 采样抖动一个节拍，所以改成 TC 中断驱动。
 *  ★ 两条路径的【功能等价性】已在 portserial.c 顶部逐条说明。
 * ========================================================================== */

#include <stdint.h>

#define INLINE                      __inline
#define PR_BEGIN_EXTERN_C           extern "C" {
#define PR_END_EXTERN_C             }

/*
 * assert：本工程按"发布配置"编，断言全部编掉。
 * 要开调试断言就把 MB_USE_ASSERT 改成 1，并在 port_critical.c 里实现
 * mb_assert_failed()。
 */
#ifndef MB_USE_ASSERT
#define MB_USE_ASSERT               0
#endif

#if MB_USE_ASSERT
void mb_assert_failed(const char *file, int line);
#define assert(x)   do { if (!(x)) mb_assert_failed(__FILE__, __LINE__); } while (0)
#else
#define assert(x)   ((void)0)
#endif

/*
 * 临界区：FreeModbus 只在操作事件队列/帧缓冲时用，区间极短（几个赋值），
 * 直接关中断最省事也最安全。返回进入前的 PRIMASK，嵌套安全。
 */
extern uint32_t mb_enter_critical(void);
extern void     mb_exit_critical(uint32_t primask);

#define ENTER_CRITICAL_SECTION( )   uint32_t __primask = mb_enter_critical()
#define EXIT_CRITICAL_SECTION( )    mb_exit_critical( __primask )

typedef uint8_t  BOOL;

typedef unsigned char UCHAR;
typedef char          CHAR;

typedef uint16_t USHORT;
typedef int16_t  SHORT;

typedef uint32_t ULONG;
typedef int32_t  LONG;

#ifndef TRUE
#define TRUE            1
#endif

#ifndef FALSE
#define FALSE           0
#endif

/* ==========================================================================
 *  本工程的硬件资源分配
 *
 *  和从机工程【完全一致】—— 同一块 KF56-10 冠军板，同一颗 SP3485：
 *      USART2  PA2(TX) / PA3(RX)   -> SP3485 DI/RO
 *      PG8                         -> SP3485 DE/RE   (1=发送 0=接收)
 *      TIM7                        -> 50us 时基 / 3.5 字符超时
 *
 *  ★ 为什么可以照抄 PG8（这里曾经差点误判，记下来）：
 *    从机工程注释里说"PG8 与 NRF24L01 的 NRF_IRQ 共用"，
 *    而 FOC 工程里 PD14 = FSMC_D0 需要把 SRAM 片选拉高避免顶牛 ——
 *    但那些片选是 **PG10(NE3) / PG12(NE4)**（见 SYSTEM/hw_pwm.c 的说明），
 *    PG8 在 FOC 全工程【没有任何引用】，也不参与 SRAM 的异步时序。
 *    所以 PG8 拿来做 485 DE 是安全的，不需要飞线。
 *
 *  引脚占用核对（FOC 工程内，已逐个 grep 确认）：
 *    PA2/PA3  USART2         —— 无引用（PA0 是 KEY_UP，不冲突）      OK
 *    PG8      RS485 DE/RE    —— 无引用（hw_pwm.c 只动 PG10/PG12）     OK
 *    TIM7     Modbus 时基     —— 无引用                              OK
 *    TIM2     FOC 时基        —— foc_time.c 占用，互不相干              OK
 *    PB2      —— 空闲备用（若将来 PG8 被别的功能抢走，改这里即可）      spare
 *    USART1   FOC 命令口      —— 115200，与 485 完全无关               OK
 * ========================================================================== */

/* ---- Modbus 串口：USART2，PA2(TX)/PA3(RX) ---- */
#define MB_USART                USART2
#define MB_USART_IRQn           USART2_IRQn
#define MB_USART_IRQHandler     USART2_IRQHandler
#define MB_USART_CLK            RCC_APB1Periph_USART2

#define MB_GPIO_PORT            GPIOA
#define MB_GPIO_CLK             RCC_AHB1Periph_GPIOA
#define MB_TX_PIN               GPIO_Pin_2
#define MB_RX_PIN               GPIO_Pin_3
#define MB_TX_PIN_SOURCE        GPIO_PinSource2
#define MB_RX_PIN_SOURCE        GPIO_PinSource3
#define MB_GPIO_AF              GPIO_AF_USART2

/* ---- RS485 方向控制：PG8（与从机工程同一根线） ---- */
#define MB_DE_PORT              GPIOG
#define MB_DE_CLK               RCC_AHB1Periph_GPIOG
#define MB_DE_PIN               GPIO_Pin_8

#define MB_DE_TX()              GPIO_SetBits(MB_DE_PORT, MB_DE_PIN)
#define MB_DE_RX()              GPIO_ResetBits(MB_DE_PORT, MB_DE_PIN)

/* ---- 定时器：TIM7 做 50us 基准（F407 上 TIM7 只挂 APB1，本工程未占用） ---- */
#define MB_TIM                  TIM7
#define MB_TIM_IRQn             TIM7_IRQn
#define MB_TIM_IRQHandler       TIM7_IRQHandler
#define MB_TIM_CLK              RCC_APB1Periph_TIM7
#define MB_TIM_RCC_ENABLE()     RCC_APB1PeriphClockCmd(MB_TIM_CLK, ENABLE)

/* ---- 中断优先级 ----
 * ★ 都必须低于 FOC 的实时性要求。本工程的 1kHz 节拍靠【主循环轮询】，
 *   不靠中断，所以 Modbus 用优先级 2 是安全的；反而是 Modbus 自己
 *   更需要"及时"，因为它有 3.5 字符（0.3ms @115200）的帧尾判定。
 *
 * ★ TIM7 与 USART2 用【相同的抢占优先级】：两者不会互相打断，
 *   但都能打断主循环。这样 3.5 字符超时不会被串口 ISR 拖后
 *   —— 拖后的后果是两帧被粘成一帧，从站永远 CRC 错。
 *
 * ★ 同级抢占意味着 TIM7 ISR 里不能调用会触发 USART2 ISR 的操作，
 *   本实现里也确实没有（TIM7 只递减倒计时 + post 事件）。
 * ========================================================================== */
#define MB_USART_PREEMPT_PRIO   2
#define MB_USART_SUB_PRIO       1
#define MB_TIM_PREEMPT_PRIO     2
#define MB_TIM_SUB_PRIO         1

#endif /* _PORT_H */
