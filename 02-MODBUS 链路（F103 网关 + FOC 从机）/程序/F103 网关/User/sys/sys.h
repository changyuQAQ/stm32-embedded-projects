#ifndef __SYS_H
#define __SYS_H

#include "stm32f10x.h"

/* 兼容 F407 移植代码的类型别名 */
typedef uint8_t   u8;
typedef uint16_t  u16;
typedef uint32_t  u32;

/* 系统毫秒计数器（SysTick 1ms 中断递增，32 位，49.7 天回绕） */
extern volatile u32 sys_tick_ms;

void delay_init(void);
void delay_ms(u16 nms);
void delay_us(u32 nus);

/* 已过 <ms> 毫秒：处理回绕的安全比较 */
#define SYS_TIME_PASSED(start)   ((u32)(sys_tick_ms - (start)))

#endif /* __SYS_H */
