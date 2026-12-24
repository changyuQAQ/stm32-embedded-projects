#ifndef __DELAY_H
#define __DELAY_H

#include "sys.h"

/* 全局 1ms 计数器，中断中自增，主循环读取 */
extern volatile u32 sys_tick_ms;

void delay_init(u8 SYSCLK);
void delay_us(u32 nus);
void delay_ms(u16 nms);

#endif
