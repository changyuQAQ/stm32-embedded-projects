/**
  ******************************************************************************
  * @file    stm32f10x_it.c
  * @brief   异常处理（中断服务函数都在各外设驱动文件里）
  *
  * 说明：本工程把外设 ISR 放在各自的驱动 .c 中，便于就近维护：
  *   SysTick_Handler            -> User/sys/sys.c
  *   USART1_IRQHandler          -> User/usart/usart.c
  *   USART2_IRQHandler          -> User/rs485/rs485.c
  *   USB_LP_CAN1_RX0_IRQHandler -> User/can/can.c
  * 这里只放 Cortex-M3 内核异常，绝不能重复定义上面几个。
  ******************************************************************************
  */

#include "stm32f10x_it.h"

void NMI_Handler(void)
{
}

/*
 * HardFault：先把出错时的 PC / LR 存到全局变量，再挂住。
 * 用 pyocd 连上读 g_hf_pc / g_hf_lr 就知道是从哪跑飞的：
 *   pyocd 里 read32(0x2000_xxxx) 或者直接看 map 文件里的符号地址。
 *
 * ★ 必须用 Keil 的"嵌入汇编函数"形式（__asm void xxx(void)），
 *   不能用 C 函数里塞 __asm{...}：后者不支持 LDR Rn, =symbol，
 *   会报 Error #29 expected an expression。
 */
volatile u32 g_hf_pc = 0;
volatile u32 g_hf_lr = 0;

__asm void HardFault_Handler(void)
{
    IMPORT g_hf_pc
    IMPORT g_hf_lr

    TST     LR, #4                  ; bit2=1 -> exception frame is on PSP
    ITE     EQ
    MRSEQ   R0, MSP
    MRSNE   R0, PSP
    LDR     R1, [R0, #24]           ; stacked PC
    LDR     R2, =g_hf_pc
    STR     R1, [R2]
    MOV     R1, LR
    LDR     R2, =g_hf_lr
    STR     R1, [R2]

    B       .                       ; park here for the debugger
}

void MemManage_Handler(void)
{
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    while (1)
    {
    }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}
