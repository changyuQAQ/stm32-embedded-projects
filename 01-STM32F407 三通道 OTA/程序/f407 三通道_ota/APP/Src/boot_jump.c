/**
 ******************************************************************************
 * @file    boot_jump.c
 * @brief   BootLoader 底层跳转、外设清理与软复位实现
 ******************************************************************************
 */

#include "boot_jump.h"
#include "ota_layout.h"
#include "bsp_clock.h"
#include "bsp_iwdg.h"
#include "bsp_at24c02.h"
#include "wifi_ota.h"
#include <stdio.h>

/**
 * @brief  切换 MSP、重开中断并跳转至 A 区 Reset_Handler (AC5 嵌入式汇编, 不返回)
 */
static __asm void Jump_To_App(uint32_t stack_ptr, uint32_t reset_handler)
{
    MSR     MSP, r0
    CPSIE   i
    BX      r1
}

void BootLoader_Clear_Register(void)
{
    __disable_irq();

    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL  = 0u;
    SCB->ICSR     = SCB_ICSR_PENDSTCLR_Msk;

    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);
    USART_DeInit(USART1);
    if ((RCC->APB1ENR & RCC_APB1Periph_USART3) != 0u) {
        USART_ITConfig(USART3, USART_IT_RXNE, DISABLE);
    }
    USART_DeInit(USART3);
    I2C_DeInit(EEPROM_I2C);
    SPI_I2S_DeInit(SPI1);

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_SPI1, DISABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1 | RCC_APB1Periph_USART3, DISABLE);

    CAN_DeInit(CAN1);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, DISABLE);

    /* STM32F407 共 82 个外部中断, 必须覆盖 ICER/ICPR[0..2] */
    NVIC->ICER[0] = 0xFFFFFFFFu;
    NVIC->ICER[1] = 0xFFFFFFFFu;
    NVIC->ICER[2] = 0xFFFFFFFFu;
    NVIC->ICPR[0] = 0xFFFFFFFFu;
    NVIC->ICPR[1] = 0xFFFFFFFFu;
    NVIC->ICPR[2] = 0xFFFFFFFFu;

    SCB->VTOR = APP_START;
    __DSB();
    __ISB();
}

uint8_t Boot_JumpToApp(uint32_t app_addr)
{
    uint32_t stack_ptr     = *(uint32_t *)app_addr;
    uint32_t reset_handler = *(uint32_t *)(app_addr + 4u);

    if (!Ota_IsValidAppVector(stack_ptr, reset_handler)) {
        printf("Failed to jump to Area A, no valid firmware (sp=0x%08lX pc=0x%08lX)\r\n",
               (unsigned long)stack_ptr, (unsigned long)reset_handler);
        return 0u;
    }

    /* 跳转前喂一次狗, 给新 APP 留出完整窗口; 中断在切完 MSP 后由 Jump_To_App 重开 */
    Bsp_Iwdg_Feed();
    BootLoader_Clear_Register();
    Jump_To_App(stack_ptr, reset_handler);

    return 1u;
}

void Boot_ResetNow(uint32_t delay_ms)
{
    Wifi_Console_Flush();
    if (delay_ms > 0u) {
        Delay_ms(delay_ms);
    }
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {
    }
    NVIC_SystemReset();
}
