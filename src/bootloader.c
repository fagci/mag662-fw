#include "bootloader.h"
#include "stm32l0xx.h"

void bootloader_jump(void)
{
    /* Stop everything that could fire an exception or interrupt. */
    __disable_irq();

    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL  = 0U;

    NVIC->ICER[0] = 0xFFFFFFFFU;
    NVIC->ICPR[0] = 0xFFFFFFFFU;

    /*
     * Put all peripherals (GPIO, USART, SPI, I2C, SYSCFG...) back into their
     * reset state. This matters when we arrive here via the bootloader's GO
     * command: the ROM bootloader leaves USART1/GPIO configured, and the ROM
     * bootloader entry code expects a clean peripheral state.
     */
    RCC->IOPRSTR  = 0xFFFFFFFFU;
    RCC->AHBRSTR  = 0xFFFFFFFFU;
    RCC->APB2RSTR = 0xFFFFFFFFU;
    RCC->APB1RSTR = 0xFFFFFFFFU;
    RCC->IOPRSTR  = 0U;
    RCC->AHBRSTR  = 0U;
    RCC->APB2RSTR = 0U;
    RCC->APB1RSTR = 0U;

    /*
     * Remap system memory at 0x00000000 exactly like a hardware boot from
     * system memory (BOOT0 = 1). The ROM bootloader expects this mapping.
     */
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    __DSB();
    SYSCFG->CFGR1 = (SYSCFG->CFGR1 & ~SYSCFG_CFGR1_MEM_MODE) |
                    SYSCFG_CFGR1_MEM_MODE_0;
    __DSB();

    /*
     * Point VTOR directly at system memory as well, so the ROM bootloader
     * vectors work even if MEM_MODE remapping is not honoured.
     */
    SCB->VTOR = STM32_SYSTEM_MEMORY_BASE;
    __DSB();
    __ISB();

    uint32_t initial_sp = *(volatile uint32_t *)(STM32_SYSTEM_MEMORY_BASE + 0U);
    uint32_t reset_pc   = *(volatile uint32_t *)(STM32_SYSTEM_MEMORY_BASE + 4U);

    __set_MSP(initial_sp);
    __DSB();
    __ISB();

    void (*bootloader_entry)(void) = (void (*)(void))reset_pc;
    bootloader_entry();

    for (;;) {
        /* Unreachable */
    }
}
