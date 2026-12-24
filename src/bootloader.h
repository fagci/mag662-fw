#ifndef BOOTLOADER_H
#define BOOTLOADER_H

/* STM32L0 system memory (ROM bootloader) base address */
#define STM32_SYSTEM_MEMORY_BASE 0x1FF00000UL

/*
 * Jump to the STM32 system memory bootloader.
 *
 * The bootloader talks USART1 (PA9/PA10) or USART2 (PA2/PA3) at 8E1,
 * auto-baud, so no BOOT0 toggling is required after this firmware is installed.
 * This function does not return.
 */
void bootloader_jump(void);

#endif /* BOOTLOADER_H */
