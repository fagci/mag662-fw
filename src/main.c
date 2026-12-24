#include "bootloader.h"

/*
 * crti.o is not linked because of -nostartfiles, but newlib's
 * __libc_init_array() (called from the CMSIS startup) still references _init.
 */
void _init(void) {}
void _fini(void) {}

int main(void)
{
    /*
     * Minimal "jumper" firmware: on every reset immediately enter the STM32
     * ROM UART bootloader. Once this is flashed (the first time still needs
     * BOOT0), the board can be reflashed over TTL1/USART1 without touching
     * BOOT0 again.
     */
    bootloader_jump();
    return 0;
}
