#include "driver/eeprom.h"
#include "stm32l0xx.h"

#define EEPROM_BASE_ADDR DATA_EEPROM_BASE

static void eeprom_unlock(void)
{
    if ((FLASH->PECR & FLASH_PECR_PELOCK) != 0U) {
        FLASH->PEKEYR = 0x89ABCDEFUL;
        FLASH->PEKEYR = 0x02030405UL;
    }
}
static void eeprom_wait(void)
{
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {}
}
static void eeprom_lock(void)
{
    FLASH->PECR |= FLASH_PECR_PELOCK;
}

uint32_t eeprom_read32(uint32_t offset)
{
    return *(volatile uint32_t *)(EEPROM_BASE_ADDR + offset);
}

void eeprom_write32(uint32_t offset, uint32_t value)
{
    volatile uint32_t *p = (volatile uint32_t *)(EEPROM_BASE_ADDR + offset);
    eeprom_unlock();
    eeprom_wait();
    *p = 0U;          /* erase word */
    eeprom_wait();
    *p = value;       /* program word */
    eeprom_wait();
    eeprom_lock();
}
