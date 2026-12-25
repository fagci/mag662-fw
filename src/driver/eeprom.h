#ifndef EEPROM_H
#define EEPROM_H

#include <stdint.h>

uint32_t eeprom_read32(uint32_t offset);
void eeprom_write32(uint32_t offset, uint32_t value);

#endif
