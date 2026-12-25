#ifndef BANDS_H
#define BANDS_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BAND_MODE_AM = 0,
    BAND_MODE_LSB,
    BAND_MODE_USB,
    BAND_MODE_FM,
    BAND_MODE_AIR,
    BAND_MODE_NFM
} BandMode;

typedef struct {
    const char *name;
    uint32_t start_khz;
    uint32_t end_khz;   /* inclusive */
    uint32_t step_khz;
    uint8_t mode;
} Band;

#define BANDS_MAX 32

uint8_t bands_count(void);
const Band *band_at(uint8_t index);
const char *band_mode_name(uint8_t mode);
uint32_t band_default_freq(uint8_t index);
uint8_t bands_default_index(void);

#endif
