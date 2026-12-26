#ifndef STORE_H
#define STORE_H

#include <stdbool.h>
#include <stdint.h>
#include "bands.h"

typedef struct {
    uint8_t band;
    uint8_t volume;
    bool step_fine;
    bool muted;
    bool sam;
    uint8_t ssb_alt;
    uint8_t deemp_idx;
    bool softmute_on;
    bool nb_on;
    uint8_t contrast;
    uint8_t bw_idx;
    uint8_t squelch;
    uint8_t fm_agc_idx;
    uint8_t am_agc_idx;
    uint8_t highcut_idx;
    bool mono;
    uint8_t bl_timeout_idx;
    uint8_t brightness;
    uint8_t cw_pitch_idx;
    uint8_t rtty_mode;
    bool cw_narrow;
    uint8_t ssb_bw_idx;
    uint8_t sam_side;
    bool air833;
    uint8_t digit_idx;
    uint8_t scan_thr;
    uint8_t nb_am;
    uint8_t am_coch;
    uint8_t nb_fm;
    uint8_t stereo_idx;
    bool fmsi;
    bool free_mode;
    bool free_input;
    uint8_t free_mod;
    uint8_t free_step;
    uint32_t freq;      /* 10 Hz units */
    uint32_t free_freq; /* 10 Hz units */
    uint32_t band_freq[BANDS_MAX]; /* 10 Hz units */
} RadioState;

extern RadioState g_radio;

void state_init(void);
void state_mark_global(uint32_t now_ms);
void state_mark_band(uint8_t band, uint32_t now_ms);
void state_poll(uint32_t now_ms);

#define PRESET_SLOTS 8
bool store_preset_get(uint8_t slot, uint32_t *freq, uint8_t *band, uint8_t *bw, bool *sam, uint8_t *alt,
                      bool *free_mode, bool *free_input, uint8_t *free_mod, uint8_t *free_step);
void store_preset_set(uint8_t slot, uint32_t freq, uint8_t band, uint8_t bw, bool sam, uint8_t alt,
                      bool free_mode, bool free_input, uint8_t free_mod, uint8_t free_step);
void store_preset_clear(uint8_t slot);

#endif
