#ifndef TEF6686_H
#define TEF6686_H

#include <stdint.h>
#include <stdbool.h>

#ifndef ENABLE_MPX_SPECTRUM
#define ENABLE_MPX_SPECTRUM 1
#endif

/* TEF6686 7-bit I2C address */
#define TEF6686_I2C_ADDR 0x64U

/* Modules */
#define TEF_MOD_FM      0x20U
#define TEF_MOD_AM      0x21U
#define TEF_MOD_AUDIO   0x30U
#define TEF_MOD_SYSTEM  0x40U

void tef6686_bus_init(void);
bool tef6686_write_raw(const uint8_t *buf, uint8_t len);

bool tef6686_set_cmd(uint8_t module, uint8_t cmd, const uint16_t *params, uint8_t nparams);
bool tef6686_get_cmd(uint8_t module, uint8_t cmd, uint16_t *out, uint8_t nparams);

int16_t tef6686_get_state(void);
bool tef6686_load_dsp_init(void);
bool tef6686_full_init(void);

bool tef6686_set_ref_clock(uint32_t hz);
bool tef6686_write_memory(uint16_t addr, uint16_t val);
bool tef6686_patch_mode(bool ssb);
bool tef6686_set_frequency_khz(uint32_t khz);
bool tef6686_tune_fm(uint32_t khz);
bool tef6686_tune_am(uint32_t khz);
bool tef6686_tune_am_sam(uint32_t khz);
bool tef6686_tune_ssb(uint32_t khz, bool usb);
bool tef6686_tune_ssb_mode(uint32_t khz, uint8_t mode);
bool tef6686_tune_air(uint32_t khz);
bool tef6686_tune_nfm(uint32_t khz);
bool tef6686_set_bandwidth_fm(uint8_t mode, uint16_t bw);
bool tef6686_set_bandwidth_am(uint8_t mode, uint16_t bw);
bool tef6686_set_fm_own_filter(uint16_t width_khz);
bool tef6686_set_am_filter(uint16_t width_01khz);
bool tef6686_get_quality(uint16_t q[7]);
bool tef6686_get_quality_am(uint16_t q[7]);
bool tef6686_get_rds(uint16_t r[6]);
bool tef6686_set_tone_step(uint16_t hz, bool narrow);
void tef6686_set_cw_pitch(uint16_t hz);
void tef6686_set_rtty_shift(uint16_t shift);
void tef6686_set_sam_side(uint8_t side);
bool tef6686_read_tone(int16_t *re, int16_t *im);
bool tef6686_sam_follow(void);
#if ENABLE_MPX_SPECTRUM
bool tef6686_read_memory(uint16_t addr, uint16_t *val);
bool tef6686_mpx_start(void);
bool tef6686_mpx_read(int8_t *samples);
bool tef6686_mpx_stop(void);
#endif
bool tef6686_get_status(uint16_t *status);
bool tef6686_set_volume(int16_t volume);
bool tef6686_set_mute(bool mute);
bool tef6686_set_deemphasis(uint16_t us);
bool tef6686_set_softmute(bool on);
bool tef6686_set_noise_blanker(uint8_t level);
bool tef6686_set_softmute_am(bool on);
bool tef6686_set_noise_blanker_am(uint8_t level);
bool tef6686_set_highcut_am(bool on, uint16_t hz);
bool tef6686_set_highcut_min_am(bool on, uint16_t hz);
bool tef6686_set_am_cochannel(uint8_t idx);
bool tef6686_set_stereo_thr(uint8_t idx);
bool tef6686_set_fmsi(bool on);
bool tef6686_set_fm_agc(uint16_t agc);
bool tef6686_set_am_agc(uint16_t agc);
bool tef6686_set_highcut(bool on, uint16_t hz);
bool tef6686_set_mono(bool mono);

#endif
