#include "store.h"
#include "driver/eeprom.h"

#define STORE_MAGIC      0x4D473633UL /* "MG63" */
#define STORE_MAGIC_OLD  0x4D473632UL /* "MG62" */
#define STORE_OFF_MAGIC      0U
#define STORE_OFF_GLOBAL     4U
#define STORE_OFF_FREE       8U
#define STORE_OFF_FREE_FREQ  12U
#define STORE_OFF_EXTRA      16U
#define STORE_OFF_BANDS      0x20U
#define STORE_OFF_PRESETS    0x100U
#define STORE_SAVE_MS        500U

RadioState g_radio;

static bool dirty_magic;
static bool dirty_global;
static bool dirty_free;
static uint32_t dirty_band_mask;
static uint32_t dirty_since;

static uint32_t pack_global(void)
{
    uint32_t v = (uint32_t)(g_radio.band & 0x1FU);
    v |= ((uint32_t)(g_radio.volume & 0x7FU)) << 5;
    if (g_radio.step_fine) v |= (1UL << 12);
    if (g_radio.muted) v |= (1UL << 13);
    v |= ((uint32_t)(g_radio.bw_idx & 0x0FU)) << 14;
    if (g_radio.sam) v |= (1UL << 18);
    v |= ((uint32_t)(g_radio.ssb_alt & 3U)) << 19;
    v |= ((uint32_t)(g_radio.deemp_idx & 3U)) << 21;
    if (g_radio.softmute_on) v |= (1UL << 23);
    if (g_radio.nb_on) v |= (1UL << 24);
    v |= ((uint32_t)(g_radio.contrast & 0x0FU)) << 25;
    return v;
}

static void unpack_global(uint32_t v)
{
    g_radio.band = (uint8_t)(v & 0x1FU);
    g_radio.volume = (uint8_t)((v >> 5) & 0x7FU);
    g_radio.step_fine = ((v >> 12) & 1U) != 0U;
    g_radio.muted = ((v >> 13) & 1U) != 0U;
    g_radio.bw_idx = (uint8_t)((v >> 14) & 0x0FU);
    g_radio.sam = ((v >> 18) & 1U) != 0U;
    g_radio.ssb_alt = (uint8_t)((v >> 19) & 3U);
    g_radio.deemp_idx = (uint8_t)((v >> 21) & 3U);
    if (g_radio.deemp_idx > 2U) g_radio.deemp_idx = 0U;
    g_radio.softmute_on = ((v >> 23) & 1U) != 0U;
    g_radio.nb_on = ((v >> 24) & 1U) != 0U;
    g_radio.contrast = (uint8_t)((v >> 25) & 0x0FU);
}

static uint32_t pack_free(void)
{
    uint32_t v = g_radio.free_mode ? 1UL : 0UL;
    v |= ((uint32_t)(g_radio.free_mod & 0x0FU)) << 1;
    v |= ((uint32_t)(g_radio.free_step & 0x0FU)) << 5;
    if (g_radio.free_input) v |= (1UL << 9);
    v |= ((uint32_t)(g_radio.squelch & 7U)) << 10;
    v |= ((uint32_t)(g_radio.fm_agc_idx & 3U)) << 13;
    v |= ((uint32_t)(g_radio.am_agc_idx & 3U)) << 15;
    v |= ((uint32_t)(g_radio.highcut_idx & 7U)) << 17;
    if (g_radio.mono) v |= (1UL << 20);
    v |= ((uint32_t)(g_radio.bl_timeout_idx & 3U)) << 21;
    v |= ((uint32_t)(g_radio.digit_idx & 7U)) << 23;
    v |= ((uint32_t)(g_radio.scan_thr & 0x0FU)) << 26;
    return v;
}

static uint32_t pack_extra(void)
{
    uint32_t v = (uint32_t)(g_radio.nb_am & 7U);
    v |= ((uint32_t)(g_radio.am_coch & 3U)) << 3;
    v |= ((uint32_t)(g_radio.nb_fm & 7U)) << 5;
    v |= ((uint32_t)(g_radio.stereo_idx & 3U)) << 8;
    if (g_radio.fmsi) v |= (1UL << 10);
    v |= ((uint32_t)(g_radio.brightness & 0x0FU)) << 11;
    v |= ((uint32_t)(g_radio.cw_pitch_idx & 7U)) << 15;
    v |= ((uint32_t)(g_radio.rtty_mode & 3U)) << 18;
    if (g_radio.cw_narrow) v |= (1UL << 20);
    v |= ((uint32_t)(g_radio.ssb_bw_idx & 3U)) << 21;
    v |= ((uint32_t)(g_radio.sam_side & 3U)) << 23;
    if (g_radio.air833) v |= (1UL << 25);
    return v;
}

void state_init(void)
{
    uint8_t count = bands_count();
    uint32_t magic = eeprom_read32(STORE_OFF_MAGIC);
    bool valid = (magic == STORE_MAGIC);
    bool old = (magic == STORE_MAGIC_OLD);
    g_radio.band = bands_default_index();
    g_radio.volume = 65U;
    g_radio.step_fine = false;
    g_radio.muted = false;
    g_radio.bw_idx = 0U;
    g_radio.sam = false;
    g_radio.ssb_alt = 0U;
    g_radio.deemp_idx = 0U;
    g_radio.softmute_on = false;
    g_radio.nb_on = false;
    g_radio.contrast = 0U;
    g_radio.free_mode = false;
    g_radio.free_input = false;
    g_radio.free_mod = 0U;
    g_radio.free_step = 3U;
    g_radio.free_freq = 10480000U;
    g_radio.squelch = 0U;
    g_radio.fm_agc_idx = 2U;
    g_radio.am_agc_idx = 2U;
    g_radio.highcut_idx = 0U;
    g_radio.mono = false;
    g_radio.bl_timeout_idx = 0U;
    g_radio.brightness = 5U;
    g_radio.cw_pitch_idx = 3U;
    g_radio.rtty_mode = 0U;
    g_radio.cw_narrow = false;
    g_radio.ssb_bw_idx = 0U;
    g_radio.sam_side = 0U;
    g_radio.air833 = false;
    g_radio.digit_idx = 2U;
    g_radio.scan_thr = 3U;
    g_radio.nb_am = 0U;
    g_radio.am_coch = 0U;
    g_radio.nb_fm = 0U;
    g_radio.stereo_idx = 0U;
    g_radio.fmsi = false;
    if (valid || old) {
        unpack_global(eeprom_read32(STORE_OFF_GLOBAL));
        if (g_radio.band >= count) g_radio.band = bands_default_index();
        if (g_radio.volume > 100U) g_radio.volume = 65U;
    }
    for (uint8_t i = 0U; i < count; i++) {
        const Band *b = band_at(i);
        uint32_t f = (valid || old) ? eeprom_read32(STORE_OFF_BANDS + (uint32_t)i * 4U) : 0U;
        if (old && f != 0U) f *= 100U;
        if (f < b->start_khz * 100U || f > b->end_khz * 100U) f = band_default_freq(i);
        g_radio.band_freq[i] = f;
    }
    if (valid) {
        uint32_t fw = eeprom_read32(STORE_OFF_FREE);
        g_radio.free_mode = (fw & 1U) != 0U;
        g_radio.free_mod = (uint8_t)((fw >> 1) & 0x0FU);
        g_radio.free_step = (uint8_t)((fw >> 5) & 0x0FU);
        g_radio.free_input = ((fw >> 9) & 1U) != 0U;
        g_radio.squelch = (uint8_t)((fw >> 10) & 7U);
        if (g_radio.squelch > 5U) g_radio.squelch = 0U;
        g_radio.fm_agc_idx = (uint8_t)((fw >> 13) & 3U);
        g_radio.am_agc_idx = (uint8_t)((fw >> 15) & 3U);
        g_radio.highcut_idx = (uint8_t)((fw >> 17) & 7U);
        if (g_radio.highcut_idx > 5U) g_radio.highcut_idx = 0U;
        g_radio.mono = ((fw >> 20) & 1U) != 0U;
        g_radio.bl_timeout_idx = (uint8_t)((fw >> 21) & 3U);
        g_radio.digit_idx = (uint8_t)((fw >> 23) & 7U);
        g_radio.scan_thr = (uint8_t)((fw >> 26) & 0x0FU);
        if (g_radio.scan_thr < 1U || g_radio.scan_thr > 15U) g_radio.scan_thr = 3U;
        uint32_t ex = eeprom_read32(STORE_OFF_EXTRA);
        g_radio.nb_am = (uint8_t)(ex & 7U);
        if (g_radio.nb_am > 5U) g_radio.nb_am = 0U;
        g_radio.am_coch = (uint8_t)((ex >> 3) & 3U);
        if (g_radio.am_coch > 3U) g_radio.am_coch = 0U;
        g_radio.nb_fm = (uint8_t)((ex >> 5) & 7U);
        if (g_radio.nb_fm > 5U) g_radio.nb_fm = 0U;
        g_radio.stereo_idx = (uint8_t)((ex >> 8) & 3U);
        g_radio.fmsi = ((ex >> 10) & 1U) != 0U;
        g_radio.brightness = (uint8_t)((ex >> 11) & 0x0FU);
        if (g_radio.brightness < 1U || g_radio.brightness > 10U) g_radio.brightness = 5U;
        g_radio.cw_pitch_idx = (uint8_t)((ex >> 15) & 7U);
        if (g_radio.cw_pitch_idx > 6U) g_radio.cw_pitch_idx = 3U;
        g_radio.rtty_mode = (uint8_t)((ex >> 18) & 3U);
        if (g_radio.rtty_mode > 2U) g_radio.rtty_mode = 0U;
        g_radio.cw_narrow = ((ex >> 20) & 1U) != 0U;
        g_radio.ssb_bw_idx = (uint8_t)((ex >> 21) & 3U);
        g_radio.sam_side = (uint8_t)((ex >> 23) & 3U);
        if (g_radio.sam_side > 2U) g_radio.sam_side = 0U;
        g_radio.air833 = ((ex >> 25) & 1U) != 0U;
        if (g_radio.free_mod >= 10U) g_radio.free_mod = 0U;
        if (g_radio.free_step >= 12U) g_radio.free_step = 3U;
        uint32_t ff = eeprom_read32(STORE_OFF_FREE_FREQ);
        if (ff != 0U) g_radio.free_freq = ff;
    }
    if (old) {
        /* migrate kHz -> 10 Hz units */
        for (uint8_t i = 0U; i < count; i++)
            eeprom_write32(STORE_OFF_BANDS + (uint32_t)i * 4U, g_radio.band_freq[i]);
        for (uint8_t s = 0U; s < PRESET_SLOTS; s++) {
            uint32_t off = STORE_OFF_PRESETS + (uint32_t)s * 8U;
            uint32_t w0 = eeprom_read32(off);
            if (w0 != 0U) eeprom_write32(off, w0 * 100U);
        }
        eeprom_write32(STORE_OFF_GLOBAL, pack_global());
        eeprom_write32(STORE_OFF_FREE, pack_free());
        eeprom_write32(STORE_OFF_FREE_FREQ, g_radio.free_freq);
        eeprom_write32(STORE_OFF_EXTRA, pack_extra());
        eeprom_write32(STORE_OFF_MAGIC, STORE_MAGIC);
        valid = true;
    }
    g_radio.freq = g_radio.free_mode ? g_radio.free_freq : g_radio.band_freq[g_radio.band];
    dirty_magic = !valid;
    dirty_global = !valid;
    dirty_free = !valid;
    dirty_band_mask = 0U;
    dirty_since = 0U;
}

void state_mark_global(uint32_t now_ms)
{
    dirty_global = true;
    dirty_free = true;
    dirty_since = now_ms;
}

void state_mark_band(uint8_t band, uint32_t now_ms)
{
    if (band < BANDS_MAX) dirty_band_mask |= (1UL << band);
    dirty_since = now_ms;
}

void state_poll(uint32_t now_ms)
{
    if (!dirty_magic && !dirty_global && !dirty_free && dirty_band_mask == 0U) return;
    if ((now_ms - dirty_since) < STORE_SAVE_MS) return;
    if (dirty_magic) {
        eeprom_write32(STORE_OFF_MAGIC, STORE_MAGIC);
        dirty_magic = false;
    }
    if (dirty_global) {
        eeprom_write32(STORE_OFF_GLOBAL, pack_global());
        dirty_global = false;
    }
    if (dirty_free) {
        eeprom_write32(STORE_OFF_FREE, pack_free());
        eeprom_write32(STORE_OFF_FREE_FREQ, g_radio.free_freq);
        eeprom_write32(STORE_OFF_EXTRA, pack_extra());
        dirty_free = false;
    }
    uint32_t mask = dirty_band_mask;
    for (uint8_t i = 0U; i < BANDS_MAX; i++) {
        if (mask & (1UL << i)) {
            eeprom_write32(STORE_OFF_BANDS + (uint32_t)i * 4U, g_radio.band_freq[i]);
            dirty_band_mask &= ~(1UL << i);
        }
    }
    dirty_since = now_ms;
}

bool store_preset_get(uint8_t slot, uint32_t *freq, uint8_t *band, uint8_t *bw, bool *sam, uint8_t *alt,
                      bool *free_mode, bool *free_input, uint8_t *free_mod, uint8_t *free_step)
{
    if (slot >= PRESET_SLOTS) return false;
    uint32_t off = STORE_OFF_PRESETS + (uint32_t)slot * 8U;
    uint32_t w0 = eeprom_read32(off);
    if (w0 == 0U) return false;
    uint32_t w1 = eeprom_read32(off + 4U);
    if (freq) *freq = w0;
    if (band) *band = (uint8_t)(w1 & 0x1FU);
    if (bw) *bw = (uint8_t)((w1 >> 5) & 0x0FU);
    if (sam) *sam = ((w1 >> 9) & 1U) != 0U;
    if (alt) *alt = (uint8_t)((w1 >> 10) & 3U);
    if (free_mode) *free_mode = ((w1 >> 20) & 1U) != 0U;
    if (free_input) *free_input = ((w1 >> 21) & 1U) != 0U;
    if (free_mod) *free_mod = (uint8_t)((w1 >> 12) & 0x0FU);
    if (free_step) *free_step = (uint8_t)((w1 >> 16) & 0x0FU);
    return true;
}

void store_preset_set(uint8_t slot, uint32_t freq, uint8_t band, uint8_t bw, bool sam, uint8_t alt,
                      bool free_mode, bool free_input, uint8_t free_mod, uint8_t free_step)
{
    if (slot >= PRESET_SLOTS) return;
    uint32_t off = STORE_OFF_PRESETS + (uint32_t)slot * 8U;
    uint32_t w1 = (uint32_t)(band & 0x1FU);
    w1 |= ((uint32_t)(bw & 0x0FU)) << 5;
    if (sam) w1 |= (1UL << 9);
    w1 |= ((uint32_t)(alt & 3U)) << 10;
    w1 |= ((uint32_t)(free_mod & 0x0FU)) << 12;
    w1 |= ((uint32_t)(free_step & 0x0FU)) << 16;
    if (free_mode) w1 |= (1UL << 20);
    if (free_input) w1 |= (1UL << 21);
    eeprom_write32(off, freq);
    eeprom_write32(off + 4U, w1);
}

void store_preset_clear(uint8_t slot)
{
    if (slot >= PRESET_SLOTS) return;
    uint32_t off = STORE_OFF_PRESETS + (uint32_t)slot * 8U;
    eeprom_write32(off + 4U, 0U);
    eeprom_write32(off, 0U);
}
