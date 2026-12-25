#include "store.h"
#include "driver/eeprom.h"

#define STORE_MAGIC      0x4D473632UL /* "MG62" */
#define STORE_OFF_MAGIC  0U
#define STORE_OFF_GLOBAL 4U
#define STORE_OFF_BANDS  0x20U
#define STORE_SAVE_MS    500U

RadioState g_radio;

static bool dirty_magic;
static bool dirty_global;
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

void state_init(void)
{
    uint8_t count = bands_count();
    bool valid = (eeprom_read32(STORE_OFF_MAGIC) == STORE_MAGIC);
    g_radio.band = bands_default_index(); /* FM by default */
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
    if (valid) {
        unpack_global(eeprom_read32(STORE_OFF_GLOBAL));
        if (g_radio.band >= count) g_radio.band = bands_default_index();
        if (g_radio.volume > 100U) g_radio.volume = 65U;
    }
    for (uint8_t i = 0U; i < count; i++) {
        const Band *b = band_at(i);
        uint32_t f = valid ? eeprom_read32(STORE_OFF_BANDS + (uint32_t)i * 4U) : 0U;
        if (f < b->start_khz || f > b->end_khz) f = band_default_freq(i);
        g_radio.band_freq[i] = f;
    }
    g_radio.freq = g_radio.band_freq[g_radio.band];
    dirty_magic = !valid;
    dirty_global = !valid;
    dirty_band_mask = 0U;
    dirty_since = 0U;
}

void state_mark_global(uint32_t now_ms)
{
    dirty_global = true;
    dirty_since = now_ms;
}

void state_mark_band(uint8_t band, uint32_t now_ms)
{
    if (band < BANDS_MAX) dirty_band_mask |= (1UL << band);
    dirty_since = now_ms;
}

void state_poll(uint32_t now_ms)
{
    if (!dirty_magic && !dirty_global && dirty_band_mask == 0U) return;
    if ((now_ms - dirty_since) < STORE_SAVE_MS) return;
    if (dirty_magic) {
        eeprom_write32(STORE_OFF_MAGIC, STORE_MAGIC);
        dirty_magic = false;
    }
    if (dirty_global) {
        eeprom_write32(STORE_OFF_GLOBAL, pack_global());
        dirty_global = false;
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

#define STORE_OFF_PRESETS 0x100U

bool store_preset_get(uint8_t slot, uint32_t *freq, uint8_t *band, uint8_t *bw, bool *sam, uint8_t *alt)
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
    return true;
}

void store_preset_set(uint8_t slot, uint32_t freq, uint8_t band, uint8_t bw, bool sam, uint8_t alt)
{
    if (slot >= PRESET_SLOTS) return;
    uint32_t off = STORE_OFF_PRESETS + (uint32_t)slot * 8U;
    uint32_t w1 = (uint32_t)(band & 0x1FU);
    w1 |= ((uint32_t)(bw & 0x0FU)) << 5;
    if (sam) w1 |= (1UL << 9);
    w1 |= ((uint32_t)(alt & 3U)) << 10;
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
