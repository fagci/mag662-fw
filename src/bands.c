#include "bands.h"

static const Band BANDS[] = {
    /* LW / MW broadcast */
    { "LW",   153U,   279U,    9U,   BAND_MODE_AM },
    { "MW",   520U,   1710U,   9U,   BAND_MODE_AM },
    /* SW broadcast bands */
    { "120M", 2300U,  2495U,   5U,   BAND_MODE_AM },
    { "90M",  3200U,  3400U,   5U,   BAND_MODE_AM },
    { "75M",  3900U,  4000U,   5U,   BAND_MODE_AM },
    { "60M",  4750U,  5060U,   5U,   BAND_MODE_AM },
    { "49M",  5900U,  6200U,   5U,   BAND_MODE_AM },
    { "41M",  7200U,  7450U,   5U,   BAND_MODE_AM },
    { "31M",  9400U,  9900U,   5U,   BAND_MODE_AM },
    { "25M",  11600U, 12100U,  5U,   BAND_MODE_AM },
    { "22M",  13570U, 13870U,  5U,   BAND_MODE_AM },
    { "19M",  15100U, 15800U,  5U,   BAND_MODE_AM },
    { "16M",  17480U, 17900U,  5U,   BAND_MODE_AM },
    { "15M",  18900U, 19020U,  5U,   BAND_MODE_AM },
    { "13M",  21450U, 21850U,  5U,   BAND_MODE_AM },
    { "11M",  25670U, 26100U,  5U,   BAND_MODE_AM },
    /* Amateur HF SSB bands */
    { "160m", 1800U,  2000U,   1U,   BAND_MODE_LSB },
    { "80m",  3500U,  3800U,   1U,   BAND_MODE_LSB },
    { "60mH", 5300U,  5410U,   1U,   BAND_MODE_USB },
    { "40m",  7000U,  7200U,   1U,   BAND_MODE_LSB },
    { "30m",  10100U, 10150U,  1U,   BAND_MODE_USB },
    { "20m",  14000U, 14350U,  1U,   BAND_MODE_USB },
    { "17m",  18068U, 18168U,  1U,   BAND_MODE_USB },
    { "15m",  21000U, 21450U,  1U,   BAND_MODE_USB },
    { "12m",  24890U, 24990U,  1U,   BAND_MODE_USB },
    { "10m",  28000U, 29700U,  1U,   BAND_MODE_USB },
    /* FM broadcast */
    { "FM",   87500U, 108000U, 100U, BAND_MODE_FM },
    /* Air band (AM via VHF patch) */
    { "AIR",  118000U, 136000U, 25U, BAND_MODE_AIR },
    /* Narrow FM VHF service bands */
    { "2m",   144000U, 146000U, 25U, BAND_MODE_NFM },
    { "MAR",  156000U, 163000U, 25U, BAND_MODE_NFM },
};
#define BAND_COUNT ((uint8_t)(sizeof(BANDS) / sizeof(BANDS[0])))

uint8_t bands_count(void) { return BAND_COUNT; }

const Band *band_at(uint8_t index)
{
    if (index >= BAND_COUNT) return &BANDS[BAND_COUNT - 1U];
    return &BANDS[index];
}

const char *band_mode_name(uint8_t mode)
{
    switch (mode) {
    case BAND_MODE_AM:  return "AM";
    case BAND_MODE_LSB: return "LSB";
    case BAND_MODE_USB: return "USB";
    case BAND_MODE_FM:  return "FM";
    case BAND_MODE_AIR: return "AIR";
    case BAND_MODE_NFM: return "NFM";
    default:            return "?";
    }
}

uint32_t band_default_freq(uint8_t index)
{
    if (index >= BAND_COUNT) return BANDS[BAND_COUNT - 1U].start_khz;
    if (BANDS[index].mode == BAND_MODE_FM) return 10480000U;
    if (BANDS[index].mode == BAND_MODE_AIR) return 12150000U;
    if (BANDS[index].mode == BAND_MODE_NFM) {
        if (BANDS[index].start_khz == 144000U) return 14550000U;
        return 15680000U;
    }
    return BANDS[index].start_khz * 100U;
}

uint8_t bands_default_index(void)
{
    for (uint8_t i = 0U; i < BAND_COUNT; i++) {
        if (BANDS[i].mode == BAND_MODE_FM) return i;
    }
    return 0U;
}
