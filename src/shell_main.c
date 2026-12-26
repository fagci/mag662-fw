#include "bootloader.h"
#include "stm32l0xx.h"
#include "driver/st7565.h"
#include "driver/tef6686.h"
#include "bands.h"
#include "store.h"
#include "driver/eeprom.h"
#include "ui/graphics.h"
#if ENABLE_MPX_SPECTRUM
#include "ui/fft_twiddle.h"
#endif

void _init(void) {}
void _fini(void) {}
void *_sbrk(int incr) { (void)incr; return (void *)-1; }

static void adc_pin_analog(GPIO_TypeDef *port, uint8_t pin);
static void adc_init_hw(void);
static uint16_t adc_read_ch(uint8_t ch);

static void delay_cycles(volatile uint32_t n) { while (n-- > 0U) {} }

static void systick_init_ms(void)
{
    SysTick->LOAD = 15999U;
    SysTick->VAL = 0U;
    SysTick->CTRL = 7U;
}
void SysTick_Handler(void) {}
static void wait_ms_1(void)
{
    while ((SysTick->CTRL & (1UL << 16)) == 0U) {
        __WFI();
    }
}

/* ---------------- UART1 PA9/PA10, 115200 8E1 ---------------- */
static void usart1_init(void)
{
    USART1->CR1 = 0U;
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_SYSCFGEN;
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {}
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_HSI;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {}
    GPIOA->MODER = (GPIOA->MODER & ~((3U << 18) | (3U << 20))) |
                   (2U << 18) | (2U << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xFU << 4) | (0xFU << 8))) |
                    (4U << 4) | (4U << 8);
    USART1->BRR = 139U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE |
                  USART_CR1_M0 | USART_CR1_PCE;
}

static void uart_putc(char c)
{
    while ((USART1->ISR & USART_ISR_TXE) == 0U) {}
    USART1->TDR = (uint32_t)(uint8_t)c;
}
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_u8(uint8_t v)
{
    if (v >= 100U) uart_putc((char)('0' + v / 100U));
    if (v >= 10U) uart_putc((char)('0' + (v / 10U) % 10U));
    uart_putc((char)('0' + v % 10U));
}
static void uart_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    uart_putc(hex[(v >> 4) & 0xFU]);
    uart_putc(hex[v & 0xFU]);
}
static void uart_u16(uint16_t v)
{
    if (v >= 10000U) uart_putc((char)('0' + v / 10000U));
    if (v >= 1000U) uart_putc((char)('0' + (v / 1000U) % 10U));
    if (v >= 100U) uart_putc((char)('0' + (v / 100U) % 10U));
    if (v >= 10U) uart_putc((char)('0' + (v / 10U) % 10U));
    uart_putc((char)('0' + v % 10U));
}
static void uart_i16(int16_t v)
{
    if (v < 0) { uart_putc('-'); uart_u16((uint16_t)(-v)); }
    else uart_u16((uint16_t)v);
}
static void uart_u32(uint32_t v)
{
    if (v >= 1000000000U) uart_putc((char)('0' + v / 1000000000U));
    if (v >= 100000000U) uart_putc((char)('0' + (v / 100000000U) % 10U));
    if (v >= 10000000U) uart_putc((char)('0' + (v / 10000000U) % 10U));
    if (v >= 1000000U) uart_putc((char)('0' + (v / 1000000U) % 10U));
    if (v >= 100000U) uart_putc((char)('0' + (v / 100000U) % 10U));
    if (v >= 10000U) uart_putc((char)('0' + (v / 10000U) % 10U));
    if (v >= 1000U) uart_putc((char)('0' + (v / 1000U) % 10U));
    if (v >= 100U) uart_putc((char)('0' + (v / 100U) % 10U));
    if (v >= 10U) uart_putc((char)('0' + (v / 10U) % 10U));
    uart_putc((char)('0' + v % 10U));
}
static uint8_t uart_getc(void)
{
    while ((USART1->ISR & USART_ISR_RXNE) == 0U) {}
    return (uint8_t)USART1->RDR;
}
static void uart_gets(char *buf, uint32_t maxlen)
{
    uint32_t n = 0U;
    for (;;) {
        char c = (char)uart_getc();
        if (c == '\r' || c == '\n') {
            if (n > 0U) break;
            continue;
        }
        if (n + 1U < maxlen) {
            buf[n++] = c;
            uart_putc(c); /* echo */
        }
    }
    buf[n] = '\0';
    uart_puts("\r\n");
}
static int str_eq(const char *a, const char *b)
{
    while (*a && *b) { if (*a != *b) return 0; a++; b++; }
    return (*a == '\0' && *b == '\0');
}

/* ---------------- GPIO helpers ---------------- */
static void gpio_af(GPIO_TypeDef *port, uint8_t pin, uint8_t af, uint8_t pupd)
{
    uint32_t shift = (uint32_t)pin * 2U;
    uint32_t idx = (uint32_t)pin >> 3;
    uint32_t pos = ((uint32_t)pin & 7U) * 4U;
    port->MODER = (port->MODER & ~(3UL << shift)) | (2UL << shift);
    port->OTYPER &= ~(1UL << pin);
    port->PUPDR = (port->PUPDR & ~(3UL << shift)) | ((uint32_t)pupd << shift);
    port->AFR[idx] = (port->AFR[idx] & ~(0xFUL << pos)) | ((uint32_t)af << pos);
}
static void gpio_af_od(GPIO_TypeDef *port, uint8_t pin, uint8_t af)
{
    gpio_af(port, pin, af, 1U);
    port->OTYPER |= (1UL << pin);
}
static void gpio_out(GPIO_TypeDef *port, uint8_t pin, uint8_t high)
{
    uint32_t shift = (uint32_t)pin * 2U;
    port->MODER = (port->MODER & ~(3UL << shift)) | (1UL << shift);
    port->OTYPER &= ~(1UL << pin);
    port->PUPDR &= ~(3UL << shift);
    if (high) port->BSRR = (1UL << pin);
    else port->BSRR = (1UL << (pin + 16U));
}
static void gpio_analog(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift = (uint32_t)pin * 2U;
    port->PUPDR &= ~(3UL << shift);
    port->MODER |= (3UL << shift);
}

/* ---------------- Simple radio UI ---------------- */
static void ui_input_pu(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift = (uint32_t)pin * 2U;
    port->MODER = (port->MODER & ~(3UL << shift));
    port->PUPDR = (port->PUPDR & ~(3UL << shift)) | (1UL << shift);
}
static uint8_t ui_read(GPIO_TypeDef *port, uint8_t pin)
{
    return (port->IDR & (1UL << pin)) ? 1U : 0U;
}
static const int8_t enc_table[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0
};

enum { FREE_MOD_AM=0, FREE_MOD_LSB, FREE_MOD_USB, FREE_MOD_FM, FREE_MOD_AIR, FREE_MOD_NFM, FREE_MOD_SAM, FREE_MOD_CW, FREE_MOD_RTTY, FREE_MOD_PSK, FREE_MOD_COUNT };
static const char *const FREE_MOD_NAMES[FREE_MOD_COUNT] = { "AM","LSB","USB","FM","AIR","NFM","SAM","CW","RTTY","PSK" };
static const uint32_t FREE_STEPS[12] = { 5U,10U,50U,100U,500U,900U,1000U,1250U,2500U,5000U,10000U,50000U };
static const char *const FREE_STEP_NAMES[12] = { "50Hz","100Hz","500Hz","1k","5k","9k","10k","12.5k","25k","50k","100k","500k" };
static uint8_t ui_free_mod(void) { return (g_radio.free_mod < FREE_MOD_COUNT) ? g_radio.free_mod : 0U; }
static uint8_t ui_free_step(void) { return (g_radio.free_step < 12U) ? g_radio.free_step : 3U; }
static void ui_free_bounds(uint8_t mod, uint32_t *mn, uint32_t *mx)
{
    if (mod == FREE_MOD_FM) { *mn = 4600000U; *mx = 32710000U; }
    else if (mod == FREE_MOD_AIR || mod == FREE_MOD_NFM) { *mn = 10800000U; *mx = 32710000U; }
    else { *mn = 15000U; *mx = 3000000U; }
}
static uint32_t ui_free_default(uint8_t mod)
{
    switch (mod) {
    case FREE_MOD_AM: return 590000U;
    case FREE_MOD_LSB: return 710000U;
    case FREE_MOD_USB: return 1410000U;
    case FREE_MOD_FM: return 10480000U;
    case FREE_MOD_AIR: return 12150000U;
    case FREE_MOD_NFM: return 14550000U;
    case FREE_MOD_SAM: return 590000U;
    case FREE_MOD_CW: return 700000U;
    case FREE_MOD_RTTY: case FREE_MOD_PSK: return 1400000U;
    default: return 590000U;
    }
}
static bool ui_fm_mode(void)
{
    if (g_radio.free_mode) return ui_free_mod() == FREE_MOD_FM;
    return band_at(g_radio.band)->mode == BAND_MODE_FM;
}
static bool ui_ssb_mode(void)
{
    if (g_radio.free_mode) {
        uint8_t m = ui_free_mod();
        return m == FREE_MOD_LSB || m == FREE_MOD_USB || m == FREE_MOD_SAM ||
               m == FREE_MOD_CW || m == FREE_MOD_RTTY || m == FREE_MOD_PSK;
    }
    const Band *b = band_at(g_radio.band);
    if (b->mode == BAND_MODE_LSB || b->mode == BAND_MODE_USB) return true;
    if (b->mode == BAND_MODE_AM && g_radio.sam) return true;
    return false;
}
static BandMode ui_scan_mode(void)
{
    if (g_radio.free_mode) {
        switch (ui_free_mod()) {
        case FREE_MOD_FM: return BAND_MODE_FM;
        case FREE_MOD_AIR: return BAND_MODE_AIR;
        case FREE_MOD_NFM: return BAND_MODE_NFM;
        case FREE_MOD_LSB: return BAND_MODE_LSB;
        case FREE_MOD_USB: return BAND_MODE_USB;
        default: return BAND_MODE_AM;
        }
    }
    return band_at(g_radio.band)->mode;
}

typedef struct { uint8_t mode; uint16_t bw; const char *label; uint8_t own; } UiFmBw;
static const UiFmBw FM_BW[] = {
    { 1U, 3110U, "Auto", 0U },
    { 0U, 560U,  "56k",  0U },
    { 0U, 1140U, "114k", 0U },
    { 0U, 1680U, "168k", 0U },
    { 0U, 2360U, "236k", 0U },
    { 0U, 3110U, "311k", 0U },
    { 0U, 48U,   "48k",  1U },
    { 0U, 42U,   "42k",  1U },
    { 0U, 36U,   "36k",  1U },
    { 0U, 32U,   "32k",  1U },
    { 0U, 28U,   "28k",  1U },
};
#define FM_BW_COUNT ((uint8_t)(sizeof(FM_BW) / sizeof(FM_BW[0])))
typedef struct { uint16_t bw; const char *label; } UiAmBw;
static const UiAmBw AM_BW[] = {
    { 30U, "3k" }, { 40U, "4k" }, { 60U, "6k" }, { 80U, "8k" },
    { 18U, "1.8k" }, { 20U, "2k" }, { 24U, "2.4k" }, { 35U, "3.5k" },
    { 47U, "4.7k" }, { 51U, "5.1k" }, { 70U, "7k" }, { 100U, "10k" },
    { 120U, "12k" }, { 170U, "17k" },
};
#define AM_BW_COUNT ((uint8_t)(sizeof(AM_BW) / sizeof(AM_BW[0])))

static const char *const SSB_BW_LABELS[4] = { "3k", "1.5k", "2.1k", "2.7k" };
static uint8_t ui_bw_count(void)
{
    if (ui_ssb_mode()) return 4U;
    return ui_fm_mode() ? FM_BW_COUNT : AM_BW_COUNT;
}
static void ui_bw_clamp(void)
{
    if (ui_ssb_mode()) {
        if (g_radio.ssb_bw_idx > 3U) g_radio.ssb_bw_idx = 0U;
        return;
    }
    uint8_t n = ui_bw_count();
    if (g_radio.bw_idx >= n) g_radio.bw_idx = (uint8_t)(n - 1U);
}
static void ui_apply_bandwidth(void)
{
    if (ui_ssb_mode()) {
        (void)tef6686_set_am_filter(30U);
        static const uint16_t lim[4] = { 7000U, 1350U, 1650U, 2200U };
        uint8_t idx = g_radio.ssb_bw_idx & 3U;
        (void)tef6686_set_highcut_min_am(idx != 0U, lim[idx]);
        return;
    }
    (void)tef6686_set_highcut_min_am(false, 7000U);
    if (ui_fm_mode()) {
        uint8_t i = (g_radio.bw_idx < FM_BW_COUNT) ? g_radio.bw_idx : 0U;
        if (FM_BW[i].own) (void)tef6686_set_fm_own_filter(FM_BW[i].bw);
        else (void)tef6686_set_bandwidth_fm(FM_BW[i].mode, FM_BW[i].bw);
    } else {
        uint8_t i = (g_radio.bw_idx < AM_BW_COUNT) ? g_radio.bw_idx : 0U;
        (void)tef6686_set_am_filter(AM_BW[i].bw);
    }
}

static bool ui_apply_tune(void)
{
    if (g_radio.free_mode) {
        switch (ui_free_mod()) {
        case FREE_MOD_AM: return tef6686_tune_am(g_radio.freq);
        case FREE_MOD_LSB: return tef6686_tune_ssb_mode(g_radio.freq, 0U);
        case FREE_MOD_USB: return tef6686_tune_ssb_mode(g_radio.freq, 1U);
        case FREE_MOD_FM: return tef6686_tune_fm(g_radio.freq);
        case FREE_MOD_AIR: return tef6686_tune_air(g_radio.freq);
        case FREE_MOD_NFM: return tef6686_tune_nfm(g_radio.freq);
        case FREE_MOD_SAM: return tef6686_tune_am_sam(g_radio.freq);
        case FREE_MOD_CW: return tef6686_tune_ssb_mode(g_radio.freq, 2U);
        case FREE_MOD_RTTY: return tef6686_tune_ssb_mode(g_radio.freq, 3U);
        case FREE_MOD_PSK: return tef6686_tune_ssb_mode(g_radio.freq, 4U);
        default: return false;
        }
    }
    const Band *b = band_at(g_radio.band);
    if (b->mode == BAND_MODE_FM) return tef6686_tune_fm(g_radio.freq);
    if (b->mode == BAND_MODE_AIR) return tef6686_tune_air(g_radio.freq);
    if (b->mode == BAND_MODE_NFM) return tef6686_tune_nfm(g_radio.freq);
    if (b->mode == BAND_MODE_AM) {
        if (g_radio.sam) return tef6686_tune_am_sam(g_radio.freq);
        return tef6686_tune_am(g_radio.freq);
    }
    uint8_t m;
    if (g_radio.ssb_alt == 0U) m = (b->mode == BAND_MODE_USB) ? 1U : 0U;
    else m = (uint8_t)(g_radio.ssb_alt + 1U);
    return tef6686_tune_ssb_mode(g_radio.freq, m);
}
static const uint16_t FM_AGC_VALUES[4] = { 60U, 80U, 92U, 100U };
static const uint16_t AM_AGC_VALUES[3] = { 60U, 80U, 100U };
static const uint16_t HIGHCUT_HZ[6] = { 0U, 3000U, 5000U, 8000U, 10000U, 15000U };
static bool ui_squelch_closed;
static bool ui_backlight_on;
static uint32_t ui_idle_ms;
static uint8_t ui_blink_input;
static uint8_t ui_blink_batt;

static void ui_apply_mute(void)
{
    (void)tef6686_set_mute(g_radio.muted || ui_squelch_closed);
}

static void ui_apply_settings(void)
{
    tef6686_set_cw_pitch((uint16_t)(400U + (uint16_t)(g_radio.cw_pitch_idx % 7U) * 100U));
    tef6686_set_rtty_shift(g_radio.rtty_mode == 1U ? 450U : 170U);
    tef6686_set_sam_side(g_radio.sam_side);
    uint16_t us = (g_radio.deemp_idx == 0U) ? 500U : (g_radio.deemp_idx == 1U) ? 750U : 0U;
    (void)tef6686_set_deemphasis(us);
    (void)tef6686_set_softmute(g_radio.softmute_on);
    (void)tef6686_set_softmute_am(g_radio.softmute_on);
    (void)tef6686_set_noise_blanker(g_radio.nb_fm);
    (void)tef6686_set_noise_blanker_am(g_radio.nb_am);
    (void)tef6686_set_am_cochannel(g_radio.am_coch);
    uint8_t fi = g_radio.fm_agc_idx & 3U;
    (void)tef6686_set_fm_agc(FM_AGC_VALUES[fi]);
    uint8_t ai = g_radio.am_agc_idx;
    if (ai > 2U) ai = 2U;
    (void)tef6686_set_am_agc(AM_AGC_VALUES[ai]);
    uint8_t hi = g_radio.highcut_idx;
    if (hi > 5U) hi = 0U;
    (void)tef6686_set_highcut(hi != 0U, hi ? HIGHCUT_HZ[hi] : 4000U);
    (void)tef6686_set_highcut_am(hi != 0U, hi ? HIGHCUT_HZ[hi] : 4000U);
    (void)tef6686_set_fmsi(g_radio.fmsi);
    (void)tef6686_set_stereo_thr(g_radio.stereo_idx);
    (void)tef6686_set_mono(g_radio.mono);
}

static bool ui_apply_all(void)
{
    bool ok = ui_apply_tune();
    ui_bw_clamp();
    ui_apply_bandwidth();
    ui_apply_settings();
    return ok;
}

static uint32_t ui_step10(void)
{
    if (g_radio.free_mode) return FREE_STEPS[ui_free_step()];
    const Band *b = band_at(g_radio.band);
    uint32_t s = b->step_khz * 100U;
    if (g_radio.step_fine) {
        if (b->mode == BAND_MODE_AIR || b->mode == BAND_MODE_NFM) s = 10U;
        else if (s >= 10000U) s /= 10U;
        else if (s > 100U) s = 100U;
    }
    if (s == 0U) s = 1U;
    return s;
}

static bool ui_air833_active(void)
{
    if (!g_radio.air833 || g_radio.step_fine) return false;
    BandMode m = ui_scan_mode();
    return m == BAND_MODE_AIR || m == BAND_MODE_NFM;
}

static uint32_t ui_air833_next(uint32_t f, int32_t dir, uint32_t min10, uint32_t max10)
{
    uint32_t base = (f / 2500U) * 2500U;
    uint32_t off = f - base;
    uint8_t sub = (off < 420U) ? 0U : (off < 1250U) ? 1U : 2U;
    int32_t nf;
    if (dir > 0) {
        if (sub == 0U) nf = (int32_t)base + 833;
        else if (sub == 1U) nf = (int32_t)base + 1667;
        else nf = (int32_t)base + 2500;
    } else {
        if (sub == 2U) nf = (int32_t)base + 833;
        else if (sub == 1U) nf = (int32_t)base;
        else nf = (int32_t)base - 2500 + 1667;
    }
    if (nf < (int32_t)min10) {
        uint32_t b = (max10 / 2500U) * 2500U;
        uint32_t o = max10 - b;
        nf = (int32_t)b + ((o >= 1667U) ? 1667 : (o >= 833U) ? 833 : 0);
    } else if (nf > (int32_t)max10) {
        nf = (int32_t)min10;
    }
    return (uint32_t)nf;
}
static void ui_u32_str(uint32_t v, char *out)
{
    char tmp[12];
    uint8_t n = 0U;
    if (v == 0U) tmp[n++] = '0';
    while (v > 0U) { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    for (uint8_t i = 0U; i < n; i++) out[i] = tmp[n - 1U - i];
    out[n] = '\0';
}
static void ui_append(char *out, char c)
{
    uint8_t n = 0U;
    while (out[n] != '\0') n++;
    out[n] = c;
    out[n + 1U] = '\0';
}
static void ui_step_label(char *out)
{
    out[0] = '\0';
    if (g_radio.free_mode) {
        const char *lbl = FREE_STEP_NAMES[ui_free_step()];
        uint8_t n = 0U;
        while (lbl[n] != '\0') { out[n] = lbl[n]; n++; }
        out[n] = '\0';
        return;
    }
    uint32_t hz = ui_step10() * 10U;
    if (hz >= 1000U) {
        uint32_t khz = hz / 1000U;
        uint32_t rem = hz % 1000U;
        char tmp[8];
        ui_u32_str(khz, tmp);
        uint8_t n = 0U;
        while (tmp[n] != '\0') { out[n] = tmp[n]; n++; }
        if (rem != 0U) {
            out[n++] = '.';
            out[n++] = (char)('0' + (rem / 100U) % 10U);
        }
        out[n++] = 'k';
        out[n] = '\0';
    } else {
        ui_u32_str(hz, out);
        ui_append(out, 'H');
        ui_append(out, 'z');
    }
}
static void ui_fmt_freq_big(uint32_t freq10, char *out)
{
    uint32_t hz = freq10 * 10U;
    uint32_t mhz = hz / 1000000U;
    uint32_t khz = (hz / 1000U) % 1000U;
    uint8_t n = 0U;
    char tmp[12];
    if (mhz > 0U) {
        ui_u32_str(mhz, tmp);
        uint8_t t = 0U; while (tmp[t]) out[n++] = tmp[t++];
        out[n++] = '.';
        out[n++] = (char)('0' + (khz / 100U) % 10U);
        out[n++] = (char)('0' + (khz / 10U) % 10U);
        out[n++] = (char)('0' + khz % 10U);
    } else if (khz > 0U) {
        ui_u32_str(khz, tmp);
        uint8_t t = 0U; while (tmp[t]) out[n++] = tmp[t++];
    } else {
        out[n++] = '0';
    }
    out[n] = '\0';
}
static void ui_fmt_freq_small(uint32_t freq10, char *out)
{
    uint32_t rem = (freq10 * 10U) % 1000U;
    out[0] = '.';
    out[1] = (char)('0' + (rem / 100U) % 10U);
    out[2] = (char)('0' + (rem / 10U) % 10U);
    out[3] = (char)('0' + rem % 10U);
    out[4] = '\0';
}
static uint8_t ui_big_width(const char *s)
{
    uint16_t w = 0U;
    for (; *s; s++) w = (uint16_t)(w + ((*s == '.') ? 4U : 11U));
    return (uint8_t)(w > 0U ? w - 1U : 0U);
}
static bool ui_scanning;
static char ui_msg[12];
static uint32_t ui_msg_until;
static uint32_t ui_now_ms;
static uint8_t ui_preset_cur;

static void ui_set_msg(const char *s, uint32_t now_ms)
{
    uint8_t i = 0U;
    while (s[i] != '\0' && i < 11U) { ui_msg[i] = s[i]; i++; }
    ui_msg[i] = '\0';
    ui_msg_until = now_ms + 1000U;
}

static bool ui_scan_is_station(const uint16_t q[7], uint8_t mode)
{
    int16_t level = (int16_t)q[1];
    uint16_t noise = q[2];
    uint16_t co = q[3];
    uint8_t t = g_radio.scan_thr;
    if (t < 1U || t > 15U) t = 3U;
    if (mode == BAND_MODE_FM) {
        int thr = 60 + (int)t * 40; /* t=3 -> 180 */
        return level > thr && noise < 280U && co < 250U;
    }
    if (mode == BAND_MODE_AIR) {
        int thr = 60 + (int)t * 20; /* t=3 -> 120 */
        return level > thr && noise < 280U && co < 250U;
    }
    {
        int thr = 40 + (int)t * 20; /* t=3 -> 100 */
        return level > thr && noise < 300U && co < 280U;
    }
}

static uint16_t ui_batt_mv(void)
{
    uint16_t vref = adc_read_ch(17U);
    uint16_t cal = *(volatile uint16_t *)0x1FF80078U;
    if (vref == 0U || cal == 0U) return 0U;
    uint32_t vdda_mv = (3000UL * (uint32_t)cal) / (uint32_t)vref;
    uint16_t raw = adc_read_ch(0U);
    return (uint16_t)((((uint32_t)raw * vdda_mv) / 4095UL) * 2UL);
}

static int16_t ui_snr_db;
static bool ui_stereo;

static void ui_draw_smeter(int16_t level)
{
    /* compact bar left of frequency, baseline y=22 */
    const int16_t base = 22;
    const int16_t wmax = 28;
    DrawHLine(0, base, wmax, C_FILL);
    if (level > -200) {
        int32_t lv = level;
        if (lv < 0) lv = 0;
        if (lv > 600) lv = 600;
        int16_t w = (int16_t)((lv * wmax) / 600);
        if (w > 0) FillRect(0, (int16_t)(base - 3), w, 3, C_FILL);
    }
    if (level <= -200) {
        PrintSmallEx(0, 17, POS_L, C_FILL, "S--");
    } else if (level >= 340) {
        int db = ((int)level - 340 + 5) / 10;
        if (db <= 0) PrintSmallEx(0, 17, POS_L, C_FILL, "S9");
        else PrintSmallEx(0, 17, POS_L, C_FILL, "S9+%d", db);
    } else {
        int su = 9 - ((340 - (int)level + 30) / 60);
        if (su < 0) su = 0;
        PrintSmallEx(0, 17, POS_L, C_FILL, "S%d", su);
    }
    PrintSmallEx(28, 17, POS_R, C_FILL, "%d", (int)ui_snr_db);
}

static void ui_draw_battery(uint16_t mv)
{
    if (mv > 0U && mv < 3400U && (((ui_now_ms / 500U) & 1U) != 0U)) return;
    /* outline 11x5 right-aligned at x=116..126, 1px nub at x=127, y=2..6 */
    DrawRect(116, 2, 11, 5, C_FILL);
    FillRect(127, 3, 1, 3, C_FILL);
    uint32_t pct = 0U;
    if (mv >= 3000U) {
        pct = (uint32_t)(mv - 3000U) * 100UL / 1200UL;
        if (pct > 100U) pct = 100U;
    }
    uint8_t fill = (uint8_t)((pct * 9UL) / 100UL);
    if (fill > 0U) FillRect(117, 3, (int16_t)fill, 3, C_FILL);
}
static void ui_draw_batt_region(uint16_t batt_mv)
{
    ui_draw_battery(batt_mv);
    if (batt_mv > 0U) {
        uint32_t tenths = ((uint32_t)batt_mv + 50UL) / 100UL;
        uint32_t whole = tenths / 10UL;
        char out[8];
        uint8_t oi = 0U;
        if (whole >= 10U) out[oi++] = (char)('0' + (whole / 10U) % 10U);
        out[oi++] = (char)('0' + whole % 10U);
        out[oi++] = '.';
        out[oi++] = (char)('0' + tenths % 10U);
        out[oi++] = 'V';
        out[oi] = '\0';
        PrintSmallEx(114, 6, POS_R, C_FILL, "%s", out);
    }
}

static void ui_draw_level_partial(int16_t level)
{
    if (!ui_backlight_on) return;
    if (!g_radio.free_input) {
        FillRect(0, 13, 29, 10, C_CLEAR);
        ui_draw_smeter(level);
        ST7565_Blit();
    }
}

static void ui_draw_batt_partial(uint16_t batt_mv)
{
    if (!ui_backlight_on) return;
    FillRect(88, 0, 40, 9, C_CLEAR);
    ui_draw_batt_region(batt_mv);
    ST7565_Blit();
}

static void ui_draw_input_cursor_partial(void)
{
    if (!ui_backlight_on) return;
    FillRect(0, 24, 128, 1, C_CLEAR);
    if (((ui_now_ms / 400U) & 1U) == 0U) {
        uint8_t idx = g_radio.digit_idx & 7U;
        int16_t dx = (idx < 6U) ? (int16_t)(18 + idx * 11) : (int16_t)(18 + 66 + 4 + (idx - 6U) * 11);
        FillRect(dx, 24, 10, 1, C_FILL);
    }
    ST7565_Blit();
}


static uint32_t ui_nice_tick(uint32_t span)
{
    uint32_t s = span / 12U;
    if (s == 0U) s = 1U;
    uint32_t p = 1U;
    while (p <= s / 10U) p *= 10U;
    if (s >= p * 5U) return p * 5U;
    if (s >= p * 2U) return p * 2U;
    return p;
}

static const uint32_t UI_POW10[6] = { 1U, 10U, 100U, 1000U, 10000U, 100000U };

static uint8_t ui_step_decimals(uint32_t step)
{
    uint8_t tz = 0U;
    if (step == 0U) return 3U;
    while ((step % 10U) == 0U) { step /= 10U; tz++; }
    uint8_t dp = (tz >= 5U) ? 0U : (uint8_t)(5U - tz);
    if (dp == 4U) dp = 5U;
    return dp;
}

static void ui_fmt_edge10(uint32_t freq10, uint32_t step10, char *out)
{
    uint8_t dp = ui_step_decimals(step10);
    uint8_t n = 0U;
    char tmp[12];
    ui_u32_str(freq10 / 100000U, tmp);
    for (uint8_t t = 0U; tmp[t] != '\0'; t++) out[n++] = tmp[t];
    if (dp > 0U) {
        out[n++] = '.';
        uint32_t frac = (freq10 % 100000U) / UI_POW10[5U - dp];
        for (int8_t d = (int8_t)dp - 1; d >= 0; d--) {
            uint32_t div = UI_POW10[d];
            out[n++] = (char)('0' + (frac / div) % 10U);
        }
    }
    out[n] = '\0';
}

#define UI_FOUND_MAX 32U
static uint32_t ui_found_freq[UI_FOUND_MAX];
static uint8_t ui_found_count;
static uint8_t ui_found_cur;
static uint32_t ui_found_scope = 0xFFFFFFFFU;

static uint32_t ui_scan_scope_now(void)
{
    return g_radio.free_mode ? (0x100U + ui_free_mod()) : (uint32_t)g_radio.band;
}

static void ui_found_add(uint32_t f)
{
    for (uint8_t i = 0U; i < ui_found_count; i++)
        if (ui_found_freq[i] == f) return;
    if (ui_found_count < UI_FOUND_MAX) ui_found_freq[ui_found_count++] = f;
}
#define FOUND_EE_OFF 0x180U
static void ui_found_save(void)
{
    eeprom_write32(FOUND_EE_OFF, ui_found_scope);
    eeprom_write32(FOUND_EE_OFF + 4U, (uint32_t)ui_found_count);
    for (uint8_t i = 0U; i < ui_found_count; i++)
        eeprom_write32(FOUND_EE_OFF + 8U + (uint32_t)i * 4U, ui_found_freq[i]);
}
static void ui_found_load(void)
{
    uint32_t sc = eeprom_read32(FOUND_EE_OFF);
    if (sc != ui_scan_scope_now()) return;
    uint32_t cnt = eeprom_read32(FOUND_EE_OFF + 4U);
    if (cnt > UI_FOUND_MAX) return;
    ui_found_scope = sc;
    ui_found_count = (uint8_t)cnt;
    ui_found_cur = 0U;
    for (uint8_t i = 0U; i < ui_found_count; i++)
        ui_found_freq[i] = eeprom_read32(FOUND_EE_OFF + 8U + (uint32_t)i * 4U);
}

static void ui_draw_scale(void)
{
    uint32_t start10, end10;
    if (g_radio.free_mode) {
        ui_free_bounds(ui_free_mod(), &start10, &end10);
    } else {
        const Band *b = band_at(g_radio.band);
        start10 = b->start_khz * 100U;
        end10 = b->end_khz * 100U;
    }
    uint32_t span = end10 - start10;
    if (span == 0U) return;
    uint32_t step = ui_step10();
    const int16_t axis = 46;
    DrawHLine(0, axis, 128, C_FILL);
    uint32_t tick = ui_nice_tick(span);
    if (tick >= 2U) {
        uint32_t minor = tick / 2U;
        uint32_t f = ((start10 + minor - 1U) / minor) * minor;
        for (; f <= end10; f += minor) {
            if ((f % tick) == 0U) continue;
            uint8_t x = (uint8_t)(((uint64_t)(f - start10) * 127U) / span);
            DrawVLine(x, axis, 2, C_FILL);
        }
    }
    uint32_t f = ((start10 + tick - 1U) / tick) * tick;
    for (; f <= end10; f += tick) {
        uint8_t x = (uint8_t)(((uint64_t)(f - start10) * 127U) / span);
        DrawVLine(x, axis, 5, C_FILL);
    }
    uint32_t fr = g_radio.freq;
    if (fr < start10) fr = start10;
    if (fr > end10) fr = end10;
    uint8_t ax = (uint8_t)(((uint64_t)(fr - start10) * 127U) / span);
    FillRect((int16_t)ax - 2, axis + 5, 5, 1, C_FILL);
    FillRect((int16_t)ax - 1, axis + 4, 3, 1, C_FILL);
    DrawVLine((int16_t)ax, axis + 1, 3, C_FILL);
    char el[14], er[14];
    ui_fmt_edge10(start10, step, el);
    ui_fmt_edge10(end10, step, er);
    PrintSmall(1, 43, "%s", el);
    PrintSmallEx(127, 43, POS_R, C_FILL, "%s", er);
    for (uint8_t i = 0U; i < ui_found_count; i++) {
        uint32_t ff = ui_found_freq[i];
        if (ff < start10 || ff > end10) continue;
        uint8_t fx = (uint8_t)(((uint64_t)(ff - start10) * 127U) / span);
        FillRect((int16_t)fx, (int16_t)(axis - 1), 1, 1, C_FILL);
    }
}

static const uint32_t UI_DIGIT_PLACE[8] = {
    10000000U, 1000000U, 100000U, 10000U, 1000U, 100U, 10U, 1U
};

static uint16_t ui_auto_bw_khz;

static void ui_bw_text(char *out)
{
    const char *lbl;
    if (ui_ssb_mode()) {
        lbl = SSB_BW_LABELS[g_radio.ssb_bw_idx & 3U];
    } else if (ui_fm_mode()) {
        uint8_t i = (g_radio.bw_idx < FM_BW_COUNT) ? g_radio.bw_idx : 0U;
        if (FM_BW[i].mode == 1U) {
            uint8_t n = 0U;
            out[n++] = 'A';
            if (ui_auto_bw_khz > 0U) {
                char tmp[8];
                ui_u32_str(ui_auto_bw_khz, tmp);
                for (uint8_t t = 0U; tmp[t] != '\0'; t++) out[n++] = tmp[t];
            }
            out[n] = '\0';
            return;
        }
        lbl = FM_BW[i].label;
    } else {
        uint8_t i = (g_radio.bw_idx < AM_BW_COUNT) ? g_radio.bw_idx : 0U;
        lbl = AM_BW[i].label;
    }
    uint8_t n = 0U;
    while (lbl[n] != '\0') { out[n] = lbl[n]; n++; }
    out[n] = '\0';
}

static uint8_t ui_txt_mode;
static char ui_rds_ps[9] = "        ";
static bool ui_rds_have;
static uint16_t ui_rds_pi;
static uint32_t ui_rds_af[8];
static uint8_t ui_rds_af_count;
static uint16_t ui_rds_pi_cand;
static uint8_t ui_rds_pi_cnt;
static uint8_t ui_rds_pty;
static bool ui_rds_pi_valid;
static bool ui_rds_pty_valid;
static char ui_rds_rt_raw[65];
static char ui_rds_rt_text[65];
static uint8_t ui_rds_rt_len;
static bool ui_rds_rt_have;
static uint8_t ui_rds_rt_off;
static uint8_t ui_rds_rt_ab;
static uint8_t ui_rds_rt_ver;
static bool ui_rds_rt_started;
static uint32_t ui_rds_freq = 0xFFFFFFFFU;
static uint16_t ui_rds_prev[4];

static char ui_rds_char(uint8_t c)
{
    return (c >= 0x20U && c <= 0x7EU) ? (char)c : ' ';
}

static void ui_rds_rt_rebuild(void)
{
    uint8_t n = 0U;
    for (uint8_t i = 0U; i < 64U; i++) {
        char c = ui_rds_rt_raw[i];
        if (c == 0x0D) break;
        if ((uint8_t)c < 0x20U || (uint8_t)c > 0x7EU) c = ' ';
        ui_rds_rt_text[n++] = c;
    }
    while (n > 0U && ui_rds_rt_text[n - 1U] == ' ') n--;
    ui_rds_rt_text[n] = '\0';
    ui_rds_rt_len = n;
    ui_rds_rt_have = (n > 0U);
    ui_rds_rt_off = 0U;
}

static bool ui_rds_clear(void)
{
    bool had = ui_rds_have || ui_rds_rt_have || ui_rds_pi_valid || ui_rds_pty_valid;
    ui_rds_have = false;
    ui_rds_pi_valid = false;
    ui_rds_pty_valid = false;
    ui_rds_pi = 0U;
    ui_rds_af_count = 0U;
    ui_rds_pi_cand = 0U;
    ui_rds_pi_cnt = 0U;
    ui_rds_pty = 0U;
    for (uint8_t i = 0U; i < 8U; i++) ui_rds_ps[i] = ' ';
    ui_rds_ps[8] = '\0';
    for (uint8_t i = 0U; i < 64U; i++) ui_rds_rt_raw[i] = ' ';
    ui_rds_rt_raw[64] = '\0';
    ui_rds_rt_text[0] = '\0';
    ui_rds_rt_len = 0U;
    ui_rds_rt_have = false;
    ui_rds_rt_off = 0U;
    ui_rds_rt_started = false;
    ui_rds_prev[0] = ui_rds_prev[1] = ui_rds_prev[2] = ui_rds_prev[3] = 0U;
    return had;
}

static bool ui_rds_poll(void)
{
    if (!ui_fm_mode()) {
        if (ui_rds_freq != 0xFFFFFFFFU) {
            ui_rds_freq = 0xFFFFFFFFU;
            return ui_rds_clear();
        }
        return false;
    }
    if (g_radio.freq != ui_rds_freq) {
        ui_rds_freq = g_radio.freq;
        return ui_rds_clear();
    }
    uint16_t r[6] = {0};
    if (!tef6686_get_rds(r)) return false;
    uint16_t st = r[0];
    if ((st & (1U << 15)) == 0U || (st & (1U << 9)) == 0U || (st & (1U << 13)) != 0U)
        return false;
    uint16_t A = r[1], B = r[2], C = r[3], D = r[4];
    if (A == ui_rds_prev[0] && B == ui_rds_prev[1] &&
        C == ui_rds_prev[2] && D == ui_rds_prev[3]) return false;
    ui_rds_prev[0] = A; ui_rds_prev[1] = B; ui_rds_prev[2] = C; ui_rds_prev[3] = D;
    uint16_t err = r[5];
    uint8_t ae = (uint8_t)((err >> 14) & 3U);
    uint8_t be = (uint8_t)((err >> 12) & 3U);
    uint8_t ce = (uint8_t)((err >> 10) & 3U);
    uint8_t de = (uint8_t)((err >> 8) & 3U);
    bool changed = false;
    if (ae == 0U && A != 0U) {
        if (A == ui_rds_pi_cand) {
            if (ui_rds_pi_cnt < 3U) ui_rds_pi_cnt++;
        } else {
            ui_rds_pi_cand = A;
            ui_rds_pi_cnt = 1U;
        }
        if (ui_rds_pi_cnt >= 2U && (!ui_rds_pi_valid || ui_rds_pi != A)) {
            ui_rds_pi = A;
            ui_rds_pi_valid = true;
            changed = true;
        }
    }
    if (be <= 1U) {
        uint8_t pty = (uint8_t)((B >> 5) & 0x1FU);
        if (!ui_rds_pty_valid || ui_rds_pty != pty) {
            ui_rds_pty = pty;
            ui_rds_pty_valid = true;
            changed = true;
        }
    }
    uint8_t gt = (uint8_t)((B >> 12) & 0x0FU);
    uint8_t ver = (uint8_t)((B >> 11) & 1U);
    if (gt == 0U && ver == 0U && ce <= 1U) {
        uint8_t codes[2] = { (uint8_t)(C >> 8), (uint8_t)(C & 0xFFU) };
        for (uint8_t ci = 0U; ci < 2U; ci++) {
            uint8_t cd = codes[ci];
            if (cd >= 1U && cd <= 204U) {
                uint32_t af = 8750000UL + (uint32_t)cd * 10000UL;
                bool dup = false;
                for (uint8_t ai = 0U; ai < ui_rds_af_count; ai++)
                    if (ui_rds_af[ai] == af) dup = true;
                if (!dup && ui_rds_af_count < 8U) {
                    ui_rds_af[ui_rds_af_count++] = af;
                    changed = true;
                }
            }
        }
    }
    if (gt == 0U && be <= 1U && de <= 1U) {
        uint8_t off = (uint8_t)((B & 3U) * 2U);
        char c0 = ui_rds_char((uint8_t)(D >> 8));
        char c1 = ui_rds_char((uint8_t)(D & 0xFFU));
        if (ui_rds_ps[off] != c0) { ui_rds_ps[off] = c0; changed = true; }
        if (ui_rds_ps[off + 1U] != c1) { ui_rds_ps[off + 1U] = c1; changed = true; }
        ui_rds_have = true;
    } else if (gt == 2U) {
        uint8_t ab = (uint8_t)((B >> 4) & 1U);
        if (ver == 0U && be <= 1U && ce <= 1U && de <= 1U) {
            if (!ui_rds_rt_started || ui_rds_rt_ver != ver || ui_rds_rt_ab != ab) {
                for (uint8_t i = 0U; i < 64U; i++) ui_rds_rt_raw[i] = ' ';
                ui_rds_rt_raw[64] = '\0';
                ui_rds_rt_started = true;
                ui_rds_rt_ver = ver;
                ui_rds_rt_ab = ab;
                ui_rds_rt_rebuild();
                changed = true;
            }
            uint8_t seg = (uint8_t)(B & 0x0FU);
            uint8_t off = (uint8_t)(seg * 4U);
            uint8_t ch[4] = { (uint8_t)(C >> 8), (uint8_t)(C & 0xFFU),
                              (uint8_t)(D >> 8), (uint8_t)(D & 0xFFU) };
            bool diff = false;
            for (uint8_t k = 0U; k < 4U; k++) {
                char c = (ch[k] == 0x0DU) ? 0x0D : ui_rds_char(ch[k]);
                if (ui_rds_rt_raw[off + k] != c) { ui_rds_rt_raw[off + k] = c; diff = true; }
            }
            if (diff) { ui_rds_rt_rebuild(); changed = true; }
        } else if (ver == 1U && be <= 1U && de <= 1U) {
            if (!ui_rds_rt_started || ui_rds_rt_ver != ver || ui_rds_rt_ab != ab) {
                for (uint8_t i = 0U; i < 64U; i++) ui_rds_rt_raw[i] = ' ';
                ui_rds_rt_raw[64] = '\0';
                ui_rds_rt_started = true;
                ui_rds_rt_ver = ver;
                ui_rds_rt_ab = ab;
                ui_rds_rt_rebuild();
                changed = true;
            }
            uint8_t seg = (uint8_t)(B & 0x0FU);
            uint8_t off = (uint8_t)(seg * 2U);
            if (off < 32U) {
                uint8_t ch[2] = { (uint8_t)(D >> 8), (uint8_t)(D & 0xFFU) };
                bool diff = false;
                for (uint8_t k = 0U; k < 2U; k++) {
                    char c = (ch[k] == 0x0DU) ? 0x0D : ui_rds_char(ch[k]);
                    if (ui_rds_rt_raw[off + k] != c) { ui_rds_rt_raw[off + k] = c; diff = true; }
                }
                if (diff) { ui_rds_rt_rebuild(); changed = true; }
            }
        }
    }
    return changed;
}

static const char *const ui_pty_names[32] = {
    "None","News","Affairs","Info","Sport","Educ","Drama","Culture",
    "Science","Varied","Pop","Rock","Easy","Light","Classic","Other",
    "Weather","Finance","Children","Social","Religion","PhoneIn","Travel","Leisure",
    "Jazz","Country","Nation","Oldies","Folk","Docum","Test","Alarm"
};
static void ui_draw_rds(void)
{
    if (ui_txt_mode != 0U || !ui_fm_mode() || ui_rds_freq != g_radio.freq) return;
    if (ui_rds_have) {
        uint8_t y = g_radio.free_input ? 30U : 28U;
        PrintSmallEx(64, y, POS_C, C_FILL, "%s", ui_rds_ps);
    }
    if (!g_radio.free_input) {
        if (ui_rds_pi_valid && ui_rds_pty_valid)
            PrintSmallEx(64, 33, POS_C, C_FILL, "PI %04X PTY %s", (unsigned)ui_rds_pi, ui_pty_names[ui_rds_pty & 31U]);
        else if (ui_rds_pi_valid)
            PrintSmallEx(64, 33, POS_C, C_FILL, "PI %04X", (unsigned)ui_rds_pi);
        else if (ui_rds_pty_valid)
            PrintSmallEx(64, 33, POS_C, C_FILL, "PTY %s", ui_pty_names[ui_rds_pty & 31U]);
    }
}

static void ui_draw_rt(void)
{
    if (ui_txt_mode != 0U || !ui_rds_rt_have || !ui_fm_mode() || ui_rds_freq != g_radio.freq) return;
    if (ui_rds_rt_len <= 30U) {
        PrintSmallEx(64, 38, POS_C, C_FILL, "%s", ui_rds_rt_text);
    } else {
        char win[31];
        uint8_t total = (uint8_t)(ui_rds_rt_len + 4U);
        for (uint8_t i = 0U; i < 30U; i++) {
            uint8_t idx = (uint8_t)((ui_rds_rt_off + i) % total);
            win[i] = (idx < ui_rds_rt_len) ? ui_rds_rt_text[idx] : ' ';
        }
        win[30] = '\0';
        PrintSmall(0, 38, "%s", win);
    }
}

static void ui_draw_rt_partial(void)
{
    if (!ui_backlight_on) return;
    FillRect(0, 34, 128, 5, C_CLEAR);
    ui_draw_rt();
    ST7565_Blit();
}


/* ---------------- CW / RTTY / PSK31 text decoders ---------------- */
#define TXT_LINES 3
#define TXT_COLS  30
static char ui_txt[TXT_LINES][TXT_COLS + 1];
static uint8_t ui_txt_row, ui_txt_len;
static bool ui_txt_dirty;
static uint8_t ui_txt_last_mode = 0xFFU;
static uint32_t ui_txt_freq = 0xFFFFFFFFU;
static uint32_t ui_txt_step_ms;
static uint32_t ui_txt_sample_ms;
static bool ui_txt_have_prev;
static int16_t ui_txt_prev_i, ui_txt_prev_q;

static int32_t ui_abs32(int32_t v) { return v < 0 ? -v : v; }

static uint8_t ui_txt_mode_now(void)
{
    if (g_radio.free_input) return 0U;
    if (g_radio.free_mode) {
        uint8_t m = ui_free_mod();
        if (m == FREE_MOD_CW) return 1U;
        if (m == FREE_MOD_RTTY) return 2U;
        if (m == FREE_MOD_PSK) return 3U;
        return 0U;
    }
    const Band *b = band_at(g_radio.band);
    if (b->mode == BAND_MODE_LSB || b->mode == BAND_MODE_USB) {
        if (g_radio.ssb_alt == 1U) return 1U;
        if (g_radio.ssb_alt == 2U) return 2U;
        if (g_radio.ssb_alt == 3U) return 3U;
    }
    return 0U;
}

static void ui_txt_reset(void)
{
    for (uint8_t r = 0U; r < TXT_LINES; r++) ui_txt[r][0] = '\0';
    ui_txt_row = 0U;
    ui_txt_len = 0U;
    ui_txt_dirty = false;
}

static void ui_txt_add(char c)
{
    if (c == '\r' || c == '\n') c = ' ';
    if (c == ' ' && (ui_txt_len == 0U || ui_txt[ui_txt_row][ui_txt_len - 1U] == ' ')) return;
    if (ui_txt_len >= TXT_COLS) {
        if (ui_txt_row < TXT_LINES - 1U) {
            ui_txt_row++;
        } else {
            for (uint8_t r = 0U; r < TXT_LINES - 1U; r++)
                for (uint8_t i = 0U; i <= TXT_COLS; i++) ui_txt[r][i] = ui_txt[r + 1U][i];
        }
        ui_txt_len = 0U;
        ui_txt[ui_txt_row][0] = '\0';
    }
    ui_txt[ui_txt_row][ui_txt_len++] = c;
    ui_txt[ui_txt_row][ui_txt_len] = '\0';
    ui_txt_dirty = true;
}

static void ui_draw_text(void)
{
    if (ui_txt_mode == 0U) return;
    for (uint8_t r = 0U; r < TXT_LINES; r++) {
        if (ui_txt[r][0]) PrintSmall(1, (uint8_t)(28U + r * 5U), "%s", ui_txt[r]);
    }
}

static void ui_draw_text_partial(void)
{
    if (!ui_backlight_on) return;
    FillRect(0, 24, 128, 15, C_CLEAR);
    ui_draw_text();
    ST7565_Blit();
}

/* CW */
static const char ui_morse[65] = "**ETIANMSURWDKGOHVF*L*PJBXCYZQ**54*3***2**+****16=/*****7***8*90";
typedef struct {
    bool down, pending, spaced;
    uint32_t changed, edge;
    int32_t level, peak, noise;
    uint16_t marks[12];
    uint16_t limit;
    uint8_t markCount, code;
} CwState;
static CwState cw;
static void cw_reset(void)
{
    cw = (CwState){0};
    cw.spaced = true;
    cw.code = 1U;
    cw.limit = 120U;
}
static void cw_sample(int16_t i, int16_t q, uint32_t now_ms)
{
    int32_t mag = ui_abs32(i) + ui_abs32(q);
    cw.level = (cw.level * 3 + mag) / 4;
    if (cw.level > cw.peak) cw.peak = cw.level;
    else cw.peak -= cw.peak >> 12;
    int32_t thr = cw.peak / 2;
    int32_t n5 = cw.noise * 5 + 100;
    if (n5 > thr) thr = n5;
    bool key = cw.level > (cw.down ? (thr * 7) / 10 : thr);
    if (!key && !cw.down) cw.noise += (cw.level - cw.noise) / 100;
    if (key == cw.down) {
        cw.edge = now_ms;
    } else {
        uint32_t minlen = (uint32_t)cw.limit / 8U;
        if (minlen < 6U) minlen = 6U;
        if (minlen > 20U) minlen = 20U;
        if (now_ms - cw.edge >= minlen) {
            uint32_t length = cw.edge - cw.changed;
            cw.down = key;
            cw.changed = cw.edge;
            if (!cw.down && length <= 1500U) {
                if (cw.markCount == 12U) {
                    for (uint8_t k = 0U; k < 11U; k++) cw.marks[k] = cw.marks[k + 1U];
                    cw.markCount--;
                }
                cw.marks[cw.markCount++] = (uint16_t)length;
                uint16_t shortest = 65535U, longest = 0U;
                for (uint8_t k = 0U; k < cw.markCount; k++)
                    if (cw.marks[k] < shortest) shortest = cw.marks[k];
                for (uint8_t k = 0U; k < cw.markCount; k++)
                    if (cw.marks[k] <= (uint16_t)(shortest * 5U) && cw.marks[k] > longest) longest = cw.marks[k];
                if (longest >= (uint16_t)(shortest * 2U)) {
                    uint16_t lim = (uint16_t)((shortest + longest) / 2U);
                    if (lim < 40U) lim = 40U;
                    if (lim > 500U) lim = 500U;
                    cw.limit = lim;
                }
                if (cw.code < 64U) cw.code = (uint8_t)(cw.code * 2U + (length > cw.limit ? 1U : 0U));
                cw.pending = true;
                cw.spaced = false;
            }
        }
    }
    if (!cw.down && !key) {
        uint32_t gap = now_ms - cw.changed;
        if (cw.pending && gap > cw.limit) {
            char c = cw.code < 64U ? ui_morse[cw.code] : '*';
            if (c != '*') ui_txt_add(c);
            cw.code = 1U;
            cw.pending = false;
        }
        if (!cw.spaced && !cw.pending && gap > ((uint32_t)cw.limit * 5U) / 2U) {
            ui_txt_add(' ');
            cw.spaced = true;
        }
    }
}

/* RTTY 45.45 baud, 170 Hz shift, ITA2 */
static const char ui_baudot_l[32] = {0,'E','\n','A',' ','S','I','U','\r','D','R','J','N','F','C','K',
    'T','Z','L','W','H','Y','P','Q','O','B','G',0,'M','X','V',0};
static const char ui_baudot_f[32] = {0,'3','\n','-',' ','\'','8','7','\r',0,'4',0,',','!',':','(',
    '5','+',')','2','#','6','0','1','9','?','&',0,'.','/','=',0};
typedef struct {
    int32_t level, peak, noise, sig;
    bool mark, figures, receiving;
    int8_t bit, sum;
    uint8_t code;
    uint32_t start3;
} RttyState;
static RttyState rtty;
static void rtty_reset(void)
{
    rtty = (RttyState){0};
    rtty.mark = true;
}
static void rtty_char(uint8_t code)
{
    if (code == 31U) { rtty.figures = false; return; }
    if (code == 27U) { rtty.figures = true; return; }
    char c = rtty.figures ? ui_baudot_f[code] : ui_baudot_l[code];
    if (code == 4U) rtty.figures = false;
    if (c) ui_txt_add(c);
}
static void rtty_sample(int16_t i, int16_t q, int16_t pi, int16_t pq, uint32_t now_ms, uint32_t dt_ms, bool mirrored)
{
    int32_t mag = ui_abs32(i) + ui_abs32(q);
    rtty.level = (rtty.level * 3 + mag) / 4;
    if (rtty.level > rtty.peak) rtty.peak = rtty.level;
    else rtty.peak -= rtty.peak >> 12;
    bool present = rtty.level > rtty.noise * 4 + 100;
    if (rtty.level < rtty.noise || !present) rtty.noise += (rtty.level - rtty.noise) / 100;
    int32_t ii = i >> 2, qq = q >> 2, pii = pi >> 2, pqq = pq >> 2;
    int32_t cross = qq * pii - ii * pqq;
    if (mirrored) cross = -cross;
    rtty.sig += (cross - rtty.sig) / 2;
    bool high = rtty.sig > 0;
    bool mark = high;
    if (dt_ms == 0U || dt_ms > 20U) { rtty.mark = mark; return; }
    uint32_t t3 = now_ms * 3U;
    if (!rtty.receiving) {
        if (present && rtty.mark && !mark) {
            rtty.receiving = true;
            rtty.start3 = t3 - (dt_ms * 3U) / 2U;
            rtty.bit = -1;
            rtty.sum = 0;
            rtty.code = 0U;
        }
    } else {
        static const uint8_t bt3[3] = { 66U, 60U, 40U };
        uint32_t bit_t3 = bt3[g_radio.rtty_mode > 2U ? 0U : g_radio.rtty_mode];
        uint32_t center = rtty.start3 + (uint32_t)(((int)rtty.bit * 2 + 3) * (int)bit_t3) / 2U;
        const uint32_t half = 16U;
        if (t3 >= center - half && t3 <= center + half) {
            rtty.sum = (int8_t)(rtty.sum + (mark ? 1 : -1));
        } else if (t3 > center + half) {
            bool value = rtty.sum > 0;
            if (rtty.bit == -1 && value) rtty.receiving = false;
            else if (rtty.bit >= 0 && rtty.bit < 5) {
                if (value) rtty.code = (uint8_t)(rtty.code | (1U << rtty.bit));
            } else if (rtty.bit == 5) {
                if (value) rtty_char(rtty.code);
                rtty.receiving = false;
            }
            rtty.bit++;
            rtty.sum = 0;
        }
    }
    rtty.mark = mark;
}

/* PSK31 */
static const uint16_t ui_varicode[95] = {
    1,511,351,501,475,725,699,383,251,247,367,479,117,53,87,431,183,189,237,255,375,347,363,429,
    427,439,245,445,493,85,471,687,701,125,235,173,181,119,219,253,341,127,509,381,215,187,221,
    171,213,477,175,111,109,343,437,349,373,379,685,503,495,507,703,365,735,11,95,47,45,3,61,91,
    43,13,491,191,27,59,15,7,63,447,21,23,5,55,123,107,223,93,469,695,443,693,727
};
typedef struct {
    int32_t level, peak, noise, ratio;
    int32_t ph_c, ph_s;
    int32_t parts[16];
    int32_t zi, zq, lastI, lastQ;
    uint32_t origin, lastWindowAt;
    uint8_t border;
    bool summing, have_last;
    uint16_t bits;
    int32_t qual;
} PskState;
static PskState psk;
static void psk_reset(void)
{
    psk = (PskState){0};
    psk.ph_c = 16384;
    psk.origin = 0U;
}
static void psk_char(uint16_t code)
{
    char c = 0;
    if (code == 0x1DU || code == 0x1FU) c = ' ';
    for (uint8_t k = 0U; k < 95U && !c; k++) if (ui_varicode[k] == code) c = (char)(' ' + k);
    if (c && psk.qual > 50) ui_txt_add(c);
}
static void psk_symbol(uint32_t now_ms)
{
    if (!psk.have_last || (now_ms - psk.lastWindowAt) > 48U) { psk.bits = 0U; return; }
    int32_t dr = psk.zi * psk.lastI + psk.zq * psk.lastQ;
    int32_t di = psk.zq * psk.lastI - psk.zi * psk.lastQ;
    bool bit = dr > 0;
    int32_t drs = dr >> 8, dis = di >> 8;
    bool good = drs * drs > dis * dis;
    psk.qual = (psk.qual * 7 + (good ? 100 : 0)) / 8;
    psk.bits = (uint16_t)((psk.bits << 1) | (bit ? 1U : 0U));
    if ((psk.bits & 3U) == 0U) {
        uint16_t code = (uint16_t)(psk.bits >> 2);
        if (code) psk_char(code);
        psk.bits = 0U;
    } else if (psk.bits > 0x3FFFU) {
        psk.bits &= 1U;
    }
}
static void psk_sample(int16_t i, int16_t q, int16_t pi, int16_t pq, uint32_t now_ms)
{
    int32_t mag = ui_abs32(i) + ui_abs32(q);
    psk.level = (psk.level * 3 + mag) / 4;
    if (psk.level > psk.peak) psk.peak = psk.level;
    else psk.peak -= psk.peak >> 12;
    bool present = psk.level > psk.noise * 4 + 100;
    if (psk.level < psk.noise || !present) psk.noise += (psk.level - psk.noise) / 100;
    int32_t ii = i >> 3, qq = q >> 3, pii = pi >> 3, pqq = pq >> 3;
    int32_t dot = ii * pii + qq * pqq;
    if (dot > 1000 || dot < -1000) {
        int32_t r = ((qq * pii - ii * pqq) * 1000) / dot;
        psk.ratio += (r - psk.ratio) >> 4;
        if (psk.ratio > 1000) psk.ratio = 1000;
        if (psk.ratio < -1000) psk.ratio = -1000;
    }
    int32_t step_q = -(psk.ratio * 16384L) / 1000L;
    int32_t sc = step_q;
    int32_t cc = 16384 - (step_q * step_q >> 15);
    int32_t nc = (psk.ph_c * cc - psk.ph_s * sc) >> 14;
    int32_t ns = (psk.ph_s * cc + psk.ph_c * sc) >> 14;
    psk.ph_c = nc; psk.ph_s = ns;
    uint32_t in = (now_ms - psk.origin) % 32U;
    uint8_t part = (uint8_t)(in / 2U);
    psk.parts[part] += (mag - psk.parts[part]) >> 4;
    int32_t rel = ((int32_t)in - ((int32_t)psk.border * 2 + 1) + 64) % 32;
    if (rel >= 8 && rel < 24) {
        if (!psk.summing) { psk.summing = true; psk.zi = 0; psk.zq = 0; }
        int32_t si = i >> 5, sq = q >> 5;
        int32_t ri = (si * psk.ph_c - sq * psk.ph_s) >> 14;
        int32_t rq = (si * psk.ph_s + sq * psk.ph_c) >> 14;
        psk.zi += ri; psk.zq += rq;
    } else if (psk.summing) {
        psk.summing = false;
        psk_symbol(now_ms);
        psk.lastI = psk.zi; psk.lastQ = psk.zq;
        psk.lastWindowAt = now_ms;
        psk.have_last = true;
        int32_t sum = 0, low = psk.parts[0];
        uint8_t lowest = 0U;
        for (uint8_t k = 0U; k < 16U; k++) {
            sum += psk.parts[k];
            if (psk.parts[k] < low) { low = psk.parts[k]; lowest = k; }
        }
        if (low < (sum / 16) * 85 / 100) psk.border = lowest;
    }
}

static uint8_t ui_db_approx(int32_t num, int32_t den)
{
    if (den < 1) den = 1;
    if (num <= den) return 0U;
    uint32_t r = (uint32_t)(num / den);
    uint8_t lg = 0U;
    while (r > 1U) { r >>= 1; lg++; }
    return (uint8_t)(lg * 6U);
}

static void ui_append_freq1(uint32_t f10, char *out)
{
    uint32_t t = f10 / 10000U;
    char tmp[12];
    ui_u32_str(t / 10U, tmp);
    uint8_t n = 0U;
    while (out[n]) n++;
    for (uint8_t i = 0U; tmp[i]; i++) out[n++] = tmp[i];
    out[n++] = '.';
    out[n++] = (char)('0' + (t % 10U));
    out[n] = '\0';
}
static void ui_draw_rds_af(void)
{
    if (ui_txt_mode != 0U || !ui_fm_mode() || ui_rds_freq != g_radio.freq) return;
    if (ui_rds_af_count == 0U) return;
    char buf[24];
    uint8_t n = 0U;
    buf[n++] = 'A'; buf[n++] = 'F'; buf[n++] = ' ';
    buf[n] = '\0';
    ui_append_freq1(ui_rds_af[0], buf);
    if (ui_rds_af_count > 1U) {
        buf[n++] = ' ';
        buf[n] = '\0';
        ui_append_freq1(ui_rds_af[1], buf);
    }
    PrintSmallEx(64, 6, POS_C, C_FILL, "%s", buf);
}
static void ui_draw_txt_details(void)
{
    if (ui_txt_mode == 0U) return;
    if (ui_txt_mode == 1U) {
        uint8_t wpm = (uint8_t)((2400U + (uint16_t)cw.limit / 2U) / cw.limit);
        uint8_t db = ui_db_approx(cw.peak, cw.noise);
        PrintSmallEx(64, 6, POS_C, C_FILL, "%uWPM %udB", (unsigned)wpm, (unsigned)db);
    } else if (ui_txt_mode == 2U) {
        static const char *const modes[3] = { "45/170", "50/450", "75/170" };
        uint8_t db = ui_db_approx(rtty.peak, rtty.noise);
        PrintSmallEx(64, 6, POS_C, C_FILL, "%s %udB", modes[g_radio.rtty_mode > 2U ? 0U : g_radio.rtty_mode], (unsigned)db);
    } else {
        uint8_t db = ui_db_approx(psk.peak, psk.noise);
        PrintSmallEx(64, 6, POS_C, C_FILL, "PSK31 %udB", (unsigned)db);
    }
}

static void ui_draw_input_freq(void)
{
    char str[10];
    char raw[8];
    for (uint8_t i = 0U; i < 8U; i++)
        raw[i] = (char)('0' + ((g_radio.freq / UI_DIGIT_PLACE[i]) % 10U));
    str[0] = raw[0]; str[1] = raw[1]; str[2] = raw[2];
    str[3] = raw[3]; str[4] = raw[4]; str[5] = raw[5];
    str[6] = '.';
    str[7] = raw[6]; str[8] = raw[7]; str[9] = '\0';
    PrintBiggestDigitsEx(64, 22, POS_C, C_FILL, "%s", str);
    if (((ui_now_ms / 400U) & 1U) == 0U) {
        uint8_t idx = g_radio.digit_idx & 7U;
        int16_t dx = (idx < 6U) ? (int16_t)(18 + idx * 11) : (int16_t)(18 + 66 + 4 + (idx - 6U) * 11);
        FillRect(dx, 24, 10, 1, C_FILL);
    }
}

static void ui_draw(int16_t level, uint16_t batt_mv)
{
    const Band *b = band_at(g_radio.band);
    ST7565_FillScreen(0x00U);
    if (!g_radio.free_input) ui_draw_smeter(level);
    if (g_radio.free_input) {
        PrintSmall(0, 6, "INPUT %s", FREE_MOD_NAMES[ui_free_mod()]);
    } else if (g_radio.free_mode) {
        PrintSmall(0, 6, "FREE %s", FREE_MOD_NAMES[ui_free_mod()]);
    } else if (b->mode == BAND_MODE_FM || b->mode == BAND_MODE_AIR) PrintSmall(0, 6, "%s", b->name);
    else if (b->mode == BAND_MODE_NFM) PrintSmall(0, 6, "%s NFM", b->name);
    else if (b->mode == BAND_MODE_AM) PrintSmall(0, 6, "%s %s", b->name, g_radio.sam ? "SAM" : "AM");
    else {
        const char *mn = band_mode_name(b->mode);
        if (g_radio.ssb_alt == 1U) mn = "CW";
        else if (g_radio.ssb_alt == 2U) mn = "RTTY";
        else if (g_radio.ssb_alt == 3U) mn = "PSK";
        PrintSmall(0, 6, "%s %s", b->name, mn);
    }
    if (ui_msg_until != 0U && ui_now_ms < ui_msg_until) PrintSmallEx(64, 6, POS_C, C_FILL, "%s", ui_msg);
    else if (ui_scanning) PrintSmallEx(64, 6, POS_C, C_FILL, "SCAN");
    else if (g_radio.muted) PrintSmallEx(64, 6, POS_C, C_FILL, "MUTE");
    else if (ui_squelch_closed) PrintSmallEx(64, 6, POS_C, C_FILL, "SQL");
    else if (ui_txt_mode != 0U) ui_draw_txt_details();
    else ui_draw_rds_af();
    if (ui_stereo) PrintSmallEx(128, 13, POS_R, C_FILL, "S V%d", (int)g_radio.volume);
    else PrintSmallEx(128, 13, POS_R, C_FILL, "V%d", (int)g_radio.volume);
    ui_draw_battery(batt_mv);
    if (batt_mv > 0U) {
        uint32_t tenths = ((uint32_t)batt_mv + 50UL) / 100UL;
        uint32_t whole = tenths / 10UL;
        char out[8];
        uint8_t oi = 0U;
        if (whole >= 10U) out[oi++] = (char)('0' + (whole / 10U) % 10U);
        out[oi++] = (char)('0' + whole % 10U);
        out[oi++] = '.';
        out[oi++] = (char)('0' + tenths % 10U);
        out[oi++] = 'V';
        out[oi] = '\0';
        PrintSmallEx(114, 6, POS_R, C_FILL, "%s", out);
    }
    if (g_radio.free_input) {
        ui_draw_input_freq();
    } else {
        char big[12], small[6];
        ui_fmt_freq_big(g_radio.freq, big);
        ui_fmt_freq_small(g_radio.freq, small);
        PrintBiggestDigitsEx(64, 22, POS_C, C_FILL, "%s", big);
        uint8_t w = ui_big_width(big);
        uint8_t sx = (uint8_t)(64U - (w >> 1) + w + 1U);
        PrintSmall(sx, 22, "%s", small);
    }
    ui_draw_rds();
    ui_draw_rt();
    ui_draw_text();
    ui_draw_scale();
    char st[10];
    char bw[16];
    ui_step_label(st);
    ui_bw_text(bw);
    if (g_radio.free_input) {
        PrintSmallEx(12, 60, POS_C, C_FILL, "< DGT");
        PrintSmallEx(40, 60, POS_C, C_FILL, "DGT >");
        PrintSmallEx(80, 60, POS_C, C_FILL, "BW %s", bw);
        PrintSmallEx(106, 60, POS_C, C_FILL, "DIRECT");
    } else {
        PrintSmallEx(12, 60, POS_C, C_FILL, "< BND");
        PrintSmallEx(45, 60, POS_C, C_FILL, "BND >");
        PrintSmallEx(80, 60, POS_C, C_FILL, "BW %s", bw);
        PrintSmallEx(128, 60, POS_R, C_FILL, "STP %s", st);
    }
    ST7565_Blit();
}

static void ui_switch_band(int dir, uint32_t t_ms)
{
    uint8_t count = bands_count();
    uint8_t old = g_radio.band;
    uint8_t nb = old;
    if (count > 1U) {
        if (dir > 0) nb = (uint8_t)((nb + 1U) % count);
        else nb = (nb == 0U) ? (uint8_t)(count - 1U) : (uint8_t)(nb - 1U);
    }
    g_radio.band = nb;
    const Band *b = band_at(nb);
    uint32_t f = g_radio.band_freq[nb];
    if (f < b->start_khz * 100U || f > b->end_khz * 100U) f = band_default_freq(nb);
    g_radio.freq = f;
    g_radio.band_freq[nb] = f;
    (void)ui_apply_all();
    state_mark_global(t_ms);
}

typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
    uint8_t prev;
    uint32_t down;
    bool long_done;
} UiButton;

static UiButton buttons[6];

static bool ui_do_scan(int8_t dir, uint32_t *t_ms, int16_t *level, uint16_t batt_mv)
{
    BandMode smode = ui_scan_mode();
    uint32_t min10, max10, step;
    if (g_radio.free_mode) {
        ui_free_bounds(ui_free_mod(), &min10, &max10);
        step = FREE_STEPS[ui_free_step()];
    } else {
        const Band *b = band_at(g_radio.band);
        min10 = b->start_khz * 100U;
        max10 = b->end_khz * 100U;
        step = b->step_khz * 100U;
    }
    if (step == 0U) step = 1U;
    uint32_t origin = g_radio.freq;
    uint32_t f = origin;
    uint32_t span = (max10 - min10) / step + 1U;
    uint32_t settle = 30U;
    if (smode == BAND_MODE_FM) settle = 50U;
    else if (smode == BAND_MODE_AIR || smode == BAND_MODE_NFM) settle = 30U;
    else if (smode == BAND_MODE_LSB || smode == BAND_MODE_USB) settle = 20U;
    ui_scanning = true;
    ui_found_scope = ui_scan_scope_now();
    ui_found_count = 0U;
    ui_found_cur = 0U;
    bool armed = false;
    bool abort = false;
    bool found = false;
    uint32_t last_found = origin;
    for (uint32_t n = 0U; n < span; n++) {
        int32_t nf = (int32_t)f + (int32_t)dir * (int32_t)step;
        if (nf > (int32_t)max10) nf = (int32_t)min10;
        else if (nf < (int32_t)min10) nf = (int32_t)max10;
        f = (uint32_t)nf;
        g_radio.freq = f;
        (void)ui_apply_tune();
        for (uint32_t w = 0U; w < settle; w++) {
            wait_ms_1();
            (*t_ms)++;
            ui_now_ms = *t_ms;
            ui_idle_ms = *t_ms;
            if ((USART1->ISR & USART_ISR_RXNE) != 0U) { abort = true; break; }
            bool any_low = false;
            for (uint8_t i = 0U; i < 6U; i++) {
                if (ui_read(buttons[i].port, buttons[i].pin) == 0U) any_low = true;
            }
            if (!armed) { if (!any_low) armed = true; }
            else if (any_low) { abort = true; break; }
        }
        if (abort) break;
        uint16_t q[7] = {0};
        bool ok = (smode == BAND_MODE_FM) ? tef6686_get_quality(q) : tef6686_get_quality_am(q);
        if (ok) {
            *level = (int16_t)q[1];
            if (smode == BAND_MODE_FM) ui_auto_bw_khz = (uint16_t)((q[5] + 5U) / 10U);
            if (ui_scan_is_station(q, (uint8_t)smode)) {
                found = true;
                last_found = f;
                ui_found_add(f);
                ui_draw(*level, batt_mv);
                for (uint32_t w = 0U; w < 1000U; w++) {
                    wait_ms_1();
                    (*t_ms)++;
                    ui_now_ms = *t_ms;
                    ui_idle_ms = *t_ms;
                    if ((USART1->ISR & USART_ISR_RXNE) != 0U) { abort = true; break; }
                    bool any_low = false;
                    for (uint8_t i = 0U; i < 6U; i++) {
                        if (ui_read(buttons[i].port, buttons[i].pin) == 0U) any_low = true;
                    }
                    if (!armed) { if (!any_low) armed = true; }
                    else if (any_low) { abort = true; break; }
                }
                if (abort) break;
            }
        }
        ui_draw(*level, batt_mv);
    }
    ui_scanning = false;
    ui_found_save();
    if (!abort && found) f = last_found;
    if (found || abort) {
        g_radio.freq = f;
        if (g_radio.free_mode) {
            g_radio.free_freq = f;
            state_mark_global(*t_ms);
        } else {
            g_radio.band_freq[g_radio.band] = f;
            state_mark_band(g_radio.band, *t_ms);
        }
    } else {
        g_radio.freq = origin;
        if (g_radio.free_mode) g_radio.free_freq = origin;
    }
    (void)ui_apply_all();
    for (uint8_t i = 0U; i < 6U; i++) {
        uint8_t v = ui_read(buttons[i].port, buttons[i].pin);
        buttons[i].prev = v;
        buttons[i].long_done = (v == 0U);
    }
    ui_draw(*level, batt_mv);
    return found;
}

#if ENABLE_MPX_SPECTRUM
static int16_t fft_re[256];
static int16_t fft_im[256];
static uint8_t mpx_lvls[128];
static int8_t mpx_samples[512];

static void mpx_fft256(void)
{
    for (uint16_t i = 1U, j = 0U; i < 256U; i++) {
        uint16_t bit = 128U;
        for (; (j & bit) != 0U; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            int16_t tr = fft_re[i]; fft_re[i] = fft_re[j]; fft_re[j] = tr;
            int16_t ti = fft_im[i]; fft_im[i] = fft_im[j]; fft_im[j] = ti;
        }
    }
    for (uint16_t len = 2U; len <= 256U; len <<= 1) {
        uint16_t half = (uint16_t)(len >> 1);
        uint16_t step = (uint16_t)(512U / len);
        for (uint16_t i = 0U; i < 256U; i = (uint16_t)(i + len)) {
            for (uint16_t j = 0U; j < half; j++) {
                uint16_t idx = (uint16_t)(j * step);
                int32_t wr = fft_cos[idx];
                int32_t wi = fft_sin[idx];
                int32_t ar = fft_re[i + j], ai = fft_im[i + j];
                int32_t br = fft_re[i + j + half], bi = fft_im[i + j + half];
                int32_t tr = (wr * br + wi * bi) >> 15;
                int32_t ti = (wr * bi - wi * br) >> 15;
                fft_re[i + j] = (int16_t)((ar + tr) >> 1);
                fft_im[i + j] = (int16_t)((ai + ti) >> 1);
                fft_re[i + j + half] = (int16_t)((ar - tr) >> 1);
                fft_im[i + j + half] = (int16_t)((ai - ti) >> 1);
            }
        }
    }
}

static uint32_t mpx_bin_power(uint16_t k)
{
    uint16_t m = (uint16_t)((256U - k) & 255U);
    int32_t er = (fft_re[k] + fft_re[m]) >> 1;
    int32_t ei = (fft_im[k] - fft_im[m]) >> 1;
    int32_t orr = (fft_im[k] + fft_im[m]) >> 1;
    int32_t oi = (fft_re[m] - fft_re[k]) >> 1;
    int32_t c = fft_cos[k];
    int32_t sn = fft_sin[k];
    int32_t re = er + ((c * orr + sn * oi) >> 15);
    int32_t im = ei + ((c * oi - sn * orr) >> 15);
    return (uint32_t)(re * re + im * im);
}

static void mpx_spectrum_draw(const int8_t *samples)
{
    int32_t mean = 0;
    for (uint16_t i = 0U; i < 512U; i++) mean += samples[i];
    mean >>= 9;
    for (uint16_t i = 0U; i < 256U; i++) {
        fft_re[i] = (int16_t)((int32_t)samples[2U * i] - mean);
        fft_im[i] = (int16_t)((int32_t)samples[2U * i + 1U] - mean);
    }
    mpx_fft256();
    int minl = 999, maxl = 0;
    for (uint16_t x = 0U; x < 128U; x++) {
        uint16_t b0 = (uint16_t)((x * 231U) / 128U);
        uint16_t b1 = (uint16_t)(((x + 1U) * 231U) / 128U);
        if (b1 <= b0) b1 = (uint16_t)(b0 + 1U);
        if (b1 > 231U) b1 = 231U;
        uint32_t mp = 0U;
        for (uint16_t b = b0; b < b1; b++) {
            uint32_t p = mpx_bin_power(b);
            if (p > mp) mp = p;
        }
        int bl = 0;
        uint32_t v = mp;
        while (v >= 2U) { v >>= 1; bl++; }
        int frac = 0;
        if (bl >= 2) { uint32_t top = mp >> (bl - 2); frac = (int)(top & 3U); }
        int lvl = bl * 4 + frac;
        mpx_lvls[x] = (uint8_t)(lvl > 255 ? 255 : lvl);
        if (lvl < minl) minl = lvl;
        if (lvl > maxl) maxl = lvl;
    }
    int range = maxl - minl;
    if (range < 8) range = 8;
    ST7565_FillScreen(0x00U);
    PrintSmall(2, 6, "MPX FM");
    char fs[12];
    ui_fmt_freq_big(g_radio.freq, fs);
    PrintSmallEx(126, 6, POS_R, C_FILL, "%s", fs);
    const int16_t base = 59;
    const int16_t maxh = 44;
    DrawHLine(0, base, 128, C_FILL);
    for (uint16_t x = 0U; x < 128U; x++) {
        int h = ((int)mpx_lvls[x] - minl) * maxh / range;
        if (h < 1) h = 1;
        if (h > maxh) h = maxh;
        FillRect((int16_t)x, (int16_t)(base - h), 1, (int16_t)h, C_FILL);
    }
    ST7565_Blit();
}

static void ui_do_spectrum(uint32_t *t_ms, int16_t *level, uint16_t batt_mv)
{
    if (band_at(g_radio.band)->mode != BAND_MODE_FM) return;
    if (!tef6686_mpx_start()) {
        ST7565_FillScreen(0x00U);
        PrintSmall(4, 20, "MPX START ERR");
        ST7565_Blit();
        for (uint32_t w = 0U; w < 1200U; w++) { wait_ms_1(); (*t_ms)++; }
        ui_draw(*level, batt_mv);
        return;
    }
    int8_t *samples = mpx_samples;
    bool armed = false;
    uint8_t fails = 0U;
    for (;;) {
        if ((USART1->ISR & USART_ISR_RXNE) != 0U) { (void)USART1->RDR; break; }
        bool any_low = false;
        for (uint8_t i = 0U; i < 6U; i++) {
            if (ui_read(buttons[i].port, buttons[i].pin) == 0U) any_low = true;
        }
        if (!armed) { if (!any_low) armed = true; }
        else if (any_low) break;
        if (tef6686_mpx_read(samples)) {
            fails = 0U;
            mpx_spectrum_draw(samples);
        } else {
            fails++;
            if (fails >= 20U) {
                ST7565_FillScreen(0x00U);
                PrintSmall(4, 20, "MPX READ ERR");
                ST7565_Blit();
                for (uint32_t w = 0U; w < 1200U; w++) { wait_ms_1(); (*t_ms)++; }
                break;
            }
            (void)tef6686_mpx_start();
        }
        wait_ms_1();
        (*t_ms)++;
    }
    (void)tef6686_mpx_stop();
    for (uint8_t i = 0U; i < 6U; i++) {
        uint8_t v = ui_read(buttons[i].port, buttons[i].pin);
        buttons[i].prev = v;
        buttons[i].long_done = (v == 0U);
    }
    ui_draw(*level, batt_mv);
}

#endif /* ENABLE_MPX_SPECTRUM */

static void ui_free_reapply(uint32_t t_ms)
{
    uint8_t m = ui_free_mod();
    uint32_t mn, mx;
    ui_free_bounds(m, &mn, &mx);
    if (g_radio.free_freq < mn || g_radio.free_freq > mx)
        g_radio.free_freq = ui_free_default(m);
    g_radio.freq = g_radio.free_freq;
    (void)ui_apply_all();
    state_mark_global(t_ms);
}

static uint8_t ui_free_group(void)
{
    uint8_t m = ui_free_mod();
    if (m == FREE_MOD_FM) return 1U;
    if (m == FREE_MOD_NFM || m == FREE_MOD_AIR) return 2U;
    return 0U;
}

static void ui_free_set_group(uint8_t grp, uint32_t t_ms)
{
    if (grp == 0U) {
        uint8_t m = ui_free_mod();
        if (m == FREE_MOD_FM || m == FREE_MOD_AIR || m == FREE_MOD_NFM) g_radio.free_mod = FREE_MOD_AM;
        g_radio.free_freq = 590000U;
    } else if (grp == 1U) {
        g_radio.free_mod = FREE_MOD_FM;
        g_radio.free_freq = 10480000U;
    } else {
        g_radio.free_mod = FREE_MOD_NFM;
        g_radio.free_freq = 14550000U;
    }
    g_radio.freq = g_radio.free_freq;
    (void)ui_apply_all();
    state_mark_global(t_ms);
}

static void ui_free_step_group(int8_t dir, uint32_t t_ms)
{
    uint8_t g = ui_free_group();
    if (dir > 0) g = (uint8_t)((g + 1U) % 3U);
    else g = (g == 0U) ? 2U : (uint8_t)(g - 1U);
    ui_free_set_group(g, t_ms);
}

static void ui_cycle_free_mod(int8_t dir, uint32_t t_ms)
{
    uint8_t m = ui_free_mod();
    if (dir > 0) m = (uint8_t)((m + 1U) % FREE_MOD_COUNT);
    else m = (m == 0U) ? (uint8_t)(FREE_MOD_COUNT - 1U) : (uint8_t)(m - 1U);
    g_radio.free_mod = m;
    ui_free_reapply(t_ms);
}

static void ui_toggle_free_mode(uint32_t t_ms)
{
    if (!g_radio.free_mode) {
        const Band *b = band_at(g_radio.band);
        if (b->mode == BAND_MODE_FM) g_radio.free_mod = FREE_MOD_FM;
        else if (b->mode == BAND_MODE_AIR) g_radio.free_mod = FREE_MOD_AIR;
        else if (b->mode == BAND_MODE_NFM) g_radio.free_mod = FREE_MOD_NFM;
        else if (b->mode == BAND_MODE_AM) g_radio.free_mod = g_radio.sam ? FREE_MOD_SAM : FREE_MOD_AM;
        else if (g_radio.ssb_alt == 1U) g_radio.free_mod = FREE_MOD_CW;
        else if (g_radio.ssb_alt == 2U) g_radio.free_mod = FREE_MOD_RTTY;
        else if (g_radio.ssb_alt == 3U) g_radio.free_mod = FREE_MOD_PSK;
        else g_radio.free_mod = (b->mode == BAND_MODE_USB) ? FREE_MOD_USB : FREE_MOD_LSB;
        g_radio.free_freq = g_radio.freq;
        uint32_t mn, mx;
        ui_free_bounds(ui_free_mod(), &mn, &mx);
        if (g_radio.free_freq < mn || g_radio.free_freq > mx)
            g_radio.free_freq = ui_free_default(ui_free_mod());
        g_radio.free_mode = true;
        g_radio.free_input = false;
        g_radio.freq = g_radio.free_freq;
    } else {
        uint32_t f = g_radio.freq;
        int found = -1;
        uint8_t count = bands_count();
        for (uint8_t i = 0U; i < count; i++) {
            const Band *bd = band_at(i);
            if (f >= bd->start_khz * 100U && f <= bd->end_khz * 100U) { found = (int)i; break; }
        }
        if (found >= 0) {
            g_radio.band = (uint8_t)found;
            g_radio.freq = f;
            g_radio.band_freq[g_radio.band] = f;
        } else {
            const Band *bd = band_at(g_radio.band);
            uint32_t bf = g_radio.band_freq[g_radio.band];
            if (bf < bd->start_khz * 100U || bf > bd->end_khz * 100U)
                bf = band_default_freq(g_radio.band);
            g_radio.band_freq[g_radio.band] = bf;
            g_radio.freq = bf;
        }
        g_radio.free_mode = false;
        g_radio.free_input = false;
    }
    (void)ui_apply_all();
    state_mark_global(t_ms);
}

static void ui_preset_save(uint32_t t_ms)
{
    uint8_t slot = 0U;
    bool have = false;
    uint32_t f; uint8_t b, bw, alt, fmod, fstep; bool sam, fmode, finput;
    for (uint8_t i = 0U; i < PRESET_SLOTS; i++) {
        if (!store_preset_get(i, &f, &b, &bw, &sam, &alt, &fmode, &finput, &fmod, &fstep)) {
            slot = i; have = true; break;
        }
    }
    if (!have) slot = (uint8_t)((ui_preset_cur + 1U) % PRESET_SLOTS);
    store_preset_set(slot, g_radio.freq, g_radio.band, g_radio.bw_idx, g_radio.sam, g_radio.ssb_alt,
                     g_radio.free_mode, g_radio.free_input, g_radio.free_mod, g_radio.free_step);
    ui_preset_cur = slot;
    char m[10];
    m[0] = 'S'; m[1] = 'A'; m[2] = 'V'; m[3] = 'E'; m[4] = ' '; m[5] = 'P';
    m[6] = (char)('1' + slot); m[7] = '\0';
    ui_set_msg(m, t_ms);
}

static int8_t ui_preset_find_current(void)
{
    uint32_t f; uint8_t b, bw, alt, fmod, fstep; bool sam, fmode, finput;
    for (uint8_t i = 0U; i < PRESET_SLOTS; i++) {
        if (!store_preset_get(i, &f, &b, &bw, &sam, &alt, &fmode, &finput, &fmod, &fstep)) continue;
        if (fmode != g_radio.free_mode) continue;
        if (fmode) {
            if (finput == g_radio.free_input && fmod == ui_free_mod() && f == g_radio.freq) return (int8_t)i;
        } else {
            if (b == g_radio.band && f == g_radio.freq) return (int8_t)i;
        }
    }
    return -1;
}

static void ui_preset_toggle(uint32_t t_ms)
{
    int8_t idx = ui_preset_find_current();
    if (idx >= 0) {
        store_preset_clear((uint8_t)idx);
        char m[10];
        m[0] = 'D'; m[1] = 'E'; m[2] = 'L'; m[3] = ' '; m[4] = 'P';
        m[5] = (char)('1' + (uint8_t)idx); m[6] = '\0';
        ui_set_msg(m, t_ms);
    } else {
        ui_preset_save(t_ms);
    }
}

static void ui_preset_recall(uint32_t t_ms)
{
    uint32_t f; uint8_t b, bw, alt, fmod, fstep; bool sam, fmode, finput;
    for (uint8_t n = 1U; n <= PRESET_SLOTS; n++) {
        uint8_t slot = (uint8_t)((ui_preset_cur + n) % PRESET_SLOTS);
        if (!store_preset_get(slot, &f, &b, &bw, &sam, &alt, &fmode, &finput, &fmod, &fstep)) continue;
        if (fmode) {
            if (fmod >= FREE_MOD_COUNT || fstep >= 12U) continue;
            uint32_t mn, mx;
            ui_free_bounds(fmod, &mn, &mx);
            if (f < mn || f > mx) continue;
            ui_preset_cur = slot;
            g_radio.free_mode = true;
            g_radio.free_input = finput;
            g_radio.free_mod = fmod;
            g_radio.free_step = fstep;
            g_radio.free_freq = f;
            g_radio.freq = f;
            g_radio.bw_idx = bw;
            (void)ui_apply_all();
            state_mark_global(t_ms);
        } else {
            if (b >= bands_count()) continue;
            const Band *bd = band_at(b);
            if (f < bd->start_khz * 100U || f > bd->end_khz * 100U) continue;
            ui_preset_cur = slot;
            g_radio.free_mode = false;
            g_radio.free_input = false;
            g_radio.band = b;
            g_radio.freq = f;
            g_radio.band_freq[b] = f;
            g_radio.bw_idx = bw;
            g_radio.sam = sam;
            g_radio.ssb_alt = alt;
            (void)ui_apply_all();
            state_mark_global(t_ms);
            state_mark_band(b, t_ms);
        }
        char m[8];
        m[0] = 'P';
        m[1] = (char)('1' + slot);
        m[2] = '\0';
        ui_set_msg(m, t_ms);
        return;
    }
}

static void ui_deemp_get(char *buf)
{
    if (g_radio.deemp_idx == 0U) { buf[0]='5'; buf[1]='0'; buf[2]='u'; buf[3]='\0'; }
    else if (g_radio.deemp_idx == 1U) { buf[0]='7'; buf[1]='5'; buf[2]='u'; buf[3]='\0'; }
    else { buf[0]='O'; buf[1]='f'; buf[2]='f'; buf[3]='\0'; }
}
static void ui_deemp_adj(int8_t dir)
{
    uint8_t v = (uint8_t)((g_radio.deemp_idx + 3U + (dir > 0 ? 1U : 2U)) % 3U);
    g_radio.deemp_idx = v;
    (void)tef6686_set_deemphasis(v == 0U ? 500U : v == 1U ? 750U : 0U);
    state_mark_global(ui_now_ms);
}
static void ui_bool_get(char *buf, bool v)
{
    if (v) { buf[0]='O'; buf[1]='n'; buf[2]='\0'; }
    else { buf[0]='O'; buf[1]='f'; buf[2]='f'; buf[3]='\0'; }
}
static void ui_soft_get(char *buf) { ui_bool_get(buf, g_radio.softmute_on); }
static void ui_soft_adj(int8_t dir) { (void)dir; g_radio.softmute_on = !g_radio.softmute_on; (void)tef6686_set_softmute(g_radio.softmute_on); (void)tef6686_set_softmute_am(g_radio.softmute_on); state_mark_global(ui_now_ms); }
static void ui_nb_get(char *buf)
{
    if (g_radio.nb_fm == 0U) { buf[0]='O'; buf[1]='f'; buf[2]='f'; buf[3]='\0'; }
    else { buf[0] = (char)('0' + g_radio.nb_fm); buf[1] = '\0'; }
}
static void ui_nb_adj(int8_t dir)
{
    uint8_t v = g_radio.nb_fm;
    if (dir > 0) v = (uint8_t)((v + 1U) % 6U);
    else v = (v == 0U) ? 5U : (uint8_t)(v - 1U);
    g_radio.nb_fm = v;
    (void)tef6686_set_noise_blanker(v);
    state_mark_global(ui_now_ms);
}
static void ui_nbam_get(char *buf)
{
    if (g_radio.nb_am == 0U) { buf[0]='O'; buf[1]='f'; buf[2]='f'; buf[3]='\0'; }
    else { buf[0] = (char)('0' + g_radio.nb_am); buf[1] = '\0'; }
}
static void ui_nbam_adj(int8_t dir)
{
    uint8_t v = g_radio.nb_am;
    if (dir > 0) v = (uint8_t)((v + 1U) % 6U);
    else v = (v == 0U) ? 5U : (uint8_t)(v - 1U);
    g_radio.nb_am = v;
    (void)tef6686_set_noise_blanker_am(v);
    state_mark_global(ui_now_ms);
}
static void ui_amcoch_get(char *buf)
{
    static const char *const names[4] = { "Off", "Low", "Med", "High" };
    uint8_t i = g_radio.am_coch; if (i > 3U) i = 0U;
    const char *s2 = names[i];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_amcoch_adj(int8_t dir)
{
    uint8_t v = g_radio.am_coch; if (v > 3U) v = 0U;
    v = (dir > 0) ? (uint8_t)((v + 1U) % 4U) : (uint8_t)((v == 0U) ? 3U : (v - 1U));
    g_radio.am_coch = v;
    (void)tef6686_set_am_cochannel(v);
    state_mark_global(ui_now_ms);
}
static void ui_squelch_get(char *buf)
{
    if (g_radio.squelch == 0U) { buf[0]='O'; buf[1]='f'; buf[2]='f'; buf[3]='\0'; }
    else { buf[0] = (char)('0' + g_radio.squelch); buf[1] = '\0'; }
}
static void ui_squelch_adj(int8_t dir)
{
    uint8_t v = g_radio.squelch;
    if (dir > 0) v = (uint8_t)((v + 1U) % 6U);
    else v = (v == 0U) ? 5U : (uint8_t)(v - 1U);
    g_radio.squelch = v;
    if (v == 0U) { ui_squelch_closed = false; ui_apply_mute(); }
    state_mark_global(ui_now_ms);
}
static void ui_scan_thr_get(char *buf)
{
    uint8_t v = g_radio.scan_thr;
    if (v < 1U || v > 15U) v = 3U;
    uint8_t n = 0U;
    if (v >= 10U) buf[n++] = '1';
    buf[n++] = (char)('0' + (v % 10U));
    buf[n] = '\0';
}
static void ui_scan_thr_adj(int8_t dir)
{
    uint8_t v = g_radio.scan_thr;
    if (v < 1U || v > 15U) v = 3U;
    if (dir > 0) v = (uint8_t)((v % 15U) + 1U);
    else v = (v == 1U) ? 15U : (uint8_t)(v - 1U);
    g_radio.scan_thr = v;
    state_mark_global(ui_now_ms);
}
static void ui_fmagc_get(char *buf)
{
    static const char *const names[4] = { "60", "80", "92", "100" };
    const char *s2 = names[g_radio.fm_agc_idx & 3U];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_fmagc_adj(int8_t dir)
{
    uint8_t v = g_radio.fm_agc_idx & 3U;
    v = (dir > 0) ? (uint8_t)((v + 1U) & 3U) : (uint8_t)((v + 3U) & 3U);
    g_radio.fm_agc_idx = v;
    (void)tef6686_set_fm_agc(FM_AGC_VALUES[v]);
    state_mark_global(ui_now_ms);
}
static void ui_amagc_get(char *buf)
{
    static const char *const names[3] = { "60", "80", "100" };
    uint8_t i = g_radio.am_agc_idx; if (i > 2U) i = 2U;
    const char *s2 = names[i];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_amagc_adj(int8_t dir)
{
    uint8_t v = g_radio.am_agc_idx; if (v > 2U) v = 2U;
    v = (dir > 0) ? (uint8_t)((v + 1U) % 3U) : (uint8_t)((v == 0U) ? 2U : (v - 1U));
    g_radio.am_agc_idx = v;
    (void)tef6686_set_am_agc(AM_AGC_VALUES[v]);
    state_mark_global(ui_now_ms);
}
static void ui_hc_get(char *buf)
{
    static const char *const names[6] = { "Off", "3k", "5k", "8k", "10k", "15k" };
    uint8_t i = g_radio.highcut_idx; if (i > 5U) i = 0U;
    const char *s2 = names[i];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_hc_adj(int8_t dir)
{
    uint8_t v = g_radio.highcut_idx; if (v > 5U) v = 0U;
    v = (dir > 0) ? (uint8_t)((v + 1U) % 6U) : (uint8_t)((v == 0U) ? 5U : (v - 1U));
    g_radio.highcut_idx = v;
    (void)tef6686_set_highcut(v != 0U, v ? HIGHCUT_HZ[v] : 4000U);
    state_mark_global(ui_now_ms);
}
static void ui_mono_get(char *buf) { ui_bool_get(buf, g_radio.mono); }
static void ui_mono_adj(int8_t dir) { (void)dir; g_radio.mono = !g_radio.mono; (void)tef6686_set_mono(g_radio.mono); state_mark_global(ui_now_ms); }
static void ui_stereo_get(char *buf)
{
    static const char *const names[4] = { "Off", "Low", "Med", "High" };
    const char *s2 = names[g_radio.stereo_idx & 3U];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_stereo_adj(int8_t dir)
{
    uint8_t v = g_radio.stereo_idx & 3U;
    v = (dir > 0) ? (uint8_t)((v + 1U) & 3U) : (uint8_t)((v + 3U) & 3U);
    g_radio.stereo_idx = v;
    (void)tef6686_set_stereo_thr(v);
    state_mark_global(ui_now_ms);
}
static void ui_fmsi_get(char *buf) { ui_bool_get(buf, g_radio.fmsi); }
static void ui_fmsi_adj(int8_t dir) { (void)dir; g_radio.fmsi = !g_radio.fmsi; (void)tef6686_set_fmsi(g_radio.fmsi); (void)tef6686_set_stereo_thr(g_radio.stereo_idx); state_mark_global(ui_now_ms); }
static void ui_bl_get(char *buf)
{
    static const char *const names[4] = { "10s", "30s", "60s", "120s" };
    const char *s2 = names[g_radio.bl_timeout_idx & 3U];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_bl_adj(int8_t dir)
{
    uint8_t v = g_radio.bl_timeout_idx & 3U;
    v = (dir > 0) ? (uint8_t)((v + 1U) & 3U) : (uint8_t)((v + 3U) & 3U);
    g_radio.bl_timeout_idx = v;
    ui_idle_ms = ui_now_ms;
    state_mark_global(ui_now_ms);
}
static void ui_bright_get(char *buf)
{
    uint8_t v = g_radio.brightness;
    if (v < 1U || v > 10U) v = 5U;
    uint8_t n = 0U;
    if (v >= 10U) buf[n++] = '1';
    buf[n++] = (char)('0' + (v % 10U));
    buf[n++] = '0';
    buf[n++] = '%';
    buf[n] = '\0';
}
static void ui_bright_adj(int8_t dir)
{
    uint8_t v = g_radio.brightness;
    if (v < 1U || v > 10U) v = 5U;
    if (dir > 0) v = (uint8_t)((v % 10U) + 1U);
    else v = (v == 1U) ? 10U : (uint8_t)(v - 1U);
    g_radio.brightness = v;
    ST7565_SetBacklightLevel(v);
    state_mark_global(ui_now_ms);
}
static void ui_cwpitch_get(char *buf)
{
    uint8_t v = g_radio.cw_pitch_idx;
    if (v > 6U) v = 3U;
    uint16_t hz = (uint16_t)(400U + (uint16_t)v * 100U);
    char tmp[8];
    ui_u32_str(hz, tmp);
    uint8_t n = 0U; while (tmp[n]) { buf[n] = tmp[n]; n++; } buf[n] = '\0';
}
static void ui_cwpitch_adj(int8_t dir)
{
    uint8_t v = g_radio.cw_pitch_idx;
    if (v > 6U) v = 3U;
    v = (dir > 0) ? (uint8_t)((v + 1U) % 7U) : (uint8_t)((v + 6U) % 7U);
    g_radio.cw_pitch_idx = v;
    (void)ui_apply_all();
    state_mark_global(ui_now_ms);
}
static void ui_rttymode_get(char *buf)
{
    static const char *const names[3] = { "45/170", "50/450", "75/170" };
    const char *s2 = names[g_radio.rtty_mode > 2U ? 0U : g_radio.rtty_mode];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_rttymode_adj(int8_t dir)
{
    uint8_t v = g_radio.rtty_mode;
    if (v > 2U) v = 0U;
    v = (dir > 0) ? (uint8_t)((v + 1U) % 3U) : (uint8_t)((v + 2U) % 3U);
    g_radio.rtty_mode = v;
    (void)ui_apply_all();
    state_mark_global(ui_now_ms);
}
static void ui_cwnarrow_get(char *buf) { ui_bool_get(buf, g_radio.cw_narrow); }
static void ui_cwnarrow_adj(int8_t dir)
{
    (void)dir;
    g_radio.cw_narrow = !g_radio.cw_narrow;
    state_mark_global(ui_now_ms);
}
static void ui_samside_get(char *buf)
{
    static const char *const names[3] = { "Both", "Upper", "Lower" };
    const char *s2 = names[g_radio.sam_side > 2U ? 0U : g_radio.sam_side];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_samside_adj(int8_t dir)
{
    uint8_t v = g_radio.sam_side;
    if (v > 2U) v = 0U;
    v = (dir > 0) ? (uint8_t)((v + 1U) % 3U) : (uint8_t)((v + 2U) % 3U);
    g_radio.sam_side = v;
    (void)ui_apply_all();
    state_mark_global(ui_now_ms);
}
static void ui_air833_get(char *buf) { ui_bool_get(buf, g_radio.air833); }
static void ui_air833_adj(int8_t dir)
{
    (void)dir;
    g_radio.air833 = !g_radio.air833;
    state_mark_global(ui_now_ms);
}
static void ui_contrast_get(char *buf)
{
    if (g_radio.contrast >= 10U) { buf[0] = (char)('0' + g_radio.contrast / 10U); buf[1] = (char)('0' + g_radio.contrast % 10U); buf[2] = '\0'; }
    else { buf[0] = (char)('0' + g_radio.contrast); buf[1] = '\0'; }
}
static void ui_contrast_adj(int8_t dir)
{
    int v = (int)g_radio.contrast + (dir > 0 ? 1 : -1);
    if (v < 0) v = 15;
    if (v > 15) v = 0;
    g_radio.contrast = (uint8_t)v;
    ST7565_SetContrast(g_radio.contrast);
    state_mark_global(ui_now_ms);
}

typedef struct { const char *name; void (*get)(char *); void (*adj)(int8_t); } UiMenuItem;
static const UiMenuItem UI_MENU[] = {
    { "Deemphasis", ui_deemp_get, ui_deemp_adj },
    { "Softmute", ui_soft_get, ui_soft_adj },
    { "NB FM", ui_nb_get, ui_nb_adj },
    { "NB AM", ui_nbam_get, ui_nbam_adj },
    { "AM CoCh", ui_amcoch_get, ui_amcoch_adj },
    { "Stereo thr", ui_stereo_get, ui_stereo_adj },
    { "FMSI", ui_fmsi_get, ui_fmsi_adj },
    { "Squelch", ui_squelch_get, ui_squelch_adj },
    { "Scan thr", ui_scan_thr_get, ui_scan_thr_adj },
    { "FM AGC", ui_fmagc_get, ui_fmagc_adj },
    { "AM AGC", ui_amagc_get, ui_amagc_adj },
    { "Highcut", ui_hc_get, ui_hc_adj },
    { "Mono/Stereo", ui_mono_get, ui_mono_adj },
    { "CW pitch", ui_cwpitch_get, ui_cwpitch_adj },
    { "RTTY mode", ui_rttymode_get, ui_rttymode_adj },
    { "CW filt", ui_cwnarrow_get, ui_cwnarrow_adj },
    { "SAM side", ui_samside_get, ui_samside_adj },
    { "AIR 8.33", ui_air833_get, ui_air833_adj },
    { "Contrast", ui_contrast_get, ui_contrast_adj },
    { "Bright", ui_bright_get, ui_bright_adj },
    { "Backlight", ui_bl_get, ui_bl_adj },
};
#define UI_MENU_COUNT ((uint8_t)(sizeof(UI_MENU) / sizeof(UI_MENU[0])))
static uint8_t ui_menu_idx;

#define UI_MENU_ROWS 4U
static void ui_menu_draw(void)
{
    ST7565_FillScreen(0x00U);
    PrintSmall(2, 6, "SETTINGS");
    DrawHLine(0, 9, 128, C_FILL);
    uint8_t offset = 0U;
    if (UI_MENU_COUNT > UI_MENU_ROWS) {
        if (ui_menu_idx >= UI_MENU_ROWS) offset = (uint8_t)(ui_menu_idx - (UI_MENU_ROWS - 1U));
        if (offset > UI_MENU_COUNT - UI_MENU_ROWS) offset = (uint8_t)(UI_MENU_COUNT - UI_MENU_ROWS);
    }
    for (uint8_t row = 0U; row < UI_MENU_ROWS; row++) {
        uint8_t idx = (uint8_t)(offset + row);
        if (idx >= UI_MENU_COUNT) break;
        uint8_t row_y = (uint8_t)(12U + row * 11U);
        uint8_t base = (uint8_t)(row_y + 7U);
        PrintSmall(3, base, "%s", UI_MENU[idx].name);
        char val[12];
        UI_MENU[idx].get(val);
        PrintSmallEx(122, base, POS_R, C_FILL, "%s", val);
        if (idx == ui_menu_idx) FillRect(0, row_y, 128, 10, C_INVERT);
    }
    if (UI_MENU_COUNT > UI_MENU_ROWS) {
        DrawVLine(126, 12, 44, C_FILL);
        uint8_t sy = (uint8_t)(12U + ((uint16_t)offset * 44U) / (UI_MENU_COUNT - UI_MENU_ROWS));
        FillRect(125, sy, 3, 3, C_FILL);
    }
    ST7565_Blit();
}

static void ui_do_menu(uint32_t *t_ms, int16_t *level, uint16_t batt_mv)
{
    uint8_t p1 = (uint8_t)((ui_read(GPIOB,12U) << 1) | ui_read(GPIOB,13U));
    uint8_t p2 = (uint8_t)((ui_read(GPIOA,8U) << 1) | ui_read(GPIOB,15U));
    uint8_t b14 = ui_read(GPIOB,14U);
    uint32_t b14_down = 0U;
    int8_t acc1 = 0, acc2 = 0;
    bool redraw = true;
    for (;;) {
        if (redraw) { ui_menu_draw(); redraw = false; }
        wait_ms_1();
        (*t_ms)++;
        ui_now_ms = *t_ms;
        ui_idle_ms = *t_ms;
        if ((USART1->ISR & USART_ISR_RXNE) != 0U) { (void)USART1->RDR; break; }
        uint8_t n1 = (uint8_t)((ui_read(GPIOB,12U) << 1) | ui_read(GPIOB,13U));
        if (n1 != p1) {
            ui_idle_ms = *t_ms;
            acc1 = (int8_t)(acc1 + enc_table[(p1 << 2) | n1]);
            p1 = n1;
            if (acc1 >= 4 || acc1 <= -4) {
                int32_t dir = (acc1 > 0) ? 1 : -1;
                acc1 = (int8_t)(acc1 - dir * 4);
                if (dir > 0) ui_menu_idx = (uint8_t)((ui_menu_idx + 1U) % UI_MENU_COUNT);
                else ui_menu_idx = (ui_menu_idx == 0U) ? (uint8_t)(UI_MENU_COUNT - 1U) : (uint8_t)(ui_menu_idx - 1U);
                redraw = true;
            }
        }
        uint8_t n2 = (uint8_t)((ui_read(GPIOA,8U) << 1) | ui_read(GPIOB,15U));
        if (n2 != p2) {
            ui_idle_ms = *t_ms;
            acc2 = (int8_t)(acc2 + enc_table[(p2 << 2) | n2]);
            p2 = n2;
            if (acc2 >= 4 || acc2 <= -4) {
                int32_t dir = (acc2 > 0) ? 1 : -1;
                acc2 = (int8_t)(acc2 - dir * 4);
                UI_MENU[ui_menu_idx].adj((int8_t)dir);
                redraw = true;
            }
        }
        uint8_t nb14 = ui_read(GPIOB,14U);
        if (nb14 != b14) {
            b14 = nb14;
            if (nb14 == 0U) b14_down = *t_ms;
            else if (*t_ms - b14_down >= 20U) break;
        }
        state_poll(*t_ms);
    }
    for (uint8_t i = 0U; i < 6U; i++) {
        uint8_t v = ui_read(buttons[i].port, buttons[i].pin);
        buttons[i].prev = v;
        buttons[i].long_done = (v == 0U);
    }
    state_poll(*t_ms + 1000U);
    ui_draw(*level, batt_mv);
}

static void ui_tmode_get(char *buf)
{
    const char *s2 = g_radio.free_input ? "Input" : (g_radio.free_mode ? "Free" : "Band");
    uint8_t n = 0U;
    while (s2[n] != '\0') { buf[n] = s2[n]; n++; }
    buf[n] = '\0';
}
static void ui_tmode_adj(int8_t dir)
{
    if (dir > 0) {
        if (!g_radio.free_mode) {
            ui_toggle_free_mode(ui_now_ms);
        } else if (!g_radio.free_input) {
            g_radio.free_input = true;
            g_radio.digit_idx = 2U;
            state_mark_global(ui_now_ms);
        } else {
            g_radio.free_input = false;
            ui_toggle_free_mode(ui_now_ms);
        }
    } else {
        if (!g_radio.free_mode) {
            ui_toggle_free_mode(ui_now_ms);
            g_radio.free_input = true;
            g_radio.digit_idx = 2U;
            state_mark_global(ui_now_ms);
        } else if (g_radio.free_input) {
            g_radio.free_input = false;
            state_mark_global(ui_now_ms);
        } else {
            ui_toggle_free_mode(ui_now_ms);
        }
    }
}
static void ui_tmod_get(char *buf)
{
    const char *s2 = FREE_MOD_NAMES[ui_free_mod()];
    uint8_t n = 0U;
    while (s2[n] != '\0') { buf[n] = s2[n]; n++; }
    buf[n] = '\0';
}
static void ui_tmod_adj(int8_t dir) { ui_cycle_free_mod(dir, ui_now_ms); }
static void ui_tstep_get(char *buf)
{
    const char *s2 = FREE_STEP_NAMES[ui_free_step()];
    uint8_t n = 0U;
    while (s2[n] != '\0') { buf[n] = s2[n]; n++; }
    buf[n] = '\0';
}
static void ui_tstep_adj(int8_t dir)
{
    uint8_t v = ui_free_step();
    if (dir > 0) v = (uint8_t)((v + 1U) % 12U);
    else v = (v == 0U) ? 11U : (uint8_t)(v - 1U);
    g_radio.free_step = v;
    state_mark_global(ui_now_ms);
}

static void ui_found_get(char *buf)
{
    if (ui_found_count == 0U) { buf[0] = '-'; buf[1] = '\0'; return; }
    char t1[8], t2[8];
    ui_u32_str((uint32_t)ui_found_cur + 1U, t1);
    ui_u32_str((uint32_t)ui_found_count, t2);
    uint8_t n = 0U;
    for (uint8_t i = 0U; t1[i]; i++) buf[n++] = t1[i];
    buf[n++] = '/';
    for (uint8_t i = 0U; t2[i]; i++) buf[n++] = t2[i];
    buf[n] = '\0';
}

static void ui_found_adj(int8_t dir)
{
    if (ui_found_scope != ui_scan_scope_now()) {
        ui_found_scope = ui_scan_scope_now();
        ui_found_count = 0U;
        ui_found_cur = 0U;
    }
    if (ui_found_count == 0U) return;
    if (dir > 0) ui_found_cur = (uint8_t)((ui_found_cur + 1U) % ui_found_count);
    else ui_found_cur = (ui_found_cur == 0U) ? (uint8_t)(ui_found_count - 1U) : (uint8_t)(ui_found_cur - 1U);
    uint32_t f = ui_found_freq[ui_found_cur];
    g_radio.freq = f;
    if (g_radio.free_mode) {
        g_radio.free_freq = f;
        state_mark_global(ui_now_ms);
    } else {
        g_radio.band_freq[g_radio.band] = f;
        state_mark_band(g_radio.band, ui_now_ms);
    }
    (void)ui_apply_all();
}

static uint16_t ui_cw_search(void)
{
    uint32_t best = 0U;
    uint16_t best_hz = 0U;
    for (uint16_t hz = 300U; hz <= 1300U; hz += 100U) {
        if (!tef6686_set_tone_step(hz, false)) return 0U;
        for (uint8_t k = 0U; k < 5U; k++) wait_ms_1();
        uint32_t top = 0U;
        for (uint8_t k = 0U; k < 30U; k++) {
            wait_ms_1();
            int16_t re = 0, im = 0;
            if (tef6686_read_tone(&re, &im)) {
                uint32_t mag = (uint32_t)(ui_abs32(re) + ui_abs32(im));
                if (mag > top) top = mag;
            }
        }
        if (top > best) { best = top; best_hz = hz; }
    }
    if (best < 1500U || best_hz == 0U) return 0U;
    if (!tef6686_set_tone_step(best_hz, false)) return 0U;
    wait_ms_1(); wait_ms_1();
    int32_t ratio_sum = 0; uint8_t n = 0U;
    int16_t pi = 0, pq = 0; bool have = false;
    for (uint8_t k = 0U; k < 80U && n < 12U; k++) {
        wait_ms_1();
        int16_t ri = 0, rq = 0;
        if (!tef6686_read_tone(&ri, &rq)) continue;
        if (have) {
            int32_t ii = ri >> 3, qq = rq >> 3, pii = pi >> 3, pqq = pq >> 3;
            int32_t dot = ii * pii + qq * pqq;
            int32_t cross = qq * pii - ii * pqq;
            if (dot > 1000) { ratio_sum += (cross * 1000) / dot; n++; }
        }
        pi = ri; pq = rq; have = true;
    }
    int32_t res = 0;
    if (n) res = (ratio_sum / (int32_t)n) * 159 / 1000;
    int32_t tone = (int32_t)best_hz + res;
    if (tone < 300) tone = 300;
    if (tone > 1400) tone = 1400;
    return (uint16_t)tone;
}
static void ui_zero_get(char *buf) { buf[0] = '-'; buf[1] = '\0'; }
static void ui_zero_adj(int8_t dir)
{
    (void)dir;
    uint8_t m = ui_txt_mode_now();
    if (m == 0U) return;
    uint16_t tone = ui_cw_search();
    if (tone == 0U) return;
    int32_t ref = (m == 1U) ? (int32_t)(400U + (uint16_t)(g_radio.cw_pitch_idx % 7U) * 100U) : 1000;
    int32_t df10 = ((int32_t)tone - ref) / 10;
    if (df10 == 0) return;
    int32_t nf = (int32_t)g_radio.freq + df10;
    if (nf < 1) nf = 1;
    g_radio.freq = (uint32_t)nf;
    if (g_radio.free_mode) { g_radio.free_freq = (uint32_t)nf; state_mark_global(ui_now_ms); }
    else { g_radio.band_freq[g_radio.band] = (uint32_t)nf; state_mark_band(g_radio.band, ui_now_ms); }
    (void)ui_apply_all();
}

static const UiMenuItem UI_TUNE_MENU[] = {
    { "Mode",  ui_tmode_get, ui_tmode_adj },
    { "Mod",   ui_tmod_get,  ui_tmod_adj  },
    { "Step",  ui_tstep_get, ui_tstep_adj },
    { "Found", ui_found_get, ui_found_adj },
    { "Zero",  ui_zero_get,  ui_zero_adj  },
};
#define UI_TUNE_MENU_COUNT ((uint8_t)(sizeof(UI_TUNE_MENU) / sizeof(UI_TUNE_MENU[0])))
static uint8_t ui_tune_menu_idx;

static void ui_tune_menu_draw(void)
{
    ST7565_FillScreen(0x00U);
    PrintSmall(2, 6, "TUNE");
    DrawHLine(0, 9, 128, C_FILL);
    for (uint8_t i = 0U; i < UI_TUNE_MENU_COUNT; i++) {
        uint8_t row_y = (uint8_t)(12U + i * 11U);
        uint8_t base = (uint8_t)(row_y + 7U);
        PrintSmall(3, base, "%s", UI_TUNE_MENU[i].name);
        char val[12];
        UI_TUNE_MENU[i].get(val);
        PrintSmallEx(122, base, POS_R, C_FILL, "%s", val);
        if (i == ui_tune_menu_idx) FillRect(0, row_y, 128, 10, C_INVERT);
    }
    ST7565_Blit();
}

static void ui_do_tune_menu(uint32_t *t_ms, int16_t *level, uint16_t batt_mv)
{
    uint8_t p1 = (uint8_t)((ui_read(GPIOB,12U) << 1) | ui_read(GPIOB,13U));
    uint8_t p2 = (uint8_t)((ui_read(GPIOA,8U) << 1) | ui_read(GPIOB,15U));
    uint8_t b14 = ui_read(GPIOB,14U);
    uint32_t b14_down = 0U;
    int8_t acc1 = 0, acc2 = 0;
    bool redraw = true;
    for (;;) {
        if (redraw) { ui_tune_menu_draw(); redraw = false; }
        wait_ms_1();
        (*t_ms)++;
        ui_now_ms = *t_ms;
        ui_idle_ms = *t_ms;
        if ((USART1->ISR & USART_ISR_RXNE) != 0U) { (void)USART1->RDR; break; }
        uint8_t n1 = (uint8_t)((ui_read(GPIOB,12U) << 1) | ui_read(GPIOB,13U));
        if (n1 != p1) {
            ui_idle_ms = *t_ms;
            acc1 = (int8_t)(acc1 + enc_table[(p1 << 2) | n1]);
            p1 = n1;
            if (acc1 >= 4 || acc1 <= -4) {
                int32_t dir = (acc1 > 0) ? 1 : -1;
                acc1 = (int8_t)(acc1 - dir * 4);
                if (dir > 0) ui_tune_menu_idx = (uint8_t)((ui_tune_menu_idx + 1U) % UI_TUNE_MENU_COUNT);
                else ui_tune_menu_idx = (ui_tune_menu_idx == 0U) ? (uint8_t)(UI_TUNE_MENU_COUNT - 1U) : (uint8_t)(ui_tune_menu_idx - 1U);
                redraw = true;
            }
        }
        uint8_t n2 = (uint8_t)((ui_read(GPIOA,8U) << 1) | ui_read(GPIOB,15U));
        if (n2 != p2) {
            ui_idle_ms = *t_ms;
            acc2 = (int8_t)(acc2 + enc_table[(p2 << 2) | n2]);
            p2 = n2;
            if (acc2 >= 4 || acc2 <= -4) {
                int32_t dir = (acc2 > 0) ? 1 : -1;
                acc2 = (int8_t)(acc2 - dir * 4);
                UI_TUNE_MENU[ui_tune_menu_idx].adj((int8_t)dir);
                redraw = true;
            }
        }
        uint8_t nb14 = ui_read(GPIOB,14U);
        if (nb14 != b14) {
            b14 = nb14;
            if (nb14 == 0U) b14_down = *t_ms;
            else if (*t_ms - b14_down >= 20U) break;
        }
        state_poll(*t_ms);
    }
    for (uint8_t i = 0U; i < 6U; i++) {
        uint8_t v = ui_read(buttons[i].port, buttons[i].pin);
        buttons[i].prev = v;
        buttons[i].long_done = (v == 0U);
    }
    state_poll(*t_ms + 1000U);
    ui_draw(*level, batt_mv);
}

static bool ui_update_squelch(bool ok, const uint16_t q[7])
{
    bool closed = false;
    if (g_radio.squelch > 0U && g_radio.squelch <= 5U && ok) {
        int16_t level = (int16_t)q[1];
        uint16_t noise = q[2];
        uint16_t co = q[3];
        int lvl_thr = (int)g_radio.squelch * 60;
        int noise_lim = 360 - (int)g_radio.squelch * 30;
        closed = !(level > lvl_thr && (int)noise < noise_lim && co < 320U);
    }
    if (closed != ui_squelch_closed) {
        ui_squelch_closed = closed;
        ui_apply_mute();
        return true;
    }
    return false;
}

static void cmd_ui(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN;
    ui_input_pu(GPIOB, 12U); ui_input_pu(GPIOB, 13U); /* encoder 1: freq */
    ui_input_pu(GPIOA, 8U);  ui_input_pu(GPIOB, 15U); /* encoder 2: volume */
    ui_input_pu(GPIOB, 14U); ui_input_pu(GPIOA, 11U); /* encoder push buttons */
    ui_input_pu(GPIOA, 15U); ui_input_pu(GPIOB, 3U);  /* PREV / NEXT */
    ui_input_pu(GPIOB, 4U);  ui_input_pu(GPIOB, 5U);  /* BW / STEP */
    ST7565_Init();
    ST7565_SetBacklight(true);
    ui_backlight_on = true;
    ui_idle_ms = 0U;
    ui_squelch_closed = false;
    adc_init_hw();
    adc_pin_analog(GPIOA, 0U);
    state_init();
    ui_found_load();
    ST7565_SetContrast(g_radio.contrast);
    ST7565_SetBacklightLevel(g_radio.brightness);
    tef6686_bus_init();
    if (tef6686_get_state() < 2) (void)tef6686_full_init();
    ui_apply_mute();
    (void)tef6686_set_volume((int16_t)g_radio.volume);
    (void)ui_apply_all();
    int16_t level = 0;
    uint16_t batt_mv = ui_batt_mv();
    uint8_t p1 = (uint8_t)((ui_read(GPIOB,12U) << 1) | ui_read(GPIOB,13U));
    uint8_t p2 = (uint8_t)((ui_read(GPIOA,8U) << 1) | ui_read(GPIOB,15U));
    static const uint8_t bports[6] = { 1U, 0U, 0U, 1U, 1U, 1U };
    static const uint8_t bpins[6] = { 14U, 11U, 15U, 3U, 4U, 5U };
    for (uint8_t i = 0U; i < 6U; i++) {
        buttons[i].port = bports[i] ? GPIOB : GPIOA;
        buttons[i].pin = bpins[i];
        buttons[i].prev = ui_read(buttons[i].port, buttons[i].pin);
        buttons[i].down = 0U;
        buttons[i].long_done = false;
    }
    int8_t acc1 = 0, acc2 = 0;
    uint32_t t_ms = 0U, lvl_ms = 0U, rds_ms = 0U, rt_ms = 0U, sam_ms = 0U;
    while ((USART1->ISR & USART_ISR_RXNE) != 0U) (void)USART1->RDR;
    systick_init_ms();
    ui_draw(level, batt_mv);
    for (;;) {
        wait_ms_1();
        t_ms++;
        ui_now_ms = t_ms;
        if ((USART1->ISR & USART_ISR_RXNE) != 0U) { (void)USART1->RDR; break; }
        bool changed = false;
        uint32_t timeout_ms = 10000U;
        if (g_radio.bl_timeout_idx == 1U) timeout_ms = 30000U;
        else if (g_radio.bl_timeout_idx == 2U) timeout_ms = 60000U;
        else if (g_radio.bl_timeout_idx == 3U) timeout_ms = 120000U;
        if (ui_backlight_on && (t_ms - ui_idle_ms) >= timeout_ms) {
            ST7565_SetBacklight(false);
            ui_backlight_on = false;
        }
        if (!ui_backlight_on) {
            uint8_t wn1 = (uint8_t)((ui_read(GPIOB,12U) << 1) | ui_read(GPIOB,13U));
            uint8_t wn2 = (uint8_t)((ui_read(GPIOA,8U) << 1) | ui_read(GPIOB,15U));
            bool any_low = false;
            for (uint8_t i = 0U; i < 6U; i++)
                if (ui_read(buttons[i].port, buttons[i].pin) == 0U) any_low = true;
            if (any_low || wn1 != p1 || wn2 != p2) {
                ST7565_SetBacklight(true);
                ui_backlight_on = true;
                ui_idle_ms = t_ms;
                lvl_ms = t_ms - 500U;
                batt_mv = ui_batt_mv();
                ui_draw(level, batt_mv);
                p1 = wn1; p2 = wn2;
                for (uint8_t i = 0U; i < 6U; i++) {
                    uint8_t v = ui_read(buttons[i].port, buttons[i].pin);
                    buttons[i].prev = v;
                    buttons[i].long_done = (v == 0U);
                }
                continue;
            }
        }
        if (ui_msg_until != 0U && t_ms >= ui_msg_until) { ui_msg_until = 0U; changed = true; }
        uint8_t n1 = (uint8_t)((ui_read(GPIOB,12U) << 1) | ui_read(GPIOB,13U));
        if (n1 != p1) {
            ui_idle_ms = t_ms;
            acc1 = (int8_t)(acc1 + enc_table[(p1 << 2) | n1]);
            p1 = n1;
            if (acc1 >= 4 || acc1 <= -4) {
                int32_t dir = (acc1 > 0) ? 1 : -1;
                acc1 = (int8_t)(acc1 - dir * 4);
                uint32_t min10, max10;
                if (g_radio.free_mode) {
                    ui_free_bounds(ui_free_mod(), &min10, &max10);
                } else {
                    const Band *b = band_at(g_radio.band);
                    min10 = b->start_khz * 100U;
                    max10 = b->end_khz * 100U;
                }
                if (g_radio.free_input) {
                    uint32_t place = UI_DIGIT_PLACE[g_radio.digit_idx & 7U];
                    int32_t nf = (int32_t)g_radio.freq + (int32_t)dir * (int32_t)place;
                    if (nf >= (int32_t)min10 && nf <= (int32_t)max10) {
                        g_radio.freq = (uint32_t)nf;
                        g_radio.free_freq = (uint32_t)nf;
                        (void)ui_apply_all();
                        state_mark_global(t_ms);
                        changed = true;
                    }
                } else {
                    uint32_t step = ui_step10();
                    int32_t f;
                    if (ui_air833_active()) {
                        f = (int32_t)ui_air833_next(g_radio.freq, dir, min10, max10);
                    } else {
                        f = (int32_t)g_radio.freq + dir * (int32_t)step;
                        if (f < (int32_t)min10) f = (int32_t)max10;
                        else if (f > (int32_t)max10) f = (int32_t)min10;
                    }
                    if ((uint32_t)f != g_radio.freq) {
                        g_radio.freq = (uint32_t)f;
                        if (g_radio.free_mode) {
                            g_radio.free_freq = (uint32_t)f;
                            state_mark_global(t_ms);
                        } else {
                            g_radio.band_freq[g_radio.band] = (uint32_t)f;
                            state_mark_band(g_radio.band, t_ms);
                        }
                        (void)ui_apply_all();
                        changed = true;
                    }
                }
            }
        }
        uint8_t n2 = (uint8_t)((ui_read(GPIOA,8U) << 1) | ui_read(GPIOB,15U));
        if (n2 != p2) {
            ui_idle_ms = t_ms;
            acc2 = (int8_t)(acc2 + enc_table[(p2 << 2) | n2]);
            p2 = n2;
            if (acc2 >= 4 || acc2 <= -4) {
                int32_t dir = (acc2 > 0) ? 1 : -1;
                acc2 = (int8_t)(acc2 - dir * 4);
                int32_t v = (int32_t)g_radio.volume + dir * 5;
                if (v < 0) v = 0;
                if (v > 100) v = 100;
                if ((uint8_t)v != g_radio.volume || g_radio.muted) {
                    g_radio.volume = (uint8_t)v;
                    if (g_radio.muted) { g_radio.muted = false; ui_apply_mute(); }
                    (void)tef6686_set_volume((int16_t)g_radio.volume);
                    state_mark_global(t_ms);
                    changed = true;
                }
            }
        }
        for (uint8_t i = 0U; i < 6U; i++) {
            uint8_t v = ui_read(buttons[i].port, buttons[i].pin);
            if (v != buttons[i].prev) ui_idle_ms = t_ms;
            if (v == 0U && buttons[i].prev == 1U) {
                buttons[i].down = t_ms;
                buttons[i].long_done = false;
            } else if (v == 0U && buttons[i].prev == 0U) {
                if (!buttons[i].long_done && (t_ms - buttons[i].down) >= 240U) {
                    buttons[i].long_done = true;
                    if (i == 0U) { /* left encoder push long: toggle save/delete current */
                        ui_preset_toggle(t_ms);
                        changed = true;
                    } else if (i == 1U) { /* right encoder push long: settings menu */
                        ui_do_menu(&t_ms, &level, batt_mv);
                        v = ui_read(buttons[i].port, buttons[i].pin);
                        changed = true;
                    } else if (i == 2U) { /* PA15 long: scan down */
                        (void)ui_do_scan(-1, &t_ms, &level, batt_mv);
                        v = ui_read(buttons[i].port, buttons[i].pin);
                        changed = true;
                    } else if (i == 3U) { /* PB3 long: scan up */
                        (void)ui_do_scan(1, &t_ms, &level, batt_mv);
                        v = ui_read(buttons[i].port, buttons[i].pin);
                        changed = true;
                    } else if (i == 4U) { /* PB4 long: tune menu */
                        ui_do_tune_menu(&t_ms, &level, batt_mv);
                        v = ui_read(buttons[i].port, buttons[i].pin);
                        changed = true;
                    } else if (i == 5U) { /* PB5 long: spectrum on FM / free mod / SAM / SSB alt */
#if ENABLE_MPX_SPECTRUM
                        if (!g_radio.free_mode && band_at(g_radio.band)->mode == BAND_MODE_FM) {
                            ui_do_spectrum(&t_ms, &level, batt_mv);
                            v = ui_read(buttons[i].port, buttons[i].pin);
                            changed = true;
                        } else
#endif
                        if (g_radio.free_mode) {
                            ui_cycle_free_mod(1, t_ms);
                            changed = true;
                        } else {
                            const Band *bb = band_at(g_radio.band);
                            if (bb->mode == BAND_MODE_AM) {
                                g_radio.sam = !g_radio.sam;
                                (void)ui_apply_all();
                                state_mark_global(t_ms);
                                changed = true;
                            } else if (bb->mode == BAND_MODE_LSB || bb->mode == BAND_MODE_USB) {
                                g_radio.ssb_alt = (uint8_t)((g_radio.ssb_alt + 1U) & 3U);
                                (void)ui_apply_all();
                                state_mark_global(t_ms);
                                changed = true;
                            }
                        }
                    }
                }
            } else if (v == 1U && buttons[i].prev == 0U) {
                if (!buttons[i].long_done && (t_ms - buttons[i].down) >= 20U) {
                    switch (i) {
                    case 0U: /* left encoder push short: next saved preset */
                        ui_preset_recall(t_ms);
                        changed = true;
                        break;
                    case 1U: /* right encoder push short: mute */
                        g_radio.muted = !g_radio.muted;
                        ui_apply_mute();
                        state_mark_global(t_ms);
                        changed = true;
                        break;
                    case 2U: /* PA15 PREV: digit left / band prev / free mod prev */
                        if (g_radio.free_input) {
                            g_radio.digit_idx = (uint8_t)((g_radio.digit_idx + 7U) & 7U);
                            state_mark_global(t_ms);
                            changed = true;
                        } else if (g_radio.free_mode) {
                            ui_free_step_group(-1, t_ms);
                            changed = true;
                        } else {
                            ui_switch_band(-1, t_ms);
                            changed = true;
                        }
                        break;
                    case 3U: /* PB3 NEXT: digit right / band next / free mod next */
                        if (g_radio.free_input) {
                            g_radio.digit_idx = (uint8_t)((g_radio.digit_idx + 1U) & 7U);
                            state_mark_global(t_ms);
                            changed = true;
                        } else if (g_radio.free_mode) {
                            ui_free_step_group(1, t_ms);
                            changed = true;
                        } else {
                            ui_switch_band(1, t_ms);
                            changed = true;
                        }
                        break;
                    case 4U: { /* PB4 BW */
                        uint8_t n = ui_bw_count();
                        if (ui_ssb_mode()) {
                            g_radio.ssb_bw_idx = (uint8_t)((g_radio.ssb_bw_idx + 1U) % n);
                        } else {
                            g_radio.bw_idx = (uint8_t)((g_radio.bw_idx + 1U) % n);
                        }
                        ui_apply_bandwidth();
                        state_mark_global(t_ms);
                        changed = true;
                        break;
                    }
                    case 5U: /* PB5 STEP: free step cycle or fine-step toggle */
                        if (g_radio.free_mode) {
                            g_radio.free_step = (uint8_t)((ui_free_step() + 1U) % 12U);
                        } else {
                            g_radio.step_fine = !g_radio.step_fine;
                        }
                        state_mark_global(t_ms);
                        changed = true;
                        break;
                    default:
                        break;
                    }
                }
                buttons[i].long_done = false;
            }
            buttons[i].prev = v;
        }
        if (t_ms - lvl_ms >= 500U) {
            lvl_ms = t_ms;
            bool need_q = ui_backlight_on || (g_radio.squelch > 0U);
            if (need_q) {
                uint16_t q[7] = {0};
                BandMode sm = ui_scan_mode();
                bool ok = (sm == BAND_MODE_FM) ? tef6686_get_quality(q) : tef6686_get_quality_am(q);
                if (ok) {
                    int16_t lv = (int16_t)q[1];
                    int16_t snr = (int16_t)(((int32_t)lv - (int32_t)(int16_t)q[2]) / 10);
                    if (snr < 0) snr = 0;
                    if (snr > 99) snr = 99;
                    bool meter_changed = (lv != level) || (snr != ui_snr_db);
                    level = lv;
                    ui_snr_db = snr;
                    if (meter_changed) ui_draw_level_partial(level);
                    if (sm == BAND_MODE_FM) {
                        uint16_t abw = (uint16_t)((q[5] + 5U) / 10U);
                        if (abw != ui_auto_bw_khz) {
                            ui_auto_bw_khz = abw;
                            changed = true;
                        }
                    }
                }
                if (sm == BAND_MODE_FM) {
                    uint16_t sst = 0U;
                    if (tef6686_get_status(&sst)) {
                        bool st = (sst & 0x8000U) != 0U;
                        if (st != ui_stereo) { ui_stereo = st; changed = true; }
                    }
                } else if (ui_stereo) {
                    ui_stereo = false;
                    changed = true;
                }
                if (ui_update_squelch(ok, q)) changed = true;
            }
            if (ui_backlight_on) {
                uint16_t bmv = ui_batt_mv();
                if (bmv != batt_mv) {
                    uint32_t old_t = ((uint32_t)batt_mv + 50UL) / 100UL;
                    uint32_t new_t = ((uint32_t)bmv + 50UL) / 100UL;
                    bool old_low = batt_mv > 0U && batt_mv < 3400U;
                    bool new_low = bmv > 0U && bmv < 3400U;
                    batt_mv = bmv;
                    if (old_t != new_t || old_low != new_low) ui_draw_batt_partial(batt_mv);
                }
            }
        }
        if (g_radio.free_input) {
            uint8_t ph = (uint8_t)((t_ms / 400U) & 1U);
            if (ph != ui_blink_input) {
                ui_blink_input = ph;
                ui_draw_input_cursor_partial();
            }
        }
        if (batt_mv > 0U && batt_mv < 3400U) {
            uint8_t ph = (uint8_t)((t_ms / 500U) & 1U);
            if (ph != ui_blink_batt) {
                ui_blink_batt = ph;
                ui_draw_batt_partial(batt_mv);
            }
        }
        uint8_t tmode = ui_txt_mode_now();
        if (tmode != ui_txt_last_mode || g_radio.freq != ui_txt_freq) {
            ui_txt_last_mode = tmode;
            ui_txt_freq = g_radio.freq;
            ui_txt_mode = tmode;
            ui_txt_reset();
            cw_reset();
            rtty_reset();
            psk_reset();
            ui_txt_step_ms = 0U;
            ui_txt_have_prev = false;
            changed = true;
        }
        if (ui_txt_mode != 0U && ui_backlight_on) {
            if (t_ms - ui_txt_step_ms >= 500U) {
                ui_txt_step_ms = t_ms;
                uint16_t thz = (ui_txt_mode == 1U) ? (uint16_t)(400U + (uint16_t)(g_radio.cw_pitch_idx % 7U) * 100U) : 1000U;
                (void)tef6686_set_tone_step(thz, ui_txt_mode == 1U && g_radio.cw_narrow);
            }
            int16_t ti = 0, tq = 0;
            if (tef6686_read_tone(&ti, &tq)) {
                uint32_t dt = t_ms - ui_txt_sample_ms;
                if (ui_txt_have_prev) {
                    bool mir = (g_radio.freq * 10U) >= 2300000U;
                    if (ui_txt_mode == 1U) cw_sample(ti, tq, t_ms);
                    else if (ui_txt_mode == 2U) rtty_sample(ti, tq, ui_txt_prev_i, ui_txt_prev_q, t_ms, dt, mir);
                    else psk_sample(ti, tq, ui_txt_prev_i, ui_txt_prev_q, t_ms);
                }
                ui_txt_prev_i = ti;
                ui_txt_prev_q = tq;
                ui_txt_have_prev = true;
                ui_txt_sample_ms = t_ms;
            }
            if (ui_txt_dirty) {
                ui_txt_dirty = false;
                ui_draw_text_partial();
            }
        } else {
            ui_txt_have_prev = false;
        }
        if (t_ms - sam_ms >= 100U) {
            sam_ms = t_ms;
            bool sam_active = g_radio.free_mode ? (ui_free_mod() == FREE_MOD_SAM)
                                                : (band_at(g_radio.band)->mode == BAND_MODE_AM && g_radio.sam);
            if (sam_active) (void)tef6686_sam_follow();
        }
        if (t_ms - rds_ms >= 100U) {
            rds_ms = t_ms;
            if (ui_backlight_on && ui_txt_mode == 0U && ui_rds_poll()) changed = true;
        }
        if (t_ms - rt_ms >= 300U) {
            rt_ms = t_ms;
            if (ui_backlight_on && ui_txt_mode == 0U && ui_rds_rt_have && ui_rds_rt_len > 30U && ui_fm_mode() &&
                ui_rds_freq == g_radio.freq) {
                uint8_t total = (uint8_t)(ui_rds_rt_len + 4U);
                ui_rds_rt_off = (uint8_t)((ui_rds_rt_off + 1U) % total);
                ui_draw_rt_partial();
            }
        }
        uint32_t fscope = ui_scan_scope_now();
        if (fscope != ui_found_scope) {
            if (ui_found_count != 0U) changed = true;
            ui_found_scope = fscope;
            ui_found_count = 0U;
            ui_found_cur = 0U;
        }
        state_poll(t_ms);
        if (changed && ui_backlight_on) ui_draw(level, batt_mv);
    }
    state_poll(t_ms + 1000U);
    SysTick->CTRL = 0U;
    uart_puts("UI exit\r\n");
}



/* ---------------- ADC scan ---------------- */
static void adc_pin_analog(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift = (uint32_t)pin * 2U;
    port->MODER = (port->MODER & ~(3UL << shift)) | (3UL << shift);
    port->PUPDR &= ~(3UL << shift);
}
static void adc_init_hw(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC1->CR = 0U;
    ADC1->CR = ADC_CR_ADVREGEN;
    delay_cycles(2000U);
    ADC1->CR |= ADC_CR_ADCAL;
    while ((ADC1->CR & ADC_CR_ADCAL) != 0U) {}
    ADC1->CR |= ADC_CR_ADEN;
    while ((ADC1->ISR & ADC_ISR_ADRDY) == 0U) {}
    ADC1->CFGR1 = 0U;
    ADC1->CFGR2 = 0U;
    ADC1->SMPR = 7U;
    ADC1_COMMON->CCR |= ADC_CCR_VREFEN;
    delay_cycles(2000U);
}
static uint16_t adc_read_ch(uint8_t ch)
{
    ADC1->CHSELR = (1UL << ch);
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOSEQ | ADC_ISR_OVR;
    ADC1->CR |= ADC_CR_ADSTART;
    uint32_t t = 200000U;
    while ((ADC1->ISR & ADC_ISR_EOC) == 0U && --t > 0U) {}
    uint16_t v = (uint16_t)(ADC1->DR & 0xFFFFU);
    t = 200000U;
    while ((ADC1->ISR & ADC_ISR_EOSEQ) == 0U && --t > 0U) {}
    return v;
}



/* ---------------- Shell ---------------- */
int main(void)
{
    usart1_init();
    delay_cycles(100000U);
    uart_puts("\r\nMAG662 SHELL READY\r\n");
    cmd_ui(); /* start radio UI; any UART byte exits to shell */
    char line[64];
    for (;;) {
        uart_puts("> ");
        uart_gets(line, sizeof(line));
        if (str_eq(line, "ui")) cmd_ui();
        else if (str_eq(line, "boot")) { uart_puts("jump bootloader\r\n"); bootloader_jump(); }
        else if (line[0] == '\0') { /* ignore */ }
        else uart_puts("ERR unknown\r\n");
    }
    return 0;
}
