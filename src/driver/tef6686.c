#include "driver/tef6686.h"
#include "driver/tef6686_patch102.h"
#include "driver/tef6686_initvals.h"
#include "driver/tef6686_filters.h"
#include "stm32l0xx.h"

#define I2C_TIMEOUT 200000U

static void tef_delay_ms(uint32_t ms)
{
    volatile uint32_t n = ms * 3200U;
    while (n-- > 0U) {}
}
static void tef_delay_us(uint32_t us)
{
    volatile uint32_t n = us * 4U;
    while (n-- > 0U) {}
}

static void tef_i2c_gpio_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
    for (uint8_t pin = 6U; pin <= 7U; pin++) {
        uint32_t shift = (uint32_t)pin * 2U;
        uint32_t idx = (uint32_t)pin >> 3;
        uint32_t pos = ((uint32_t)pin & 7U) * 4U;
        GPIOB->MODER = (GPIOB->MODER & ~(3UL << shift)) | (2UL << shift);
        GPIOB->OTYPER |= (1UL << pin);
        GPIOB->PUPDR = (GPIOB->PUPDR & ~(3UL << shift)) | (1UL << shift);
        GPIOB->AFR[idx] = (GPIOB->AFR[idx] & ~(0xFUL << pos)) | (1UL << pos);
    }
}

void tef6686_bus_init(void)
{
    tef_i2c_gpio_init();
    RCC->APB1RSTR |= RCC_APB1RSTR_I2C1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C1RST;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    I2C1->CR1 = 0U;
    I2C1->TIMINGR = 0x00310B15U;
    I2C1->CR2 = 0U;
    I2C1->CR1 = I2C_CR1_PE;
}

static bool i2c1_write(uint8_t addr7, const uint8_t *data, uint8_t len)
{
    uint32_t t;
    if (len == 0U) return false;
    for (t = 0U; t < I2C_TIMEOUT; t++)
        if ((I2C1->ISR & I2C_ISR_BUSY) == 0U) break;
    if ((I2C1->ISR & I2C_ISR_BUSY) != 0U) return false;

    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF |
                I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    I2C1->CR2 = ((uint32_t)addr7 << 1) |
                ((uint32_t)len << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_START | I2C_CR2_AUTOEND;

    for (uint8_t i = 0U; i < len; i++) {
        bool ready = false;
        for (t = 0U; t < I2C_TIMEOUT; t++) {
            uint32_t isr = I2C1->ISR;
            if (isr & I2C_ISR_NACKF) goto fail;
            if (isr & I2C_ISR_TXIS) { ready = true; break; }
        }
        if (!ready) goto fail;
        I2C1->TXDR = data[i];
    }
    for (t = 0U; t < I2C_TIMEOUT; t++) {
        uint32_t isr = I2C1->ISR;
        if (isr & I2C_ISR_NACKF) goto fail;
        if (isr & I2C_ISR_STOPF) {
            I2C1->ICR = I2C_ICR_STOPCF;
            return true;
        }
    }
fail:
    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF |
                I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    return false;
}

static bool i2c1_read(uint8_t addr7, uint8_t *data, uint8_t len)
{
    uint32_t t;
    if (len == 0U) return false;
    for (t = 0U; t < I2C_TIMEOUT; t++)
        if ((I2C1->ISR & I2C_ISR_BUSY) == 0U) break;
    if ((I2C1->ISR & I2C_ISR_BUSY) != 0U) return false;

    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF |
                I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    I2C1->CR2 = ((uint32_t)addr7 << 1) |
                ((uint32_t)len << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_START | I2C_CR2_AUTOEND | I2C_CR2_RD_WRN;

    for (uint8_t i = 0U; i < len; i++) {
        bool ready = false;
        for (t = 0U; t < I2C_TIMEOUT; t++) {
            uint32_t isr = I2C1->ISR;
            if (isr & I2C_ISR_NACKF) goto fail;
            if (isr & I2C_ISR_RXNE) { ready = true; break; }
        }
        if (!ready) goto fail;
        data[i] = (uint8_t)I2C1->RXDR;
    }
    for (t = 0U; t < I2C_TIMEOUT; t++) {
        uint32_t isr = I2C1->ISR;
        if (isr & I2C_ISR_NACKF) goto fail;
        if (isr & I2C_ISR_STOPF) {
            I2C1->ICR = I2C_ICR_STOPCF;
            return true;
        }
    }
fail:
    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF |
                I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    return false;
}

bool tef6686_write_raw(const uint8_t *buf, uint8_t len)
{
    return i2c1_write(TEF6686_I2C_ADDR, buf, len);
}

bool tef6686_set_cmd(uint8_t module, uint8_t cmd, const uint16_t *params, uint8_t nparams)
{
    uint8_t buf[3U + 2U * 8U];
    if (nparams > 8U) return false;
    buf[0] = module;
    buf[1] = cmd;
    buf[2] = 1U;
    for (uint8_t i = 0U; i < nparams; i++) {
        buf[3U + i * 2U] = (uint8_t)(params[i] >> 8);
        buf[4U + i * 2U] = (uint8_t)(params[i] & 0xFFU);
    }
    return i2c1_write(TEF6686_I2C_ADDR, buf, (uint8_t)(3U + 2U * nparams));
}

bool tef6686_get_cmd(uint8_t module, uint8_t cmd, uint16_t *out, uint8_t nparams)
{
    uint8_t req[3] = { module, cmd, 1U };
    uint8_t raw[2U * 8U];
    if (nparams > 8U) return false;
    if (!i2c1_write(TEF6686_I2C_ADDR, req, 3U)) return false;
    tef_delay_us(30U);
    if (!i2c1_read(TEF6686_I2C_ADDR, raw, (uint8_t)(2U * nparams))) return false;
    for (uint8_t i = 0U; i < nparams; i++)
        out[i] = ((uint16_t)raw[i * 2U] << 8) | raw[i * 2U + 1U];
    return true;
}

int16_t tef6686_get_state(void)
{
    uint16_t st = 0U;
    if (!tef6686_get_cmd(TEF_MOD_SYSTEM, 128U, &st, 1U)) return -1;
    return (int16_t)st;
}

#define TEF_VARIANT_NORMAL 0U
#define TEF_VARIANT_SSB    1U
#define TEF_VARIANT_AIR    2U
static bool tef_patch_cmd(uint8_t a, uint8_t b, uint8_t c, uint32_t delay_ms)
{
    uint8_t cmd[3] = { a, b, c };
    if (!i2c1_write(TEF6686_I2C_ADDR, cmd, 3U)) return false;
    tef_delay_ms(delay_ms);
    return true;
}

static bool tef6686_load_patch_variant(uint8_t variant)
{
    const TefPatchWord *pd = 0;
    uint8_t pn = 0U;
    const TefLutWord *ld = 0;
    uint8_t ln = 0U;
    if (variant == TEF_VARIANT_SSB) {
        pd = tef_patch_delta_ssb; pn = TEF_PATCH_SSB_N;
        ld = tef_lut_delta_ssb; ln = TEF_LUT_SSB_N;
    } else if (variant == TEF_VARIANT_AIR) {
        pd = tef_patch_delta_air; pn = TEF_PATCH_AIR_N;
        ld = tef_lut_delta_air; ln = TEF_LUT_AIR_N;
    }
    if (!tef_patch_cmd(0x1CU, 0x00U, 0x00U, 50U)) return false;
    if (!tef_patch_cmd(0x1CU, 0x00U, 0x74U, 50U)) return false;
    for (uint16_t off = 0U; off < TEF_PATCH_LEN; off = (uint16_t)(off + 24U)) {
        uint8_t len = (uint8_t)((TEF_PATCH_LEN - off >= 24U) ? 24U : (TEF_PATCH_LEN - off));
        uint8_t buf[25];
        buf[0] = 0x1BU;
        for (uint8_t i = 0U; i < len; i++) buf[1U + i] = tef_patch_base[off + i];
        for (uint8_t e = 0U; e < pn; e++) {
            uint16_t bo = (uint16_t)(pd[e].idx * 6U);
            if (bo + 6U <= off || bo >= (uint16_t)(off + len)) continue;
            for (uint8_t k = 0U; k < 6U; k++) {
                uint16_t pos = (uint16_t)(bo + k);
                if (pos >= off && pos < (uint16_t)(off + len)) buf[1U + (pos - off)] = pd[e].b[k];
            }
        }
        if (!i2c1_write(TEF6686_I2C_ADDR, buf, (uint8_t)(1U + len))) return false;
        tef_delay_ms(2U);
    }
    if (!tef_patch_cmd(0x1CU, 0x00U, 0x00U, 50U)) return false;
    if (!tef_patch_cmd(0x1CU, 0x00U, 0x75U, 50U)) return false;
    for (uint16_t off = 0U; off < TEF_LUT_LEN; off = (uint16_t)(off + 24U)) {
        uint8_t len = (uint8_t)((TEF_LUT_LEN - off >= 24U) ? 24U : (TEF_LUT_LEN - off));
        uint8_t buf[25];
        buf[0] = 0x1BU;
        for (uint8_t i = 0U; i < len; i++) buf[1U + i] = tef_patch_base[TEF_PATCH_LEN + off + i];
        for (uint8_t e = 0U; e < ln; e++) {
            uint16_t bo = (uint16_t)(ld[e].idx * 2U);
            if (bo + 2U <= off || bo >= (uint16_t)(off + len)) continue;
            for (uint8_t k = 0U; k < 2U; k++) {
                uint16_t pos = (uint16_t)(bo + k);
                if (pos >= off && pos < (uint16_t)(off + len)) buf[1U + (pos - off)] = ld[e].b[k];
            }
        }
        if (!i2c1_write(TEF6686_I2C_ADDR, buf, (uint8_t)(1U + len))) return false;
        tef_delay_ms(2U);
    }
    if (!tef_patch_cmd(0x1CU, 0x00U, 0x00U, 50U)) return false;
    if (!tef_patch_cmd(0x14U, 0x00U, 0x01U, 2U)) return false;
    tef_delay_ms(50U);
    return true;
}

static bool s_variant_known;
static uint8_t s_variant;
static bool s_sam;
static bool s_air_nfm;
static bool s_fm_khz_known;
static uint8_t s_fm_khz;
static uint8_t s_volume = 65U;
static bool s_muted;
static bool s_patch_ssb;
static bool s_patch_known;
static uint16_t s_cw_pitch = 700U;
static uint16_t s_rtty_shift = 170U;
static uint8_t s_sam_side = 0U;

bool tef6686_write_memory(uint16_t addr, uint16_t val)
{
    uint8_t cmd[9] = {
        0xFAU, 0x02U, 0x01U, 0x00U, 0x00U,
        (uint8_t)(addr >> 8), (uint8_t)addr,
        (uint8_t)(val >> 8), (uint8_t)val
    };
    if (!i2c1_write(TEF6686_I2C_ADDR, cmd, 9U)) return false;
    tef_delay_ms(2U);
    return true;
}

#if ENABLE_MPX_SPECTRUM
static bool tef_write_mem_fast(uint16_t addr, uint16_t val)
{
    uint8_t cmd[9] = {
        0xFAU, 0x02U, 0x01U, 0x00U, 0x00U,
        (uint8_t)(addr >> 8), (uint8_t)addr,
        (uint8_t)(val >> 8), (uint8_t)val
    };
    return i2c1_write(TEF6686_I2C_ADDR, cmd, 9U);
}
#endif

bool tef6686_patch_mode(bool ssb)
{
    const uint16_t off = 0x3FFFU;
    const uint16_t detector = 0x421DU;
    const uint16_t gain = 0x421BU;
    const uint16_t half = 0x668EU;
    if (ssb) {
        for (uint16_t a = 0x07F0U; a <= 0x07F3U; a++)
            if (!tef6686_write_memory(a, 0U)) return false;
    }
    const uint16_t entries[5][2] = {
        { 29U, off },
        { 36U, off },
        { 33U, ssb ? gain : off },
        { 29U, ssb ? detector : off },
        { 61U, ssb ? half : off }
    };
    for (uint8_t i = 0U; i < 5U; i++) {
        if (!tef6686_write_memory((uint16_t)(0x0EA0U + entries[i][0]), entries[i][1]))
            return false;
    }
    s_patch_ssb = ssb;
    s_patch_known = true;
    return true;
}

static bool ensure_variant(uint8_t variant);

static bool tef_patch_mode_air(bool nfm)
{
    const uint16_t off = 0x3FFFU;
    const uint16_t detector = 0x421DU;
    const uint16_t entries[4][2] = {
        { 29U, off }, { 36U, nfm ? detector : off }, { 33U, off }, { 29U, off }
    };
    for (uint8_t i = 0U; i < 4U; i++) {
        if (!tef6686_write_memory((uint16_t)(0x0EA0U + entries[i][0]), entries[i][1]))
            return false;
    }
    s_air_nfm = nfm;
    s_patch_known = true;
    return true;
}

static bool ensure_air_nfm(bool nfm)
{
    if (!ensure_variant(TEF_VARIANT_AIR)) return false;
    if (s_air_nfm == nfm) return true;
    return tef_patch_mode_air(nfm);
}

static uint16_t s_fm_record[2];
static uint8_t s_fm_record_last;
static uint16_t s_fm_own_width;
static uint16_t s_am_set[2] = { 30U, 40U };
static uint8_t s_am_set_last;

static void tef_filters_reset(void)
{
    s_fm_record[0] = 0U; s_fm_record[1] = 0U;
    s_fm_record_last = 0U;
    s_fm_own_width = 0U;
    s_am_set[0] = 30U; s_am_set[1] = 40U;
    s_am_set_last = 0U;
}

static bool tef_read_memory(uint16_t addr, uint16_t *val)
{
    uint8_t cmd[7] = {
        0xFAU, 0x82U, 0x01U, 0x00U, 0x00U,
        (uint8_t)(addr >> 8), (uint8_t)addr
    };
    if (!i2c1_write(TEF6686_I2C_ADDR, cmd, 7U)) return false;
    tef_delay_us(30U);
    uint8_t raw[2];
    if (!i2c1_read(TEF6686_I2C_ADDR, raw, 2U)) return false;
    *val = ((uint16_t)raw[0] << 8) | raw[1];
    return true;
}

bool tef6686_set_fm_own_filter(uint16_t width_khz)
{
    uint8_t own = 0U;
    while (own < 5U && tef_fm_own_widths[own] != width_khz) own++;
    if (own >= 5U) return false;
    uint8_t record;
    if (s_fm_record[0] == width_khz) record = 0U;
    else if (s_fm_record[1] == width_khz) record = 1U;
    else record = 2U;
    if (record == 2U) {
        record = s_fm_record_last ? 0U : 1U;
        uint16_t addr = (uint16_t)(0x114CU + 30U * (17U + record));
        if (!tef6686_write_memory(addr, 0U)) return false;
        for (uint8_t i = 0U; i < 28U; i++) {
            if (!tef6686_write_memory((uint16_t)(addr + 1U + i),
                                      (uint16_t)(int16_t)tef_fm_own[own][i]))
                return false;
        }
        s_fm_record[record] = width_khz;
    }
    s_fm_record_last = record;
    if (s_fm_own_width == 0U) {
        (void)tef6686_set_bandwidth_fm(0U, 560U);
        tef_delay_ms(10U);
    }
    uint16_t want = (uint16_t)(17U + record);
    uint16_t now = 0U;
    for (uint8_t i = 0U; i < 3U && now != want; i++) {
        if (!tef6686_write_memory(0x0B3BU, want)) return false;
        if (!tef6686_write_memory(0x0B4DU, want)) return false;
        tef_delay_ms(3U);
        if (!tef_read_memory(0x0B4DU, &now)) return false;
    }
    s_fm_own_width = width_khz;
    return true;
}

bool tef6686_set_am_filter(uint16_t width_01khz)
{
    if (width_01khz == 60U || width_01khz == 80U)
        return tef6686_set_bandwidth_am(0U, width_01khz);
    uint8_t idx = 0U;
    while (idx < TEF_AM_FILTER_COUNT && tef_am_widths[idx] != width_01khz) idx++;
    if (idx >= TEF_AM_FILTER_COUNT) return false;
    uint8_t set;
    if (s_am_set[0] == width_01khz) set = 0U;
    else if (s_am_set[1] == width_01khz) set = 1U;
    else set = 2U;
    if (set == 2U) {
        set = s_am_set_last ? 0U : 1U;
        for (uint8_t i = 0U; i < 16U; i++) {
            int16_t tap = tef_am_taps[idx][i < 8U ? i : (uint8_t)(15U - i)];
            if (!tef6686_write_memory((uint16_t)(0x10DFU + 16U * set + i),
                                      (uint16_t)tap))
                return false;
        }
        if (!tef6686_write_memory((uint16_t)(0x1123U + set), width_01khz))
            return false;
        s_am_set[set] = width_01khz;
    }
    s_am_set_last = set;
    return tef6686_set_bandwidth_am(0U, set ? 40U : 30U);
}

static bool tef_init_variant(uint8_t variant)
{
    tef_filters_reset();
    s_sam = false;
    s_air_nfm = false;
    s_fm_khz_known = false;
    tef6686_bus_init();
    tef_delay_ms(50U);
    uint8_t rst[5] = { 0x1EU, 0x5AU, 0x01U, 0x5AU, 0x5AU };
    if (!tef6686_write_raw(rst, 5U)) return false;
    tef_delay_ms(100U);
    if (!tef6686_load_patch_variant(variant)) return false;
    tef_delay_ms(10U);

    static const uint8_t unlock102[7] = { 0x40U, 0x02U, 0x01U, 0x78U, 0xE7U, 0x88U, 0x73U };
    static const uint8_t code_a[7] = { 0x40U, 0x02U, 0x01U, 0x8BU, 0x9DU, 0xF1U, 0xCEU };
    static const uint8_t code_b[7] = { 0x40U, 0x02U, 0x01U, 0xF0U, 0x39U, 0xCCU, 0x1CU };
    static const uint8_t enable_all[7] = { 0xFAU, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0x03U };
    if (!tef6686_write_raw(unlock102, 7U)) return false;
    tef_delay_ms(5U);
    for (uint8_t i = 0U; i < TEF_INITVALS_COUNT; i++) {
        if (!tef6686_write_memory(tef_initvals[i].addr, tef_initvals[i].val)) return false;
    }
    if (variant != TEF_VARIANT_NORMAL) {
        (void)tef6686_write_memory(0x0DB3U, 0U);
        (void)tef6686_write_memory(0x0DD8U, 0U);
    }
    if (variant == TEF_VARIANT_AIR) {
        (void)tef6686_write_memory(0x0D8EU, 0x0254U);
        (void)tef6686_write_memory(0x0D8FU, 0x3880U);
    }
    if (!tef6686_write_raw(code_a, 7U)) return false;
    tef_delay_ms(2U);
    if (!tef6686_write_raw(code_b, 7U)) return false;
    tef_delay_ms(2U);
    if (!tef6686_write_raw(enable_all, 7U)) return false;
    tef_delay_ms(2U);
    if (!tef6686_write_raw(unlock102, 7U)) return false;
    if (!tef6686_write_raw(code_a, 7U)) return false;
    tef_delay_ms(5U);
    uint16_t clk[3] = { 0x00B7U, 0x1B00U, 0x0000U };
    if (!tef6686_set_cmd(TEF_MOD_SYSTEM, 4U, clk, 3U)) return false;
    uint16_t act[1] = { 1U };
    if (!tef6686_set_cmd(TEF_MOD_SYSTEM, 5U, act, 1U)) return false;
    tef_delay_ms(100U);
    s_patch_known = false;
    if (variant == TEF_VARIANT_SSB) {
        if (!tef6686_patch_mode(true)) return false;
    } else if (variant == TEF_VARIANT_AIR) {
        if (!tef_patch_mode_air(false)) return false;
    }
    int16_t st = tef6686_get_state();
    if (st < 0) return false;

    uint16_t mode[1] = { 0U };
    (void)tef6686_set_cmd(TEF_MOD_SYSTEM, 1U, mode, 1U);

    /* FM / audio init table from PE5PVB tuner_init_tab */
    uint16_t fm_lvlstep[7] = { 0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFCU, 0xFFF8U, 0x0000U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x26U, fm_lvlstep, 7U);
    uint16_t fm_hcmax[3] = { 0x0000U, 0x0168U, 0x012CU };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x36U, fm_hcmax, 3U);
    uint16_t fm_hcmin[2] = { 0x0000U, 0x0FA0U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x37U, fm_hcmin, 2U);
    uint16_t fm_lcmax[2] = { 0x0000U, 0x0064U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x39U, fm_lcmax, 2U);
    uint16_t fm_lcmin[2] = { 0x0000U, 0x0014U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x3AU, fm_lcmin, 2U);
    uint16_t fm_hctime[4] = { 0x003CU, 0x0078U, 0x0064U, 0x00C8U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x3CU, fm_hctime, 4U);
    uint16_t fm_sttime[4] = { 0x01F4U, 0x07D0U, 0x00C8U, 0x00C8U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x46U, fm_sttime, 4U);
    uint16_t fm_shlvl[3] = { 0x0000U, 0x0258U, 0x00F0U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x48U, fm_shlvl, 3U);
    uint16_t fm_shnoise[3] = { 0x0000U, 0x00A0U, 0x008CU };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x49U, fm_shnoise, 3U);
    uint16_t fm_shmph[3] = { 0x0000U, 0x00A0U, 0x008CU };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x4AU, fm_shmph, 3U);
    uint16_t fm_shmax[2] = { 0x0000U, 0x0FA0U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 0x4BU, fm_shmax, 2U);
    uint16_t ana_out[2] = { 0x0080U, 0x0001U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 21U, ana_out, 2U);
    uint16_t dig_io[5] = { 0x0021U, 0x0002U, 0x0010U, 0x0100U, 0x12C0U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 22U, dig_io, 5U);
    uint16_t ainput[1] = { 0U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 12U, ainput, 1U);
    uint16_t scaler[2] = { 0x0020U, 0x0000U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 23U, scaler, 2U);
    uint16_t wg[6] = { 0U, 0U, 0xFF38U, 0x0190U, 0xFF38U, 0x03E8U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 24U, wg, 6U);
    uint16_t out_src1[2] = { 0x0021U, 0x00E0U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 13U, out_src1, 2U);
    uint16_t out_src2[2] = { 0x0080U, 0x00E0U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 13U, out_src2, 2U);
    uint16_t deemph[1] = { 500U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 31U, deemph, 1U);
    uint16_t rds[3] = { 1U, 1U, 0U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 81U, rds, 3U);
    uint16_t mute_p[1] = { s_muted ? 1U : 0U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 11U, mute_p, 1U);
    uint16_t vol_p[1] = { (uint16_t)(int16_t)(-599 + ((int32_t)s_volume * 649) / 100) };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 10U, vol_p, 1U);
    s_variant_known = true;
    s_variant = variant;
    return true;
}

static bool ensure_variant(uint8_t variant)
{
    if (s_variant_known && s_variant == variant) return true;
    return tef_init_variant(variant);
}

bool tef6686_full_init(void)
{
    return tef_init_variant(TEF_VARIANT_NORMAL);
}

bool tef6686_set_ref_clock(uint32_t hz)
{
    uint8_t start[3] = { 0x14U, 0x00U, 0x01U };
    if (!tef6686_write_raw(start, 3U)) return false;
    tef_delay_ms(50U);
    uint16_t p[3] = { (uint16_t)(hz >> 16), (uint16_t)(hz & 0xFFFFU), 0U };
    if (!tef6686_set_cmd(TEF_MOD_SYSTEM, 4U, p, 3U)) return false;
    uint16_t act[1] = { 1U };
    if (!tef6686_set_cmd(TEF_MOD_SYSTEM, 5U, act, 1U)) return false;
    tef_delay_ms(100U);
    return true;
}

bool tef6686_tune_fm(uint32_t freq10)
{
    if (!ensure_variant(TEF_VARIANT_NORMAL)) return false;
    uint32_t base = freq10 / 1000U;
    uint8_t khz = (uint8_t)((freq10 % 1000U) / 100U);
    if (!s_fm_khz_known || s_fm_khz != khz) {
        if (!tef6686_write_memory(0x1D8EU, khz)) return false;
        s_fm_khz = khz;
        s_fm_khz_known = true;
    }
    uint16_t p[2] = { 1U, (uint16_t)base };
    return tef6686_set_cmd(TEF_MOD_FM, 1U, p, 2U);
}

bool tef6686_tune_am(uint32_t freq10)
{
    if (!ensure_variant(TEF_VARIANT_NORMAL)) return false;
    uint32_t khz = (freq10 + 50U) / 100U;
    uint16_t p[2] = { 1U, (uint16_t)khz };
    return tef6686_set_cmd(TEF_MOD_AM, 1U, p, 2U);
}

bool tef6686_tune_am_sam(uint32_t freq10)
{
    if (!ensure_variant(TEF_VARIANT_SSB)) return false;
    if (!s_sam) {
        if (!tef6686_write_memory(0x0803U, 1U)) return false;
        (void)tef6686_write_memory(0x07FDU, 0U);
        (void)tef6686_write_memory(0x07FCU, 0U);
        (void)tef6686_write_memory(0x0802U, 0U);
        s_sam = true;
    }
    int32_t station_hz = (int32_t)(freq10 * 10U);
    int32_t side = (s_sam_side == 1U) ? 1300 : (s_sam_side == 2U) ? -1300 : 0;
    int32_t tuned = (station_hz + side) / 1000 * 1000;
    int32_t shift_hz = tuned + 500 - station_hz;
    int32_t shift = shift_hz * 65536 / 40612;
    if (tuned >= 2300000) shift = -shift;
    uint16_t pshift[2] = { 5U, (uint16_t)(int16_t)(16384 + shift) };
    if (!tef6686_set_cmd(TEF_MOD_AM, 1U, pshift, 2U)) return false;
    uint16_t ptune[2] = { 1U, (uint16_t)(tuned / 1000) };
    return tef6686_set_cmd(TEF_MOD_AM, 1U, ptune, 2U);
}

bool tef6686_tune_ssb_mode(uint32_t freq10, uint8_t mode)
{
    if (!ensure_variant(TEF_VARIANT_SSB)) return false;
    if (s_sam) {
        if (!tef6686_write_memory(0x0803U, 0U)) return false;
        s_sam = false;
    }
    int32_t station = (int32_t)(freq10 * 10U);
    bool usb = true;
    if (mode == 0U) usb = false;
    else if (mode == 1U) usb = true;
    else if (mode == 2U) { station -= (int32_t)s_cw_pitch; usb = true; }
    else if (mode == 3U) { station -= (int32_t)(1000U + s_rtty_shift / 2U); usb = true; }
    else if (mode == 4U) { station -= 1000; usb = true; }
    int32_t half = 500;
    int32_t tuned;
    if (usb) tuned = (station + 3000 - half) / 1000 * 1000;
    else tuned = (station - 3000 - half + 999) / 1000 * 1000;
    if (tuned < 150000) tuned = 150000;
    if (tuned > 30000000) tuned = 30000000;
    int32_t shift_hz = tuned + half - station;
    int32_t shift = shift_hz * 65536 / 40612;
    if (tuned >= 2300000) shift = -shift;
    uint16_t pshift[2] = { 5U, (uint16_t)(int16_t)(16384 + shift) };
    if (!tef6686_set_cmd(TEF_MOD_AM, 1U, pshift, 2U)) return false;
    uint16_t ptune[2] = { 1U, (uint16_t)(tuned / 1000) };
    return tef6686_set_cmd(TEF_MOD_AM, 1U, ptune, 2U);
}

bool tef6686_tune_ssb(uint32_t khz, bool usb)
{
    return tef6686_tune_ssb_mode(khz, usb ? 1U : 0U);
}

bool tef6686_tune_nfm(uint32_t freq10)
{
    if (!ensure_air_nfm(true)) return false;
    uint32_t fine = (freq10 % 1000U) / 10U;
    uint16_t ps1[2] = { 5U, (uint16_t)(16384U + fine) };
    if (!tef6686_set_cmd(TEF_MOD_AM, 1U, ps1, 2U)) return false;
    uint16_t ps2[2] = { 5U, 16384U };
    if (!tef6686_set_cmd(TEF_MOD_AM, 1U, ps2, 2U)) return false;
    uint16_t pt[2] = { 1U, (uint16_t)(freq10 / 1000U) };
    return tef6686_set_cmd(TEF_MOD_AM, 1U, pt, 2U);
}

bool tef6686_tune_air(uint32_t freq10)
{
    if (!ensure_air_nfm(false)) return false;
    uint32_t total100 = freq10 / 10U;
    if (!tef6686_write_memory(0x07FAU, (uint16_t)(total100 % 100U))) return false;
    uint16_t p[2] = { 1U, (uint16_t)(total100 / 100U) };
    return tef6686_set_cmd(TEF_MOD_AM, 1U, p, 2U);
}

bool tef6686_set_bandwidth_fm(uint8_t mode, uint16_t bw)
{
    uint16_t p[4] = { mode, bw, 1000U, 1000U };
    return tef6686_set_cmd(TEF_MOD_FM, 10U, p, 4U);
}

bool tef6686_set_bandwidth_am(uint8_t mode, uint16_t bw)
{
    uint16_t p[2] = { mode, bw };
    return tef6686_set_cmd(TEF_MOD_AM, 10U, p, 2U);
}

bool tef6686_set_frequency_khz(uint32_t khz)
{
    return tef6686_tune_fm(khz * 100U);
}

bool tef6686_get_quality(uint16_t q[7])
{
    return tef6686_get_cmd(TEF_MOD_FM, 128U, q, 7U);
}

bool tef6686_get_quality_am(uint16_t q[7])
{
    return tef6686_get_cmd(TEF_MOD_AM, 128U, q, 7U);
}

bool tef6686_get_rds(uint16_t r[6])
{
    return tef6686_get_cmd(TEF_MOD_FM, 130U, r, 6U);
}

void tef6686_set_cw_pitch(uint16_t hz) { s_cw_pitch = hz; }
void tef6686_set_rtty_shift(uint16_t shift) { s_rtty_shift = shift; }
void tef6686_set_sam_side(uint8_t side) { s_sam_side = side; }

bool tef6686_set_tone_step(uint16_t hz, bool narrow)
{
    static uint16_t denom = 40625U;
    static bool known = false;
    if (!known) {
        uint16_t osc = 0U;
        if (tef_read_memory(0x0D75U, &osc)) {
            denom = (osc == 1U) ? 42187U : 40625U;
            known = true;
        }
    }
    int32_t step = ((int32_t)hz * 65536L) / (int32_t)denom;
    if (!tef6686_write_memory(0x07FDU, (uint16_t)(int16_t)step)) return false;
    return tef6686_write_memory(0x0802U, narrow ? 1U : 0U);
}

bool tef6686_read_tone(int16_t *re, int16_t *im)
{
    uint16_t r = 0U, q = 0U;
    if (!tef_read_memory(0x07FEU, &r)) return false;
    if (!tef_read_memory(0x07FFU, &q)) return false;
    *re = (int16_t)r;
    *im = (int16_t)q;
    return true;
}

bool tef6686_sam_follow(void)
{
    if (!s_sam) return false;
    int16_t r1 = 0, i1 = 0, r2 = 0, i2 = 0;
    if (!tef6686_read_tone(&r1, &i1)) return false;
    tef_delay_ms(1U);
    if (!tef6686_read_tone(&r2, &i2)) return false;
    if ((int32_t)r2 * r2 + (int32_t)i2 * i2 < 250000L) return false;
    uint16_t sh = 0U;
    if (!tef_read_memory(0x07F9U, &sh)) return false;
    int32_t dot = (int32_t)r2 * r1 + (int32_t)i2 * i1;
    int32_t cross = (int32_t)i2 * r1 - (int32_t)r2 * i1;
    int32_t ratio = dot ? (cross * 1000L) / dot : 0;
    if (ratio > 2000) ratio = 2000;
    if (ratio < -2000) ratio = -2000;
    int32_t hz = (ratio * 106L) / 1000L;
    int32_t trim;
    if (hz > 15 || hz < -15) trim = -(hz * 113L) / 100L;
    else trim = -(ratio * 25L) / 1000L;
    if (trim < -400) trim = -400;
    if (trim > 400) trim = 400;
    if (trim) (void)tef6686_write_memory(0x07F9U, (uint16_t)((int32_t)sh + trim));
    return true;
}

bool tef6686_get_status(uint16_t *status)
{
    return tef6686_get_cmd(TEF_MOD_FM, 133U, status, 1U);
}

bool tef6686_set_volume(int16_t volume)
{
    if (volume < 0) volume = 0;
    if (volume > 100) volume = 100;
    s_volume = (uint8_t)volume;
    /* map 0..100 -> -599..50 */
    int32_t v = -599 + ((int32_t)volume * 649) / 100;
    uint16_t p[1] = { (uint16_t)(int16_t)v };
    return tef6686_set_cmd(TEF_MOD_AUDIO, 10U, p, 1U);
}

bool tef6686_set_mute(bool mute)
{
    s_muted = mute;
    uint16_t p[1] = { mute ? 1U : 0U };
    return tef6686_set_cmd(TEF_MOD_AUDIO, 11U, p, 1U);
}

#define TEF_MPX_CONTROL 0x1ECBU
#define TEF_MPX_RATE    0x0BF8U
#define TEF_MPX_HOOK    0x5753U

#if ENABLE_MPX_SPECTRUM
bool tef6686_read_memory(uint16_t addr, uint16_t *val)
{
    return tef_read_memory(addr, val);
}

bool tef6686_mpx_start(void)
{
    if (!ensure_variant(TEF_VARIANT_NORMAL)) return false;
    if (!tef6686_write_memory((uint16_t)(TEF_MPX_CONTROL - 2U), 0x8000U)) return false;
    if (!tef6686_write_memory((uint16_t)(TEF_MPX_CONTROL - 1U), 0x7FFFU)) return false;
    if (!tef6686_write_memory(TEF_MPX_CONTROL, 0U)) return false;
    if (!tef6686_write_memory((uint16_t)(TEF_MPX_CONTROL + 1U), 0U)) return false;
    if (!tef6686_write_memory(0x1D71U, 0U)) return false;
    if (!tef6686_write_memory(0x0EA0U, TEF_MPX_HOOK)) return false;
    if (!tef_write_mem_fast(TEF_MPX_CONTROL, (uint16_t)(TEF_MPX_CONTROL + 2U))) return false;
    if (!tef_write_mem_fast((uint16_t)(TEF_MPX_CONTROL + 1U), 128U)) return false;
    return true;
}

bool tef6686_mpx_read(int8_t *samples)
{
    uint16_t left = 1U, speed = 0U;
    for (uint8_t i = 0U; i < 12U; i++) {
        if (!tef_read_memory((uint16_t)(TEF_MPX_CONTROL + 1U), &left)) return false;
        if (left == 0U) break;
        tef_delay_ms(1U);
    }
    if (left != 0U) return false;
    if (!tef_read_memory(TEF_MPX_RATE, &speed)) return false;
    uint32_t rate = (uint32_t)speed * 1125UL / 128UL;
    if (rate < 150000UL || rate > 180000UL) return false;
    for (uint16_t idx = 0U; idx < 512U; idx = (uint16_t)(idx + 8U)) {
        uint16_t addr = (uint16_t)(TEF_MPX_CONTROL + 2U + idx / 2U);
        uint8_t cmd[7] = {
            0xFAU, 0x81U, 0x01U, 0x00U, 0x10U,
            (uint8_t)(addr >> 8), (uint8_t)addr
        };
        if (!i2c1_write(TEF6686_I2C_ADDR, cmd, 7U)) return false;
        tef_delay_us(30U);
        if (!i2c1_read(TEF6686_I2C_ADDR, (uint8_t *)&samples[idx], 8U)) return false;
    }
    (void)tef_write_mem_fast(TEF_MPX_CONTROL, (uint16_t)(TEF_MPX_CONTROL + 2U));
    (void)tef_write_mem_fast((uint16_t)(TEF_MPX_CONTROL + 1U), 128U);
    return true;
}

bool tef6686_mpx_stop(void)
{
    return tef_write_mem_fast((uint16_t)(TEF_MPX_CONTROL + 1U), 0U);
}
#endif

bool tef6686_set_deemphasis(uint16_t us)
{
    uint16_t p[1] = { us };
    return tef6686_set_cmd(TEF_MOD_FM, 31U, p, 1U);
}

bool tef6686_set_softmute(bool on)
{
    uint16_t p[2] = { on ? 1U : 0U, 200U };
    return tef6686_set_cmd(TEF_MOD_FM, 45U, p, 2U);
}

bool tef6686_set_noise_blanker(uint8_t level)
{
    uint16_t mode = (level == 0U) ? 0U : 1U;
    uint16_t start = (level == 0U) ? 1000U : (uint16_t)(level * 20U * 10U);
    uint16_t p[2] = { mode, start };
    return tef6686_set_cmd(TEF_MOD_FM, 23U, p, 2U);
}

bool tef6686_set_softmute_am(bool on)
{
    uint16_t p[2] = { on ? 1U : 0U, 250U };
    return tef6686_set_cmd(TEF_MOD_AM, 45U, p, 2U);
}

bool tef6686_set_noise_blanker_am(uint8_t level)
{
    uint16_t mode = (level == 0U) ? 0U : 1U;
    uint16_t start = (level == 0U) ? 1000U : (uint16_t)(level * 20U * 10U);
    uint16_t p[2] = { mode, start };
    if (!tef6686_set_cmd(TEF_MOD_AM, 23U, p, 2U)) return false;
    uint16_t pa[2] = { mode, 1000U };
    return tef6686_set_cmd(TEF_MOD_AM, 24U, pa, 2U);
}

bool tef6686_set_highcut_am(bool on, uint16_t hz)
{
    uint16_t p[2] = { on ? 1U : 0U, hz };
    return tef6686_set_cmd(TEF_MOD_AM, 55U, p, 2U);
}

bool tef6686_set_highcut_min_am(bool on, uint16_t hz)
{
    uint16_t p[2] = { on ? 1U : 0U, hz };
    return tef6686_set_cmd(TEF_MOD_AM, 56U, p, 2U);
}

bool tef6686_set_am_cochannel(uint8_t idx)
{
    if (idx == 0U) {
        uint16_t p[4] = { 0U, 2U, 0U, 0U };
        return tef6686_set_cmd(TEF_MOD_AM, 14U, p, 4U);
    }
    static const uint16_t starts[3] = { 200U, 500U, 1000U };
    static const uint16_t levels[3] = { 1U, 1U, 2U };
    uint8_t i = (idx > 3U) ? 2U : (uint8_t)(idx - 1U);
    uint16_t p[4] = { 1U, 2U, starts[i], levels[i] };
    return tef6686_set_cmd(TEF_MOD_AM, 14U, p, 4U);
}

bool tef6686_set_stereo_thr(uint8_t idx)
{
    if (idx == 0U) return true;
    static const uint16_t starts[4] = { 0U, 100U, 200U, 400U };
    uint8_t i = (idx > 3U) ? 3U : idx;
    uint16_t st[3] = { 3U, starts[i], 60U };
    if (!tef6686_set_cmd(TEF_MOD_FM, 62U, st, 3U)) return false;
    uint16_t noise[3] = { 3U, 240U, 200U };
    if (!tef6686_set_cmd(TEF_MOD_FM, 63U, noise, 3U)) return false;
    uint16_t mph[3] = { 3U, 240U, 200U };
    return tef6686_set_cmd(TEF_MOD_FM, 64U, mph, 3U);
}

bool tef6686_set_fmsi(bool on)
{
    uint16_t p[1] = { on ? 1U : 0U };
    if (!tef6686_set_cmd(TEF_MOD_FM, 32U, p, 1U)) return false;
    if (!on) return true;
    uint16_t bt[2] = { 10U, 10U };
    if (!tef6686_set_cmd(TEF_MOD_FM, 90U, bt, 2U)) return false;
    uint16_t bg[4] = { 700U, 600U, 500U, 400U };
    if (!tef6686_set_cmd(TEF_MOD_FM, 91U, bg, 4U)) return false;
    uint16_t bb[4] = { 100U, 75U, 50U, 25U };
    return tef6686_set_cmd(TEF_MOD_FM, 92U, bb, 4U);
}

bool tef6686_set_fm_agc(uint16_t agc)
{
    uint16_t p[2] = { (uint16_t)(agc * 10U), 0U };
    return tef6686_set_cmd(TEF_MOD_FM, 11U, p, 2U);
}

bool tef6686_set_am_agc(uint16_t agc)
{
    uint16_t p[1] = { (uint16_t)(agc * 10U) };
    return tef6686_set_cmd(TEF_MOD_AM, 11U, p, 1U);
}

bool tef6686_set_highcut(bool on, uint16_t hz)
{
    uint16_t p[2] = { on ? 1U : 0U, hz };
    return tef6686_set_cmd(TEF_MOD_FM, 55U, p, 2U);
}

bool tef6686_set_mono(bool mono)
{
    uint16_t p[2] = { mono ? 2U : 0U, 400U };
    return tef6686_set_cmd(TEF_MOD_FM, 66U, p, 2U);
}
