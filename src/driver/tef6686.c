#include "driver/tef6686.h"
#include "driver/tef6686_dsp.h"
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
    I2C1->TIMINGR = 0x30420F13U;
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

bool tef6686_load_dsp_init(void)
{
    const uint8_t *data = tef_dsp_init;
    uint16_t len = (uint16_t)TEF_DSP_INIT_LEN;
    uint16_t pos = 0U;
    while (pos < len) {
        uint8_t chunk_len = data[pos++];
        if (chunk_len == 0U) break;
        if ((uint32_t)pos + chunk_len > len) return false;
        if (chunk_len == 2U && data[pos] == 0xFFU) {
            uint8_t delay = data[pos + 1U];
            pos += 2U;
            tef_delay_ms(delay);
        } else {
            if (!i2c1_write(TEF6686_I2C_ADDR, &data[pos], chunk_len)) return false;
            tef_delay_ms(2U);
            pos = (uint16_t)(pos + chunk_len);
        }
    }
    return true;
}

bool tef6686_full_init(void)
{
    tef6686_bus_init();
    tef_delay_ms(50U);
    /* Hard reset tuner (module 0x1E, 0x5A5A) then load DSP patch cleanly */
    uint8_t rst[5] = { 0x1EU, 0x5AU, 0x01U, 0x5AU, 0x5AU };
    if (!tef6686_write_raw(rst, 5U)) return false;
    tef_delay_ms(10U);
    if (!tef6686_load_dsp_init()) return false;
    tef_delay_ms(50U);
    int16_t st = tef6686_get_state();
    if (st < 0) return false;

    /* normal operation mode (0 = run, 1 = standby) */
    uint16_t mode[1] = { 0U };
    (void)tef6686_set_cmd(TEF_MOD_SYSTEM, 1U, mode, 1U);

    /* audio routing/config from PE5PVB + tehniq3 tuner_init_tab */
    uint16_t ana_out[2] = { 0x0080U, 0x0001U };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 21U, ana_out, 2U);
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
    /* RDS enable */
    uint16_t rds[3] = { 1U, 1U, 0U };
    (void)tef6686_set_cmd(TEF_MOD_FM, 81U, rds, 3U);
    /* unmute + volume (0..100 -> -599..50), default 65% */
    uint16_t unmute[1] = { 0U };
    uint16_t vol[1] = { (uint16_t)(int16_t)(-599 + (65 * 649) / 100) };
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 11U, unmute, 1U);
    (void)tef6686_set_cmd(TEF_MOD_AUDIO, 10U, vol, 1U);
    return true;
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

bool tef6686_set_frequency_khz(uint32_t khz)
{
    uint16_t p[2] = { 1U, (uint16_t)(khz / 10U) };
    return tef6686_set_cmd(TEF_MOD_FM, 1U, p, 2U);
}

bool tef6686_get_quality(uint16_t q[7])
{
    return tef6686_get_cmd(TEF_MOD_FM, 128U, q, 7U);
}

bool tef6686_get_status(uint16_t *status)
{
    return tef6686_get_cmd(TEF_MOD_FM, 133U, status, 1U);
}

bool tef6686_set_volume(int16_t volume)
{
    if (volume < 0) volume = 0;
    if (volume > 100) volume = 100;
    /* map 0..100 -> -599..50 */
    int32_t v = -599 + ((int32_t)volume * 649) / 100;
    uint16_t p[1] = { (uint16_t)(int16_t)v };
    return tef6686_set_cmd(TEF_MOD_AUDIO, 10U, p, 1U);
}

bool tef6686_set_mute(bool mute)
{
    uint16_t p[1] = { mute ? 1U : 0U };
    return tef6686_set_cmd(TEF_MOD_AUDIO, 11U, p, 1U);
}
