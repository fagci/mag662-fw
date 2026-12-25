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

/* ---------------- Pin scan ---------------- */
typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
    char name[5];
    uint8_t up, dn, is_float;
} pin_info_t;
static pin_info_t pins[40];
static uint8_t pin_count;

static void add_pin(GPIO_TypeDef *port, char port_letter, uint8_t pin)
{
    pin_info_t *p = &pins[pin_count++];
    p->port = port; p->pin = pin;
    p->name[0] = 'P'; p->name[1] = port_letter;
    if (pin >= 10U) {
        p->name[2] = '1'; p->name[3] = (char)('0' + (pin - 10U)); p->name[4] = '\0';
    } else {
        p->name[2] = (char)('0' + pin); p->name[3] = '\0';
    }
}
static void build_pin_list(void)
{
    pin_count = 0U;
    for (uint8_t i = 0; i < 16U; i++) {
        if (i == 9U || i == 10U || i == 13U || i == 14U) continue;
        add_pin(GPIOA, 'A', i);
    }
    for (uint8_t i = 0; i < 16U; i++) add_pin(GPIOB, 'B', i);
    add_pin(GPIOC, 'C', 13U);
}
static void update_pins(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;
    for (uint8_t i = 0; i < pin_count; i++) {
        pin_info_t *p = &pins[i];
        uint32_t shift = (uint32_t)p->pin * 2U;
        uint32_t mask = 1UL << p->pin;
        p->port->MODER = (p->port->MODER & ~(3UL << shift));
        p->port->PUPDR = (p->port->PUPDR & ~(3UL << shift)) | (1UL << shift);
        delay_cycles(200U);
        p->up = (p->port->IDR & mask) ? 1U : 0U;
        p->port->PUPDR = (p->port->PUPDR & ~(3UL << shift)) | (2UL << shift);
        delay_cycles(200U);
        p->dn = (p->port->IDR & mask) ? 1U : 0U;
        p->port->PUPDR &= ~(3UL << shift);
        p->port->MODER |= (3UL << shift);
        p->is_float = (p->up == 1U && p->dn == 0U) ? 1U : 0U;
    }
}
static void cmd_pins(void)
{
    build_pin_list();
    update_pins();
    for (uint8_t i = 0; i < pin_count; i++) {
        const pin_info_t *p = &pins[i];
        uart_puts(p->name);
        uart_puts(" up="); uart_u8(p->up);
        uart_puts(" dn="); uart_u8(p->dn);
        uart_puts(" ");
        if (p->up == 1U && p->dn == 0U) uart_puts("FLOAT");
        else if (p->up == 0U && p->dn == 0U) uart_puts("LOW");
        else if (p->up == 1U && p->dn == 1U) uart_puts("HIGH");
        else uart_puts("WEIRD");
        uart_puts("\r\n");
    }
}

/* ---------------- SPI scan ---------------- */
static uint8_t spi_xfer(SPI_TypeDef *spi, uint8_t value)
{
    while ((spi->SR & SPI_SR_TXE) == 0U) {}
    spi->DR = value;
    while ((spi->SR & SPI_SR_RXNE) == 0U) {}
    return (uint8_t)spi->DR;
}
static uint8_t disp_spi_mode3;

static void spi_init(SPI_TypeDef *spi)
{
    spi->CR1 = 0U; spi->CR2 = 0U;
    uint32_t cr1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
                   SPI_CR1_BR_0 | SPI_CR1_BR_1 | SPI_CR1_SPE;
    if (disp_spi_mode3) cr1 |= SPI_CR1_CPOL | SPI_CR1_CPHA;
    spi->CR1 = cr1;
}
static uint8_t pin_is_spi_pin(const pin_info_t *p, uint8_t spi_index)
{
    if (spi_index == 0U) return (p->port == GPIOA && (p->pin == 5U || p->pin == 6U || p->pin == 7U));
    if (spi_index == 1U) return (p->port == GPIOB && (p->pin == 3U || p->pin == 4U || p->pin == 5U));
    return (p->port == GPIOB && (p->pin == 13U || p->pin == 14U || p->pin == 15U));
}
static void spi_scan_bus(SPI_TypeDef *spi, uint8_t spi_index, const char *label)
{
    if (spi_index == 0U) {
        gpio_af(GPIOA, 5U, 0U, 0U); gpio_af(GPIOA, 6U, 0U, 2U); gpio_af(GPIOA, 7U, 0U, 0U);
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    } else if (spi_index == 1U) {
        gpio_af(GPIOB, 3U, 0U, 0U); gpio_af(GPIOB, 4U, 0U, 2U); gpio_af(GPIOB, 5U, 0U, 0U);
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    } else {
        gpio_af(GPIOB, 13U, 0U, 0U); gpio_af(GPIOB, 14U, 0U, 2U); gpio_af(GPIOB, 15U, 0U, 0U);
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    }
    spi_init(spi);
    uart_puts("SPI "); uart_puts(label); uart_puts(":\r\n");
    uint8_t tried = 0U, found = 0U;
    const uint8_t tx[4] = {0x00U, 0xFFU, 0xAAU, 0x55U};
    for (uint8_t i = 0; i < pin_count; i++) {
        const pin_info_t *p = &pins[i];
        if (!p->is_float || pin_is_spi_pin(p, spi_index)) continue;
        tried++;
        gpio_out(p->port, p->pin, 1U);
        delay_cycles(50U);
        gpio_out(p->port, p->pin, 0U);
        delay_cycles(50U);
        uint8_t rx[4];
        for (uint8_t j = 0; j < 4U; j++) rx[j] = spi_xfer(spi, tx[j]);
        while ((spi->SR & SPI_SR_BSY) != 0U) {}
        gpio_out(p->port, p->pin, 1U);
        gpio_analog(p->port, p->pin);
        uint8_t any = 0U;
        for (uint8_t j = 0; j < 4U; j++) if (rx[j] != 0U) any = 1U;
        if (any) {
            found++;
            uart_puts("  CS="); uart_puts(p->name); uart_puts(" rx=");
            for (uint8_t j = 0; j < 4U; j++) { if (j) uart_putc(' '); uart_hex8(rx[j]); }
            uart_puts("\r\n");
        }
    }
    spi->CR1 = 0U;
    uart_puts("  tried="); uart_u8(tried);
    uart_puts(" found="); uart_u8(found); uart_puts("\r\n");
}
static void cmd_spi(void)
{
    build_pin_list();
    update_pins();
    spi_scan_bus(SPI1, 0U, "1(PA5/6/7)");
    spi_scan_bus(SPI1, 1U, "1(PB3/4/5)");
    spi_scan_bus(SPI2, 2U, "2(PB13/14/15)");
}

/* ---------------- I2C scan ---------------- */
static uint8_t i2c_probe_addr(I2C_TypeDef *i2c, uint8_t addr7)
{
    uint32_t t;
    for (t = 0; t < 50000U; t++) if ((i2c->ISR & I2C_ISR_BUSY) == 0U) break;
    if ((i2c->ISR & I2C_ISR_BUSY) != 0U) return 0U;
    i2c->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    i2c->CR2 = ((uint32_t)addr7 << 1) | (1UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_START | I2C_CR2_AUTOEND;
    uint8_t nack = 0U, done = 0U;
    for (t = 0; t < 50000U; t++) {
        uint32_t isr = i2c->ISR;
        if (isr & I2C_ISR_NACKF) { nack = 1U; done = 1U; break; }
        if (isr & I2C_ISR_TXIS) i2c->TXDR = 0U;
        if (isr & I2C_ISR_STOPF) { done = 1U; break; }
    }
    for (t = 0; t < 50000U; t++) {
        uint32_t isr = i2c->ISR;
        if (isr & I2C_ISR_NACKF) nack = 1U;
        if (isr & I2C_ISR_STOPF) { done = 1U; break; }
    }
    i2c->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    return (done != 0U && nack == 0U) ? 1U : 0U;
}
static void i2c_scan_bus(uint8_t bus_index, const char *label)
{
    I2C_TypeDef *i2c;
    if (bus_index == 0U) {
        i2c = I2C1;
        RCC->APB1RSTR |= RCC_APB1RSTR_I2C1RST; RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C1RST;
        RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
        gpio_af_od(GPIOB, 6U, 1U); gpio_af_od(GPIOB, 7U, 1U);
    } else {
        i2c = I2C2;
        RCC->APB1RSTR |= RCC_APB1RSTR_I2C2RST; RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C2RST;
        RCC->APB1ENR |= RCC_APB1ENR_I2C2EN;
        if (bus_index == 1U) { gpio_af_od(GPIOB, 10U, 6U); gpio_af_od(GPIOB, 11U, 6U); }
        else { gpio_af_od(GPIOB, 13U, 6U); gpio_af_od(GPIOB, 14U, 6U); }
    }
    i2c->CR1 = 0U;
    i2c->TIMINGR = 0x30420F13U;
    i2c->CR2 = 0U;
    i2c->CR1 = I2C_CR1_PE;
    uart_puts("I2C "); uart_puts(label); uart_puts(":\r\n");
    uint8_t found = 0U;
    for (uint8_t a = 0x08U; a <= 0x77U; a++) {
        if (i2c_probe_addr(i2c, a)) {
            uart_puts("  ACK 0x"); uart_hex8(a); uart_puts("\r\n"); found++;
        }
    }
    uart_puts("  found="); uart_u8(found); uart_puts("\r\n");
    i2c->CR1 = 0U;
    if (bus_index == 0U) { gpio_analog(GPIOB, 6U); gpio_analog(GPIOB, 7U); }
    else if (bus_index == 1U) { gpio_analog(GPIOB, 10U); gpio_analog(GPIOB, 11U); }
    else { gpio_analog(GPIOB, 13U); gpio_analog(GPIOB, 14U); }
}
static void cmd_i2c(void)
{
    i2c_scan_bus(0U, "1(PB6/7)");
    i2c_scan_bus(1U, "2(PB10/11)");
    i2c_scan_bus(2U, "2(PB13/14)");
}

/* ---------------- Display probe (SPI1 PA5=SCK PA7=MOSI) ---------------- */
typedef struct { GPIO_TypeDef *port; uint8_t pin; const char *name; } dpin_t;
static const dpin_t cand_pins[] = {
    { GPIOA, 4U, "PA4" }, { GPIOA, 6U, "PA6" }, { GPIOA, 1U, "PA1" },
    { GPIOA, 2U, "PA2" }, { GPIOA, 12U, "PA12" }, { GPIOA, 15U, "PA15" },
};
static const dpin_t cand_high[] = {
    { GPIOA, 0U, "PA0" }, { GPIOA, 8U, "PA8" }, { GPIOA, 11U, "PA11" },
    { GPIOB, 12U, "PB12" }, { GPIOB, 14U, "PB14" },
};
static const dpin_t cand_float[] = {
    { GPIOA, 1U, "PA1" }, { GPIOA, 2U, "PA2" }, { GPIOA, 4U, "PA4" },
    { GPIOA, 5U, "PA5" }, { GPIOA, 6U, "PA6" }, { GPIOA, 7U, "PA7" },
    { GPIOA, 12U, "PA12" }, { GPIOA, 15U, "PA15" },
    { GPIOB, 0U, "PB0" }, { GPIOB, 1U, "PB1" }, { GPIOB, 3U, "PB3" },
    { GPIOB, 4U, "PB4" }, { GPIOB, 5U, "PB5" }, { GPIOB, 8U, "PB8" },
    { GPIOB, 9U, "PB9" }, { GPIOB, 10U, "PB10" }, { GPIOB, 11U, "PB11" },
    { GPIOC, 13U, "PC13" },
};
static const dpin_t cand_all[] = {
    { GPIOA, 1U, "PA1" }, { GPIOA, 2U, "PA2" }, { GPIOA, 4U, "PA4" },
    { GPIOA, 5U, "PA5" }, { GPIOA, 6U, "PA6" }, { GPIOA, 7U, "PA7" },
    { GPIOA, 12U, "PA12" }, { GPIOA, 15U, "PA15" },
    { GPIOB, 0U, "PB0" }, { GPIOB, 1U, "PB1" }, { GPIOB, 3U, "PB3" },
    { GPIOB, 4U, "PB4" }, { GPIOB, 5U, "PB5" }, { GPIOB, 8U, "PB8" },
    { GPIOB, 9U, "PB9" }, { GPIOB, 10U, "PB10" }, { GPIOB, 11U, "PB11" },
    { GPIOC, 13U, "PC13" },
    { GPIOA, 0U, "PA0" }, { GPIOA, 8U, "PA8" }, { GPIOA, 11U, "PA11" },
    { GPIOB, 2U, "PB2" }, { GPIOB, 12U, "PB12" }, { GPIOB, 13U, "PB13" },
    { GPIOB, 14U, "PB14" }, { GPIOB, 15U, "PB15" },
};
#define CAND_COUNT (sizeof(cand_pins)/sizeof(cand_pins[0]))
#define HIGH_COUNT (sizeof(cand_high)/sizeof(cand_high[0]))
#define FLOAT_COUNT (sizeof(cand_float)/sizeof(cand_float[0]))
#define ALL_COUNT (sizeof(cand_all)/sizeof(cand_all[0]))

static SPI_TypeDef *disp_spi;

static void lcd_cmd_pin(const dpin_t *cs, const dpin_t *dc, uint8_t b)
{
    gpio_out(dc->port, dc->pin, 0U);
    gpio_out(cs->port, cs->pin, 0U);
    spi_xfer(disp_spi, b);
}
static void lcd_data_pin(const dpin_t *cs, const dpin_t *dc, uint8_t b)
{
    gpio_out(dc->port, dc->pin, 1U);
    gpio_out(cs->port, cs->pin, 0U);
    spi_xfer(disp_spi, b);
}
static void lcd_send_init(const dpin_t *cs, const dpin_t *dc)
{
    static const uint8_t init_cmds[] = {
        0xE2U, 0xAEU, 0x40U, 0xA0U, 0xA6U, 0xA2U, 0xC0U, 0x25U,
        0x81U, 0x20U, 0x2FU, 0xF8U, 0x00U
    };
    for (uint32_t i = 0; i < sizeof(init_cmds); i++) lcd_cmd_pin(cs, dc, init_cmds[i]);
    delay_cycles(200000U);
    lcd_cmd_pin(cs, dc, 0xAFU);
}

static void lcd_fill_pattern(const dpin_t *cs, const dpin_t *dc)
{
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_pin(cs, dc, (uint8_t)(0xB0U | page));
        lcd_cmd_pin(cs, dc, 0x10U);
        lcd_cmd_pin(cs, dc, 0x00U);
        uint8_t val = (page < 4U) ? 0xFFU : 0x00U;
        for (uint16_t col = 0; col < 128U; col++) lcd_data_pin(cs, dc, val);
    }
}

static void lcd_init_and_fill(const dpin_t *cs, const dpin_t *dc, const dpin_t *rst)
{
    gpio_out(cs->port, cs->pin, 1U);
    gpio_out(dc->port, dc->pin, 0U);
    gpio_out(rst->port, rst->pin, 1U);
    delay_cycles(2000U);
    gpio_out(rst->port, rst->pin, 0U);
    delay_cycles(20000U);
    gpio_out(rst->port, rst->pin, 1U);
    delay_cycles(20000U);
    lcd_send_init(cs, dc);
    lcd_fill_pattern(cs, dc);
    gpio_out(cs->port, cs->pin, 1U);
}

static void lcd_init_and_fill_norst(const dpin_t *cs, const dpin_t *dc)
{
    gpio_out(cs->port, cs->pin, 1U);
    gpio_out(dc->port, dc->pin, 0U);
    delay_cycles(2000U);
    lcd_send_init(cs, dc);
    lcd_fill_pattern(cs, dc);
    gpio_out(cs->port, cs->pin, 1U);
}

static void dpin_restore(const dpin_t *p)
{
    gpio_analog(p->port, p->pin);
}

static void lcd_off(const dpin_t *cs, const dpin_t *dc)
{
    gpio_out(dc->port, dc->pin, 0U);
    gpio_out(cs->port, cs->pin, 0U);
    spi_xfer(disp_spi, 0xAEU);
    gpio_out(cs->port, cs->pin, 1U);
}
static void cmd_disp(uint8_t mode)
{
    uint8_t pair_mode = 0U;
    uint8_t all_mode = 0U;
    if (mode == 0U || mode == 4U || mode == 7U) {
        disp_spi = SPI1;
        gpio_af(GPIOA, 5U, 0U, 0U);
        gpio_af(GPIOA, 7U, 0U, 0U);
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    } else if (mode == 1U || mode == 5U || mode == 8U) {
        disp_spi = SPI1;
        gpio_af(GPIOB, 3U, 0U, 0U);
        gpio_af(GPIOB, 5U, 0U, 0U);
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    } else {
        disp_spi = SPI2;
        gpio_af(GPIOB, 13U, 0U, 0U);
        gpio_af(GPIOB, 15U, 0U, 0U);
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    }
    if (mode >= 4U) pair_mode = 1U;
    if (mode >= 7U) all_mode = 1U;

    spi_init(disp_spi);
    uint16_t idx = 0U;
    if (pair_mode == 0U) {
        const dpin_t *cands = cand_pins;
        uint32_t cand_count = CAND_COUNT;
        if (mode == 3U) { cands = cand_high; cand_count = HIGH_COUNT; }
        for (uint32_t ci = 0; ci < cand_count; ci++) {
            for (uint32_t di = 0; di < cand_count; di++) {
                if (di == ci) continue;
                for (uint32_t ri = 0; ri < cand_count; ri++) {
                    if (ri == ci || ri == di) continue;
                    uart_puts("TRY "); uart_u8((uint8_t)idx);
                    uart_puts(" CS="); uart_puts(cands[ci].name);
                    uart_puts(" DC="); uart_puts(cands[di].name);
                    uart_puts(" RST="); uart_puts(cands[ri].name); uart_puts("\r\n");
                    lcd_init_and_fill(&cands[ci], &cands[di], &cands[ri]);
                    delay_cycles(1200000U);
                    uart_puts("OFF "); uart_u8((uint8_t)idx); uart_puts("\r\n");
                    lcd_off(&cands[ci], &cands[di]);
                    dpin_restore(&cands[ci]); dpin_restore(&cands[di]); dpin_restore(&cands[ri]);
                    idx++;
                }
            }
        }
    } else {
        /* Pair scan: CS/DC over candidate pins, RST untouched (held high in all_mode) */
        dpin_t list[32];
        uint32_t n = 0U;
        const dpin_t *src = all_mode ? cand_all : cand_float;
        uint32_t src_n = all_mode ? ALL_COUNT : FLOAT_COUNT;
        for (uint32_t i = 0; i < src_n; i++) {
            const dpin_t *p = &src[i];
            if ((mode == 4U || mode == 7U) && p->port == GPIOA && (p->pin == 5U || p->pin == 7U)) continue;
            if ((mode == 5U || mode == 8U) && p->port == GPIOB && (p->pin == 3U || p->pin == 5U)) continue;
            if ((mode == 6U || mode == 9U) && p->port == GPIOB && (p->pin == 13U || p->pin == 15U)) continue;
            list[n++] = *p;
        }
        for (uint32_t i = 0; i < n; i++) {
            if (all_mode) gpio_out(list[i].port, list[i].pin, 1U);
            else gpio_analog(list[i].port, list[i].pin);
        }
        for (uint32_t ci = 0; ci < n; ci++) {
            for (uint32_t di = 0; di < n; di++) {
                if (di == ci) continue;
                uart_puts("TRY "); uart_u8((uint8_t)idx);
                uart_puts(" CS="); uart_puts(list[ci].name);
                uart_puts(" DC="); uart_puts(list[di].name);
                uart_puts(" RST=-\r\n");
                lcd_init_and_fill_norst(&list[ci], &list[di]);
                delay_cycles(all_mode ? 300000U : 800000U);
                uart_puts("OFF "); uart_u8((uint8_t)idx); uart_puts("\r\n");
                lcd_off(&list[ci], &list[di]);
                if (all_mode) {
                    gpio_out(list[ci].port, list[ci].pin, 1U);
                    gpio_out(list[di].port, list[di].pin, 1U);
                } else {
                    dpin_restore(&list[ci]); dpin_restore(&list[di]);
                }
                idx++;
            }
        }
        if (all_mode) {
            for (uint32_t i = 0; i < n; i++) gpio_analog(list[i].port, list[i].pin);
        }
    }
    disp_spi->CR1 = 0U;
}

static void cmd_disp24(void)
{
    /* Reproduce combo 24 from mode 7: SPI1 PA5/PA7, CS=PA2, DC=PA4, RST held high */
    disp_spi = SPI1;
    gpio_af(GPIOA, 5U, 0U, 0U);
    gpio_af(GPIOA, 7U, 0U, 0U);
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    spi_init(disp_spi);
    for (uint32_t i = 0; i < ALL_COUNT; i++) {
        if (cand_all[i].port == GPIOA && (cand_all[i].pin == 5U || cand_all[i].pin == 7U)) continue;
        gpio_out(cand_all[i].port, cand_all[i].pin, 1U);
    }
    gpio_out(GPIOA, 3U, 1U); /* backlight on */
    dpin_t cs = { GPIOA, 2U, "PA2" };
    dpin_t dc = { GPIOA, 4U, "PA4" };
    uart_puts("DISP24 ON\r\n");
    lcd_init_and_fill_norst(&cs, &dc);
    delay_cycles(5000000U);
    uart_puts("DISP24 OFF\r\n");
    lcd_off(&cs, &dc);
    for (uint32_t i = 0; i < ALL_COUNT; i++) gpio_analog(cand_all[i].port, cand_all[i].pin);
    disp_spi->CR1 = 0U;
}

static void cmd_dispmin(void)
{
    /* Minimal hookup: SPI1 PA5/PA7, CS=PA2, DC=PA4, backlight PA3; other pins untouched */
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN |
                   RCC_IOPENR_GPIOCEN | RCC_IOPENR_GPIOHEN;
    disp_spi = SPI1;
    gpio_af(GPIOA, 5U, 0U, 0U);
    gpio_af(GPIOA, 7U, 0U, 0U);
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    spi_init(disp_spi);
    gpio_out(GPIOA, 3U, 1U); /* backlight */
    dpin_t cs = { GPIOA, 2U, "PA2" };
    dpin_t dc = { GPIOA, 4U, "PA4" };
    uart_puts("DISPMIN ON\r\n");
    lcd_init_and_fill_norst(&cs, &dc);
    delay_cycles(5000000U);
    uart_puts("DISPMIN OFF\r\n");
    lcd_off(&cs, &dc);
    dpin_restore(&cs); dpin_restore(&dc);
    disp_spi->CR1 = 0U;
}

static void lcd_setup_found(void)
{
    disp_spi = SPI1;
    gpio_af(GPIOA, 5U, 0U, 0U);
    gpio_af(GPIOA, 7U, 0U, 0U);
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    spi_init(disp_spi);
    gpio_out(GPIOA, 3U, 1U); /* backlight on */
    gpio_out(GPIOA, 2U, 1U); /* CS high */
    gpio_out(GPIOA, 4U, 0U); /* DC low */
    gpio_out(GPIOA, 1U, 1U); /* RST high */
    delay_cycles(5000U);
    gpio_out(GPIOA, 1U, 0U); /* reset pulse */
    delay_cycles(50000U);
    gpio_out(GPIOA, 1U, 1U);
    delay_cycles(50000U);
}

static void cmd_lcdtest(void)
{
    lcd_setup_found();
    dpin_t cs = { GPIOA, 2U, "PA2" };
    dpin_t dc = { GPIOA, 4U, "PA4" };
    lcd_send_init(&cs, &dc);
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_pin(&cs, &dc, (uint8_t)(0xB0U | page));
        lcd_cmd_pin(&cs, &dc, 0x10U);
        lcd_cmd_pin(&cs, &dc, 0x00U);
        for (uint16_t col = 0; col < 128U; col++) {
            uint8_t v = 0x00U;
            if (page == 0U || page == 7U || col == 0U || col == 127U) v = 0xFFU;
            lcd_data_pin(&cs, &dc, v);
        }
    }
    uart_puts("LCDTEST DONE\r\n");
}

static void lcd_clear_white(const dpin_t *cs, const dpin_t *dc)
{
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_pin(cs, dc, (uint8_t)(0xB0U | page));
        lcd_cmd_pin(cs, dc, 0x10U);
        lcd_cmd_pin(cs, dc, 0x00U);
        for (uint16_t col = 0; col < 128U; col++) lcd_data_pin(cs, dc, 0x00U);
    }
}

static void cmd_lcdclear(void)
{
    lcd_setup_found();
    dpin_t cs = { GPIOA, 2U, "PA2" };
    dpin_t dc = { GPIOA, 4U, "PA4" };
    lcd_send_init(&cs, &dc);
    lcd_clear_white(&cs, &dc);
    uart_puts("LCD CLEAR\r\n");
}

static void lcd_draw_border(const dpin_t *cs, const dpin_t *dc)
{
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_pin(cs, dc, (uint8_t)(0xB0U | page));
        lcd_cmd_pin(cs, dc, 0x10U);
        lcd_cmd_pin(cs, dc, 0x00U);
        for (uint16_t col = 0; col < 128U; col++) {
            uint8_t v = (page == 0U || page == 7U || col == 0U || col == 127U) ? 0xFFU : 0x00U;
            lcd_data_pin(cs, dc, v);
        }
    }
}

static void cmd_lcdtune(void)
{
    lcd_setup_found();
    dpin_t cs = { GPIOA, 2U, "PA2" };
    dpin_t dc = { GPIOA, 4U, "PA4" };
    lcd_send_init(&cs, &dc);
    lcd_draw_border(&cs, &dc);
    for (;;) {
        for (uint8_t v = 0U; v < 64U; v++) {
            lcd_cmd_pin(&cs, &dc, 0x81U);
            lcd_cmd_pin(&cs, &dc, v);
            uart_puts("CONTRAST "); uart_hex8(v); uart_puts("\r\n");
            delay_cycles(2000000U);
            if ((USART1->ISR & USART_ISR_RXNE) != 0U) {
                (void)USART1->RDR;
                uart_puts("TUNE DONE\r\n");
                return;
            }
        }
    }
}

static void cmd_demo(void)
{
    ST7565_Init();
    ST7565_FillScreen(0);
    ST7565_Blit();
    DrawRect(0, 0, LCD_WIDTH, LCD_HEIGHT, C_FILL);
    PrintSmall(4, 10, "MAG662");
    PrintMedium(4, 24, "TEF6686");
    PrintBiggestDigitsEx(64, 44, POS_C, C_FILL, "123.45");
    ST7565_Blit();
    uart_puts("DEMO DONE\r\n");
}

static void cmd_contrast(const char *arg)
{
    uint8_t v = 0U;
    while (*arg >= '0' && *arg <= '9') {
        v = (uint8_t)(v * 10U + (uint8_t)(*arg - '0'));
        arg++;
    }
    if (v > 15U) v = 15U;
    ST7565_SetContrast(v);
    uart_puts("OK\r\n");
}

static void cmd_lcdblack(void)
{
    ST7565_Init();
    ST7565_FillScreen(0xFFU);
    ST7565_Blit();
    uart_puts("LCD BLACK\r\n");
}

static void cmd_lcdwhite(void)
{
    ST7565_Init();
    ST7565_FillScreen(0x00U);
    ST7565_Blit();
    uart_puts("LCD WHITE\r\n");
}

static void cmd_oldblack(void)
{
    lcd_setup_found();
    dpin_t cs = { GPIOA, 2U, "PA2" };
    dpin_t dc = { GPIOA, 4U, "PA4" };
    lcd_send_init(&cs, &dc);
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_pin(&cs, &dc, (uint8_t)(0xB0U | page));
        lcd_cmd_pin(&cs, &dc, 0x10U);
        lcd_cmd_pin(&cs, &dc, 0x00U);
        for (uint16_t col = 0; col < 128U; col++) lcd_data_pin(&cs, &dc, 0xFFU);
    }
    uart_puts("OLD BLACK\r\n");
}

static void cmd_dcscan(void)
{
    static const dpin_t cand[] = {
        { GPIOA, 4U, "PA4" }, { GPIOA, 6U, "PA6" }, { GPIOA, 12U, "PA12" },
        { GPIOA, 15U, "PA15" }, { GPIOA, 0U, "PA0" }, { GPIOA, 8U, "PA8" },
        { GPIOA, 11U, "PA11" },
        { GPIOB, 0U, "PB0" }, { GPIOB, 1U, "PB1" }, { GPIOB, 2U, "PB2" },
        { GPIOB, 3U, "PB3" }, { GPIOB, 4U, "PB4" }, { GPIOB, 5U, "PB5" },
        { GPIOB, 8U, "PB8" }, { GPIOB, 9U, "PB9" }, { GPIOB, 10U, "PB10" },
        { GPIOB, 11U, "PB11" }, { GPIOB, 12U, "PB12" }, { GPIOB, 13U, "PB13" },
        { GPIOB, 14U, "PB14" }, { GPIOB, 15U, "PB15" },
        { GPIOC, 13U, "PC13" }, { GPIOC, 14U, "PC14" }, { GPIOC, 15U, "PC15" },
        { GPIOH, 0U, "PH0" }, { GPIOH, 1U, "PH1" },
    };
    const uint32_t n = sizeof(cand) / sizeof(cand[0]);
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN |
                   RCC_IOPENR_GPIOCEN | RCC_IOPENR_GPIOHEN;
    disp_spi = SPI1;
    gpio_af(GPIOA, 5U, 0U, 0U);
    gpio_af(GPIOA, 7U, 0U, 0U);
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    spi_init(disp_spi);
    gpio_out(GPIOA, 3U, 1U); /* backlight */
    gpio_out(GPIOA, 1U, 1U); /* RST high */
    gpio_out(GPIOA, 2U, 1U); /* CS high */
    for (uint32_t i = 0; i < n; i++) gpio_analog(cand[i].port, cand[i].pin);
    for (uint32_t i = 0; i < n; i++) {
        dpin_t dc = cand[i];
        dpin_t cs = { GPIOA, 2U, "PA2" };
        gpio_out(dc.port, dc.pin, 0U);
        uart_puts("TRY "); uart_puts(dc.name); uart_puts("\r\n");
        (void)uart_getc();
        lcd_send_init(&cs, &dc);
        lcd_cmd_pin(&cs, &dc, 0x81U);
        lcd_cmd_pin(&cs, &dc, 0x1FU);
        for (uint8_t page = 0; page < 8U; page++) {
            lcd_cmd_pin(&cs, &dc, (uint8_t)(0xB0U | page));
            lcd_cmd_pin(&cs, &dc, 0x10U);
            lcd_cmd_pin(&cs, &dc, 0x00U);
            for (uint16_t col = 0; col < 128U; col++) lcd_data_pin(&cs, &dc, 0xFFU);
        }
        uart_puts("OK "); uart_puts(dc.name); uart_puts("\r\n");
        (void)uart_getc();
        gpio_analog(dc.port, dc.pin);
    }
    uart_puts("DCSCAN DONE\r\n");
}

static void cmd_oldzero(void)
{
    lcd_setup_found();
    dpin_t cs = { GPIOA, 2U, "PA2" };
    dpin_t dc = { GPIOA, 4U, "PA4" };
    lcd_send_init(&cs, &dc);
    lcd_cmd_pin(&cs, &dc, 0x81U);
    lcd_cmd_pin(&cs, &dc, 0x1FU);
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_pin(&cs, &dc, (uint8_t)(0xB0U | page));
        lcd_cmd_pin(&cs, &dc, 0x10U);
        lcd_cmd_pin(&cs, &dc, 0x00U);
        for (uint16_t col = 0; col < 128U; col++) lcd_data_pin(&cs, &dc, 0x00U);
    }
    uart_puts("OLD ZERO\r\n");
}

static void lcd_cmd_dc(const dpin_t *dc, uint8_t b)
{
    gpio_out(dc->port, dc->pin, 0U);
    spi_xfer(disp_spi, b);
}
static void lcd_data_dc(const dpin_t *dc, uint8_t b)
{
    gpio_out(dc->port, dc->pin, 1U);
    spi_xfer(disp_spi, b);
}

static void cmd_dcpa2(void)
{
    /* Test hypothesis: CS tied low on board, DC = PA2 */
    disp_spi = SPI1;
    gpio_af(GPIOA, 5U, 0U, 0U);
    gpio_af(GPIOA, 7U, 0U, 0U);
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    spi_init(disp_spi);
    gpio_out(GPIOA, 3U, 1U); /* backlight */
    gpio_out(GPIOA, 1U, 1U); /* RST high */
    dpin_t dc = { GPIOA, 2U, "PA2" };
    gpio_out(dc.port, dc.pin, 0U);
    static const uint8_t init_old[] = {
        0xE2U, 0xAEU, 0x40U, 0xA0U, 0xA6U, 0xA2U, 0xC0U, 0x25U,
        0x81U, 0x1FU, 0x2FU, 0xF8U, 0x00U, 0xAFU
    };
    for (uint8_t i = 0; i < sizeof(init_old); i++) lcd_cmd_dc(&dc, init_old[i]);
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_dc(&dc, (uint8_t)(0xB0U | page));
        lcd_cmd_dc(&dc, 0x10U);
        lcd_cmd_dc(&dc, 0x00U);
        for (uint16_t col = 0; col < 128U; col++) lcd_data_dc(&dc, 0xFFU);
    }
    uart_puts("DCPA2 DONE\r\n");
}

/* ---------------- Direct pin control: set PA4 1|0|z ---------------- */
static void cmd_set(const char *arg)
{
    if (arg[0] == '\0') { uart_puts("ERR syntax\r\n"); return; }
    char port_ch = arg[0];
    GPIO_TypeDef *port;
    if (port_ch == 'A') port = GPIOA;
    else if (port_ch == 'B') port = GPIOB;
    else if (port_ch == 'C') port = GPIOC;
    else { uart_puts("ERR port\r\n"); return; }
    uint32_t i = 1U;
    uint8_t pin = 0U;
    uint8_t digits = 0U;
    while (arg[i] >= '0' && arg[i] <= '9') {
        pin = (uint8_t)(pin * 10U + (uint8_t)(arg[i] - '0'));
        i++; digits++;
    }
    if (digits == 0U || pin > 15U || arg[i] != ' ') { uart_puts("ERR pin\r\n"); return; }
    i++;
    char st = arg[i];
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;
    if (st == '1') gpio_out(port, pin, 1U);
    else if (st == '0') gpio_out(port, pin, 0U);
    else if (st == 'z') gpio_analog(port, pin);
    else { uart_puts("ERR state\r\n"); return; }
    uart_puts("OK\r\n");
}

/* ---------------- TEF6686 ---------------- */
static void cmd_tefid(void)
{
    uint16_t id[4] = {0};
    tef6686_bus_init();
    bool ok = tef6686_get_cmd(0x40U, 130U, id, 4U);
    uart_puts("TEF id ok="); uart_u8(ok ? 1U : 0U);
    for (uint8_t i = 0U; i < 4U; i++) {
        uart_putc(' '); uart_hex8((uint8_t)(id[i] >> 8)); uart_hex8((uint8_t)id[i]);
    }
    uart_puts("\r\n");
}
static void cmd_tefrds(void)
{
    uint16_t r[8] = {0};
    tef6686_bus_init();
    bool ok = tef6686_get_cmd(0x20U, 131U, r, 8U);
    uart_puts("TEF rds ok="); uart_u8(ok ? 1U : 0U);
    for (uint8_t i = 0U; i < 8U; i++) {
        uart_putc(' '); uart_hex8((uint8_t)(r[i] >> 8)); uart_hex8((uint8_t)r[i]);
    }
    uart_puts("\r\n");
}
static void cmd_tefstate(void)
{
    tef6686_bus_init();
    int16_t st = tef6686_get_state();
    uart_puts("TEF state=");
    if (st < 0) uart_puts("ERR"); else uart_i16(st);
    uart_puts("\r\n");
}
static void cmd_tefinit(void)
{
    bool ok = tef6686_full_init();
    int16_t st = tef6686_get_state();
    uart_puts("TEF init ok="); uart_u8(ok ? 1U : 0U);
    uart_puts(" state=");
    if (st < 0) uart_puts("ERR"); else uart_i16(st);
    uart_puts("\r\n");
}
static void cmd_teftune(const char *arg)
{
    uint32_t khz = 0U;
    while (*arg >= '0' && *arg <= '9') { khz = khz * 10U + (uint32_t)(*arg - '0'); arg++; }
    tef6686_bus_init();
    bool ok = tef6686_set_frequency_khz(khz);
    uart_puts("TEF tune ok="); uart_u8(ok ? 1U : 0U);
    uart_puts(" khz="); uart_u32(khz);
    uart_puts("\r\n");
}
static void cmd_tefref(const char *arg)
{
    uint32_t hz = 0U;
    while (*arg >= '0' && *arg <= '9') { hz = hz * 10U + (uint32_t)(*arg - '0'); arg++; }
    tef6686_bus_init();
    bool ok = tef6686_set_ref_clock(hz);
    int16_t st = tef6686_get_state();
    uart_puts("TEF ref ok="); uart_u8(ok ? 1U : 0U);
    uart_puts(" hz="); uart_u32(hz);
    uart_puts(" state=");
    if (st < 0) uart_puts("ERR"); else uart_i16(st);
    uart_puts("\r\n");
}
static void cmd_tefvol(const char *arg)
{
    int16_t v = 0;
    while (*arg >= '0' && *arg <= '9') { v = (int16_t)(v * 10 + (int16_t)(*arg - '0')); arg++; }
    tef6686_bus_init();
    bool ok = tef6686_set_volume(v);
    uart_puts("TEF vol ok="); uart_u8(ok ? 1U : 0U);
    uart_puts(" vol="); uart_i16(v);
    uart_puts("\r\n");
}
static void cmd_tefstat(void)
{
    uint16_t q[7] = {0};
    uint16_t status = 0U;
    tef6686_bus_init();
    bool okq = tef6686_get_quality(q);
    bool oks = tef6686_get_status(&status);
    uart_puts("TEF stat q="); uart_u8(okq ? 1U : 0U);
    for (uint8_t i = 0U; i < 7U; i++) {
        uart_putc(' '); uart_i16((int16_t)q[i]);
    }
    uart_puts(" st="); uart_u8(oks ? 1U : 0U);
    uart_putc(' '); uart_hex8((uint8_t)(status >> 8)); uart_hex8((uint8_t)status);
    uart_puts("\r\n");
}

/* ---------------- Pin monitor for encoder discovery ---------------- */
typedef struct { GPIO_TypeDef *port; uint8_t pin; const char *name; } monpin_t;
static const monpin_t mon_pins[] = {
    { GPIOA, 0U, "PA0" }, { GPIOA, 4U, "PA4" }, { GPIOA, 6U, "PA6" },
    { GPIOA, 8U, "PA8" }, { GPIOA, 11U, "PA11" }, { GPIOA, 12U, "PA12" },
    { GPIOA, 15U, "PA15" }, { GPIOB, 0U, "PB0" }, { GPIOB, 1U, "PB1" },
    { GPIOB, 2U, "PB2" }, { GPIOB, 3U, "PB3" }, { GPIOB, 4U, "PB4" },
    { GPIOB, 5U, "PB5" }, { GPIOB, 8U, "PB8" }, { GPIOB, 9U, "PB9" },
    { GPIOB, 12U, "PB12" }, { GPIOB, 13U, "PB13" }, { GPIOB, 14U, "PB14" },
    { GPIOB, 15U, "PB15" }, { GPIOC, 13U, "PC13" },
};
#define MON_PIN_COUNT (sizeof(mon_pins) / sizeof(mon_pins[0]))

static void systick_init_ms(void)
{
    SysTick->LOAD = 15999U;
    SysTick->VAL = 0U;
    SysTick->CTRL = 5U; /* ENABLE | CLKSOURCE (processor clock) */
}
static void wait_ms_1(void)
{
    while ((SysTick->CTRL & (1UL << 16)) == 0U) {}
}

static void cmd_mon(const char *arg)
{
    uint32_t secs = 10U;
    if (*arg >= '0' && *arg <= '9') {
        secs = 0U;
        while (*arg >= '0' && *arg <= '9') { secs = secs * 10U + (uint32_t)(*arg - '0'); arg++; }
        if (secs == 0U) secs = 1U;
        if (secs > 60U) secs = 60U;
    }
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;
    for (uint8_t i = 0U; i < MON_PIN_COUNT; i++) {
        const monpin_t *p = &mon_pins[i];
        uint32_t shift = (uint32_t)p->pin * 2U;
        p->port->MODER = (p->port->MODER & ~(3UL << shift));
        p->port->PUPDR = (p->port->PUPDR & ~(3UL << shift)) | (1UL << shift);
    }
    uint8_t prev[MON_PIN_COUNT];
    for (uint8_t i = 0U; i < MON_PIN_COUNT; i++)
        prev[i] = (mon_pins[i].port->IDR & (1UL << mon_pins[i].pin)) ? 1U : 0U;
    uart_puts("MON start (");
    uart_u32(secs);
    uart_puts("s)\r\n");
    systick_init_ms();
    for (uint32_t t = 0U; t < secs * 1000U; t++) {
        for (uint8_t i = 0U; i < MON_PIN_COUNT; i++) {
            uint8_t v = (mon_pins[i].port->IDR & (1UL << mon_pins[i].pin)) ? 1U : 0U;
            if (v != prev[i]) {
                prev[i] = v;
                uart_puts(mon_pins[i].name);
                uart_puts("=");
                uart_u8(v);
                uart_puts(" t=");
                uart_u32(t);
                uart_puts("\r\n");
            }
        }
        wait_ms_1();
    }
    SysTick->CTRL = 0U;
    uart_puts("MON done\r\n");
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
static uint8_t ui_disp_style(void)
{
    if (g_radio.free_input) return 0U;
    if (g_radio.free_mode) {
        uint8_t m = ui_free_mod();
        if (m == FREE_MOD_FM) return 1U;
        if (m == FREE_MOD_AIR || m == FREE_MOD_NFM) return 2U;
        return 0U;
    }
    uint8_t m = band_at(g_radio.band)->mode;
    if (m == BAND_MODE_FM) return 1U;
    if (m == BAND_MODE_AIR || m == BAND_MODE_NFM) return 2U;
    return 0U;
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

static uint8_t ui_bw_count(void)
{
    return ui_fm_mode() ? FM_BW_COUNT : AM_BW_COUNT;
}
static void ui_bw_clamp(void)
{
    uint8_t n = ui_bw_count();
    if (g_radio.bw_idx >= n) g_radio.bw_idx = (uint8_t)(n - 1U);
}
static void ui_apply_bandwidth(void)
{
    if (ui_fm_mode()) {
        uint8_t i = (g_radio.bw_idx < FM_BW_COUNT) ? g_radio.bw_idx : 0U;
        if (FM_BW[i].own) (void)tef6686_set_fm_own_filter(FM_BW[i].bw);
        else (void)tef6686_set_bandwidth_fm(FM_BW[i].mode, FM_BW[i].bw);
    } else {
        uint8_t i = (g_radio.bw_idx < AM_BW_COUNT) ? g_radio.bw_idx : 0U;
        (void)tef6686_set_am_filter(AM_BW[i].bw);
    }
}
static const char *ui_bw_label(void)
{
    if (ui_fm_mode())
        return FM_BW[(g_radio.bw_idx < FM_BW_COUNT) ? g_radio.bw_idx : 0U].label;
    return AM_BW[(g_radio.bw_idx < AM_BW_COUNT) ? g_radio.bw_idx : 0U].label;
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
    uint16_t us = (g_radio.deemp_idx == 0U) ? 500U : (g_radio.deemp_idx == 1U) ? 750U : 0U;
    (void)tef6686_set_deemphasis(us);
    (void)tef6686_set_softmute(g_radio.softmute_on);
    (void)tef6686_set_softmute_am(g_radio.softmute_on);
    (void)tef6686_set_noise_blanker(g_radio.nb_on);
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
        if (s >= 10000U) s /= 10U;
        else if (s > 100U) s = 100U;
    }
    if (s == 0U) s = 1U;
    return s;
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
static void ui_fmt_freq(uint32_t freq10, uint8_t style, char *out)
{
    if (style == 1U) { /* FM: MHz 3 decimals */
        uint32_t mhz = freq10 / 100000U;
        uint32_t frac = (freq10 % 100000U) / 100U;
        uint8_t n = 0U;
        char tmp[8];
        ui_u32_str(mhz, tmp);
        uint8_t tn = 0U; while (tmp[tn]) { out[n++] = tmp[tn++]; }
        out[n++] = '.';
        out[n++] = (char)('0' + (frac / 100U) % 10U);
        out[n++] = (char)('0' + (frac / 10U) % 10U);
        out[n++] = (char)('0' + frac % 10U);
        out[n] = '\0';
    } else if (style == 2U) { /* AIR/NFM: MHz 4 decimals */
        uint32_t mhz = freq10 / 100000U;
        uint32_t frac = (freq10 % 100000U) / 10U;
        uint8_t n = 0U;
        char tmp[8];
        ui_u32_str(mhz, tmp);
        uint8_t tn = 0U; while (tmp[tn]) { out[n++] = tmp[tn++]; }
        out[n++] = '.';
        out[n++] = (char)('0' + (frac / 1000U) % 10U);
        out[n++] = (char)('0' + (frac / 100U) % 10U);
        out[n++] = (char)('0' + (frac / 10U) % 10U);
        out[n++] = (char)('0' + frac % 10U);
        out[n] = '\0';
    } else { /* kHz 2 decimals */
        uint32_t khz = freq10 / 100U;
        uint32_t frac = freq10 % 100U;
        uint8_t n = 0U;
        char tmp[10];
        ui_u32_str(khz, tmp);
        uint8_t tn = 0U; while (tmp[tn]) { out[n++] = tmp[tn++]; }
        out[n++] = '.';
        out[n++] = (char)('0' + (frac / 10U) % 10U);
        out[n++] = (char)('0' + frac % 10U);
        out[n] = '\0';
    }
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
    if (t < 1U || t > 5U) t = 3U;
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

static void ui_draw_battery(uint16_t mv)
{
    if (mv > 0U && mv < 3400U && (((ui_now_ms / 500U) & 1U) != 0U)) return;
    /* outline 11x5 at x=96..106, y=2..6, nub at x=107..108 */
    DrawRect(96, 2, 11, 5, C_FILL);
    FillRect(107, 3, 2, 3, C_FILL);
    uint32_t pct = 0U;
    if (mv >= 3000U) {
        pct = (uint32_t)(mv - 3000U) * 100UL / 1200UL;
        if (pct > 100U) pct = 100U;
    }
    uint8_t fill = (uint8_t)((pct * 9UL) / 100UL);
    if (fill > 0U) FillRect(97, 3, (int16_t)fill, 3, C_FILL);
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
        PrintSmallEx(94, 6, POS_R, C_FILL, "%s", out);
    }
}

static void ui_draw_level_partial(int16_t level)
{
    FillRect(96, 25, 32, 8, C_CLEAR);
    if (level > -200) PrintSmallEx(126, 31, POS_R, C_FILL, "L %d", (int)(level / 10));
    ST7565_Blit();
}

static void ui_draw_batt_partial(uint16_t batt_mv)
{
    FillRect(70, 0, 40, 10, C_CLEAR);
    ui_draw_batt_region(batt_mv);
    ST7565_Blit();
}

static void ui_draw_input_cursor_partial(void)
{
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

static void ui_fmt_edge10(uint32_t freq10, uint8_t style, char *out)
{
    if (style == 0U) ui_u32_str(freq10 / 100U, out);
    else ui_fmt_freq(freq10, style, out);
}

static void ui_draw_scale(void)
{
    uint32_t start10, end10;
    uint8_t style = ui_disp_style();
    if (g_radio.free_mode) {
        ui_free_bounds(ui_free_mod(), &start10, &end10);
    } else {
        const Band *b = band_at(g_radio.band);
        start10 = b->start_khz * 100U;
        end10 = b->end_khz * 100U;
    }
    uint32_t span = end10 - start10;
    if (span == 0U) return;
    const int16_t axis = 40;
    DrawHLine(0, axis, 128, C_FILL);
    uint32_t tick = ui_nice_tick(span);
    if (tick >= 2U) {
        uint32_t minor = tick / 2U;
        uint32_t f = ((start10 + minor - 1U) / minor) * minor;
        for (; f <= end10; f += minor) {
            if ((f % tick) == 0U) continue;
            uint8_t x = (uint8_t)(((uint64_t)(f - start10) * 127U) / span);
            DrawVLine(x, axis - 1, 2, C_FILL);
        }
    }
    uint32_t f = ((start10 + tick - 1U) / tick) * tick;
    for (; f <= end10; f += tick) {
        uint8_t x = (uint8_t)(((uint64_t)(f - start10) * 127U) / span);
        DrawVLine(x, axis - 4, 5, C_FILL);
    }
    uint32_t fr = g_radio.freq;
    if (fr < start10) fr = start10;
    if (fr > end10) fr = end10;
    uint8_t ax = (uint8_t)(((uint64_t)(fr - start10) * 127U) / span);
    FillRect((int16_t)ax - 2, axis - 5, 5, 1, C_FILL);
    FillRect((int16_t)ax - 1, axis - 4, 3, 1, C_FILL);
    DrawVLine((int16_t)ax, axis - 3, 3, C_FILL);
    char el[14], er[14];
    ui_fmt_edge10(start10, style, el);
    ui_fmt_edge10(end10, style, er);
    PrintSmall(1, 48, "%s", el);
    PrintSmallEx(127, 48, POS_R, C_FILL, "%s", er);
}

static const uint32_t UI_DIGIT_PLACE[8] = {
    10000000U, 1000000U, 100000U, 10000U, 1000U, 100U, 10U, 1U
};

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
    if (g_radio.free_input) {
        PrintSmall(2, 6, "INPUT %s", FREE_MOD_NAMES[ui_free_mod()]);
    } else if (g_radio.free_mode) {
        PrintSmall(2, 6, "FREE %s", FREE_MOD_NAMES[ui_free_mod()]);
    } else if (b->mode == BAND_MODE_FM || b->mode == BAND_MODE_AIR) PrintSmall(2, 6, "%s", b->name);
    else if (b->mode == BAND_MODE_NFM) PrintSmall(2, 6, "%s NFM", b->name);
    else if (b->mode == BAND_MODE_AM) PrintSmall(2, 6, "%s %s", b->name, g_radio.sam ? "SAM" : "AM");
    else {
        const char *mn = band_mode_name(b->mode);
        if (g_radio.ssb_alt == 1U) mn = "CW";
        else if (g_radio.ssb_alt == 2U) mn = "RTTY";
        else if (g_radio.ssb_alt == 3U) mn = "PSK";
        PrintSmall(2, 6, "%s %s", b->name, mn);
    }
    if (ui_msg_until != 0U && ui_now_ms < ui_msg_until) PrintSmallEx(126, 6, POS_R, C_FILL, "%s", ui_msg);
    else if (ui_scanning) PrintSmallEx(126, 6, POS_R, C_FILL, "SCAN");
    else if (g_radio.muted) PrintSmallEx(126, 6, POS_R, C_FILL, "MUTE");
    else if (ui_squelch_closed) PrintSmallEx(126, 6, POS_R, C_FILL, "SQL");
    else PrintSmallEx(126, 6, POS_R, C_FILL, "V%d", (int)g_radio.volume);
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
        PrintSmallEx(94, 6, POS_R, C_FILL, "%s", out);
    }
    uint8_t style = ui_disp_style();
    if (g_radio.free_input) {
        ui_draw_input_freq();
    } else {
        char fs[14];
        ui_fmt_freq(g_radio.freq, style, fs);
        PrintBiggestDigitsEx(64, 22, POS_C, C_FILL, "%s", fs);
    }
    PrintSmallEx(64, 31, POS_C, C_FILL, (style != 0U) ? "MHz" : "kHz");
    if (level > -200) PrintSmallEx(126, 31, POS_R, C_FILL, "L %d", (int)(level / 10));
    ui_draw_scale();
    char st[10];
    ui_step_label(st);
    if (g_radio.free_input) {
        PrintSmallEx(12, 60, POS_C, C_FILL, "< DGT");
        PrintSmallEx(40, 60, POS_C, C_FILL, "DGT >");
        PrintSmallEx(68, 60, POS_C, C_FILL, "BW %s", ui_bw_label());
        PrintSmallEx(106, 60, POS_C, C_FILL, "DIRECT");
    } else {
        PrintSmallEx(12, 60, POS_C, C_FILL, "< BND");
        PrintSmallEx(40, 60, POS_C, C_FILL, "BND >");
        PrintSmallEx(68, 60, POS_C, C_FILL, "BW %s", ui_bw_label());
        PrintSmallEx(106, 60, POS_C, C_FILL, "STP %s", st);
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
    uint32_t settle = 50U;
    if (smode == BAND_MODE_FM) settle = 80U;
    else if (smode == BAND_MODE_AIR || smode == BAND_MODE_NFM) settle = 40U;
    else if (smode == BAND_MODE_LSB || smode == BAND_MODE_USB) settle = 30U;
    ui_scanning = true;
    bool armed = false;
    bool abort = false;
    bool found = false;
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
            if (ui_scan_is_station(q, (uint8_t)smode)) { found = true; break; }
        }
        ui_draw(*level, batt_mv);
    }
    ui_scanning = false;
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
    char fs[8];
    ui_fmt_freq(g_radio.freq, BAND_MODE_FM, fs);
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
static void ui_nb_get(char *buf) { ui_bool_get(buf, g_radio.nb_on); }
static void ui_nb_adj(int8_t dir) { (void)dir; g_radio.nb_on = !g_radio.nb_on; (void)tef6686_set_noise_blanker(g_radio.nb_on); state_mark_global(ui_now_ms); }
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
    static const char *const names[3] = { "Off", "Low", "High" };
    uint8_t i = g_radio.am_coch; if (i > 2U) i = 0U;
    const char *s2 = names[i];
    uint8_t n = 0U; while (s2[n]) { buf[n] = s2[n]; n++; } buf[n] = '\0';
}
static void ui_amcoch_adj(int8_t dir)
{
    uint8_t v = g_radio.am_coch; if (v > 2U) v = 0U;
    v = (dir > 0) ? (uint8_t)((v + 1U) % 3U) : (uint8_t)((v == 0U) ? 2U : (v - 1U));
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
    if (v < 1U || v > 5U) v = 3U;
    buf[0] = (char)('0' + v);
    buf[1] = '\0';
}
static void ui_scan_thr_adj(int8_t dir)
{
    uint8_t v = g_radio.scan_thr;
    if (v < 1U || v > 5U) v = 3U;
    if (dir > 0) v = (uint8_t)((v % 5U) + 1U);
    else v = (v == 1U) ? 5U : (uint8_t)(v - 1U);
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
static void ui_bl_get(char *buf)
{
    static const char *const names[4] = { "Off", "30s", "60s", "120s" };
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
    { "Squelch", ui_squelch_get, ui_squelch_adj },
    { "Scan thr", ui_scan_thr_get, ui_scan_thr_adj },
    { "FM AGC", ui_fmagc_get, ui_fmagc_adj },
    { "AM AGC", ui_amagc_get, ui_amagc_adj },
    { "Highcut", ui_hc_get, ui_hc_adj },
    { "Mono/Stereo", ui_mono_get, ui_mono_adj },
    { "Contrast", ui_contrast_get, ui_contrast_adj },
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

static const UiMenuItem UI_TUNE_MENU[] = {
    { "Mode", ui_tmode_get, ui_tmode_adj },
    { "Mod",  ui_tmod_get,  ui_tmod_adj  },
    { "Step", ui_tstep_get, ui_tstep_adj },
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
    ST7565_SetContrast(g_radio.contrast);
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
    uint32_t t_ms = 0U, lvl_ms = 0U;
    while ((USART1->ISR & USART_ISR_RXNE) != 0U) (void)USART1->RDR;
    systick_init_ms();
    ui_draw(level, batt_mv);
    for (;;) {
        wait_ms_1();
        t_ms++;
        ui_now_ms = t_ms;
        if ((USART1->ISR & USART_ISR_RXNE) != 0U) { (void)USART1->RDR; break; }
        bool changed = false;
        uint32_t timeout_ms = 0U;
        if (g_radio.bl_timeout_idx == 1U) timeout_ms = 30000U;
        else if (g_radio.bl_timeout_idx == 2U) timeout_ms = 60000U;
        else if (g_radio.bl_timeout_idx == 3U) timeout_ms = 120000U;
        if (ui_backlight_on && timeout_ms != 0U && (t_ms - ui_idle_ms) >= timeout_ms) {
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
                    int32_t f = (int32_t)g_radio.freq + dir * (int32_t)step;
                    if (f < (int32_t)min10) f = (int32_t)max10;
                    else if (f > (int32_t)max10) f = (int32_t)min10;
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
#if ENABLE_MPX_SPECTRUM
                    } else if (i == 4U) { /* PB4 long: MPX spectrum on FM */
                        if (band_at(g_radio.band)->mode == BAND_MODE_FM) {
                            ui_do_spectrum(&t_ms, &level, batt_mv);
                            v = ui_read(buttons[i].port, buttons[i].pin);
                            changed = true;
                        }
#else
                    } else if (i == 4U) { /* PB4 long: tune menu (Band/Free, Mod, Step) */
                        ui_do_tune_menu(&t_ms, &level, batt_mv);
                        v = ui_read(buttons[i].port, buttons[i].pin);
                        changed = true;
#endif
                    } else if (i == 5U) { /* PB5 long: free mod cycle / SAM / SSB alt */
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
                        g_radio.bw_idx = (uint8_t)((g_radio.bw_idx + 1U) % n);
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
            uint16_t q[7] = {0};
            BandMode sm = ui_scan_mode();
            bool ok = (sm == BAND_MODE_FM) ? tef6686_get_quality(q) : tef6686_get_quality_am(q);
            if (ok) {
                int16_t lv = (int16_t)q[1];
                if (lv != level) {
                    level = lv;
                    ui_draw_level_partial(level);
                }
            }
            if (ui_update_squelch(ok, q)) changed = true;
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
        state_poll(t_ms);
        if (changed) ui_draw(level, batt_mv);
    }
    state_poll(t_ms + 1000U);
    SysTick->CTRL = 0U;
    uart_puts("UI exit\r\n");
}

static void cmd_ee(void)
{
    uint32_t magic = eeprom_read32(0U);
    uint32_t glob = eeprom_read32(4U);
    uart_puts("EE magic=");
    uart_hex8((uint8_t)(magic >> 24)); uart_hex8((uint8_t)(magic >> 16));
    uart_hex8((uint8_t)(magic >> 8)); uart_hex8((uint8_t)magic);
    uart_puts(" glob=");
    uart_hex8((uint8_t)(glob >> 24)); uart_hex8((uint8_t)(glob >> 16));
    uart_hex8((uint8_t)(glob >> 8)); uart_hex8((uint8_t)glob);
    uart_puts(" ram_band="); uart_u8(g_radio.band);
    uart_puts(" ram_f="); uart_u32(g_radio.freq);
    uart_puts(" ram_v="); uart_u8(g_radio.volume);
    uart_puts("\r\n");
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
static void cmd_adc(void)
{
    adc_init_hw();
    uint16_t vref = adc_read_ch(17U);
    uart_puts("ADC vref_raw="); uart_u16(vref);
    uart_puts(" vdda_mv="); uart_u16(vref ? (uint16_t)((1200UL * 4095UL) / vref) : 0U);
    uart_puts("\r\n");
    static const struct { GPIO_TypeDef *port; uint8_t pin; uint8_t ch; const char *name; } chans[] = {
        { GPIOA, 0U, 0U, "PA0" },
        { GPIOA, 4U, 4U, "PA4" },
        { GPIOA, 6U, 6U, "PA6" },
        { GPIOB, 0U, 8U, "PB0" },
        { GPIOB, 1U, 9U, "PB1" },
    };
    for (uint8_t i = 0U; i < 5U; i++) {
        adc_pin_analog(chans[i].port, chans[i].pin);
        uint16_t raw = adc_read_ch(chans[i].ch);
        uint16_t mv = vref ? (uint16_t)(((uint32_t)raw * 1200UL) / vref) : 0U;
        uart_puts(chans[i].name);
        uart_puts(" raw="); uart_u16(raw);
        uart_puts(" mv="); uart_u16(mv);
        uart_puts("\r\n");
    }
}

#if ENABLE_MPX_SPECTRUM
static void cmd_mpx(void)
{
    tef6686_bus_init();
    bool s = tef6686_mpx_start();
    int8_t *samples = mpx_samples;
    bool r = false;
    if (s) r = tef6686_mpx_read(samples);
    uint16_t left = 0U, speed = 0U;
    (void)tef6686_read_memory(0x1ECCU, &left);
    (void)tef6686_read_memory(0x0BF8U, &speed);
    uart_puts("MPX start="); uart_u8(s ? 1U : 0U);
    uart_puts(" read="); uart_u8(r ? 1U : 0U);
    uart_puts(" left="); uart_u16(left);
    uart_puts(" speed="); uart_u16(speed);
    if (r) {
        uart_puts(" s=");
        for (uint16_t i = 0U; i < 512U; i++) uart_hex8((uint8_t)samples[i]);
    }
    uart_puts("\r\n");
    (void)tef6686_mpx_stop();
}
#endif

/* ---------------- Shell ---------------- */
static void cmd_help(void)
{
    uart_puts("commands: help, pins, spi, i2c, disp [0..9], demo, contrast <0..15>, spimode <0|3>, set <pin> <0|1|z>, tefstate, tefinit, teftune <khz>, tefvol <0..100>, tefstat, tefid, tefrds, tefref <hz>, mon [sec], ui, ee, adc, boot\r\n");
}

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
        if (str_eq(line, "help")) cmd_help();
        else if (str_eq(line, "pins")) cmd_pins();
        else if (str_eq(line, "spi")) cmd_spi();
        else if (str_eq(line, "i2c")) cmd_i2c();
        else if (str_eq(line, "disp")) cmd_disp(0U);
        else if (str_eq(line, "disp 1")) cmd_disp(1U);
        else if (str_eq(line, "disp 2")) cmd_disp(2U);
        else if (str_eq(line, "disp 3")) cmd_disp(3U);
        else if (str_eq(line, "disp 4")) cmd_disp(4U);
        else if (str_eq(line, "disp 5")) cmd_disp(5U);
        else if (str_eq(line, "disp 6")) cmd_disp(6U);
        else if (str_eq(line, "disp 7")) cmd_disp(7U);
        else if (str_eq(line, "disp 8")) cmd_disp(8U);
        else if (str_eq(line, "disp 9")) cmd_disp(9U);
        else if (str_eq(line, "disp24")) cmd_disp24();
        else if (str_eq(line, "dispmin")) cmd_dispmin();
        else if (str_eq(line, "lcdtest")) cmd_lcdtest();
        else if (str_eq(line, "lcdclear")) cmd_lcdclear();
        else if (str_eq(line, "lcdtune")) cmd_lcdtune();
        else if (str_eq(line, "demo")) cmd_demo();
        else if (str_eq(line, "lcdblack")) cmd_lcdblack();
        else if (str_eq(line, "lcdwhite")) cmd_lcdwhite();
        else if (str_eq(line, "oldblack")) cmd_oldblack();
        else if (str_eq(line, "oldzero")) cmd_oldzero();
        else if (str_eq(line, "dcscan")) cmd_dcscan();
        else if (str_eq(line, "dcpa2")) cmd_dcpa2();
        else if (str_eq(line, "tefstate") || str_eq(line, "tef")) cmd_tefstate();
        else if (str_eq(line, "tefinit")) cmd_tefinit();
        else if (str_eq(line, "tefstat")) cmd_tefstat();
        else if (str_eq(line, "tefid")) cmd_tefid();
        else if (str_eq(line, "tefrds")) cmd_tefrds();
        else if (line[0]=='t' && line[1]=='e' && line[2]=='f' && line[3]=='r' && line[4]=='e' && line[5]=='f' && line[6]==' ') cmd_tefref(&line[7]);
        else if (line[0]=='t' && line[1]=='e' && line[2]=='f' && line[3]=='v' && line[4]=='o' && line[5]=='l' && line[6]==' ') cmd_tefvol(&line[7]);
        else if (line[0]=='t' && line[1]=='e' && line[2]=='f' && line[3]=='t' && line[4]=='u' && line[5]=='n' && line[6]=='e' && line[7]==' ') cmd_teftune(&line[8]);
        else if (line[0]=='c' && line[1]=='o' && line[2]=='n' && line[3]=='t' && line[4]=='r' && line[5]=='a' && line[6]=='s' && line[7]=='t' && line[8]==' ') cmd_contrast(&line[9]);
        else if (line[0]=='s' && line[1]=='e' && line[2]=='t' && line[3]==' ') cmd_set(&line[5]);
        else if (str_eq(line, "spimode 3")) { disp_spi_mode3 = 1U; uart_puts("SPI mode 3\r\n"); }
        else if (str_eq(line, "spimode 0")) { disp_spi_mode3 = 0U; uart_puts("SPI mode 0\r\n"); }
        else if (line[0]=='m' && line[1]=='o' && line[2]=='n' && (line[3]=='\0' || line[3]==' ')) cmd_mon(line[3]==' ' ? &line[4] : "");
        else if (str_eq(line, "ui")) cmd_ui();
        else if (str_eq(line, "ee")) cmd_ee();
        else if (str_eq(line, "adc")) cmd_adc();
#if ENABLE_MPX_SPECTRUM
        else if (str_eq(line, "mpx")) cmd_mpx();
#endif
        else if (str_eq(line, "boot")) { uart_puts("jump bootloader\r\n"); bootloader_jump(); }
        else if (line[0] == '\0') { /* ignore */ }
        else uart_puts("ERR unknown\r\n");
    }
    return 0;
}
