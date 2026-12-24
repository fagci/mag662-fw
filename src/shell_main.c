#include "bootloader.h"
#include "stm32l0xx.h"
#include "driver/st7565.h"
#include "ui/graphics.h"

void _init(void) {}
void _fini(void) {}
void *_sbrk(int incr) { (void)incr; return (void *)-1; }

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

/* ---------------- Shell ---------------- */
static void cmd_help(void)
{
    uart_puts("commands: help, pins, spi, i2c, disp [0..9], demo, contrast <0..15>, spimode <0|3>, set <pin> <0|1|z>, boot\r\n");
}

int main(void)
{
    usart1_init();
    delay_cycles(100000U);
    uart_puts("\r\nMAG662 SHELL READY\r\n");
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
        else if (line[0]=='c' && line[1]=='o' && line[2]=='n' && line[3]=='t' && line[4]=='r' && line[5]=='a' && line[6]=='s' && line[7]=='t' && line[8]==' ') cmd_contrast(&line[9]);
        else if (line[0]=='s' && line[1]=='e' && line[2]=='t' && line[3]==' ') cmd_set(&line[5]);
        else if (str_eq(line, "spimode 3")) { disp_spi_mode3 = 1U; uart_puts("SPI mode 3\r\n"); }
        else if (str_eq(line, "spimode 0")) { disp_spi_mode3 = 0U; uart_puts("SPI mode 0\r\n"); }
        else if (str_eq(line, "boot")) { uart_puts("jump bootloader\r\n"); bootloader_jump(); }
        else if (line[0] == '\0') { /* ignore */ }
        else uart_puts("ERR unknown\r\n");
    }
    return 0;
}
