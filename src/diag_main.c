#include "bootloader.h"
#include "stm32l0xx.h"

void _init(void) {}
void _fini(void) {}

/* ------------------------------------------------------------------------- */
/* UART1: PA9 TX / PA10 RX, 115200 8E1 (matches ESP32-C3 bridge)             */
/* ------------------------------------------------------------------------- */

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

    USART1->BRR = 139U; /* 16 MHz / 115200 */
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    /* 9-bit frame (M0) + even parity -> 8 data + even parity + 1 stop */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_M0 | USART_CR1_PCE;
}

static void uart_putc(char c)
{
    while ((USART1->ISR & USART_ISR_TXE) == 0U) {}
    USART1->TDR = (uint32_t)(uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s != '\0') uart_putc(*s++);
}

static void uart_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    uart_putc(hex[(v >> 4) & 0xFU]);
    uart_putc(hex[v & 0xFU]);
}

static void uart_u8(uint8_t v)
{
    if (v >= 100U) uart_putc((char)('0' + v / 100U));
    if (v >= 10U) uart_putc((char)('0' + (v / 10U) % 10U));
    uart_putc((char)('0' + v % 10U));
}

static void delay_cycles(volatile uint32_t n)
{
    while (n-- > 0U) {}
}

/* ------------------------------------------------------------------------- */
/* GPIO pin scan: classify every GPIO pin by pull-up/pull-down response      */
/* ------------------------------------------------------------------------- */

typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
    char name[5];
    uint8_t up;
    uint8_t dn;
    uint8_t is_float;
} pin_info_t;

static pin_info_t pins[40];
static uint8_t pin_count;

static void add_pin(GPIO_TypeDef *port, char port_letter, uint8_t pin)
{
    pin_info_t *p = &pins[pin_count++];
    p->port = port;
    p->pin = pin;
    p->name[0] = 'P';
    p->name[1] = port_letter;
    if (pin >= 10U) {
        p->name[2] = '1';
        p->name[3] = (char)('0' + (pin - 10U));
        p->name[4] = '\0';
    } else {
        p->name[2] = (char)('0' + pin);
        p->name[3] = '\0';
    }
}

static void build_pin_list(void)
{
    pin_count = 0;
    for (uint8_t i = 0; i < 16U; i++) {
        if (i == 9U || i == 10U || i == 13U || i == 14U) continue; /* UART1, SWD */
        add_pin(GPIOA, 'A', i);
    }
    for (uint8_t i = 0; i < 16U; i++) {
        add_pin(GPIOB, 'B', i);
    }
    add_pin(GPIOC, 'C', 13U);
}

static void pin_scan(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;

    for (uint8_t i = 0; i < pin_count; i++) {
        pin_info_t *p = &pins[i];
        uint32_t shift = (uint32_t)p->pin * 2U;
        uint32_t mask = 1UL << p->pin;

        /* input + pull-up */
        p->port->MODER = (p->port->MODER & ~(3UL << shift));
        p->port->PUPDR = (p->port->PUPDR & ~(3UL << shift)) | (1UL << shift);
        delay_cycles(200U);
        p->up = (p->port->IDR & mask) ? 1U : 0U;

        /* input + pull-down */
        p->port->PUPDR = (p->port->PUPDR & ~(3UL << shift)) | (2UL << shift);
        delay_cycles(200U);
        p->dn = (p->port->IDR & mask) ? 1U : 0U;

        /* restore analog */
        p->port->PUPDR &= ~(3UL << shift);
        p->port->MODER |= (3UL << shift);

        p->is_float = (p->up == 1U && p->dn == 0U) ? 1U : 0U;

        uart_puts(p->name);
        uart_puts(" up=");
        uart_u8(p->up);
        uart_puts(" dn=");
        uart_u8(p->dn);
        uart_puts(" ");
        if (p->up == 1U && p->dn == 0U) {
            uart_puts("FLOAT");
        } else if (p->up == 0U && p->dn == 0U) {
            uart_puts("LOW");
        } else if (p->up == 1U && p->dn == 1U) {
            uart_puts("HIGH");
        } else {
            uart_puts("WEIRD");
        }
        uart_puts("\r\n");
    }
}

/* ------------------------------------------------------------------------- */
/* SPI scan: probe floating pins as CS on SPI1/SPI2, look for MISO activity  */
/* ------------------------------------------------------------------------- */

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

static void gpio_output(GPIO_TypeDef *port, uint8_t pin, uint8_t high)
{
    uint32_t shift = (uint32_t)pin * 2U;

    port->MODER = (port->MODER & ~(3UL << shift)) | (1UL << shift);
    port->OTYPER &= ~(1UL << pin);
    port->PUPDR &= ~(3UL << shift);
    if (high) {
        port->BSRR = (1UL << pin);
    } else {
        port->BSRR = (1UL << (pin + 16U));
    }
}

static void gpio_analog(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift = (uint32_t)pin * 2U;

    port->PUPDR &= ~(3UL << shift);
    port->MODER |= (3UL << shift);
}

static uint8_t spi_xfer(SPI_TypeDef *spi, uint8_t value)
{
    while ((spi->SR & SPI_SR_TXE) == 0U) {}
    spi->DR = value;
    while ((spi->SR & SPI_SR_RXNE) == 0U) {}
    return (uint8_t)spi->DR;
}

static void spi_init(SPI_TypeDef *spi)
{
    spi->CR1 = 0U;
    spi->CR2 = 0U;
    /* Master, software NSS, 8-bit, mode 0, fPCLK/2 */
    spi->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE;
}

static uint8_t pin_is_spi_pin(const pin_info_t *p, uint8_t spi_index)
{
    if (spi_index == 0U) {
        /* SPI1 on PA5/PA6/PA7 */
        return (p->port == GPIOA && (p->pin == 5U || p->pin == 6U || p->pin == 7U));
    } else if (spi_index == 1U) {
        /* SPI1 alternate on PB3/PB4/PB5 */
        return (p->port == GPIOB && (p->pin == 3U || p->pin == 4U || p->pin == 5U));
    } else {
        /* SPI2 on PB13/PB14/PB15 */
        return (p->port == GPIOB && (p->pin == 13U || p->pin == 14U || p->pin == 15U));
    }
}

static void spi_scan_bus(SPI_TypeDef *spi, uint8_t spi_index, const char *label)
{
    if (spi_index == 0U) {
        gpio_af(GPIOA, 5U, 0U, 0U);
        gpio_af(GPIOA, 6U, 0U, 2U); /* MISO pull-down */
        gpio_af(GPIOA, 7U, 0U, 0U);
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    } else if (spi_index == 1U) {
        gpio_af(GPIOB, 3U, 0U, 0U);
        gpio_af(GPIOB, 4U, 0U, 2U); /* MISO pull-down */
        gpio_af(GPIOB, 5U, 0U, 0U);
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    } else {
        gpio_af(GPIOB, 13U, 0U, 0U);
        gpio_af(GPIOB, 14U, 0U, 2U); /* MISO pull-down */
        gpio_af(GPIOB, 15U, 0U, 0U);
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    }

    spi_init(spi);

    uart_puts("SPI ");
    uart_puts(label);
    uart_puts(":\r\n");

    uint8_t tried = 0U;
    uint8_t found = 0U;
    const uint8_t tx[4] = {0x00U, 0xFFU, 0xAAU, 0x55U};

    for (uint8_t i = 0; i < pin_count; i++) {
        const pin_info_t *p = &pins[i];
        if (!p->is_float) continue;
        if (pin_is_spi_pin(p, spi_index)) continue;

        tried++;
        gpio_output(p->port, p->pin, 1U);
        delay_cycles(50U);
        gpio_output(p->port, p->pin, 0U);
        delay_cycles(50U);

        uint8_t rx[4];
        for (uint8_t j = 0; j < 4U; j++) {
            rx[j] = spi_xfer(spi, tx[j]);
        }
        while ((spi->SR & SPI_SR_BSY) != 0U) {}
        gpio_output(p->port, p->pin, 1U);
        gpio_analog(p->port, p->pin);

        uint8_t any = 0U;
        for (uint8_t j = 0; j < 4U; j++) {
            if (rx[j] != 0x00U) any = 1U;
        }
        if (any) {
            found++;
            uart_puts("  CS=");
            uart_puts(p->name);
            uart_puts(" rx=");
            for (uint8_t j = 0; j < 4U; j++) {
                if (j) uart_putc(' ');
                uart_hex8(rx[j]);
            }
            uart_puts("\r\n");
        }
    }

    spi->CR1 = 0U;
    uart_puts("  tried=");
    uart_u8(tried);
    uart_puts(" found=");
    uart_u8(found);
    uart_puts("\r\n");
}

/* ------------------------------------------------------------------------- */
/* I2C scan: probe addresses 0x08..0x77 on candidate I2C pin sets          */
/* ------------------------------------------------------------------------- */

static void gpio_af_od(GPIO_TypeDef *port, uint8_t pin, uint8_t af)
{
    gpio_af(port, pin, af, 1U); /* pull-up enabled for open-drain bus */
    port->OTYPER |= (1UL << pin);
}

static uint8_t i2c_probe_addr(I2C_TypeDef *i2c, uint8_t addr7)
{
    uint32_t t;

    for (t = 0; t < 50000U; t++) {
        if ((i2c->ISR & I2C_ISR_BUSY) == 0U) break;
    }
    if ((i2c->ISR & I2C_ISR_BUSY) != 0U) return 0U;

    i2c->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF |
               I2C_ICR_ARLOCF | I2C_ICR_OVRCF;

    i2c->CR2 = ((uint32_t)addr7 << 1) |
               (1UL << I2C_CR2_NBYTES_Pos) |
               I2C_CR2_START | I2C_CR2_AUTOEND;

    uint8_t nack = 0U;
    uint8_t done = 0U;
    for (t = 0; t < 50000U; t++) {
        uint32_t isr = i2c->ISR;
        if ((isr & I2C_ISR_NACKF) != 0U) {
            nack = 1U;
            done = 1U;
            break;
        }
        if ((isr & I2C_ISR_TXIS) != 0U) {
            i2c->TXDR = 0U;
        }
        if ((isr & I2C_ISR_STOPF) != 0U) {
            done = 1U;
            break;
        }
    }

    for (t = 0; t < 50000U; t++) {
        uint32_t isr = i2c->ISR;
        if ((isr & I2C_ISR_NACKF) != 0U) nack = 1U;
        if ((isr & I2C_ISR_STOPF) != 0U) {
            done = 1U;
            break;
        }
    }

    i2c->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF |
               I2C_ICR_ARLOCF | I2C_ICR_OVRCF;

    if (done == 0U || nack != 0U) return 0U;
    return 1U;
}

static void i2c_scan_bus(uint8_t bus_index, const char *label)
{
    I2C_TypeDef *i2c;

    if (bus_index == 0U) {
        i2c = I2C1;
        RCC->APB1RSTR |= RCC_APB1RSTR_I2C1RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C1RST;
        RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
        gpio_af_od(GPIOB, 6U, 1U);
        gpio_af_od(GPIOB, 7U, 1U);
    } else {
        i2c = I2C2;
        RCC->APB1RSTR |= RCC_APB1RSTR_I2C2RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C2RST;
        RCC->APB1ENR |= RCC_APB1ENR_I2C2EN;
        if (bus_index == 1U) {
            gpio_af_od(GPIOB, 10U, 6U);
            gpio_af_od(GPIOB, 11U, 6U);
        } else {
            gpio_af_od(GPIOB, 13U, 6U);
            gpio_af_od(GPIOB, 14U, 6U);
        }
    }

    i2c->CR1 = 0U;
    i2c->TIMINGR = 0x30420F13U; /* 16 MHz, 100 kHz standard mode */
    i2c->CR2 = 0U;
    i2c->CR1 = I2C_CR1_PE;

    uart_puts("I2C ");
    uart_puts(label);
    uart_puts(":\r\n");

    uint8_t found = 0U;
    for (uint8_t a = 0x08U; a <= 0x77U; a++) {
        if (i2c_probe_addr(i2c, a)) {
            uart_puts("  ACK 0x");
            uart_hex8(a);
            uart_puts("\r\n");
            found++;
        }
    }
    uart_puts("  found=");
    uart_u8(found);
    uart_puts("\r\n");

    i2c->CR1 = 0U;
    if (bus_index == 0U) {
        gpio_analog(GPIOB, 6U);
        gpio_analog(GPIOB, 7U);
    } else if (bus_index == 1U) {
        gpio_analog(GPIOB, 10U);
        gpio_analog(GPIOB, 11U);
    } else {
        gpio_analog(GPIOB, 13U);
        gpio_analog(GPIOB, 14U);
    }
}

/* ------------------------------------------------------------------------- */

int main(void)
{
    usart1_init();
    delay_cycles(300000U); /* let host open serial capture */

    uart_puts("\r\n=== MAG662 SPI/PIN SCAN ===\r\n");

    build_pin_list();
    pin_scan();

    spi_scan_bus(SPI1, 0U, "1(PA5/6/7)");
    spi_scan_bus(SPI1, 1U, "1(PB3/4/5)");
    spi_scan_bus(SPI2, 2U, "2(PB13/14/15)");

    i2c_scan_bus(0U, "1(PB6/7)");
    i2c_scan_bus(1U, "2(PB10/11)");
    i2c_scan_bus(2U, "2(PB13/14)");

    uart_puts("=== SCAN DONE ===\r\n");
    delay_cycles(1000000U);

    bootloader_jump();
    return 0;
}
