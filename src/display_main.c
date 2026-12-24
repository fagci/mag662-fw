#include "bootloader.h"
#include "stm32l0xx.h"

void _init(void) {}
void _fini(void) {}

static void delay_cycles(volatile uint32_t n) { while (n-- > 0U) {} }

/* UART1 PA9/PA10 115200 8E1 */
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

static uint8_t uart_getc_blocking(void)
{
    while ((USART1->ISR & USART_ISR_RXNE) == 0U) {}
    return (uint8_t)USART1->RDR;
}

static void gpio_af(GPIO_TypeDef *port, uint8_t pin, uint8_t af)
{
    uint32_t shift = (uint32_t)pin * 2U;
    uint32_t idx = (uint32_t)pin >> 3;
    uint32_t pos = ((uint32_t)pin & 7U) * 4U;
    port->MODER = (port->MODER & ~(3UL << shift)) | (2UL << shift);
    port->OTYPER &= ~(1UL << pin);
    port->PUPDR &= ~(3UL << shift);
    port->AFR[idx] = (port->AFR[idx] & ~(0xFUL << pos)) | ((uint32_t)af << pos);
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

typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
    const char *name;
} pin_t;

static const pin_t cand_pins[] = {
    { GPIOA, 4U,  "PA4"  },
    { GPIOA, 6U,  "PA6"  },
    { GPIOA, 1U,  "PA1"  },
    { GPIOA, 2U,  "PA2"  },
    { GPIOA, 12U, "PA12" },
    { GPIOA, 15U, "PA15" },
};
#define CAND_COUNT (sizeof(cand_pins) / sizeof(cand_pins[0]))

static void spi1_init(void)
{
    gpio_af(GPIOA, 5U, 0U); /* SCK */
    gpio_af(GPIOA, 7U, 0U); /* MOSI */
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    SPI1->CR1 = 0U;
    SPI1->CR2 = 0U;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE;
}

static void spi_send(uint8_t b)
{
    while ((SPI1->SR & SPI_SR_TXE) == 0U) {}
    SPI1->DR = b;
    while ((SPI1->SR & SPI_SR_RXNE) == 0U) {}
    (void)SPI1->DR;
}

/* cs/dc/rst are real pins passed in */
static void lcd_cmd_pin(const pin_t *cs, const pin_t *dc, uint8_t b)
{
    gpio_out(dc->port, dc->pin, 0U);
    gpio_out(cs->port, cs->pin, 0U);
    spi_send(b);
}

static void lcd_data_pin(const pin_t *cs, const pin_t *dc, uint8_t b)
{
    gpio_out(dc->port, dc->pin, 1U);
    gpio_out(cs->port, cs->pin, 0U);
    spi_send(b);
}

static void lcd_end(const pin_t *cs)
{
    gpio_out(cs->port, cs->pin, 1U);
}

static void lcd_off(const pin_t *cs, const pin_t *dc)
{
    gpio_out(dc->port, dc->pin, 0U);
    gpio_out(cs->port, cs->pin, 0U);
    spi_send(0xAEU); /* display off */
    gpio_out(cs->port, cs->pin, 1U);
}

static void lcd_init_and_fill(const pin_t *cs, const pin_t *dc, const pin_t *rst)
{
    gpio_out(cs->port, cs->pin, 1U);
    gpio_out(dc->port, dc->pin, 0U);
    gpio_out(rst->port, rst->pin, 1U);
    delay_cycles(2000U);

    /* hardware reset */
    gpio_out(rst->port, rst->pin, 0U);
    delay_cycles(20000U);
    gpio_out(rst->port, rst->pin, 1U);
    delay_cycles(20000U);

    static const uint8_t init_cmds[] = {
        0xE2U, 0xA2U, 0xA0U, 0xC0U, 0x25U,
        0x81U, 0x20U, 0x2FU, 0xF8U, 0x00U, 0xAFU
    };
    for (uint32_t i = 0; i < sizeof(init_cmds); i++) {
        lcd_cmd_pin(cs, dc, init_cmds[i]);
    }

    /* Fill all 8 pages with 0xFF so display lights up visibly */
    for (uint8_t page = 0; page < 8U; page++) {
        lcd_cmd_pin(cs, dc, (uint8_t)(0xB0U | page));
        lcd_cmd_pin(cs, dc, 0x10U);
        lcd_cmd_pin(cs, dc, 0x00U);
        for (uint16_t col = 0; col < 128U; col++) {
            lcd_data_pin(cs, dc, 0xFFU);
        }
    }
    lcd_end(cs);
}

int main(void)
{
    usart1_init();
    spi1_init();
    delay_cycles(300000U);

    uart_puts("DISP PROBE READY\r\n");

    const pin_t *prev_cs = 0;
    const pin_t *prev_dc = 0;
    uint16_t prev_idx = 0U;
    uint16_t idx = 0U;

    for (uint32_t ci = 0; ci < CAND_COUNT; ci++) {
        for (uint32_t di = 0; di < CAND_COUNT; di++) {
            if (di == ci) continue;
            for (uint32_t ri = 0; ri < CAND_COUNT; ri++) {
                if (ri == ci || ri == di) continue;

                uart_puts("TRY ");
                uart_u8((uint8_t)idx);
                uart_puts(" CS=");
                uart_puts(cand_pins[ci].name);
                uart_puts(" DC=");
                uart_puts(cand_pins[di].name);
                uart_puts(" RST=");
                uart_puts(cand_pins[ri].name);
                uart_puts("\r\n");

                (void)uart_getc_blocking();

                if (prev_cs != 0) {
                    uart_puts("OFF ");
                    uart_u8((uint8_t)prev_idx);
                    uart_puts("\r\n");
                    lcd_off(prev_cs, prev_dc);
                }

                lcd_init_and_fill(&cand_pins[ci], &cand_pins[di], &cand_pins[ri]);
                prev_cs = &cand_pins[ci];
                prev_dc = &cand_pins[di];
                prev_idx = idx;

                uart_puts("OK ");
                uart_u8((uint8_t)idx);
                uart_puts("\r\n");
                idx++;
            }
        }
    }

    uart_puts("END\r\n");
    (void)uart_getc_blocking();
    if (prev_cs != 0) {
        uart_puts("OFF ");
        uart_u8((uint8_t)prev_idx);
        uart_puts("\r\n");
        lcd_off(prev_cs, prev_dc);
    }

    uart_puts("DISP PROBE DONE\r\n");
    delay_cycles(1000000U);
    bootloader_jump();
    return 0;
}
