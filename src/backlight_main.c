#include "bootloader.h"
#include "stm32l0xx.h"

void _init(void) {}
void _fini(void) {}

static void delay_cycles(volatile uint32_t n) { while (n-- > 0U) {} }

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
static uint8_t uart_getc_blocking(void)
{
    while ((USART1->ISR & USART_ISR_RXNE) == 0U) {}
    return (uint8_t)USART1->RDR;
}

static void gpio_out_low(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift = (uint32_t)pin * 2U;
    port->MODER = (port->MODER & ~(3UL << shift)) | (1UL << shift);
    port->OTYPER &= ~(1UL << pin);
    port->PUPDR &= ~(3UL << shift);
    port->BSRR = (1UL << (pin + 16U));
}

static void gpio_analog(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift = (uint32_t)pin * 2U;
    port->PUPDR &= ~(3UL << shift);
    port->MODER |= (3UL << shift);
}

typedef struct { GPIO_TypeDef *port; uint8_t pin; const char *name; } pin_t;
static const pin_t pins[] = {
    { GPIOA, 0U,  "PA0"  },
    { GPIOA, 8U,  "PA8"  },
    { GPIOA, 11U, "PA11" },
    { GPIOB, 12U, "PB12" },
    { GPIOB, 13U, "PB13" },
    { GPIOB, 14U, "PB14" },
    { GPIOB, 15U, "PB15" },
};
#define PIN_COUNT (sizeof(pins)/sizeof(pins[0]))

int main(void)
{
    usart1_init();
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN;
    delay_cycles(300000U);
    uart_puts("BL PROBE READY\r\n");

    for (;;) {
        for (uint32_t i = 0; i < PIN_COUNT; i++) {
            uart_puts("TRY ");
            uart_puts(pins[i].name);
            uart_puts("\r\n");
            (void)uart_getc_blocking();
            gpio_out_low(pins[i].port, pins[i].pin);
            uart_puts("OK ");
            uart_puts(pins[i].name);
            uart_puts("\r\n");
            (void)uart_getc_blocking();
            gpio_analog(pins[i].port, pins[i].pin);
        }
    }
    return 0;
}
