#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "stm32l0xx.h"
#include "st7565.h"

#define LCD_POLL_LIMIT 100000u
#define ST7565_CMD_SET_START_LINE 0x40

/* Confirmed pinout: SCK=PA5, MOSI=PA7, CS tied low, DC=PA2, RST=PA1, BL=PA3 */
#define PIN_A0_PIN   2U
#define PIN_RST_PIN  1U
#define PIN_BL_PIN   3U

uint8_t gFrameBuffer[FRAME_LINES][LCD_WIDTH];
bool gLineChanged[FRAME_LINES];
bool gRedrawScreen = true;
bool gSuppressDisplayUpdates = false;
uint32_t gLastRender;

#define ST7565_EV_BASE 20U
static uint8_t lcd_contrast = 0U;

static void delay_ms(uint32_t ms)
{
    volatile uint32_t n = ms * 2000U;
    while (n-- > 0U) {}
}

static void gpio_af0(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift = (uint32_t)pin * 2U;
    uint32_t idx = (uint32_t)pin >> 3;
    uint32_t pos = ((uint32_t)pin & 7U) * 4U;
    port->MODER = (port->MODER & ~(3UL << shift)) | (2UL << shift);
    port->OTYPER &= ~(1UL << pin);
    port->PUPDR &= ~(3UL << shift);
    port->AFR[idx] &= ~(0xFUL << pos);
}

static void gpio_out_pin(uint8_t pin, uint8_t high)
{
    uint32_t shift = (uint32_t)pin * 2U;
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << shift)) | (1UL << shift);
    GPIOA->OTYPER &= ~(1UL << pin);
    GPIOA->PUPDR &= ~(3UL << shift);
    if (high) GPIOA->BSRR = (1UL << pin);
    else GPIOA->BSRR = (1UL << (pin + 16U));
}

#define BL_PWM_ARR 799U
#define BL_PWM_ON  400U

static void backlight_pwm_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    /* PA3 AF2 = TIM2_CH4 */
    uint32_t shift = (uint32_t)PIN_BL_PIN * 2U;
    uint32_t pos = (uint32_t)PIN_BL_PIN * 4U;
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << shift)) | (2UL << shift);
    GPIOA->OTYPER &= ~(1UL << PIN_BL_PIN);
    GPIOA->PUPDR &= ~(3UL << shift);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFUL << pos)) | (2UL << pos);
    TIM2->CR1 = 0U;
    TIM2->PSC = 0U;
    TIM2->ARR = BL_PWM_ARR;
    TIM2->CCR4 = 0U;
    TIM2->CCMR2 = (TIM2->CCMR2 & ~TIM_CCMR2_OC4M) |
                  (6UL << TIM_CCMR2_OC4M_Pos);
    TIM2->CCMR2 |= TIM_CCMR2_OC4PE;
    TIM2->CCER |= TIM_CCER_CC4E;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void SPI_Init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;

    gpio_out_pin(PIN_A0_PIN, 0U);
    gpio_out_pin(PIN_RST_PIN, 1U);
    backlight_pwm_init();

    gpio_af0(GPIOA, 5U); /* SCK */
    gpio_af0(GPIOA, 7U); /* MOSI */

    SPI1->CR1 = 0U;
    SPI1->CR2 = 0U;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
                SPI_CR1_BR_0 | SPI_CR1_BR_1 | SPI_CR1_SPE;
}

static bool waitIdle(void)
{
    for (uint32_t n = LCD_POLL_LIMIT; n; --n) {
        if ((SPI1->SR & SPI_SR_BSY) == 0U) return true;
    }
    return false;
}

/* CS is hardwired to GND on the board. */
static bool CS_Assert(void)
{
    return true;
}

static void CS_Release(void)
{
}

static void A0_Set(void) { GPIOA->BSRR = (1UL << PIN_A0_PIN); }
static void A0_Reset(void) { GPIOA->BSRR = (1UL << (PIN_A0_PIN + 16U)); }

static bool SPI_WriteByte(uint8_t Value)
{
    for (uint32_t n = LCD_POLL_LIMIT; n; --n) {
        if ((SPI1->SR & SPI_SR_TXE) == 0U) continue;
        SPI1->DR = Value;
        for (uint32_t m = LCD_POLL_LIMIT; m; --m) {
            if ((SPI1->SR & SPI_SR_RXNE) != 0U) {
                (void)SPI1->DR;
                return true;
            }
        }
        return false;
    }
    return false;
}

void ST7565_HardwareReset(void)
{
    GPIOA->BSRR = (1UL << (PIN_RST_PIN + 16U));
    delay_ms(10);
    GPIOA->BSRR = (1UL << PIN_RST_PIN);
    delay_ms(10);
}

static bool selectColumnAndLine(uint8_t column, uint8_t line) {
  A0_Reset();
  return SPI_WriteByte(line + 0xB0) &&
         SPI_WriteByte(((column >> 4) & 0x0F) | 0x10) &&
         SPI_WriteByte(column & 0x0F);
}

// ---------------------------------------------------------------------------
// Внутренняя отправка строки (CS должен быть уже выставлен)
// ---------------------------------------------------------------------------
static bool FlushLine(uint8_t line) {
  if (!selectColumnAndLine(0, line))
    return false;
  A0_Set();
  const uint8_t *src = gFrameBuffer[line];
  for (uint8_t i = 0; i < LCD_WIDTH; i++)
    if (!SPI_WriteByte(src[i]))
      return false;
  return true;
}

// ---------------------------------------------------------------------------
// Публичные функции вывода
// ---------------------------------------------------------------------------

void ST7565_SelectColumnAndLine(uint8_t Column, uint8_t Line) {
  (void)selectColumnAndLine(Column, Line);
}

void ST7565_WriteByte(uint8_t Value) {
  A0_Reset();
  (void)SPI_WriteByte(Value);
  (void)waitIdle();
}

void ST7565_DrawLine(const unsigned int Column, const unsigned int Line,
                     const uint8_t *pBitmap, const unsigned int Size) {
  if (!CS_Assert())
    return;
  if (!selectColumnAndLine(Column, Line)) {
    CS_Release();
    return;
  }
  A0_Set();
  for (unsigned i = 0; i < Size; i++)
    if (!SPI_WriteByte(pBitmap[i]))
      break;
  CS_Release();
}

void ST7565_MarkLineDirty(uint8_t line) {
  if (line < FRAME_LINES)
    gLineChanged[line] = true;
}

void ST7565_MarkRegionDirty(uint8_t start_line, uint8_t end_line) {
  for (uint8_t l = start_line; l <= end_line && l < FRAME_LINES; l++)
    gLineChanged[l] = true;
}

void ST7565_ForceFullRedraw(void) {
  memset(gLineChanged, true, sizeof(gLineChanged));
  gRedrawScreen = true;
}

// ---------------------------------------------------------------------------
// Blit — O(FRAME_LINES), никакого memcmp / checksum
// ---------------------------------------------------------------------------
void ST7565_Blit(void) {
  bool any = false;
  for (uint8_t l = 0; l < FRAME_LINES; l++) {
    if (gLineChanged[l]) {
      any = true;
      break;
    }
  }
  if (!any) {
    gRedrawScreen = false;
    return;
  }

  if (!CS_Assert()) {
    gRedrawScreen = true;
    return;
  }
  ST7565_WriteByte(ST7565_CMD_SET_START_LINE | 0);
  bool complete = true;
  for (uint8_t line = 0; line < FRAME_LINES; line++) {
    if (gLineChanged[line]) {
      if (!FlushLine(line)) {
        complete = false;
        break;
      }
      gLineChanged[line] = false;
    }
  }
  CS_Release();
  gRedrawScreen = !complete;
}

void ST7565_BlitLine(unsigned line) {
  if (line >= FRAME_LINES || !gLineChanged[line])
    return;
  if (!CS_Assert()) {
    gRedrawScreen = true;
    return;
  }
  ST7565_WriteByte(ST7565_CMD_SET_START_LINE | 0);
  const bool complete = FlushLine(line);
  CS_Release();
  if (complete)
    gLineChanged[line] = false;
  else
    gRedrawScreen = true;
}

void ST7565_FillScreen(uint8_t value) {
  memset(gFrameBuffer, value, sizeof(gFrameBuffer));
  memset(gLineChanged, true, sizeof(gLineChanged));
  gRedrawScreen = true;
}

// ---------------------------------------------------------------------------
// Инициализация
// ---------------------------------------------------------------------------

#define ST7565_CMD_SOFTWARE_RESET 0xE2
#define ST7565_CMD_BIAS_SELECT 0xA2
#define ST7565_CMD_COM_DIRECTION 0xC0
#define ST7565_CMD_SEG_DIRECTION 0xA0
#define ST7565_CMD_INVERSE_DISPLAY 0xA6
#define ST7565_CMD_ALL_PIXEL_ON 0xA4
#define ST7565_CMD_REGULATION_RATIO 0x20
#define ST7565_CMD_SET_EV 0x81
#define ST7565_CMD_POWER_CIRCUIT 0x28
#define ST7565_CMD_DISPLAY_ON_OFF 0xAE

static const uint8_t init_cmds[] = {
    ST7565_CMD_BIAS_SELECT | 0,   ST7565_CMD_COM_DIRECTION | (0 << 3),
    ST7565_CMD_SEG_DIRECTION | 1, ST7565_CMD_INVERSE_DISPLAY | 0,
    ST7565_CMD_ALL_PIXEL_ON | 0,  ST7565_CMD_REGULATION_RATIO | 4,
};

static void send_init_cmds(void) {
  for (uint8_t i = 0; i < sizeof(init_cmds); i++)
    ST7565_WriteByte(init_cmds[i]);
  ST7565_WriteByte(ST7565_CMD_SET_EV);
  ST7565_WriteByte((uint8_t)(ST7565_EV_BASE + lcd_contrast));
}

void ST7565_Init(void) {
  SPI_Init();
  ST7565_HardwareReset();

  if (!CS_Assert())
    return;
  uint8_t init_old[] = {
    0xE2U, 0xAEU, 0x40U, 0xA0U, 0xA6U, 0xA2U, 0xC8U, 0x25U,
    0x81U, (uint8_t)(ST7565_EV_BASE + lcd_contrast), 0x2FU, 0xF8U, 0x00U, 0xAFU
  };
  for (uint8_t i = 0; i < sizeof(init_old); i++) ST7565_WriteByte(init_old[i]);
  delay_ms(20);
  CS_Release();

  memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
  memset(gLineChanged, true, sizeof(gLineChanged));
  CS_Assert();
  for (uint8_t line = 0; line < FRAME_LINES; line++)
    (void)FlushLine(line);
  ST7565_WriteByte(ST7565_CMD_DISPLAY_ON_OFF | 1);
  CS_Release();

  memset(gLineChanged, true, sizeof(gLineChanged));
  gRedrawScreen = true;
}

void ST7565_SetContrast(uint8_t contrast) {
  lcd_contrast = contrast;
  if (!CS_Assert())
    return;
  ST7565_WriteByte(ST7565_CMD_SET_EV);
  ST7565_WriteByte((uint8_t)(ST7565_EV_BASE + contrast));
  CS_Release();
}

static uint8_t bl_level = 5U;
static bool bl_on;

void ST7565_SetBacklightLevel(uint8_t level)
{
    if (level < 1U) level = 1U;
    if (level > 10U) level = 10U;
    bl_level = level;
    if (bl_on) TIM2->CCR4 = (uint16_t)(((BL_PWM_ARR + 1U) * bl_level) / 10U);
}

void ST7565_SetBacklight(bool on)
{
    bl_on = on;
    TIM2->CCR4 = on ? (uint16_t)(((BL_PWM_ARR + 1U) * bl_level) / 10U) : 0U;
}

void ST7565_SetDisplayOn(bool on)
{
    if (!CS_Assert()) return;
    ST7565_WriteByte((uint8_t)(ST7565_CMD_DISPLAY_ON_OFF | (on ? 1U : 0U)));
    CS_Release();
}
