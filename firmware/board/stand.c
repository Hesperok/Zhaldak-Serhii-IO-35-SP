#include "stand.h"
#include "main.h"

extern I2C_HandleTypeDef hi2c1;
static ADC_HandleTypeDef adc;

static void spi_select(bool low) {
  if (low)
    GPIOA->BRR = GPIO_PIN_4;
  else
    GPIOA->BSRR = GPIO_PIN_4;
}

static void spi_set_fast(bool enable) {
  SPI1->CR1 &= ~SPI_CR1_SPE;
  uint32_t cr1 = SPI1->CR1 & ~SPI_CR1_BR_Msk;
  /* 48 MHz / 128 = 375 kHz for SD init; 48 MHz / 16 = 3 MHz operational */
  cr1 |= enable ? (3u << SPI_CR1_BR_Pos) : (6u << SPI_CR1_BR_Pos);
  SPI1->CR1 = cr1 | SPI_CR1_SPE;
}

static uint8_t spi_transfer(uint8_t tx) {
  while ((SPI1->SR & SPI_SR_TXE) == 0u) {
  }
  *(volatile uint8_t *)&SPI1->DR = tx;
  while ((SPI1->SR & SPI_SR_RXNE) == 0u) {
  }
  return *(volatile uint8_t *)&SPI1->DR;
}

int stand_init(void) {
  __HAL_RCC_ADC_CLK_ENABLE();
  __HAL_RCC_SPI1_CLK_ENABLE();
  HAL_I2C_DeInit(&hi2c1);

  /* PB8/PB9: open-drain GPIO release I2C for BMP180 */
  GPIOB->BRR = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitTypeDef serial = {.Pin = GPIO_PIN_8 | GPIO_PIN_9,
                             .Mode = GPIO_MODE_INPUT,
                             .Pull = GPIO_PULLUP,
                             .Speed = GPIO_SPEED_FREQ_HIGH};
  HAL_GPIO_Init(GPIOB, &serial);
  GPIOB->OTYPER |= GPIO_PIN_8 | GPIO_PIN_9;

  /* PA0: LDR voltage divider ADC1_IN0 */
  GPIO_InitTypeDef pin = {.Pin = GPIO_PIN_0, .Mode = GPIO_MODE_ANALOG};
  HAL_GPIO_Init(GPIOA, &pin);

  /* PA1: sample button, active low */
  pin.Pin = GPIO_PIN_1;
  pin.Mode = GPIO_MODE_INPUT;
  pin.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &pin);

  /* PA4: SPI1 software CS# (idle high) */
  GPIOA->BSRR = GPIO_PIN_4;
  pin.Pin = GPIO_PIN_4;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &pin);

  /* PB3/PB4/PB5: SPI1 SCK/MISO/MOSI (AF0, Mode 0) */
  pin.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_HIGH;
  pin.Alternate = GPIO_AF0_SPI1;
  HAL_GPIO_Init(GPIOB, &pin);

  /* PB0=ADC, PB1=EVENT, PB2=STORE diagnostic probe outputs */
  GPIOB->BRR = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  pin.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &pin);

  /* SPI1: Master, software NSS, 8-bit FRXTH, CPOL=0 CPHA=0, /128 (375 kHz) */
  SPI1->CR1 = 0u;
  SPI1->CR2 = SPI_CR2_FRXTH | (7u << SPI_CR2_DS_Pos);
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
              (6u << SPI_CR1_BR_Pos) | SPI_CR1_SPE;

  adc.Instance = ADC1;
  adc.Init = (ADC_InitTypeDef){.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4,
                               .Resolution = ADC_RESOLUTION_12B,
                               .ScanConvMode = ADC_SCAN_SEQ_FIXED,
                               .EOCSelection = ADC_EOC_SINGLE_CONV,
                               .NbrOfConversion = 1,
                               .ExternalTrigConv = ADC_SOFTWARE_START,
                               .SamplingTimeCommon1 = ADC_SAMPLETIME_39CYCLES_5,
                               .SamplingTimeCommon2 = ADC_SAMPLETIME_39CYCLES_5,
                               .Overrun = ADC_OVR_DATA_OVERWRITTEN};
  ADC_ChannelConfTypeDef ch = {.Channel = ADC_CHANNEL_0,
                               .Rank = ADC_RANK_CHANNEL_NUMBER,
                               .SamplingTime = ADC_SAMPLINGTIME_COMMON_1};
  if (HAL_ADC_Init(&adc) != HAL_OK)
    return 1;
  if (HAL_ADC_ConfigChannel(&adc, &ch) != HAL_OK)
    return 2;
  return 0;
}

SpiLink stand_spi_link(void) {
  SpiLink link = {spi_select, spi_transfer, spi_set_fast};
  return link;
}

void probe_event(bool high) {
  if (high)
    GPIOB->BSRR = GPIO_PIN_1;
  else
    GPIOB->BRR = GPIO_PIN_1;
}

void probe_store(bool high) {
  if (high)
    GPIOB->BSRR = GPIO_PIN_2;
  else
    GPIOB->BRR = GPIO_PIN_2;
}

void led_set(bool on) {
  if (on)
    GPIOA->BSRR = GPIO_PIN_5;
  else
    GPIOA->BRR = GPIO_PIN_5;
}

int adc_read(uint16_t *out) {
  GPIOB->BSRR = GPIO_PIN_0;
  int err = HAL_ADC_Start(&adc);
  if (!err)
    err = HAL_ADC_PollForConversion(&adc, 2);
  if (!err)
    *out = (uint16_t)HAL_ADC_GetValue(&adc);
  HAL_ADC_Stop(&adc);
  GPIOB->BRR = GPIO_PIN_0;
  return err;
}

/* PB8/PB9 remain open drain. Releasing SDA lets the sensor drive ACK and data. */
enum { CLK = 1 << 8, DAT = 1 << 9 };

static void half(void) {
  uint32_t a = SysTick->VAL;
  while ((a + 48000U - SysTick->VAL) % 48000U < 188U) {
  }
}

static void set_sda(unsigned one) {
  if (one)
    GPIOB->MODER &= ~(3u << 18);
  else
    GPIOB->MODER |= 1u << 18;
}

static unsigned cycle(unsigned bit) {
  set_sda(bit);
  half();
  GPIOB->MODER &= ~(3u << 16);
  half();
  unsigned high = (GPIOB->IDR & DAT) != 0;
  GPIOB->MODER |= 1u << 16;
  return high;
}

static int put(uint8_t byte) {
  for (unsigned mask = 128; mask; mask >>= 1)
    cycle(byte & mask);
  return cycle(1);
}

static void begin(void) {
  set_sda(1);
  half();
  GPIOB->MODER &= ~(3u << 16);
  half();
  set_sda(0);
  half();
  GPIOB->MODER |= 1u << 16;
}

static void finish(void) {
  set_sda(0);
  half();
  GPIOB->MODER &= ~(3u << 16);
  half();
  set_sda(1);
  half();
}

int bmp_bus(bool write, uint8_t reg, uint8_t *data, unsigned n) {
  if ((GPIOB->IDR & (CLK | DAT)) != (CLK | DAT))
    return 3;
  begin();
  int fail = put(0xee) || put(reg);
  if (!write && !fail) {
    begin();
    fail = put(0xef);
  }
  for (unsigned i = 0; i < n && !fail; i++) {
    if (write)
      fail = put(data[i]);
    else {
      unsigned x = 0;
      for (int j = 0; j < 8; j++)
        x = x * 2 + cycle(1);
      cycle(i + 1 == n);
      data[i] = (uint8_t)x;
    }
  }
  finish();
  return fail;
}

bool key_down(void) {
  return HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_RESET;
}
