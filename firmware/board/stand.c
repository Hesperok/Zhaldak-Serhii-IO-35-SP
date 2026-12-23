#include "stand.h"
#include "main.h"

extern UART_HandleTypeDef huart2;
static ADC_HandleTypeDef adc;

/* ---------- TIM3 1 MHz free-running microsecond counter ---------- */
static volatile uint32_t g_tim3_hi = 0u;

void perf_timer_init(void) {
  __HAL_RCC_TIM3_CLK_ENABLE();
  TIM3->CR1 = 0u;
  TIM3->PSC = 47u; /* 48 MHz / (47 + 1) = 1 MHz -> 1 us/tick */
  TIM3->ARR = 0xFFFFu;
  TIM3->EGR = TIM_EGR_UG;
  TIM3->SR = 0u;
  TIM3->DIER = TIM_DIER_UIE;
  g_tim3_hi = 0u;
  NVIC_SetPriority(TIM3_IRQn, 1u);
  NVIC_EnableIRQ(TIM3_IRQn);
  TIM3->CR1 = TIM_CR1_CEN;
}

void TIM3_IRQHandler(void) {
  if (TIM3->SR & TIM_SR_UIF) {
    TIM3->SR = ~TIM_SR_UIF;
    g_tim3_hi++;
  }
}

uint64_t perf_us64(void) {
  uint32_t hi1, hi2, lo;
  do {
    hi1 = g_tim3_hi;
    lo = TIM3->CNT;
    if ((TIM3->SR & TIM_SR_UIF) && lo < 0x8000u)
      hi1++;
    hi2 = g_tim3_hi;
  } while (hi1 != hi2 && !(TIM3->SR & TIM_SR_UIF));
  return ((uint64_t)hi1 << 16) | lo;
}

uint32_t perf_us(void) { return (uint32_t)perf_us64(); }

/* ---------- Interrupt-driven USART2 RX ring buffer ---------- */
enum { RX_RING_SIZE = 128u };
static volatile uint8_t g_rx_ring[RX_RING_SIZE];
static volatile uint16_t g_rx_head = 0u;
static volatile uint16_t g_rx_tail = 0u;
static volatile uint32_t g_uart_ore = 0u;
static volatile uint32_t g_uart_drop = 0u;
static volatile uint32_t g_uart_eol_us = 0u;

static void (*g_hook_btn)(uint32_t edge_us) = 0;
static void (*g_hook_rx)(uint8_t byte, uint32_t now_us) = 0;

void stand_set_isr_hooks(void (*on_btn)(uint32_t edge_us),
                         void (*on_rx)(uint8_t byte, uint32_t now_us)) {
  g_hook_btn = on_btn;
  g_hook_rx = on_rx;
}

void stand_set_prio_pins(uint8_t prio) {
  GPIOB->BSRR = (0x7UL << 16) | ((uint32_t)prio & 0x7u);
}

#ifdef USE_FREERTOS
uint32_t HAL_GetTick(void) { return (uint32_t)(perf_us64() / 1000ull); }
#endif

void USART2_IRQHandler(void) {
  uint32_t isr = USART2->ISR;
  if (isr & USART_ISR_ORE) {
    USART2->ICR = USART_ICR_ORECF;
    g_uart_ore++;
  }
  if (isr & (USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
    USART2->ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  }
  if (isr & USART_ISR_RXNE_RXFNE) {
    uint8_t b = (uint8_t)USART2->RDR;
    uint32_t now_us = perf_us();
    if (b == '\n' || b == '\r')
      g_uart_eol_us = now_us;
    if (g_hook_rx) {
      g_hook_rx(b, now_us);
    } else {
      uint16_t next = (uint16_t)((g_rx_head + 1u) % RX_RING_SIZE);
      if (next == g_rx_tail) {
        g_uart_drop++;
      } else {
        g_rx_ring[g_rx_head] = b;
        g_rx_head = next;
      }
    }
  }
}

bool uart_rx_pop(uint8_t *out) {
  if (g_rx_tail == g_rx_head)
    return false;
  *out = g_rx_ring[g_rx_tail];
  g_rx_tail = (uint16_t)((g_rx_tail + 1u) % RX_RING_SIZE);
  return true;
}

uint32_t uart_rx_ore_count(void) { return g_uart_ore; }
uint32_t uart_rx_drop_count(void) { return g_uart_drop; }
uint32_t uart_last_eol_us(void) { return g_uart_eol_us; }
void uart_reset_err_counts(void) {
  g_uart_ore = 0u;
  g_uart_drop = 0u;
}

/* ---------- EXTI1 button falling-edge timestamp ---------- */
static volatile uint32_t g_btn_edge_us = 0u;
static volatile uint8_t g_btn_edge_armed = 0u;

void EXTI0_1_IRQHandler(void) {
  if (EXTI->FPR1 & EXTI_FPR1_FPIF1) {
    EXTI->FPR1 = EXTI_FPR1_FPIF1;
    uint32_t now_us = perf_us();
    if (!g_btn_edge_armed) {
      g_btn_edge_us = now_us;
      g_btn_edge_armed = 1u;
    }
    if (g_hook_btn)
      g_hook_btn(now_us);
  }
}

bool btn_irq_take(uint32_t *edge_us) {
  if (!g_btn_edge_armed)
    return false;
  if (edge_us)
    *edge_us = g_btn_edge_us;
  g_btn_edge_armed = 0u;
  return true;
}

uint32_t btn_irq_edge_us(void) { return g_btn_edge_us; }

void stand_irq_init(void) {
  /* Enable USART2 RXNE interrupt */
  USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  USART2->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
  NVIC_SetPriority(USART2_IRQn, 2u);
  NVIC_EnableIRQ(USART2_IRQn);

  /* Enable EXTI1 (PA1 falling edge) */
  EXTI->FPR1 = EXTI_FPR1_FPIF1;
  NVIC_SetPriority(EXTI0_1_IRQn, 2u);
  NVIC_EnableIRQ(EXTI0_1_IRQn);
}

/* ---------- Stack painting (MSP) ---------- */
extern uint32_t _estack;
extern uint32_t _Min_Stack_Size;
#define STACK_PATTERN 0xDEADBEEFu

static uint32_t *stack_bottom(void) {
  return (uint32_t *)((uintptr_t)&_estack - (uintptr_t)&_Min_Stack_Size);
}

void stack_paint(void) {
  uint32_t *p = stack_bottom();
  uint32_t *sp = (uint32_t *)(uintptr_t)__get_MSP();
  while (p < sp - 16)
    *p++ = STACK_PATTERN;
}

uint32_t stack_used_bytes(void) {
  uint32_t *p = stack_bottom();
  while (p < &_estack && *p == STACK_PATTERN)
    p++;
  return (uint32_t)((uintptr_t)&_estack - (uintptr_t)p);
}

uint32_t stack_total_bytes(void) { return (uint32_t)(uintptr_t)&_Min_Stack_Size; }

/* ---------- SPI1 (PB3/PB4/PB5 AF0, PA4 CS#) ---------- */
static void spi_select(bool low) {
  if (low)
    GPIOA->BRR = GPIO_PIN_4;
  else
    GPIOA->BSRR = GPIO_PIN_4;
}

static void spi_set_fast(bool enable) {
  SPI1->CR1 &= ~SPI_CR1_SPE;
  uint32_t cr1 = SPI1->CR1 & ~SPI_CR1_BR_Msk;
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

  /* PA1: sample button, active low, falling-edge EXTI1 for latency timestamp */
  pin.Pin = GPIO_PIN_1;
  pin.Mode = GPIO_MODE_IT_FALLING;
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
