#include "stand.h"
#include "main.h"
extern I2C_HandleTypeDef hi2c1;
static ADC_HandleTypeDef adc;
int stand_init(void) {
  __HAL_RCC_ADC_CLK_ENABLE();
  GPIO_InitTypeDef pin = {.Pin = GPIO_PIN_0, .Mode = GPIO_MODE_ANALOG};
  HAL_GPIO_Init(GPIOA, &pin);
  pin.Pin = GPIO_PIN_1;
  pin.Mode = GPIO_MODE_INPUT;
  pin.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &pin);
  pin.Pin = GPIO_PIN_0;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &pin);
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
int adc_read(uint16_t *out) {
  GPIOB->BSRR = 1;
  int err = HAL_ADC_Start(&adc);
  if (!err)
    err = HAL_ADC_PollForConversion(&adc, 2);
  if (!err)
    *out = HAL_ADC_GetValue(&adc);
  HAL_ADC_Stop(&adc);
  GPIOB->BRR = 1;
  return err;
}
int bmp_bus(bool write, uint8_t reg, uint8_t *data, unsigned n) {
  return (write ? HAL_I2C_Mem_Write : HAL_I2C_Mem_Read)(
      &hi2c1, 0x77 << 1, reg, I2C_MEMADD_SIZE_8BIT, data, n, 5);
}
bool key_down(void) {
  return HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_RESET;
}
