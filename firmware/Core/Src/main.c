/* LuxDose Lab 5 — QP/C v8.1.6 on FreeRTOS V11.1.0 BSP & startup */
#include "FreeRTOS.h"
#include "ao_lux.h"
#include "bsp_qp.h"
#include "card_store.h"
#include "fmt.h"
#include "main.h"
#include "perf.h"
#include "qpc.h"
#include "stand.h"
#include "task.h"
#ifdef QP_DIAG_MUTEX
#include "semphr.h"
#endif
#include <stdarg.h>
#include <string.h>

extern QEvt const *ao_button_evt(void);

UART_HandleTypeDef huart2;
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);

static Thermometer g_thermo;
static SdCard g_sd;
static StoreState g_store;
static int g_init_rc = 0;
static int g_bmp_err = 0;
static int g_sd_rc = 0;
static volatile bool g_diag_bus_fault = false;

static int sd_dev_read(void *ctx, uint32_t lba, uint8_t out[512]) {
  return sd_read_sector((SdCard *)ctx, lba, out);
}
static int sd_dev_write(void *ctx, uint32_t lba, const uint8_t in[512]) {
  probe_store(true);
  int rc = sd_write_sector((SdCard *)ctx, lba, in);
  probe_store(false);
  return rc;
}
static BlockDev g_bdev = {sd_dev_read, sd_dev_write, &g_sd};

/* ---------- Static QP/C memory pools, queues, stacks & subscribers ---------- */
#ifdef QP_DIAG_POOL1
static QF_MPOOL_EL(SampleEvt) l_smlPoolSto[1];
#else
static QF_MPOOL_EL(SampleEvt) l_smlPoolSto[16];
#endif
static QF_MPOOL_EL(BusReqEvt) l_medPoolSto[20];
static QF_MPOOL_EL(ExpStartEvt) l_lrgPoolSto[6];

static QSubscrList l_subscrSto[MAX_PUB_SIG];

static QEvtPtr l_busQSto[6];
static QEvtPtr l_sensorQSto[6];
static QEvtPtr l_ctrlQSto[8];
static QEvtPtr l_consoleQSto[16];
static QEvtPtr l_loggerQSto[6];
static QEvtPtr l_exportQSto[6];

static StackType_t l_busStk[120];
static StackType_t l_sensorStk[116];
static StackType_t l_ctrlStk[124];
static StackType_t l_consoleStk[148];
static StackType_t l_loggerStk[108];
#ifdef TEST_STACK_OVERFLOW
static StackType_t l_exportStk[48];
#else
static StackType_t l_exportStk[108];
#endif

static StaticTask_t l_idle_tcb;
static StackType_t l_idle_stk[configMINIMAL_STACK_SIZE];
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize) {
  *ppxIdleTaskTCBBuffer = &l_idle_tcb;
  *ppxIdleTaskStackBuffer = l_idle_stk;
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

#ifdef QP_DIAG_MUTEX
static StaticSemaphore_t l_diagMtxBuf;
static SemaphoreHandle_t l_diagMtx;
void bsp_diag_mutex_take(void) { xSemaphoreTake(l_diagMtx, portMAX_DELAY); }
void bsp_diag_mutex_give(void) { xSemaphoreGive(l_diagMtx); }
#else
void bsp_diag_mutex_take(void) {}
void bsp_diag_mutex_give(void) {}
#endif

/* ---------- AO queue peak tracking (§8.4) & trace pins (§8.2) ---------- */
static QActive *l_ao_by_prio[QF_MAX_ACTIVE + 1U];
static uint8_t l_q_max[QF_MAX_ACTIVE + 1U];
static uint8_t l_q_len[QF_MAX_ACTIVE + 1U];
static const char *l_ao_name[QF_MAX_ACTIVE + 1U];
static volatile uint8_t g_trace_pins = 0U;

static void register_ao_trace(QActive *ao, const char *name, uint8_t qlen) {
  uint8_t p = ao->prio;
  if (p <= QF_MAX_ACTIVE) {
    l_ao_by_prio[p] = ao;
    l_q_len[p] = qlen;
    l_q_max[p] = 0U;
    l_ao_name[p] = name;
  }
}

void trace_queue_rx(void const *q, uint32_t waiting) {
  for (uint8_t p = 1U; p <= QF_MAX_ACTIVE; p++) {
    if (l_ao_by_prio[p] && (void const *)l_ao_by_prio[p]->eQueue == q) {
      if (waiting > l_q_max[p])
        l_q_max[p] = (uint8_t)waiting;
      break;
    }
  }
}

void rtos_trace_switch(uint8_t prio) {
  if (g_trace_pins)
    stand_set_prio_pins(prio);
}

/* ---------- Measurement counters (identical names to Labs 3-4) ---------- */
static PerfStat g_stats[STAT_COUNT] = {
    {.name = "ldr"},     {.name = "bmp"},     {.name = "key"},
    {.name = "cmd"},     {.name = "store"},   {.name = "export"},
    {.name = "btn_lat"}, {.name = "cmd_lat"}, {.name = "isr_task"},
    {.name = "bus_wait"}, {.name = "rtc_max"}};
static PerfStat st_tick = {.name = "tick_hook"};
static JitterStat jt_ldr;
static volatile uint32_t g_bad_cmd = 0U, g_bmp_err_cnt = 0U,
                         g_store_err_cnt = 0U, g_lost_lines_isr = 0U;
static volatile uint32_t g_btn_edge_us = 0U;

/* UART line assembler inside USART2 ISR -> posts LineEvt via Q_NEW_X_FROM_ISR */
static char g_isr_line[44];
static uint8_t g_isr_len = 0U;

static void on_btn_isr(uint32_t edge_us) {
  BaseType_t woken = pdFALSE;
  g_btn_edge_us = edge_us;
  QACTIVE_POST_FROM_ISR(AO_Controller, ao_button_evt(), &woken, (void *)0);
  portYIELD_FROM_ISR(woken);
}

static void on_rx_isr(uint8_t b, uint32_t now_us) {
  BaseType_t woken = pdFALSE;
  if (b == '\r' || b == '\n') {
    if (g_isr_len > 0U) {
      g_isr_line[g_isr_len] = '\0';
      LineEvt *le = (LineEvt *)0;
      Q_NEW_X_FROM_ISR(le, LineEvt, 1U, LINE_SIG);
      if (le) {
        le->rx_us = now_us;
        memcpy(le->text, g_isr_line, g_isr_len + 1U);
        if (!QACTIVE_POST_X_FROM_ISR(AO_Console, &le->super, 1U, &woken,
                                     (void *)0))
          g_lost_lines_isr++;
      } else {
        g_lost_lines_isr++;
      }
      g_isr_len = 0U;
    }
  } else if (g_isr_len < sizeof(g_isr_line) - 1U) {
    g_isr_line[g_isr_len++] = (char)b;
  }
  portYIELD_FROM_ISR(woken);
}

/* ---------- QP/C & FreeRTOS mandatory callbacks ---------- */
void vApplicationTickHook(void) {
  uint32_t t0 = perf_us();
  BaseType_t woken = pdFALSE;
  QTIMEEVT_TICK_FROM_ISR(0U, &woken, (void *)0);
  perf_stat_add(&st_tick, perf_us() - t0);
  portYIELD_FROM_ISR(woken);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
  (void)xTask;
  __disable_irq();
  uart_puts("FATAL stack overflow in ");
  uart_puts(pcTaskName ? pcTaskName : "?");
  uart_puts("\r\n");
  for (;;) {
  }
}

void Q_onError(char const *const module, int_t const id) {
  __disable_irq();
  uart_printf("FATAL Q_onError mod=%s id=%d\r\n", module ? module : "?",
              (int)id);
  for (;;) {
  }
}

void QF_onStartup(void) {
  stand_set_isr_hooks(on_btn_isr, on_rx_isr);
  stand_irq_init();
}

void QF_onCleanup(void) {}

/* ---------- BSP bridge implementations ---------- */
uint32_t bsp_now_ms(void) { return HAL_GetTick(); }
uint32_t bsp_now_us(void) { return perf_us(); }
int bsp_adc_sample(uint16_t *out) { return g_init_rc ? g_init_rc : adc_read(out); }
bool bsp_key_is_down(void) { return key_down(); }
void bsp_set_led(bool on) { led_set(on); }
void bsp_set_event_pin(bool high) { probe_event(high); }
int bsp_bmp_start(void) {
  if (g_bmp_err != 0)
    g_bmp_err = identify(&g_thermo, bmp_bus);
  if (g_bmp_err == 0)
    g_bmp_err = request_temp(bmp_bus);
  return g_bmp_err;
}
int bsp_bmp_read(int16_t *out_deci_c) {
  g_bmp_err = read_temp(&g_thermo, bmp_bus, out_deci_c);
  return g_bmp_err;
}
int bsp_sd_commit(const ExposureRecord *rec, StoreState *state) {
  if (g_sd_rc != 0)
    return -1;
  int rc = store_commit(&g_bdev, state, rec);
  if (rc == 0)
    g_store = *state;
  return rc;
}
const StoreState *bsp_store_state(void) { return &g_store; }
void bsp_stat_add(uint8_t id, uint32_t dt_us) {
  if (id < STAT_COUNT)
    perf_stat_add(&g_stats[id], dt_us);
}
void bsp_jitter_add(uint32_t now_us) { jitter_add(&jt_ldr, now_us); }
void bsp_stats_reset(void) {
  for (unsigned i = 0U; i < STAT_COUNT; i++)
    perf_stat_reset(&g_stats[i]);
  perf_stat_reset(&st_tick);
  jitter_reset(&jt_ldr, 20000U);
  uart_reset_err_counts();
  g_bad_cmd = 0U;
  g_bmp_err_cnt = 0U;
  g_store_err_cnt = 0U;
  g_lost_lines_isr = 0U;
}
void bsp_inc_bad_cmd(void) { g_bad_cmd++; }
void bsp_inc_bmp_err(void) { g_bmp_err_cnt++; }
void bsp_inc_store_err(void) { g_store_err_cnt++; }
uint32_t bsp_last_btn_edge_us(void) { return g_btn_edge_us; }
uint32_t bsp_last_eol_us(void) { return uart_last_eol_us(); }
uint32_t bsp_uart_ore(void) { return uart_rx_ore_count(); }
void bsp_busy_us(uint32_t us) {
  uint32_t t0 = perf_us();
  while (perf_us() - t0 < us) {
  }
}
void bsp_diag_bus_fault_inject(bool hold) { g_diag_bus_fault = hold; }
bool bsp_diag_bus_faulted(void) { return g_diag_bus_fault; }
void bsp_diag_block_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
void bsp_toggle_trace_pins(void) {
  g_trace_pins = !g_trace_pins;
  uart_printf("OK TRACEPINS=%u\r\n", (unsigned)g_trace_pins);
}

void bsp_diag_qflood_isr_test(bool strict) {
  BaseType_t woken = pdFALSE;
  uint32_t sent = 0U, lost = 0U;
  for (unsigned i = 0U; i < 20U; i++) {
    if (strict) {
      QACTIVE_POST_FROM_ISR(AO_Export, ao_button_evt(), &woken, (void *)0);
      sent++;
    } else {
      if (QACTIVE_POST_X_FROM_ISR(AO_Export, ao_button_evt(), 1U, &woken,
                                  (void *)0))
        sent++;
      else
        lost++;
    }
  }
  uart_printf("QOVERFLOW_X sent=%lu lost=%lu\r\n", (unsigned long)sent,
              (unsigned long)lost);
}

void bsp_uart_print(const char *fmt, ...) {
  /* Forward through lightweight formatter (reuses fmt.c logic) */
  va_list ap;
  va_start(ap, fmt);
  for (; *fmt; fmt++) {
    if (*fmt != '%') {
      uart_putc(*fmt);
      continue;
    }
    fmt++;
    unsigned width = 0U;
    char pad = ' ';
    if (*fmt == '0') {
      pad = '0';
      fmt++;
    }
    while (*fmt >= '0' && *fmt <= '9') {
      width = width * 10U + (unsigned)(*fmt - '0');
      fmt++;
    }
    if (*fmt == 'l')
      fmt++;
    if (*fmt == 's') {
      const char *s = va_arg(ap, const char *);
      uart_puts(s ? s : "?");
    } else if (*fmt == 'u') {
      uart_printf(pad == '0' && width == 2 ? "%02u" : "%u",
                  va_arg(ap, unsigned int));
    } else if (*fmt == 'd') {
      uart_printf("%d", va_arg(ap, int));
    } else if (*fmt == 'x') {
      uart_printf(pad == '0' && width == 2 ? "%02x" : "%x",
                  va_arg(ap, unsigned int));
    }
  }
  va_end(ap);
}

void bsp_print_stats(void) {
  for (unsigned i = 0U; i < STAT_COUNT; i++) {
    PerfStat const *s = &g_stats[i];
    uart_printf("STAT name=%s n=%lu min_us=%lu avg_us=%lu max_us=%lu\r\n",
                s->name, (unsigned long)s->count, (unsigned long)s->min_us,
                (unsigned long)perf_stat_avg(s), (unsigned long)s->max_us);
  }
  uart_printf("STAT name=tick_hook n=%lu min_us=%lu avg_us=%lu max_us=%lu\r\n",
              (unsigned long)st_tick.count, (unsigned long)st_tick.min_us,
              (unsigned long)perf_stat_avg(&st_tick),
              (unsigned long)st_tick.max_us);
  uart_printf("JITTER task=ldr n=%lu min_us=%ld max_us=%ld missed=%lu "
              "hist=%lu,%lu,%lu,%lu,%lu\r\n",
              (unsigned long)jt_ldr.samples, (long)jt_ldr.min_jitter_us,
              (long)jt_ldr.max_jitter_us, (unsigned long)jt_ldr.missed,
              (unsigned long)jt_ldr.hist[0], (unsigned long)jt_ldr.hist[1],
              (unsigned long)jt_ldr.hist[2], (unsigned long)jt_ldr.hist[3],
              (unsigned long)jt_ldr.hist[4]);
  uart_printf("LOAD tick_hz=%u UART ore=%lu drop=%lu bad=%lu bmp_err=%lu "
              "store_err=%lu\r\n",
              (unsigned)TICK_HZ, (unsigned long)uart_rx_ore_count(),
              (unsigned long)g_lost_lines_isr, (unsigned long)g_bad_cmd,
              (unsigned long)g_bmp_err_cnt, (unsigned long)g_store_err_cnt);
}

void bsp_print_tasks_mem(void) {
  static TaskStatus_t st[8];
  uint32_t total_rt = 0U;
  UBaseType_t n = uxTaskGetSystemState(st, 8U, &total_rt);
  if (total_rt == 0U)
    total_rt = 1U;
  for (UBaseType_t i = 0U; i < n; i++) {
    uint32_t pct = (uint32_t)(((uint64_t)st[i].ulRunTimeCounter * 100ULL) /
                              (uint64_t)total_rt);
    uart_printf("TASK name=%s prio=%u rt=%lu pct=%lu hwm_w=%u hwm_b=%u\r\n",
                st[i].pcTaskName, (unsigned)st[i].uxCurrentPriority,
                (unsigned long)st[i].ulRunTimeCounter, (unsigned long)pct,
                (unsigned)st[i].usStackHighWaterMark,
                (unsigned)(st[i].usStackHighWaterMark * sizeof(StackType_t)));
  }
  uart_printf("STACK used=%lu total=%lu HEAP free=0 min_ever=0 total=0\r\n",
              (unsigned long)stack_used_bytes(),
              (unsigned long)stack_total_bytes());
}

void bsp_print_qstat(uint8_t defer_min_free, uint32_t lost_lines,
                     uint32_t lost_logs) {
  for (uint8_t p = 1U; p <= QF_MAX_ACTIVE; p++) {
    if (l_ao_by_prio[p]) {
      uart_printf("QUEUE %s max_used=%u/%u\r\n", l_ao_name[p],
                  (unsigned)l_q_max[p], (unsigned)l_q_len[p]);
    }
  }
  uart_printf("DEFER Logger min_free=%u/4\r\n", (unsigned)defer_min_free);
  uart_printf("POOL 1 min_free=%u/%u\r\n", (unsigned)QF_getPoolMin(1U),
              (unsigned)Q_DIM(l_smlPoolSto));
  uart_printf("POOL 2 min_free=%u/%u\r\n", (unsigned)QF_getPoolMin(2U),
              (unsigned)Q_DIM(l_medPoolSto));
  uart_printf("POOL 3 min_free=%u/%u\r\n", (unsigned)QF_getPoolMin(3U),
              (unsigned)Q_DIM(l_lrgPoolSto));
  uart_printf("LOST lines=%lu logs=%lu\r\n",
              (unsigned long)(lost_lines + g_lost_lines_isr),
              (unsigned long)lost_logs);
}

int main(void) {
  stack_paint();
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART2_UART_Init();

  perf_timer_init();
  uint32_t boot_t0 = perf_us();

  g_init_rc = stand_init();
  g_bmp_err = identify(&g_thermo, bmp_bus);
  g_sd_rc = sd_init(&g_sd, stand_spi_link());
  int load_rc = (g_sd_rc == 0) ? store_load(&g_bdev, &g_store) : -1;
  led_set(false);
  bsp_stats_reset();

  uint16_t raw = 0U;
  (void)(g_init_rc ? g_init_rc : adc_read(&raw));
  uint32_t first_adc_us = perf_us() - boot_t0;
  int16_t temp_dc = 0;
  if (g_bmp_err == 0 && request_temp(bmp_bus) == 0) {
    bsp_busy_us(6000U);
    g_bmp_err = read_temp(&g_thermo, bmp_bus, &temp_dc);
  }
  uint32_t first_bmp_us = perf_us() - boot_t0;

#ifdef QP_DIAG_MUTEX
  l_diagMtx = xSemaphoreCreateMutexStatic(&l_diagMtxBuf);
#endif

  QF_init();
  QF_poolInit(l_smlPoolSto, sizeof(l_smlPoolSto), sizeof(l_smlPoolSto[0]));
  QF_poolInit(l_medPoolSto, sizeof(l_medPoolSto), sizeof(l_medPoolSto[0]));
  QF_poolInit(l_lrgPoolSto, sizeof(l_lrgPoolSto), sizeof(l_lrgPoolSto[0]));
  QActive_psInit(l_subscrSto, Q_DIM(l_subscrSto));

  Bus_ctor();
  Sensor_ctor();
  Controller_ctor();
  Console_ctor();
  Logger_ctor();
  Export_ctor();

  QActive_setAttr(AO_Bus, TASK_NAME_ATTR, "Bus");
  QActive_setAttr(AO_Sensor, TASK_NAME_ATTR, "Sensor");
  QActive_setAttr(AO_Controller, TASK_NAME_ATTR, "Ctrl");
  QActive_setAttr(AO_Console, TASK_NAME_ATTR, "Console");
  QActive_setAttr(AO_Logger, TASK_NAME_ATTR, "Logger");
  QActive_setAttr(AO_Export, TASK_NAME_ATTR, "Export");

  QActive_start(AO_Sensor, 6U, l_sensorQSto, Q_DIM(l_sensorQSto), l_sensorStk,
                sizeof(l_sensorStk), (void *)0);
  QActive_start(AO_Controller, 5U, l_ctrlQSto, Q_DIM(l_ctrlQSto), l_ctrlStk,
                sizeof(l_ctrlStk), (void *)0);
  QActive_start(AO_Console, 4U, l_consoleQSto, Q_DIM(l_consoleQSto),
                l_consoleStk, sizeof(l_consoleStk), (void *)0);
  QActive_start(AO_Bus, 3U, l_busQSto, Q_DIM(l_busQSto), l_busStk,
                sizeof(l_busStk), (void *)0);
  QActive_start(AO_Logger, 2U, l_loggerQSto, Q_DIM(l_loggerQSto), l_loggerStk,
                sizeof(l_loggerStk), (void *)0);
  QActive_start(AO_Export, 1U, l_exportQSto, Q_DIM(l_exportQSto), l_exportStk,
                sizeof(l_exportStk), (void *)0);

  register_ao_trace(AO_Bus, "Bus", Q_DIM(l_busQSto));
  register_ao_trace(AO_Sensor, "Sensor", Q_DIM(l_sensorQSto));
  register_ao_trace(AO_Controller, "Ctrl", Q_DIM(l_ctrlQSto));
  register_ao_trace(AO_Console, "Console", Q_DIM(l_consoleQSto));
  register_ao_trace(AO_Logger, "Logger", Q_DIM(l_loggerQSto));
  register_ao_trace(AO_Export, "Export", Q_DIM(l_exportQSto));

  uart_printf("BOOT arch=qpc lab=5 tick_hz=%u hclk=%lu adc_us=%lu bmp_us=%lu "
              "id=%02x berr=%d sd=%d load=%d seq=%lu dmg=%u\r\n",
              (unsigned)TICK_HZ, (unsigned long)HAL_RCC_GetHCLKFreq(),
              (unsigned long)first_adc_us, (unsigned long)first_bmp_us,
              (unsigned)g_thermo.id, g_bmp_err, g_sd_rc, load_rc,
              (unsigned long)g_store.last.seq,
              (unsigned)g_store.damaged_slots);

  return QF_run();
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    Error_Handler();
  RCC_ClkInitStruct.ClockType =
      RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
    Error_Handler();
}

static void MX_USART2_UART_Init(void) {
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
    Error_Handler();
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(Led_GPIO_Port, Led_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = User_Button_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(User_Button_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Led_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(Led_GPIO_Port, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}
