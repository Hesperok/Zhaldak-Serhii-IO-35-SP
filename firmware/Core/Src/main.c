/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : LuxDose Lab 3 Bare-Metal Super-Loop Firmware
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "card_store.h"
#include "fmt.h"
#include "luxdose.h"
#include "perf.h"
#include "stand.h"
#include <string.h>

UART_HandleTypeDef huart2;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);

#define printf uart_printf

static int sd_dev_read(void *ctx, uint32_t lba, uint8_t out[512]) {
  return sd_read_sector((SdCard *)ctx, lba, out);
}

static int sd_dev_write(void *ctx, uint32_t lba, const uint8_t in[512]) {
  probe_store(true);
  int rc = sd_write_sector((SdCard *)ctx, lba, in);
  probe_store(false);
  return rc;
}

/* ---------- Performance statistics (shared format across Labs 3-5) ---------- */
static PerfStat st_ldr = {.name = "ldr"};
static PerfStat st_bmp = {.name = "bmp"};
static PerfStat st_key = {.name = "key"};
static PerfStat st_cmd = {.name = "cmd"};
static PerfStat st_store = {.name = "store"};
static PerfStat st_export = {.name = "export"};
static PerfStat st_loop = {.name = "loop"};
static PerfStat st_btn_lat = {.name = "btn_lat"};
static PerfStat st_cmd_lat = {.name = "cmd_lat"};
static JitterStat jt_ldr;

static uint32_t g_bad_cmd = 0u;
static uint32_t g_bmp_err_cnt = 0u;
static uint32_t g_store_err_cnt = 0u;
static uint32_t g_busy_us = 0u;
static uint32_t g_load_win_start = 0u;
static uint32_t g_last_load_pct = 0u;

static void reset_all_stats(void) {
  perf_stat_reset(&st_ldr);
  perf_stat_reset(&st_bmp);
  perf_stat_reset(&st_key);
  perf_stat_reset(&st_cmd);
  perf_stat_reset(&st_store);
  perf_stat_reset(&st_export);
  perf_stat_reset(&st_loop);
  perf_stat_reset(&st_btn_lat);
  perf_stat_reset(&st_cmd_lat);
  jitter_reset(&jt_ldr, 20000u);
  uart_reset_err_counts();
  g_bad_cmd = 0u;
  g_bmp_err_cnt = 0u;
  g_store_err_cnt = 0u;
  g_busy_us = 0u;
  g_load_win_start = perf_us();
}

static void print_stat(const PerfStat *s) {
  printf("STAT name=%s n=%lu min_us=%lu avg_us=%lu max_us=%lu\r\n", s->name,
         (unsigned long)s->count, (unsigned long)s->min_us,
         (unsigned long)perf_stat_avg(s), (unsigned long)s->max_us);
}

static void print_status(const LuxApp *app, const StoreState *store, int bmp_err) {
  printf("STATUS mode=%s id=%lu dose=%lu rem=%lu valid=%lu skip=%lu rel=%u "
         "temp=%d tmin=%d tmax=%d tok=%u berr=%d led=%u seq=%lu t_us=%lu\r\n",
         lux_mode_str(app->mode), (unsigned long)app->specimen_id,
         (unsigned long)app->dose_pms, (unsigned long)lux_remaining_pms(app),
         (unsigned long)app->valid_ms, (unsigned long)app->skip_ms,
         (unsigned)app->last_rel, (int)app->temp_dc, (int)app->temp_min_dc,
         (int)app->temp_max_dc, app->temp_ok ? 1u : 0u, bmp_err,
         app->budget_reached ? 1u : 0u, (unsigned long)store->last.seq,
         (unsigned long)perf_us());
}

static void print_last(const StoreState *store) {
  printf("LAST ok=%u slot=%u dmg=%u seq=%lu id=%lu dose=%lu valid=%lu skip=%lu "
         "tmin=%d tmax=%d flags=%u\r\n",
         store->has_valid ? 1u : 0u, (unsigned)store->active_slot,
         (unsigned)store->damaged_slots, (unsigned long)store->last.seq,
         (unsigned long)store->last.specimen_id,
         (unsigned long)store->last.dose_permille_ms,
         (unsigned long)store->last.valid_ms, (unsigned long)store->last.skip_ms,
         (int)store->last.temp_min_dc, (int)store->last.temp_max_dc,
         (unsigned)store->last.flags);
}

static void run_export(const LuxApp *app, const StoreState *store) {
  uint32_t t0 = perf_us();
  printf("EXPORT_BEGIN id=%lu mode=%s dose=%lu rem=%lu\r\n",
         (unsigned long)app->specimen_id, lux_mode_str(app->mode),
         (unsigned long)app->dose_pms, (unsigned long)lux_remaining_pms(app));
  for (unsigned i = 0; i < 32u; i++) {
    printf("EXP row=%02u id=%lu dose=%lu valid=%lu skip=%lu rel=%u temp=%d "
           "seq=%lu t=%lu\r\n",
           i, (unsigned long)app->specimen_id, (unsigned long)app->dose_pms,
           (unsigned long)app->valid_ms, (unsigned long)app->skip_ms,
           (unsigned)app->last_rel, (int)app->temp_dc,
           (unsigned long)store->last.seq, (unsigned long)perf_us());
  }
  printf("EXPORT_END dur_us=%lu\r\n", (unsigned long)(perf_us() - t0));
  perf_stat_add(&st_export, perf_us() - t0);
}

static int commit_card(const BlockDev *bdev, StoreState *store,
                       const ExposureRecord *rec) {
  uint32_t t0 = perf_us();
  int rc = store_commit(bdev, store, rec);
  uint32_t dt = perf_us() - t0;
  perf_stat_add(&st_store, dt);
  if (rc != 0)
    g_store_err_cnt++;
  return rc;
}

int main(void) {
  stack_paint();
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART2_UART_Init();

  perf_timer_init();
  uint32_t boot_t0 = perf_us();

  static Thermometer thermo;
  static Key key;
  static SdCard sd;
  static StoreState store;
  static LuxApp app;
  memset(&thermo, 0, sizeof thermo);
  memset(&key, 0, sizeof key);
  memset(&sd, 0, sizeof sd);
  memset(&store, 0, sizeof store);
  memset(&app, 0, sizeof app);

  int init_rc = stand_init();
  int bmp_err = identify(&thermo, bmp_bus);
  int sd_rc = sd_init(&sd, stand_spi_link());
  BlockDev bdev = {sd_dev_read, sd_dev_write, &sd};
  int load_rc = (sd_rc == 0) ? store_load(&bdev, &store) : -1;
  lux_init(&app, &store);
  led_set(false);
  stand_irq_init();
  reset_all_stats();

  /* First temperature and ADC measurement for startup time measurement */
  uint16_t raw = 0u;
  int adc_err = init_rc ? init_rc : adc_read(&raw);
  uint32_t first_adc_us = perf_us() - boot_t0;
  int16_t temp_dc = 0;
  if (bmp_err == 0) {
    bmp_err = request_temp(bmp_bus);
    if (bmp_err == 0) {
      uint32_t wait_t = perf_us();
      while (perf_us() - wait_t < 6000u) {
      }
      bmp_err = read_temp(&thermo, bmp_bus, &temp_dc);
    }
  }
  uint32_t now_ms = HAL_GetTick();
  lux_on_temp(&app, temp_dc, bmp_err, now_ms);
  (void)lux_on_light(&app, raw, adc_err, now_ms);
  uint32_t first_bmp_us = perf_us() - boot_t0;

  printf("BOOT arch=superloop lab=3 hclk=%lu adc_us=%lu bmp_us=%lu id=%02x "
         "berr=%d sd=%d load=%d seq=%lu dmg=%u\r\n",
         (unsigned long)HAL_RCC_GetHCLKFreq(), (unsigned long)first_adc_us,
         (unsigned long)first_bmp_us, (unsigned)thermo.id, bmp_err, sd_rc,
         load_rc, (unsigned long)store.last.seq, (unsigned)store.damaged_slots);

  uint32_t ldr_at = HAL_GetTick() + 20u;
  uint32_t key_at = HAL_GetTick() + 5u;
  uint32_t bmp_at = HAL_GetTick() + 1000u;
  uint32_t bmp_read_at = 0u;
  uint32_t hb_at = HAL_GetTick() + 1000u;
  bool bmp_waiting = false;

  char cmd_buf[48];
  unsigned cmd_len = 0u;

  for (;;) {
    uint32_t loop_t0 = perf_us();
    uint32_t now = HAL_GetTick();

    /* 1. Button polling + debounce (5 ms period, 20 ms stability -> FR-03) */
    if ((int32_t)(now - key_at) >= 0) {
      uint32_t t0 = perf_us();
      key_at += 5u;
      if ((int32_t)(now - key_at) >= 20)
        key_at = now + 5u;
      bool down = key_down();
      if (pressed(&key, down, now)) {
        probe_event(true);
        uint32_t edge_us = 0u;
        bool had_irq = btn_irq_take(&edge_us);
        uint32_t lat_us = had_irq ? (perf_us() - edge_us) : 20000u;
        perf_stat_add(&st_btn_lat, lat_us);
        bool did_close = false;
        ExposureRecord rec = {0};
        lux_toggle_button(&app, now, &did_close, &rec);
        if (!did_close) {
          led_set(false);
          printf("EVT t_us=%lu name=btn_open id=%lu lat_us=%lu\r\n",
                 (unsigned long)perf_us(), (unsigned long)app.specimen_id,
                 (unsigned long)lat_us);
        } else {
          int crc = (sd_rc == 0) ? commit_card(&bdev, &store, &rec) : -1;
          printf("EVT t_us=%lu name=btn_close id=%lu dose=%lu lat_us=%lu "
                 "commit=%d seq=%lu\r\n",
                 (unsigned long)perf_us(), (unsigned long)rec.specimen_id,
                 (unsigned long)rec.dose_permille_ms, (unsigned long)lat_us,
                 crc, (unsigned long)store.last.seq);
        }
        probe_event(false);
      } else if (!down && !key.stable) {
        /* Clear stale armed edge if bounce never reached 20 ms stability */
        uint32_t dummy = 0u;
        (void)btn_irq_take(&dummy);
      }
      uint32_t dt = perf_us() - t0;
      perf_stat_add(&st_key, dt);
      g_busy_us += dt;
    }

    /* 2. LDR polling & exposure integration (20 ms period -> FR-01,04,05,06) */
    if ((int32_t)(now - ldr_at) >= 0) {
      uint32_t t0 = perf_us();
      jitter_add(&jt_ldr, t0);
      ldr_at += 20u;
      if ((int32_t)(now - ldr_at) >= 40)
        ldr_at = now + 20u;
      adc_err = init_rc ? init_rc : adc_read(&raw);
      if (lux_on_light(&app, raw, adc_err, now)) {
        led_set(true);
        printf("EVT t_us=%lu name=budget_hit id=%lu dose=%lu\r\n",
               (unsigned long)perf_us(), (unsigned long)app.specimen_id,
               (unsigned long)app.dose_pms);
      }
      uint32_t dt = perf_us() - t0;
      perf_stat_add(&st_ldr, dt);
      g_busy_us += dt;
    }

    /* 3. BMP180 2-phase non-blocking polling (1000 ms period -> FR-02,05) */
    if ((int32_t)(now - bmp_at) >= 0) {
      uint32_t t0 = perf_us();
      bmp_at += 1000u;
      if ((int32_t)(now - bmp_at) >= 1000)
        bmp_at = now + 1000u;
      if (bmp_err != 0)
        bmp_err = identify(&thermo, bmp_bus);
      if (bmp_err == 0)
        bmp_err = request_temp(bmp_bus);
      if (bmp_err != 0) {
        g_bmp_err_cnt++;
        lux_on_temp(&app, 0, bmp_err, now);
        bmp_waiting = false;
      } else {
        bmp_waiting = true;
        bmp_read_at = HAL_GetTick() + 6u;
      }
      uint32_t dt = perf_us() - t0;
      perf_stat_add(&st_bmp, dt);
      g_busy_us += dt;
    }
    if (bmp_waiting && (int32_t)(now - bmp_read_at) >= 0) {
      uint32_t t0 = perf_us();
      bmp_err = read_temp(&thermo, bmp_bus, &temp_dc);
      bmp_waiting = false;
      if (bmp_err != 0)
        g_bmp_err_cnt++;
      lux_on_temp(&app, temp_dc, bmp_err, now);
      uint32_t dt = perf_us() - t0;
      perf_stat_add(&st_bmp, dt);
      g_busy_us += dt;
    }

    /* 4. UART command parser (FR-07) */
    uint8_t ch = 0u;
    while (uart_rx_pop(&ch)) {
      if (ch == '\r' || ch == '\n') {
        if (cmd_len > 0u) {
          uint32_t t0 = perf_us();
          uint32_t clat = t0 - uart_last_eol_us();
          perf_stat_add(&st_cmd_lat, clat);
          cmd_buf[cmd_len] = '\0';
          LuxCmd cmd = lux_parse_cmd(cmd_buf);
          cmd_len = 0u;
          switch (cmd) {
          case CMD_PING:
            printf("PONG t_us=%lu lat_us=%lu\r\n", (unsigned long)perf_us(),
                   (unsigned long)clat);
            break;
          case CMD_STATUS:
            print_status(&app, &store, bmp_err);
            break;
          case CMD_OPEN:
            if (lux_open(&app, now)) {
              led_set(false);
              printf("OK OPEN id=%lu\r\n", (unsigned long)app.specimen_id);
            } else {
              printf("ERR busy\r\n");
            }
            break;
          case CMD_CLOSE: {
            ExposureRecord rec = {0};
            if (lux_close(&app, &rec)) {
              int crc = (sd_rc == 0) ? commit_card(&bdev, &store, &rec) : -1;
              printf("OK CLOSE id=%lu dose=%lu commit=%d seq=%lu\r\n",
                     (unsigned long)rec.specimen_id,
                     (unsigned long)rec.dose_permille_ms, crc,
                     (unsigned long)store.last.seq);
            } else {
              printf("ERR idle\r\n");
            }
            break;
          }
          case CMD_PAUSE:
            printf(lux_pause(&app) ? "OK PAUSE\r\n" : "ERR state\r\n");
            break;
          case CMD_RESUME:
            printf(lux_resume(&app, now) ? "OK RESUME\r\n" : "ERR state\r\n");
            break;
          case CMD_LAST:
            print_last(&store);
            break;
          case CMD_EXPORT:
            run_export(&app, &store);
            break;
          case CMD_STATS:
            print_stat(&st_ldr);
            print_stat(&st_bmp);
            print_stat(&st_key);
            print_stat(&st_cmd);
            print_stat(&st_store);
            print_stat(&st_export);
            print_stat(&st_loop);
            print_stat(&st_btn_lat);
            print_stat(&st_cmd_lat);
            printf("JITTER task=ldr n=%lu min_us=%ld max_us=%ld missed=%lu "
                   "hist=%lu,%lu,%lu,%lu,%lu\r\n",
                   (unsigned long)jt_ldr.samples, (long)jt_ldr.min_jitter_us,
                   (long)jt_ldr.max_jitter_us, (unsigned long)jt_ldr.missed,
                   (unsigned long)jt_ldr.hist[0], (unsigned long)jt_ldr.hist[1],
                   (unsigned long)jt_ldr.hist[2], (unsigned long)jt_ldr.hist[3],
                   (unsigned long)jt_ldr.hist[4]);
            printf("LOAD pct=%lu UART ore=%lu drop=%lu bad=%lu bmp_err=%lu "
                   "store_err=%lu\r\n",
                   (unsigned long)g_last_load_pct,
                   (unsigned long)uart_rx_ore_count(),
                   (unsigned long)uart_rx_drop_count(),
                   (unsigned long)g_bad_cmd, (unsigned long)g_bmp_err_cnt,
                   (unsigned long)g_store_err_cnt);
            break;
          case CMD_MEM:
            printf("STACK used=%lu total=%lu HEAP arena=0 used=0 free=0\r\n",
                   (unsigned long)stack_used_bytes(),
                   (unsigned long)stack_total_bytes());
            break;
          case CMD_RSTSTAT:
            reset_all_stats();
            printf("OK RSTSTAT\r\n");
            break;
          default:
            g_bad_cmd++;
            printf("ERR unknown\r\n");
            break;
          }
          uint32_t dt = perf_us() - t0;
          perf_stat_add(&st_cmd, dt);
          g_busy_us += dt;
        }
      } else if (cmd_len < sizeof(cmd_buf) - 1u) {
        cmd_buf[cmd_len++] = (char)ch;
      }
    }

    /* 5. Periodic 1-second heartbeat + CPU load window */
    if ((int32_t)(now - hb_at) >= 0) {
      hb_at += 1000u;
      if ((int32_t)(now - hb_at) >= 1000)
        hb_at = now + 1000u;
      uint32_t win = perf_us() - g_load_win_start;
      if (win >= 100000u) {
        g_last_load_pct = (uint32_t)(((uint64_t)g_busy_us * 100ull) / win);
        if (g_last_load_pct > 100u)
          g_last_load_pct = 100u;
        g_busy_us = 0u;
        g_load_win_start = perf_us();
      }
      printf("HB ms=%lu mode=%s id=%lu dose=%lu valid=%lu skip=%lu rel=%u "
             "temp=%d err=%d load=%lu seq=%lu ore=%lu\r\n",
             (unsigned long)now, lux_mode_str(app.mode),
             (unsigned long)app.specimen_id, (unsigned long)app.dose_pms,
             (unsigned long)app.valid_ms, (unsigned long)app.skip_ms,
             (unsigned)app.last_rel, (int)app.temp_dc, bmp_err,
             (unsigned long)g_last_load_pct, (unsigned long)store.last.seq,
             (unsigned long)uart_rx_ore_count());
    }

    perf_stat_add(&st_loop, perf_us() - loop_t0);
  }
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
