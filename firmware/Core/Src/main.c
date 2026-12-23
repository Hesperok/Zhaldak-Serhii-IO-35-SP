/* LuxDose Lab 4 — FreeRTOS V11.1.0 (GCC/ARM_CM0) */
#include "FreeRTOS.h"
#include "card_store.h"
#include "fmt.h"
#include "luxdose.h"
#include "main.h"
#include "perf.h"
#include "queue.h"
#include "semphr.h"
#include "stand.h"
#include "stream_buffer.h"
#include "task.h"
#include <string.h>

UART_HandleTypeDef huart2;
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);

#define printf uart_printf

/* ---------- Shared static hardware/app state ---------- */
static Thermometer g_thermo;
static SdCard g_sd;
static StoreState g_store;
static LuxApp g_app;
static int g_init_rc = 0;
static int g_bmp_err = 0;
static int g_sd_rc = 0;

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

/* ---------- RTOS objects ---------- */
static TaskHandle_t hEvent, hSensor, hCmd, hStore, hExport;
static QueueHandle_t qStore;
static StreamBufferHandle_t sbUartRx;
static SemaphoreHandle_t uartMutex, busMutex, appMutex, busBinSem;

/* Static IDLE task memory (required when configSUPPORT_STATIC_ALLOCATION=1) */
static StaticTask_t g_idle_tcb;
static StackType_t g_idle_stack[configMINIMAL_STACK_SIZE];
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize) {
  *ppxIdleTaskTCBBuffer = &g_idle_tcb;
  *ppxIdleTaskStackBuffer = g_idle_stack;
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

/* ---------- Performance & RTOS diagnostics ---------- */
static PerfStat st_ldr = {.name = "ldr"};
static PerfStat st_bmp = {.name = "bmp"};
static PerfStat st_key = {.name = "key"};
static PerfStat st_cmd = {.name = "cmd"};
static PerfStat st_store = {.name = "store"};
static PerfStat st_export = {.name = "export"};
static PerfStat st_btn_lat = {.name = "btn_lat"};
static PerfStat st_cmd_lat = {.name = "cmd_lat"};
static PerfStat st_isr_task = {.name = "isr_task"};
static PerfStat st_tick = {.name = "tick_hook"};
static PerfStat st_bus_wait = {.name = "bus_wait"};
static JitterStat jt_ldr;

static volatile uint32_t g_bad_cmd = 0u;
static volatile uint32_t g_bmp_err_cnt = 0u;
static volatile uint32_t g_store_err_cnt = 0u;
static volatile uint32_t g_q_lost = 0u;
static volatile uint32_t g_sb_drop = 0u;
static volatile uint32_t g_btn_isr_us = 0u;
static volatile uint8_t g_trace_pins = 0u;

/* Context-switch trace ring (last 32 switches for S3 preemption timeline) */
typedef struct {
  uint32_t t_us;
  uint8_t prio;
} SwTrace;
static volatile SwTrace g_sw_ring[32];
static volatile uint8_t g_sw_idx = 0u;
static volatile uint32_t g_sw_total = 0u;

void rtos_trace_switch(uint8_t prio) {
  uint8_t i = g_sw_idx & 31u;
  g_sw_ring[i].t_us = perf_us();
  g_sw_ring[i].prio = prio;
  g_sw_idx++;
  g_sw_total++;
  if (g_trace_pins)
    stand_set_prio_pins(prio);
}

/* Priority-inversion & context-switch diagnostic flags */
static volatile uint8_t g_pi_mode = 0u; /* 1=mutex, 2=binsem */
static volatile uint32_t g_pi_wait_us = 0u;
static volatile uint8_t g_pi_low_ready = 0u;
static volatile uint8_t g_pi_hi_done = 0u;
static volatile uint8_t g_starve_req = 0u;
static volatile uint32_t g_ctx_t0 = 0u;
static PerfStat st_ctx = {.name = "ctx_sw"};

/* ---------- FreeRTOS hooks ---------- */
void vApplicationTickHook(void) {
  uint32_t t0 = perf_us();
  uint32_t dt = perf_us() - t0;
  perf_stat_add(&st_tick, dt);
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

void vApplicationMallocFailedHook(void) {
  __disable_irq();
  uart_puts("FATAL malloc failed\r\n");
  for (;;) {
  }
}

/* ---------- ISR callbacks (FromISR only!) ---------- */
static void on_btn_isr(uint32_t edge_us) {
  BaseType_t woken = pdFALSE;
  g_btn_isr_us = edge_us;
  if (hEvent)
    vTaskNotifyGiveFromISR(hEvent, &woken);
  portYIELD_FROM_ISR(woken);
}

static void on_rx_isr(uint8_t byte, uint32_t now_us) {
  (void)now_us;
  BaseType_t woken = pdFALSE;
  if (sbUartRx) {
    if (xStreamBufferSendFromISR(sbUartRx, &byte, 1u, &woken) == 0u)
      g_sb_drop++;
  }
  portYIELD_FROM_ISR(woken);
}

static void reset_all_stats(void) {
  perf_stat_reset(&st_ldr);
  perf_stat_reset(&st_bmp);
  perf_stat_reset(&st_key);
  perf_stat_reset(&st_cmd);
  perf_stat_reset(&st_store);
  perf_stat_reset(&st_export);
  perf_stat_reset(&st_btn_lat);
  perf_stat_reset(&st_cmd_lat);
  perf_stat_reset(&st_isr_task);
  perf_stat_reset(&st_tick);
  perf_stat_reset(&st_bus_wait);
  perf_stat_reset(&st_ctx);
  jitter_reset(&jt_ldr, 20000u);
  uart_reset_err_counts();
  g_bad_cmd = 0u;
  g_bmp_err_cnt = 0u;
  g_store_err_cnt = 0u;
  g_q_lost = 0u;
  g_sb_drop = 0u;
}

static void print_stat(const PerfStat *s) {
  printf("STAT name=%s n=%lu min_us=%lu avg_us=%lu max_us=%lu\r\n", s->name,
         (unsigned long)s->count, (unsigned long)s->min_us,
         (unsigned long)perf_stat_avg(s), (unsigned long)s->max_us);
}

/* ---------- Tasks ---------- */
static void vEventTask(void *arg) {
  (void)arg;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t t_wake = perf_us();
    uint32_t edge = g_btn_isr_us;
    if (g_ctx_t0) {
      perf_stat_add(&st_ctx, t_wake - g_ctx_t0);
      g_ctx_t0 = 0u;
      continue;
    }
    if (g_starve_req) {
      g_starve_req = 0u;
      uint32_t s0 = perf_us();
      while (perf_us() - s0 < 500000u) {
      }
      continue;
    }
    perf_stat_add(&st_isr_task, t_wake - edge);

    /* FR-03: 20 ms stability window (non-blocking sleep) */
    vTaskDelay(pdMS_TO_TICKS(20));
    if (!key_down())
      continue;

    uint32_t t0 = perf_us();
    probe_event(true);
    uint32_t lat_us = t0 - edge;
    perf_stat_add(&st_btn_lat, lat_us);

    bool did_close = false;
    ExposureRecord rec = {0};
    xSemaphoreTake(appMutex, portMAX_DELAY);
    lux_toggle_button(&g_app, HAL_GetTick(), &did_close, &rec);
    uint32_t cur_id = g_app.specimen_id;
    xSemaphoreGive(appMutex);

    if (!did_close) {
      led_set(false);
      xSemaphoreTake(uartMutex, portMAX_DELAY);
      printf("EVT t_us=%lu name=btn_open id=%lu lat_us=%lu\r\n",
             (unsigned long)perf_us(), (unsigned long)cur_id,
             (unsigned long)lat_us);
      xSemaphoreGive(uartMutex);
    } else {
      BaseType_t qok = xQueueSend(qStore, &rec, pdMS_TO_TICKS(5));
      if (qok != pdTRUE)
        g_q_lost++;
      xSemaphoreTake(uartMutex, portMAX_DELAY);
      printf("EVT t_us=%lu name=btn_close id=%lu dose=%lu lat_us=%lu "
             "commit=%d seq=%lu\r\n",
             (unsigned long)perf_us(), (unsigned long)rec.specimen_id,
             (unsigned long)rec.dose_permille_ms, (unsigned long)lat_us,
             qok == pdTRUE ? 0 : -1, (unsigned long)g_store.last.seq);
      xSemaphoreGive(uartMutex);
    }
    probe_event(false);
    perf_stat_add(&st_key, perf_us() - t0);

    /* Wait for key release so long hold produces exactly 1 event */
    while (key_down())
      vTaskDelay(pdMS_TO_TICKS(10));
    vTaskDelay(pdMS_TO_TICKS(15));
    /* Clear any bounce notification queued during release */
    (void)ulTaskNotifyTake(pdTRUE, 0);
  }
}

static void vSensorTask(void *arg) {
  (void)arg;
  TickType_t last = xTaskGetTickCount();
  uint32_t tick_cnt = 0u;
  bool bmp_waiting = false;
  int16_t temp_dc = 240;

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(20));

    /* Priority-inversion experiment participant (high priority = 4) */
    if (g_pi_mode && g_pi_low_ready && !g_pi_hi_done) {
      SemaphoreHandle_t lock = (g_pi_mode == 1u) ? busMutex : busBinSem;
      uint32_t w0 = perf_us();
      xSemaphoreTake(lock, portMAX_DELAY);
      g_pi_wait_us = perf_us() - w0;
      xSemaphoreGive(lock);
      g_pi_hi_done = 1u;
    }

    uint32_t t0 = perf_us();
    jitter_add(&jt_ldr, t0);
    uint16_t raw = 0u;
    int adc_err = g_init_rc ? g_init_rc : adc_read(&raw);
    uint32_t now_ms = HAL_GetTick();

    xSemaphoreTake(appMutex, portMAX_DELAY);
    bool hit = lux_on_light(&g_app, raw, adc_err, now_ms);
    uint32_t hit_id = g_app.specimen_id;
    uint32_t hit_dose = g_app.dose_pms;
    xSemaphoreGive(appMutex);
    if (hit) {
      led_set(true);
      xSemaphoreTake(uartMutex, portMAX_DELAY);
      printf("EVT t_us=%lu name=budget_hit id=%lu dose=%lu\r\n",
             (unsigned long)perf_us(), (unsigned long)hit_id,
             (unsigned long)hit_dose);
      xSemaphoreGive(uartMutex);
    }
    perf_stat_add(&st_ldr, perf_us() - t0);

    /* Phase 2 of BMP180 (20 ms after request >= 4.5 ms) */
    if (bmp_waiting) {
      uint32_t bt0 = perf_us();
      uint32_t w0 = perf_us();
      if (xSemaphoreTake(busMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        perf_stat_add(&st_bus_wait, perf_us() - w0);
        g_bmp_err = read_temp(&g_thermo, bmp_bus, &temp_dc);
        xSemaphoreGive(busMutex);
      } else {
        g_bmp_err = 9;
      }
      bmp_waiting = false;
      if (g_bmp_err != 0)
        g_bmp_err_cnt++;
      xSemaphoreTake(appMutex, portMAX_DELAY);
      lux_on_temp(&g_app, temp_dc, g_bmp_err, HAL_GetTick());
      xSemaphoreGive(appMutex);
      perf_stat_add(&st_bmp, perf_us() - bt0);
    }

    /* Every 50th sample (1000 ms): start BMP180 + print HB */
    tick_cnt++;
    if (tick_cnt % 50u == 0u) {
      uint32_t bt0 = perf_us();
      uint32_t w0 = perf_us();
      if (xSemaphoreTake(busMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        perf_stat_add(&st_bus_wait, perf_us() - w0);
        if (g_bmp_err != 0)
          g_bmp_err = identify(&g_thermo, bmp_bus);
        if (g_bmp_err == 0)
          g_bmp_err = request_temp(bmp_bus);
        xSemaphoreGive(busMutex);
      } else {
        g_bmp_err = 9;
      }
      if (g_bmp_err != 0) {
        g_bmp_err_cnt++;
        xSemaphoreTake(appMutex, portMAX_DELAY);
        lux_on_temp(&g_app, 0, g_bmp_err, HAL_GetTick());
        xSemaphoreGive(appMutex);
      } else {
        bmp_waiting = true;
      }
      perf_stat_add(&st_bmp, perf_us() - bt0);

      xSemaphoreTake(appMutex, portMAX_DELAY);
      LuxApp snap = g_app;
      xSemaphoreGive(appMutex);
      if (xSemaphoreTake(uartMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
        printf("HB ms=%lu mode=%s id=%lu dose=%lu valid=%lu skip=%lu rel=%u "
               "temp=%d err=%d seq=%lu ore=%lu\r\n",
               (unsigned long)HAL_GetTick(), lux_mode_str(snap.mode),
               (unsigned long)snap.specimen_id, (unsigned long)snap.dose_pms,
               (unsigned long)snap.valid_ms, (unsigned long)snap.skip_ms,
               (unsigned)snap.last_rel, (int)snap.temp_dc, g_bmp_err,
               (unsigned long)g_store.last.seq,
               (unsigned long)uart_rx_ore_count());
        xSemaphoreGive(uartMutex);
      }
    }
  }
}

static void vStoreTask(void *arg) {
  (void)arg;
  ExposureRecord rec;
  for (;;) {
    if (xQueueReceive(qStore, &rec, pdMS_TO_TICKS(20)) == pdTRUE) {
      uint32_t t0 = perf_us();
      xSemaphoreTake(busMutex, portMAX_DELAY);
      int rc = (g_sd_rc == 0) ? store_commit(&g_bdev, &g_store, &rec) : -1;
      xSemaphoreGive(busMutex);
      perf_stat_add(&st_store, perf_us() - t0);
      if (rc != 0)
        g_store_err_cnt++;
    }
    /* Priority inversion low-prio holder (prio 2) */
    if (g_pi_mode && !g_pi_low_ready) {
      SemaphoreHandle_t lock = (g_pi_mode == 1u) ? busMutex : busBinSem;
      xSemaphoreTake(lock, portMAX_DELAY);
      g_pi_low_ready = 1u;
      /* Hold lock for ~12 ms of real CPU work (cannot expire while preempted!) */
      volatile uint32_t acc = 0u;
      for (uint32_t k = 0u; k < 48000u; k++)
        acc += k;
      xSemaphoreGive(lock);
      while (g_pi_mode)
        vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
}

static void vExportTask(void *arg) {
  (void)arg;
#ifdef TEST_STACK_OVERFLOW
  /* Intentional deep buffer to verify configCHECK_FOR_STACK_OVERFLOW */
  volatile uint8_t overflow_pad[220];
#endif
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#ifdef TEST_STACK_OVERFLOW
    for (unsigned i = 0; i < sizeof overflow_pad; i++)
      overflow_pad[i] = (uint8_t)i;
#endif
    uint32_t t0 = perf_us();
    xSemaphoreTake(appMutex, portMAX_DELAY);
    LuxApp snap = g_app;
    xSemaphoreGive(appMutex);
    uint32_t seq = g_store.last.seq;

    xSemaphoreTake(uartMutex, portMAX_DELAY);
    printf("EXPORT_BEGIN id=%lu mode=%s dose=%lu rem=%lu\r\n",
           (unsigned long)snap.specimen_id, lux_mode_str(snap.mode),
           (unsigned long)snap.dose_pms, (unsigned long)lux_remaining_pms(&snap));
    xSemaphoreGive(uartMutex);

    for (unsigned i = 0; i < 32u; i++) {
      xSemaphoreTake(uartMutex, portMAX_DELAY);
      printf("EXP row=%02u id=%lu dose=%lu valid=%lu skip=%lu rel=%u temp=%d "
             "seq=%lu t=%lu\r\n",
             i, (unsigned long)snap.specimen_id, (unsigned long)snap.dose_pms,
             (unsigned long)snap.valid_ms, (unsigned long)snap.skip_ms,
             (unsigned)snap.last_rel, (int)snap.temp_dc, (unsigned long)seq,
             (unsigned long)perf_us());
      xSemaphoreGive(uartMutex);
      taskYIELD();
    }
    xSemaphoreTake(uartMutex, portMAX_DELAY);
    printf("EXPORT_END dur_us=%lu\r\n", (unsigned long)(perf_us() - t0));
    xSemaphoreGive(uartMutex);
    perf_stat_add(&st_export, perf_us() - t0);
  }
}

static void print_tasks_and_stack(void) {
  TaskStatus_t st[8];
  uint32_t total_rt = 0u;
  UBaseType_t n = uxTaskGetSystemState(st, 8u, &total_rt);
  if (total_rt == 0u)
    total_rt = 1u;
  for (UBaseType_t i = 0; i < n; i++) {
    uint32_t pct = (uint32_t)(((uint64_t)st[i].ulRunTimeCounter * 100ull) /
                              (uint64_t)total_rt);
    printf("TASK name=%s prio=%u rt=%lu pct=%lu hwm_w=%u hwm_b=%u\r\n",
           st[i].pcTaskName, (unsigned)st[i].uxCurrentPriority,
           (unsigned long)st[i].ulRunTimeCounter, (unsigned long)pct,
           (unsigned)st[i].usStackHighWaterMark,
           (unsigned)(st[i].usStackHighWaterMark * sizeof(StackType_t)));
  }
  printf("STACK used=%lu total=%lu HEAP free=%u min_ever=%u total=%u\r\n",
         (unsigned long)stack_used_bytes(), (unsigned long)stack_total_bytes(),
         (unsigned)xPortGetFreeHeapSize(),
         (unsigned)xPortGetMinimumEverFreeHeapSize(),
         (unsigned)configTOTAL_HEAP_SIZE);
}

static void run_pi_experiment(uint8_t mode) {
  g_pi_wait_us = 0u;
  g_pi_low_ready = 0u;
  g_pi_hi_done = 0u;
  g_pi_mode = mode;
  /* Wait until low-prio store task acquires lock */
  while (!g_pi_low_ready)
    vTaskDelay(pdMS_TO_TICKS(1));
  /* Medium-priority (prio 3 = cmd) burns CPU for 45 ms while sensor (prio 4) waits */
  uint32_t s0 = perf_us();
  while (perf_us() - s0 < 45000u) {
  }
  while (!g_pi_hi_done)
    vTaskDelay(pdMS_TO_TICKS(2));
  g_pi_mode = 0u;
  xSemaphoreTake(uartMutex, portMAX_DELAY);
  printf("PI_RESULT kind=%s wait_us=%lu\r\n", mode == 1u ? "mutex" : "binsem",
         (unsigned long)g_pi_wait_us);
  xSemaphoreGive(uartMutex);
}

static void vCmdTask(void *arg) {
  (void)arg;
  char line[48];
  unsigned len = 0u;
  for (;;) {
    uint8_t ch = 0u;
    if (xStreamBufferReceive(sbUartRx, &ch, 1u, portMAX_DELAY) != 1u)
      continue;
    if (ch == '\r' || ch == '\n') {
      if (len == 0u)
        continue;
      uint32_t t0 = perf_us();
      uint32_t clat = t0 - uart_last_eol_us();
      perf_stat_add(&st_cmd_lat, clat);
      line[len] = '\0';
      len = 0u;

      if (strcmp(line, "TASKS") == 0 || strcmp(line, "STACK") == 0) {
        xSemaphoreTake(uartMutex, portMAX_DELAY);
        print_tasks_and_stack();
        xSemaphoreGive(uartMutex);
      } else if (strcmp(line, "TRACE") == 0) {
        xSemaphoreTake(uartMutex, portMAX_DELAY);
        printf("TRACE total=%lu", (unsigned long)g_sw_total);
        for (unsigned i = 0; i < 16u; i++) {
          uint8_t idx = (uint8_t)((g_sw_idx - 16u + i) & 31u);
          printf(" %lu:p%u", (unsigned long)g_sw_ring[idx].t_us,
                 (unsigned)g_sw_ring[idx].prio);
        }
        printf("\r\n");
        xSemaphoreGive(uartMutex);
      } else if (strcmp(line, "TRACEPINS") == 0) {
        g_trace_pins = !g_trace_pins;
        xSemaphoreTake(uartMutex, portMAX_DELAY);
        printf("OK TRACEPINS=%u\r\n", (unsigned)g_trace_pins);
        xSemaphoreGive(uartMutex);
      } else if (strcmp(line, "OSCOST") == 0) {
        perf_stat_reset(&st_ctx);
        for (unsigned i = 0; i < 32u; i++) {
          g_ctx_t0 = perf_us();
          xTaskNotifyGive(hEvent);
          vTaskDelay(pdMS_TO_TICKS(1));
        }
        xSemaphoreTake(uartMutex, portMAX_DELAY);
        print_stat(&st_ctx);
        print_stat(&st_isr_task);
        print_stat(&st_tick);
        print_stat(&st_bus_wait);
        xSemaphoreGive(uartMutex);
      } else if (strcmp(line, "PI_MUTEX") == 0) {
        run_pi_experiment(1u);
      } else if (strcmp(line, "PI_BINSEM") == 0) {
        run_pi_experiment(2u);
      } else if (strcmp(line, "STARVE") == 0) {
        g_starve_req = 1u;
        xTaskNotifyGive(hEvent);
        vTaskDelay(pdMS_TO_TICKS(20));
        xSemaphoreTake(uartMutex, portMAX_DELAY);
        printf("OK STARVE_DONE\r\n");
        print_tasks_and_stack();
        xSemaphoreGive(uartMutex);
      } else if (strcmp(line, "QFLOOD") == 0) {
        uint32_t sent = 0u, lost = 0u;
        ExposureRecord dummy = {.specimen_id = 99u, .dose_permille_ms = 12345u};
        for (unsigned i = 0; i < 16u; i++) {
          if (xQueueSend(qStore, &dummy, 0) == pdTRUE)
            sent++;
          else {
            lost++;
            g_q_lost++;
          }
        }
        xSemaphoreTake(uartMutex, portMAX_DELAY);
        printf("QFLOOD sent=%lu lost=%lu total_lost=%lu\r\n",
               (unsigned long)sent, (unsigned long)lost,
               (unsigned long)g_q_lost);
        xSemaphoreGive(uartMutex);
      } else {
        LuxCmd cmd = lux_parse_cmd(line);
        switch (cmd) {
        case CMD_PING:
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          printf("PONG t_us=%lu lat_us=%lu\r\n", (unsigned long)perf_us(),
                 (unsigned long)clat);
          xSemaphoreGive(uartMutex);
          break;
        case CMD_STATUS: {
          xSemaphoreTake(appMutex, portMAX_DELAY);
          LuxApp s = g_app;
          xSemaphoreGive(appMutex);
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          printf("STATUS mode=%s id=%lu dose=%lu rem=%lu valid=%lu skip=%lu "
                 "rel=%u temp=%d tmin=%d tmax=%d tok=%u berr=%d led=%u seq=%lu "
                 "t_us=%lu\r\n",
                 lux_mode_str(s.mode), (unsigned long)s.specimen_id,
                 (unsigned long)s.dose_pms, (unsigned long)lux_remaining_pms(&s),
                 (unsigned long)s.valid_ms, (unsigned long)s.skip_ms,
                 (unsigned)s.last_rel, (int)s.temp_dc, (int)s.temp_min_dc,
                 (int)s.temp_max_dc, s.temp_ok ? 1u : 0u, g_bmp_err,
                 s.budget_reached ? 1u : 0u, (unsigned long)g_store.last.seq,
                 (unsigned long)perf_us());
          xSemaphoreGive(uartMutex);
          break;
        }
        case CMD_OPEN: {
          xSemaphoreTake(appMutex, portMAX_DELAY);
          bool ok = lux_open(&g_app, HAL_GetTick());
          uint32_t id = g_app.specimen_id;
          xSemaphoreGive(appMutex);
          if (ok)
            led_set(false);
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          if (ok)
            printf("OK OPEN id=%lu\r\n", (unsigned long)id);
          else
            printf("ERR busy\r\n");
          xSemaphoreGive(uartMutex);
          break;
        }
        case CMD_CLOSE: {
          ExposureRecord rec = {0};
          xSemaphoreTake(appMutex, portMAX_DELAY);
          bool ok = lux_close(&g_app, &rec);
          xSemaphoreGive(appMutex);
          if (ok) {
            if (xQueueSend(qStore, &rec, pdMS_TO_TICKS(50)) != pdTRUE)
              g_q_lost++;
            /* Brief wait so LAST right after CLOSE sees committed seq */
            vTaskDelay(pdMS_TO_TICKS(60));
          }
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          if (ok)
            printf("OK CLOSE id=%lu dose=%lu commit=0 seq=%lu\r\n",
                   (unsigned long)rec.specimen_id,
                   (unsigned long)rec.dose_permille_ms,
                   (unsigned long)g_store.last.seq);
          else
            printf("ERR idle\r\n");
          xSemaphoreGive(uartMutex);
          break;
        }
        case CMD_PAUSE: {
          xSemaphoreTake(appMutex, portMAX_DELAY);
          bool ok = lux_pause(&g_app);
          xSemaphoreGive(appMutex);
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          printf(ok ? "OK PAUSE\r\n" : "ERR state\r\n");
          xSemaphoreGive(uartMutex);
          break;
        }
        case CMD_RESUME: {
          xSemaphoreTake(appMutex, portMAX_DELAY);
          bool ok = lux_resume(&g_app, HAL_GetTick());
          xSemaphoreGive(appMutex);
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          printf(ok ? "OK RESUME\r\n" : "ERR state\r\n");
          xSemaphoreGive(uartMutex);
          break;
        }
        case CMD_LAST:
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          printf("LAST ok=%u slot=%u dmg=%u seq=%lu id=%lu dose=%lu valid=%lu "
                 "skip=%lu tmin=%d tmax=%d flags=%u\r\n",
                 g_store.has_valid ? 1u : 0u, (unsigned)g_store.active_slot,
                 (unsigned)g_store.damaged_slots,
                 (unsigned long)g_store.last.seq,
                 (unsigned long)g_store.last.specimen_id,
                 (unsigned long)g_store.last.dose_permille_ms,
                 (unsigned long)g_store.last.valid_ms,
                 (unsigned long)g_store.last.skip_ms,
                 (int)g_store.last.temp_min_dc, (int)g_store.last.temp_max_dc,
                 (unsigned)g_store.last.flags);
          xSemaphoreGive(uartMutex);
          break;
        case CMD_EXPORT:
          xTaskNotifyGive(hExport);
          break;
        case CMD_STATS:
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          print_stat(&st_ldr);
          print_stat(&st_bmp);
          print_stat(&st_key);
          print_stat(&st_cmd);
          print_stat(&st_store);
          print_stat(&st_export);
          print_stat(&st_btn_lat);
          print_stat(&st_cmd_lat);
          print_stat(&st_isr_task);
          print_stat(&st_bus_wait);
          printf("JITTER task=ldr n=%lu min_us=%ld max_us=%ld missed=%lu "
                 "hist=%lu,%lu,%lu,%lu,%lu\r\n",
                 (unsigned long)jt_ldr.samples, (long)jt_ldr.min_jitter_us,
                 (long)jt_ldr.max_jitter_us, (unsigned long)jt_ldr.missed,
                 (unsigned long)jt_ldr.hist[0], (unsigned long)jt_ldr.hist[1],
                 (unsigned long)jt_ldr.hist[2], (unsigned long)jt_ldr.hist[3],
                 (unsigned long)jt_ldr.hist[4]);
          printf("LOAD tick_hz=%u UART ore=%lu drop=%lu bad=%lu bmp_err=%lu "
                 "store_err=%lu q_lost=%lu\r\n",
                 (unsigned)TICK_HZ, (unsigned long)uart_rx_ore_count(),
                 (unsigned long)(uart_rx_drop_count() + g_sb_drop),
                 (unsigned long)g_bad_cmd, (unsigned long)g_bmp_err_cnt,
                 (unsigned long)g_store_err_cnt, (unsigned long)g_q_lost);
          xSemaphoreGive(uartMutex);
          break;
        case CMD_MEM:
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          print_tasks_and_stack();
          xSemaphoreGive(uartMutex);
          break;
        case CMD_RSTSTAT:
          reset_all_stats();
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          printf("OK RSTSTAT\r\n");
          xSemaphoreGive(uartMutex);
          break;
        default:
          g_bad_cmd++;
          xSemaphoreTake(uartMutex, portMAX_DELAY);
          printf("ERR unknown\r\n");
          xSemaphoreGive(uartMutex);
          break;
        }
      }
      perf_stat_add(&st_cmd, perf_us() - t0);
    } else if (len < sizeof(line) - 1u) {
      line[len++] = (char)ch;
    }
  }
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
  lux_init(&g_app, &g_store);
  led_set(false);
  reset_all_stats();

  /* Initial sensor sample before scheduler start for identical startup metric */
  uint16_t raw = 0u;
  int adc_err = g_init_rc ? g_init_rc : adc_read(&raw);
  uint32_t first_adc_us = perf_us() - boot_t0;
  int16_t temp_dc = 0;
  if (g_bmp_err == 0) {
    g_bmp_err = request_temp(bmp_bus);
    if (g_bmp_err == 0) {
      uint32_t wt = perf_us();
      while (perf_us() - wt < 6000u) {
      }
      g_bmp_err = read_temp(&g_thermo, bmp_bus, &temp_dc);
    }
  }
  uint32_t now_ms = HAL_GetTick();
  lux_on_temp(&g_app, temp_dc, g_bmp_err, now_ms);
  (void)lux_on_light(&g_app, raw, adc_err, now_ms);
  uint32_t first_bmp_us = perf_us() - boot_t0;

  /* Create FreeRTOS primitives */
  qStore = xQueueCreate(4u, sizeof(ExposureRecord));
  sbUartRx = xStreamBufferCreate(256u, 1u);
  uartMutex = xSemaphoreCreateMutex();
  busMutex = xSemaphoreCreateMutex();
  appMutex = xSemaphoreCreateMutex();
  busBinSem = xSemaphoreCreateBinary();
  if (busBinSem)
    xSemaphoreGive(busBinSem);

  BaseType_t ok = (qStore && sbUartRx && uartMutex && busMutex && appMutex &&
                   busBinSem)
                      ? pdPASS
                      : pdFAIL;
#ifdef TEST_STACK_OVERFLOW
  const uint16_t export_stk = 64u;
#else
  const uint16_t export_stk = 144u;
#endif
  if (ok == pdPASS)
    ok = xTaskCreate(vEventTask, "event", 144u, NULL, 5u, &hEvent);
  if (ok == pdPASS)
    ok = xTaskCreate(vSensorTask, "sensor", 152u, NULL, 4u, &hSensor);
  if (ok == pdPASS)
    ok = xTaskCreate(vCmdTask, "cmd", 200u, NULL, 3u, &hCmd);
  if (ok == pdPASS)
    ok = xTaskCreate(vStoreTask, "store", 152u, NULL, 2u, &hStore);
  if (ok == pdPASS)
    ok = xTaskCreate(vExportTask, "export", export_stk, NULL, 1u, &hExport);

  if (ok != pdPASS) {
    printf("FATAL task_create_failed\r\n");
    for (;;) {
    }
  }

  printf("BOOT arch=freertos lab=4 tick_hz=%u hclk=%lu adc_us=%lu bmp_us=%lu "
         "id=%02x berr=%d sd=%d load=%d seq=%lu dmg=%u heap_free=%u\r\n",
         (unsigned)TICK_HZ, (unsigned long)HAL_RCC_GetHCLKFreq(),
         (unsigned long)first_adc_us, (unsigned long)first_bmp_us,
         (unsigned)g_thermo.id, g_bmp_err, g_sd_rc, load_rc,
         (unsigned long)g_store.last.seq, (unsigned)g_store.damaged_slots,
         (unsigned)xPortGetFreeHeapSize());

  stand_set_isr_hooks(on_btn_isr, on_rx_isr);
  stand_irq_init();
  vTaskStartScheduler();
  for (;;) {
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
