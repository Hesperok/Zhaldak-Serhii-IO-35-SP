#pragma once
#include "card_store.h"
#include <stdbool.h>
#include <stdint.h>

/* Hardware & measurement bridge for QP/C Active Objects (zero FreeRTOS/HAL includes) */
uint32_t bsp_now_ms(void);
uint32_t bsp_now_us(void);
int bsp_adc_sample(uint16_t *out);
bool bsp_key_is_down(void);
void bsp_set_led(bool on);
void bsp_set_event_pin(bool high);

int bsp_bmp_start(void);
int bsp_bmp_read(int16_t *out_deci_c);
int bsp_sd_commit(const ExposureRecord *rec, StoreState *state);
const StoreState *bsp_store_state(void);

void bsp_uart_print(const char *fmt, ...);
void bsp_stat_add(uint8_t id, uint32_t dt_us);
void bsp_jitter_add(uint32_t now_us);
void bsp_stats_reset(void);
void bsp_print_stats(void);
void bsp_print_tasks_mem(void);
void bsp_print_qstat(uint8_t defer_min_free, uint32_t lost_lines, uint32_t lost_logs);
void bsp_toggle_trace_pins(void);
void bsp_inc_bad_cmd(void);
void bsp_inc_bmp_err(void);
void bsp_inc_store_err(void);
uint32_t bsp_last_btn_edge_us(void);
uint32_t bsp_last_eol_us(void);
uint32_t bsp_uart_ore(void);
void bsp_busy_us(uint32_t us);
void bsp_diag_bus_fault_inject(bool hold);
bool bsp_diag_bus_faulted(void);
void bsp_diag_block_ms(uint32_t ms);
void bsp_diag_mutex_take(void);
void bsp_diag_mutex_give(void);
void bsp_diag_qflood_isr_test(bool strict);

enum {
  STAT_LDR = 0,
  STAT_BMP,
  STAT_KEY,
  STAT_CMD,
  STAT_STORE,
  STAT_EXPORT,
  STAT_BTN_LAT,
  STAT_CMD_LAT,
  STAT_ISR_TASK,
  STAT_BUS_WAIT,
  STAT_RTC_MAX,
  STAT_COUNT
};
