#pragma once
#include "card_store.h"
#include "optics.h"
#include <stdbool.h>
#include <stdint.h>

enum {
  LUX_BUDGET_PMS = 30000000u, /* 30 relative seconds = 30,000,000 permille*ms */
  LUX_MAX_DT_MS = 40u,        /* FR-05: reject sampling gaps > 40 ms */
  LUX_TEMP_STALE_MS = 1500u   /* FR-05: reject temperature older than 1500 ms */
};

typedef enum {
  LUX_IDLE = 0,
  LUX_ACTIVE = 1,
  LUX_PAUSED = 2
} LuxMode;

typedef enum {
  CMD_NONE = 0,
  CMD_STATUS,
  CMD_OPEN,
  CMD_CLOSE,
  CMD_PAUSE,
  CMD_RESUME,
  CMD_LAST,
  CMD_EXPORT,
  CMD_STATS,
  CMD_MEM,
  CMD_PING,
  CMD_RSTSTAT,
  CMD_BAD
} LuxCmd;

typedef struct {
  LuxMode mode;
  uint32_t specimen_id;
  uint32_t dose_pms;
  uint32_t valid_ms;
  uint32_t skip_ms;
  int16_t temp_dc;
  int16_t temp_min_dc;
  int16_t temp_max_dc;
  bool temp_ok;
  bool has_temp_bounds;
  uint32_t temp_ts_ms;
  Window ldr_win;
  uint16_t last_raw;
  uint16_t last_rel;
  uint16_t prev_valid_rel;
  bool has_prev_sample;
  bool has_prev_valid;
  uint32_t prev_sample_ms;
  bool budget_reached;
} LuxApp;

void lux_init(LuxApp *app, const StoreState *loaded);
void lux_on_temp(LuxApp *app, int16_t deci_c, int err, uint32_t now_ms);
bool lux_on_light(LuxApp *app, uint16_t raw, int adc_err, uint32_t now_ms);
bool lux_open(LuxApp *app, uint32_t now_ms);
bool lux_close(LuxApp *app, ExposureRecord *out_rec);
bool lux_pause(LuxApp *app);
bool lux_resume(LuxApp *app, uint32_t now_ms);
bool lux_toggle_button(LuxApp *app, uint32_t now_ms, bool *closed,
                       ExposureRecord *out_rec);
uint32_t lux_remaining_pms(const LuxApp *app);
const char *lux_mode_str(LuxMode mode);
LuxCmd lux_parse_cmd(const char *line);
