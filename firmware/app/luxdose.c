#include "luxdose.h"
#include <string.h>

void lux_init(LuxApp *app, const StoreState *loaded) {
  memset(app, 0, sizeof *app);
  app->mode = LUX_IDLE;
  if (loaded && loaded->has_valid)
    app->specimen_id = loaded->last.specimen_id;
}

void lux_on_temp(LuxApp *app, int16_t deci_c, int err, uint32_t now_ms) {
  if (err != 0) {
    app->temp_ok = false;
    return;
  }
  app->temp_dc = deci_c;
  app->temp_ok = true;
  app->temp_ts_ms = now_ms;
  if (app->mode == LUX_ACTIVE) {
    if (!app->has_temp_bounds) {
      app->temp_min_dc = deci_c;
      app->temp_max_dc = deci_c;
      app->has_temp_bounds = true;
    } else {
      if (deci_c < app->temp_min_dc)
        app->temp_min_dc = deci_c;
      if (deci_c > app->temp_max_dc)
        app->temp_max_dc = deci_c;
    }
  }
}

bool lux_open(LuxApp *app, uint32_t now_ms) {
  if (app->mode != LUX_IDLE)
    return false;
  app->specimen_id++;
  app->mode = LUX_ACTIVE;
  app->dose_pms = 0u;
  app->valid_ms = 0u;
  app->skip_ms = 0u;
  app->has_temp_bounds = false;
  app->temp_min_dc = app->temp_ok ? app->temp_dc : 0;
  app->temp_max_dc = app->temp_ok ? app->temp_dc : 0;
  if (app->temp_ok)
    app->has_temp_bounds = true;
  app->has_prev_sample = true;
  app->prev_sample_ms = now_ms;
  app->has_prev_valid = false;
  app->ldr_win.initialized = false;
  app->budget_reached = false;
  return true;
}

bool lux_close(LuxApp *app, ExposureRecord *out_rec) {
  if (app->mode == LUX_IDLE)
    return false;
  if (out_rec) {
    memset(out_rec, 0, sizeof *out_rec);
    out_rec->specimen_id = app->specimen_id;
    out_rec->dose_permille_ms = app->dose_pms;
    out_rec->valid_ms = app->valid_ms;
    out_rec->skip_ms = app->skip_ms;
    out_rec->temp_min_dc = app->has_temp_bounds ? app->temp_min_dc : 0;
    out_rec->temp_max_dc = app->has_temp_bounds ? app->temp_max_dc : 0;
    out_rec->flags =
        (uint16_t)((app->budget_reached ? 1u : 0u) | (app->skip_ms > 0u ? 2u : 0u));
  }
  app->mode = LUX_IDLE;
  app->has_prev_sample = false;
  app->has_prev_valid = false;
  return true;
}

bool lux_pause(LuxApp *app) {
  if (app->mode != LUX_ACTIVE)
    return false;
  app->mode = LUX_PAUSED;
  app->has_prev_sample = false;
  app->has_prev_valid = false;
  return true;
}

bool lux_resume(LuxApp *app, uint32_t now_ms) {
  if (app->mode != LUX_PAUSED)
    return false;
  app->mode = LUX_ACTIVE;
  app->has_prev_sample = true;
  app->prev_sample_ms = now_ms;
  app->has_prev_valid = false;
  return true;
}

bool lux_toggle_button(LuxApp *app, uint32_t now_ms, bool *closed,
                       ExposureRecord *out_rec) {
  if (closed)
    *closed = false;
  if (app->mode == LUX_IDLE)
    return lux_open(app, now_ms);
  bool ok = lux_close(app, out_rec);
  if (closed)
    *closed = ok;
  return ok;
}

bool lux_on_light(LuxApp *app, uint16_t raw, int adc_err, uint32_t now_ms) {
  app->last_raw = raw;
  uint16_t rel = 0u;
  if (adc_err == 0) {
    rel = light(&app->ldr_win, raw);
    app->last_rel = rel;
  }

  if (app->mode != LUX_ACTIVE)
    return false;

  if (!app->has_prev_sample) {
    app->has_prev_sample = true;
    app->prev_sample_ms = now_ms;
    if (adc_err == 0) {
      app->prev_valid_rel = rel;
      app->has_prev_valid = true;
    }
    return false;
  }

  uint32_t dt = now_ms - app->prev_sample_ms;
  app->prev_sample_ms = now_ms;

  bool temp_fresh =
      app->temp_ok && ((now_ms - app->temp_ts_ms) <= LUX_TEMP_STALE_MS);
  bool interval_ok = (dt <= LUX_MAX_DT_MS);

  if (adc_err != 0 || !temp_fresh || !interval_ok) {
    app->skip_ms += dt;
    app->has_prev_valid = false;
    return false;
  }

  if (!app->has_prev_valid) {
    /* First valid sample after open/resume/recovery uses current signal */
    app->prev_valid_rel = rel;
    app->has_prev_valid = true;
  }

  uint64_t add = (uint64_t)app->prev_valid_rel * (uint64_t)dt;
  uint64_t total = (uint64_t)app->dose_pms + add;
  app->dose_pms = total > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)total;
  app->valid_ms += dt;
  app->prev_valid_rel = rel;

  bool newly_reached = false;
  if (!app->budget_reached && app->dose_pms >= LUX_BUDGET_PMS) {
    app->budget_reached = true;
    newly_reached = true;
  }
  return newly_reached;
}

uint32_t lux_remaining_pms(const LuxApp *app) {
  if (app->dose_pms >= LUX_BUDGET_PMS)
    return 0u;
  return LUX_BUDGET_PMS - app->dose_pms;
}

const char *lux_mode_str(LuxMode mode) {
  switch (mode) {
  case LUX_ACTIVE:
    return "ACTIVE";
  case LUX_PAUSED:
    return "PAUSED";
  default:
    return "IDLE";
  }
}

LuxCmd lux_parse_cmd(const char *line) {
  if (!line || !line[0])
    return CMD_NONE;
  if (strcmp(line, "STATUS") == 0)
    return CMD_STATUS;
  if (strcmp(line, "OPEN") == 0)
    return CMD_OPEN;
  if (strcmp(line, "CLOSE") == 0)
    return CMD_CLOSE;
  if (strcmp(line, "PAUSE") == 0)
    return CMD_PAUSE;
  if (strcmp(line, "RESUME") == 0)
    return CMD_RESUME;
  if (strcmp(line, "LAST") == 0)
    return CMD_LAST;
  if (strcmp(line, "EXPORT") == 0)
    return CMD_EXPORT;
  if (strcmp(line, "STATS") == 0)
    return CMD_STATS;
  if (strcmp(line, "MEM") == 0)
    return CMD_MEM;
  if (strcmp(line, "PING") == 0)
    return CMD_PING;
  if (strcmp(line, "RSTSTAT") == 0)
    return CMD_RSTSTAT;
  return CMD_BAD;
}
