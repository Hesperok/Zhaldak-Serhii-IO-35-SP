#include "wokwi-api.h"

static struct StimState {
  pin_t key_out;
  pin_t sda_clamp;
  uint32_t mode;
  uint32_t step;
} g_st;

typedef struct StimState StimState;

static void set_key(StimState *st, bool press) {
  if (press) {
    pin_mode(st->key_out, OUTPUT_LOW);
  } else {
    pin_mode(st->key_out, INPUT);
  }
}

static void on_timer(void *user_data) {
  StimState *st = (StimState *)user_data;
  uint32_t t_ms = (uint32_t)(get_sim_nanos() / 1000000ULL);

  if (st->mode == 1u) {
    /* Start presses at 1500 ms, every 1100 ms, total 34 presses */
    if (t_ms < 1500u || st->step >= 34u) {
      set_key(st, false);
      return;
    }
    uint32_t rel = (t_ms - 1500u) % 1100u;
    uint32_t idx = (t_ms - 1500u) / 1100u;
    st->step = idx;
    if (idx < 4u) {
      /* Bounce burst (3 ms low, 3 ms high, then steady 60 ms low) */
      bool down = (rel < 3u) || (rel >= 6u && rel < 66u);
      set_key(st, down);
    } else {
      /* Clean 55 ms press */
      set_key(st, rel < 55u);
    }
  } else if (st->mode == 2u) {
    /* SDA clamp fault window: 4000 ms .. 9000 ms */
    if (t_ms >= 4000u && t_ms < 9000u) {
      pin_mode(st->sda_clamp, OUTPUT_LOW);
    } else {
      pin_mode(st->sda_clamp, INPUT);
    }
  } else if (st->mode == 3u) {
    /* Bounce rejection (1.0..1.5s: 5ms glitches) + 600ms hold (2.0..2.6s) + 30 clean */
    if (t_ms >= 1000u && t_ms < 1500u) {
      uint32_t r = (t_ms - 1000u) % 50u;
      set_key(st, r < 6u);
    } else if (t_ms >= 2000u && t_ms < 2600u) {
      set_key(st, true);
    } else if (t_ms >= 3200u) {
      uint32_t idx = (t_ms - 3200u) / 300u;
      uint32_t r = (t_ms - 3200u) % 300u;
      set_key(st, idx < 30u && r < 50u);
    } else {
      set_key(st, false);
    }
  } else if (st->mode == 4u) {
    /* S2 nominal: press every 120,000 ms (2 min) for 55 ms */
    if (t_ms >= 5000u) {
      uint32_t r = (t_ms - 5000u) % 120000u;
      set_key(st, r < 55u);
    } else {
      set_key(st, false);
    }
  }
}

void chip_init(void) {
  StimState *st = &g_st;
  st->step = 0u;
  st->key_out = pin_init("KEY_OUT", INPUT);
  st->sda_clamp = pin_init("SDA_CLAMP", INPUT);
  uint32_t attr = attr_init("mode", 0);
  st->mode = attr_read(attr);

  const timer_config_t cfg = {
      .callback = on_timer,
      .user_data = st,
  };
  timer_t tid = timer_init(&cfg);
  timer_start(tid, 1000u, true); /* 1 ms resolution */
}
