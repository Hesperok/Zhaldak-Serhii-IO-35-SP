#pragma once
#include <stdint.h>

typedef struct {
  const char *name;
  uint32_t count;
  uint32_t min_us;
  uint32_t max_us;
  uint64_t sum_us;
} PerfStat;

typedef struct {
  uint32_t period_us;
  uint32_t prev_us;
  int32_t min_jitter_us;
  int32_t max_jitter_us;
  uint32_t samples;
  uint32_t missed;
  uint32_t hist[5]; /* <100, 100-500, 500-2000, 2000-10000, >=10000 us */
} JitterStat;

static inline void perf_stat_reset(PerfStat *s) {
  s->count = 0u;
  s->min_us = 0u;
  s->max_us = 0u;
  s->sum_us = 0u;
}

static inline void perf_stat_add(PerfStat *s, uint32_t dt_us) {
  if (s->count == 0u || dt_us < s->min_us)
    s->min_us = dt_us;
  if (dt_us > s->max_us)
    s->max_us = dt_us;
  s->sum_us += dt_us;
  s->count++;
}

static inline uint32_t perf_stat_avg(const PerfStat *s) {
  return s->count ? (uint32_t)(s->sum_us / s->count) : 0u;
}

static inline void jitter_reset(JitterStat *j, uint32_t period_us) {
  j->period_us = period_us;
  j->prev_us = 0u;
  j->min_jitter_us = 2147483647;
  j->max_jitter_us = -2147483647;
  j->samples = 0u;
  j->missed = 0u;
  for (unsigned i = 0; i < 5u; i++)
    j->hist[i] = 0u;
}

static inline void jitter_add(JitterStat *j, uint32_t now_us) {
  if (j->prev_us != 0u) {
    uint32_t dt = now_us - j->prev_us;
    int32_t jit = (int32_t)dt - (int32_t)j->period_us;
    if (jit < j->min_jitter_us)
      j->min_jitter_us = jit;
    if (jit > j->max_jitter_us)
      j->max_jitter_us = jit;
    uint32_t abs_j = (uint32_t)(jit < 0 ? -jit : jit);
    if (abs_j < 100u)
      j->hist[0]++;
    else if (abs_j < 500u)
      j->hist[1]++;
    else if (abs_j < 2000u)
      j->hist[2]++;
    else if (abs_j < 10000u)
      j->hist[3]++;
    else
      j->hist[4]++;
    /* Missed deadline: FR-01 requires 15..25 ms (i.e. > 25 ms or > 2 periods) */
    if (dt > j->period_us + 5000u)
      j->missed++;
    j->samples++;
  }
  j->prev_us = now_us;
}
