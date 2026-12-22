#pragma once
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef unsigned int uint32_t;
typedef int int32_t;
typedef unsigned long long uint64_t;
typedef _Bool bool;
#define true 1
#define false 0

typedef int32_t pin_t;
typedef uint32_t timer_t;

enum { LOW = 0, HIGH = 1 };

enum {
  INPUT = 0,
  OUTPUT = 1,
  INPUT_PULLUP = 2,
  INPUT_PULLDOWN = 3,
  ANALOG = 4,
  OUTPUT_LOW = 16,
  OUTPUT_HIGH = 17
};

typedef struct {
  void *user_data;
  void (*callback)(void *user_data);
} timer_config_t;

int __attribute__((export_name("__wokwi_api_version_1"))) __attribute__((weak))
__wokwi_api_version_1(void) {
  return 1;
}

extern __attribute__((export_name("chipInit"))) void chip_init(void);

extern __attribute__((import_name("pinInit"))) pin_t
pin_init(const char *name, uint32_t mode);
extern __attribute__((import_name("pinMode"))) void
pin_mode(pin_t pin, uint32_t mode);
extern __attribute__((import_name("pinWrite"))) void
pin_write(pin_t pin, uint32_t value);
extern __attribute__((import_name("pinRead"))) uint32_t pin_read(pin_t pin);
extern __attribute__((import_name("attrInit"))) uint32_t
attr_init(const char *name, uint32_t default_value);
extern __attribute__((import_name("attrRead"))) uint32_t
attr_read(uint32_t attr);
extern __attribute__((import_name("timerInit"))) timer_t
timer_init(const timer_config_t *config);
extern __attribute__((import_name("timerStart"))) void
timer_start(timer_t timer, uint32_t micros, bool repeat);
extern __attribute__((import_name("timerStop"))) void timer_stop(timer_t timer);
extern __attribute__((import_name("getSimNanos"))) double
get_sim_nanos_d(void);

static inline uint64_t get_sim_nanos(void) {
  return (uint64_t)get_sim_nanos_d();
}
