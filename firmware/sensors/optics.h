#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef int (*Bus)(bool write, uint8_t reg, uint8_t *data, unsigned n);
typedef struct {
  uint16_t ac5, ac6;
  int16_t mc, md;
  uint16_t ut;
  uint8_t id;
} Thermometer;
typedef struct {
  uint16_t previous, older;
  bool initialized;
} Window;
typedef struct {
  uint32_t since;
  bool edge, stable;
} Key;
int identify(Thermometer *, Bus);
int request_temp(Bus);
int read_temp(Thermometer *, Bus, int16_t *);
uint16_t light(Window *, uint16_t);
bool pressed(Key *, bool, uint32_t);
