#pragma once
#include "optics.h"
int stand_init(void);
int adc_read(uint16_t *out);
int bmp_bus(bool write, uint8_t reg, uint8_t *data, unsigned size);
bool key_down(void);
