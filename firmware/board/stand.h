#pragma once
#include "optics.h"
#include "sd_spi.h"

int stand_init(void);
int adc_read(uint16_t *out);
int bmp_bus(bool write, uint8_t reg, uint8_t *data, unsigned size);
bool key_down(void);
SpiLink stand_spi_link(void);
void probe_event(bool high);
void probe_store(bool high);
void led_set(bool on);
