#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  void (*select)(bool low);
  uint8_t (*transfer)(uint8_t tx);
  void (*fast_clock)(bool enable);
} SpiLink;

typedef struct {
  SpiLink link;
  bool ready;
  bool high_cap;
  uint32_t ocr;
  uint8_t last_r1;
} SdCard;

int sd_init(SdCard *card, SpiLink link);
int sd_read_sector(SdCard *card, uint32_t lba, uint8_t out[512]);
int sd_write_sector(SdCard *card, uint32_t lba, const uint8_t in[512]);
