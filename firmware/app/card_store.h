#pragma once
#include <stdbool.h>
#include <stdint.h>

enum {
  STORE_SLOT_A_LBA = 2048u,
  STORE_SLOT_B_LBA = 2049u,
  STORE_MAGIC_HEAD = 0x4C584432u,
  STORE_MAGIC_TAIL = 0x434D4954u
};

typedef struct {
  uint32_t seq;
  uint32_t specimen_id;
  uint32_t dose_permille_ms;
  uint32_t valid_ms;
  uint32_t skip_ms;
  int16_t temp_min_dc;
  int16_t temp_max_dc;
  uint16_t flags;
  uint16_t reserved;
} ExposureRecord;

typedef struct {
  int (*read_sector)(void *ctx, uint32_t lba, uint8_t out[512]);
  int (*write_sector)(void *ctx, uint32_t lba, const uint8_t in[512]);
  void *ctx;
} BlockDev;

typedef struct {
  bool has_valid;
  uint8_t active_slot;
  uint8_t damaged_slots;
  ExposureRecord last;
  uint8_t io_buf[512]; /* Single reusable sector buffer: avoids 1 KB stack frames */
} StoreState;

uint32_t lux_crc32(const uint8_t *data, unsigned len);
void store_encode_sector(const ExposureRecord *rec, uint8_t sector[512]);
bool store_decode_sector(const uint8_t sector[512], ExposureRecord *out);
int store_load(const BlockDev *dev, StoreState *state);
int store_commit(const BlockDev *dev, StoreState *state,
                 const ExposureRecord *rec);
