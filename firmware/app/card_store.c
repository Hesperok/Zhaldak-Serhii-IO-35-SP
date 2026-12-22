#include "card_store.h"
#include <string.h>

static void put_u32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t get_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

static void put_u16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t get_u16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t lux_crc32(const uint8_t *data, unsigned len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (unsigned i = 0; i < len; i++) {
    crc ^= data[i];
    for (unsigned b = 0; b < 8u; b++) {
      uint32_t mask = -(crc & 1u);
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return ~crc;
}

void store_encode_sector(const ExposureRecord *rec, uint8_t sector[512]) {
  memset(sector, 0, 512u);
  put_u32(sector + 0, STORE_MAGIC_HEAD);
  put_u32(sector + 4, rec->seq);
  put_u32(sector + 8, rec->specimen_id);
  put_u32(sector + 12, rec->dose_permille_ms);
  put_u32(sector + 16, rec->valid_ms);
  put_u32(sector + 20, rec->skip_ms);
  put_u16(sector + 24, (uint16_t)rec->temp_min_dc);
  put_u16(sector + 26, (uint16_t)rec->temp_max_dc);
  put_u16(sector + 28, rec->flags);
  put_u16(sector + 30, rec->reserved);
  put_u32(sector + 32, lux_crc32(sector, 32u));
  put_u32(sector + 504, STORE_MAGIC_TAIL);
  put_u32(sector + 508, lux_crc32(sector, 508u));
}

bool store_decode_sector(const uint8_t sector[512], ExposureRecord *out) {
  if (get_u32(sector + 0) != STORE_MAGIC_HEAD)
    return false;
  if (get_u32(sector + 504) != STORE_MAGIC_TAIL)
    return false;
  if (get_u32(sector + 32) != lux_crc32(sector, 32u))
    return false;
  if (get_u32(sector + 508) != lux_crc32(sector, 508u))
    return false;
  out->seq = get_u32(sector + 4);
  out->specimen_id = get_u32(sector + 8);
  out->dose_permille_ms = get_u32(sector + 12);
  out->valid_ms = get_u32(sector + 16);
  out->skip_ms = get_u32(sector + 20);
  out->temp_min_dc = (int16_t)get_u16(sector + 24);
  out->temp_max_dc = (int16_t)get_u16(sector + 26);
  out->flags = get_u16(sector + 28);
  out->reserved = get_u16(sector + 30);
  return out->seq > 0u;
}

static bool sector_is_blank(const uint8_t sector[512]) {
  uint8_t first = sector[0];
  if (first != 0x00u && first != 0xFFu)
    return false;
  for (unsigned i = 1u; i < 512u; i++) {
    if (sector[i] != first)
      return false;
  }
  return true;
}

int store_load(const BlockDev *dev, StoreState *state) {
  ExposureRecord a = {0}, b = {0};
  bool ok_a = false, ok_b = false;
  state->has_valid = false;
  state->active_slot = 0u;
  state->damaged_slots = 0u;
  memset(&state->last, 0, sizeof state->last);

  int rc_a = dev->read_sector(dev->ctx, STORE_SLOT_A_LBA, state->io_buf);
  if (rc_a == 0) {
    ok_a = store_decode_sector(state->io_buf, &a);
    if (!ok_a && !sector_is_blank(state->io_buf))
      state->damaged_slots++;
  }
  int rc_b = dev->read_sector(dev->ctx, STORE_SLOT_B_LBA, state->io_buf);
  if (rc_b == 0) {
    ok_b = store_decode_sector(state->io_buf, &b);
    if (!ok_b && !sector_is_blank(state->io_buf))
      state->damaged_slots++;
  }
  if (rc_a != 0 && rc_b != 0)
    return rc_a;

  if (ok_a && (!ok_b || a.seq >= b.seq)) {
    state->has_valid = true;
    state->active_slot = 0u;
    state->last = a;
  } else if (ok_b) {
    state->has_valid = true;
    state->active_slot = 1u;
    state->last = b;
  }
  return 0;
}

int store_commit(const BlockDev *dev, StoreState *state,
                 const ExposureRecord *rec) {
  ExposureRecord next = *rec;
  next.seq = state->has_valid ? (state->last.seq + 1u) : 1u;
  uint8_t target_slot =
      state->has_valid ? (uint8_t)(state->active_slot ^ 1u) : 0u;
  uint32_t lba = target_slot == 0u ? STORE_SLOT_A_LBA : STORE_SLOT_B_LBA;

  store_encode_sector(&next, state->io_buf);
  uint32_t expected_crc = lux_crc32(state->io_buf, 508u);
  int rc = dev->write_sector(dev->ctx, lba, state->io_buf);
  if (rc != 0)
    return rc;

  rc = dev->read_sector(dev->ctx, lba, state->io_buf);
  if (rc != 0)
    return rc;
  ExposureRecord check = {0};
  if (!store_decode_sector(state->io_buf, &check) || check.seq != next.seq ||
      lux_crc32(state->io_buf, 508u) != expected_crc)
    return -1;

  state->has_valid = true;
  state->active_slot = target_slot;
  state->last = next;
  return 0;
}
