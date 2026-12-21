#include "sd_spi.h"

enum {
  SD_OK = 0,
  SD_ERR_IDLE = 1,
  SD_ERR_CMD8 = 2,
  SD_ERR_ACMD41 = 3,
  SD_ERR_OCR = 4,
  SD_ERR_CMD16 = 5,
  SD_ERR_READ_CMD = 6,
  SD_ERR_READ_TOKEN = 7,
  SD_ERR_WRITE_CMD = 8,
  SD_ERR_WRITE_RESP = 9,
  SD_ERR_WRITE_BUSY = 10,
  SD_ERR_NOT_READY = 11
};

static uint8_t wait_r1(const SpiLink *s, unsigned limit) {
  for (unsigned i = 0; i < limit; i++) {
    uint8_t v = s->transfer(0xFFu);
    if ((v & 0x80u) == 0u)
      return v;
  }
  return 0xFFu;
}

static bool wait_idle_bus(const SpiLink *s, unsigned limit) {
  for (unsigned i = 0; i < limit; i++) {
    if (s->transfer(0xFFu) == 0xFFu)
      return true;
  }
  return false;
}

static uint8_t send_cmd(const SpiLink *s, uint8_t idx, uint32_t arg,
                        uint8_t crc) {
  s->transfer(0xFFu);
  s->transfer((uint8_t)(0x40u | idx));
  s->transfer((uint8_t)(arg >> 24));
  s->transfer((uint8_t)(arg >> 16));
  s->transfer((uint8_t)(arg >> 8));
  s->transfer((uint8_t)arg);
  s->transfer(crc);
  return wait_r1(s, 16u);
}

static void deselect(const SpiLink *s) {
  s->select(false);
  s->transfer(0xFFu);
}

int sd_init(SdCard *card, SpiLink link) {
  card->link = link;
  card->ready = false;
  card->high_cap = false;
  card->ocr = 0u;
  card->last_r1 = 0xFFu;

  link.fast_clock(false);
  link.select(false);
  for (unsigned i = 0; i < 10u; i++)
    link.transfer(0xFFu);

  link.select(true);
  uint8_t r1 = send_cmd(&link, 0u, 0u, 0x95u);
  card->last_r1 = r1;
  deselect(&link);
  if (r1 != 0x01u)
    return SD_ERR_IDLE;

  link.select(true);
  r1 = send_cmd(&link, 8u, 0x000001AAu, 0x87u);
  card->last_r1 = r1;
  bool v2 = false;
  if (r1 == 0x01u) {
    uint8_t r7[4];
    for (unsigned i = 0; i < 4u; i++)
      r7[i] = link.transfer(0xFFu);
    if (r7[2] != 0x01u || r7[3] != 0xAAu) {
      deselect(&link);
      return SD_ERR_CMD8;
    }
    v2 = true;
  } else if ((r1 & 0x04u) == 0u) {
    deselect(&link);
    return SD_ERR_CMD8;
  }
  deselect(&link);

  uint32_t acmd_arg = v2 ? 0x40000000u : 0u;
  bool inited = false;
  for (unsigned attempt = 0; attempt < 200u; attempt++) {
    link.select(true);
    r1 = send_cmd(&link, 55u, 0u, 0x65u);
    deselect(&link);
    if (r1 > 0x01u)
      break;
    link.select(true);
    r1 = send_cmd(&link, 41u, acmd_arg, v2 ? 0x77u : 0xE5u);
    card->last_r1 = r1;
    deselect(&link);
    if (r1 == 0x00u) {
      inited = true;
      break;
    }
  }
  if (!inited)
    return SD_ERR_ACMD41;

  if (v2) {
    link.select(true);
    r1 = send_cmd(&link, 58u, 0u, 0xFDu);
    card->last_r1 = r1;
    if (r1 != 0x00u) {
      deselect(&link);
      return SD_ERR_OCR;
    }
    uint32_t ocr = 0u;
    for (unsigned i = 0; i < 4u; i++)
      ocr = (ocr << 8) | link.transfer(0xFFu);
    deselect(&link);
    card->ocr = ocr;
    card->high_cap = (ocr & 0x40000000u) != 0u;
  }

  if (!card->high_cap) {
    link.select(true);
    r1 = send_cmd(&link, 16u, 512u, 0x15u);
    card->last_r1 = r1;
    deselect(&link);
    if (r1 != 0x00u)
      return SD_ERR_CMD16;
  }

  link.fast_clock(true);
  card->ready = true;
  return SD_OK;
}

int sd_read_sector(SdCard *card, uint32_t lba, uint8_t out[512]) {
  if (!card->ready)
    return SD_ERR_NOT_READY;
  const SpiLink *s = &card->link;
  uint32_t addr = card->high_cap ? lba : (lba << 9);

  s->select(true);
  uint8_t r1 = send_cmd(s, 17u, addr, 0xFFu);
  card->last_r1 = r1;
  if (r1 != 0x00u) {
    deselect(s);
    return SD_ERR_READ_CMD;
  }

  uint8_t tok = 0xFFu;
  for (unsigned i = 0; i < 2000u; i++) {
    tok = s->transfer(0xFFu);
    if (tok == 0xFEu)
      break;
  }
  if (tok != 0xFEu) {
    deselect(s);
    return SD_ERR_READ_TOKEN;
  }

  for (unsigned i = 0; i < 512u; i++)
    out[i] = s->transfer(0xFFu);
  (void)s->transfer(0xFFu);
  (void)s->transfer(0xFFu);
  deselect(s);
  return SD_OK;
}

int sd_write_sector(SdCard *card, uint32_t lba, const uint8_t in[512]) {
  if (!card->ready)
    return SD_ERR_NOT_READY;
  const SpiLink *s = &card->link;
  uint32_t addr = card->high_cap ? lba : (lba << 9);

  s->select(true);
  uint8_t r1 = send_cmd(s, 24u, addr, 0xFFu);
  card->last_r1 = r1;
  if (r1 != 0x00u) {
    deselect(s);
    return SD_ERR_WRITE_CMD;
  }

  s->transfer(0xFFu);
  s->transfer(0xFEu);
  for (unsigned i = 0; i < 512u; i++)
    s->transfer(in[i]);
  s->transfer(0xFFu);
  s->transfer(0xFFu);

  uint8_t resp = s->transfer(0xFFu);
  if ((resp & 0x1Fu) != 0x05u) {
    deselect(s);
    return SD_ERR_WRITE_RESP;
  }

  if (!wait_idle_bus(s, 10000u)) {
    deselect(s);
    return SD_ERR_WRITE_BUSY;
  }
  deselect(s);
  return SD_OK;
}
