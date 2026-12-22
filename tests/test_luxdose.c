#include "card_store.h"
#include "luxdose.h"
#include "optics.h"
#include "sd_spi.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* ---------------- BMP180 fake/mock bus ---------------- */
static uint8_t g_bmp_id = 0x55u;
static uint8_t g_bmp_eeprom[22];
static uint8_t g_bmp_ut[2];
static int g_bmp_fail_reg = -1;
static unsigned g_bmp_writes = 0u;
static uint8_t g_bmp_last_cmd = 0u;

static void bmp_reset_mock(void) {
  /* Exact 22-byte EEPROM captured on Wokwi PB8/PB9 logic analyzer */
  static const uint8_t vcd_eeprom[22] = {
      0x01, 0x98, 0xFF, 0xB8, 0xC7, 0xD1, 0x7F, 0xE5, 0x7F, 0xF5, 0x5A,
      0x71, 0x18, 0x2E, 0x00, 0x04, 0x80, 0x00, 0xDD, 0xF9, 0x0B, 0x34};
  g_bmp_id = 0x55u;
  memcpy(g_bmp_eeprom, vcd_eeprom, sizeof vcd_eeprom);
  /* Exact UT bytes 0x71 0x64 (29028) captured in Wokwi for 24.0 C */
  g_bmp_ut[0] = 0x71u;
  g_bmp_ut[1] = 0x64u;
  g_bmp_fail_reg = -1;
  g_bmp_writes = 0u;
  g_bmp_last_cmd = 0u;
}

static int mock_bmp_bus(bool write, uint8_t reg, uint8_t *data, unsigned n) {
  if (g_bmp_fail_reg == (int)reg)
    return 1;
  if (write) {
    g_bmp_writes++;
    if (reg == 0xF4u && n == 1u) {
      g_bmp_last_cmd = data[0];
      return 0;
    }
    return 2;
  }
  if (reg == 0xD0u && n == 1u) {
    data[0] = g_bmp_id;
    return 0;
  }
  if (reg == 0xAAu && n == 22u) {
    memcpy(data, g_bmp_eeprom, 22u);
    return 0;
  }
  if (reg == 0xF6u && n == 2u) {
    data[0] = g_bmp_ut[0];
    data[1] = g_bmp_ut[1];
    return 0;
  }
  return 3;
}

static void test_bmp180_datasheet_and_vcd(void) {
  bmp_reset_mock();
  Thermometer t = {0};
  int16_t deci = 0;

  /* 1. Real VCD-captured EEPROM and UT=0x7164 -> 24.0 C (240 deciC) */
  assert(identify(&t, mock_bmp_bus) == 0);
  assert(t.id == 0x55u);
  assert(t.ac5 == 32757u && t.ac6 == 23153u && t.mc == -8711 && t.md == 2868);
  assert(request_temp(mock_bmp_bus) == 0);
  assert(g_bmp_writes == 1u && g_bmp_last_cmd == 0x2Eu);
  assert(read_temp(&t, mock_bmp_bus, &deci) == 0);
  assert(t.ut == 29028u);
  assert(deci == 240);

  /* 2. Bosch BST-BMP180-DS000-09 worked example: UT=27898 -> 15.0 C (150) */
  g_bmp_ut[0] = (uint8_t)(27898u >> 8);
  g_bmp_ut[1] = (uint8_t)(27898u & 0xFFu);
  assert(read_temp(&t, mock_bmp_bus, &deci) == 0);
  assert(t.ut == 27898u);
  assert(deci == 150);

  /* 3. Error paths: NACK on ID, bad ID, NACK on EEPROM, zero/0xFFFF AC5 */
  g_bmp_fail_reg = 0xD0;
  assert(identify(&t, mock_bmp_bus) == 1);
  g_bmp_fail_reg = -1;
  g_bmp_id = 0x42u;
  assert(identify(&t, mock_bmp_bus) == 4);
  g_bmp_id = 0x55u;
  g_bmp_fail_reg = 0xAA;
  assert(identify(&t, mock_bmp_bus) == 1);
  g_bmp_fail_reg = -1;
  g_bmp_eeprom[8] = 0x00u;
  g_bmp_eeprom[9] = 0x00u;
  assert(identify(&t, mock_bmp_bus) == 5);
  g_bmp_eeprom[8] = 0xFFu;
  g_bmp_eeprom[9] = 0xFFu;
  assert(identify(&t, mock_bmp_bus) == 5);

  /* 4. Read error, denom == 0, out-of-range temperature */
  bmp_reset_mock();
  assert(identify(&t, mock_bmp_bus) == 0);
  g_bmp_fail_reg = 0xF6;
  assert(read_temp(&t, mock_bmp_bus, &deci) == 1);
  g_bmp_fail_reg = -1;

  Thermometer bad_div = {.ac5 = 32768u, .ac6 = 1000u, .mc = -8711, .md = 0};
  g_bmp_ut[0] = (uint8_t)(1000u >> 8);
  g_bmp_ut[1] = (uint8_t)(1000u & 0xFFu);
  assert(read_temp(&bad_div, mock_bmp_bus, &deci) == 6);

  /* Force temp > 85.0 C and < -40.0 C */
  g_bmp_ut[0] = 0xFFu;
  g_bmp_ut[1] = 0xFFu;
  assert(read_temp(&t, mock_bmp_bus, &deci) == 7);
  g_bmp_ut[0] = 0x00u;
  g_bmp_ut[1] = 0x00u;
  assert(read_temp(&t, mock_bmp_bus, &deci) == 7);
}

static void test_ldr_filter_and_units(void) {
  Window w = {0};
  /* Stand reading raw=1001 -> 756 permille */
  assert(light(&w, 1001u) == 756u);
  /* Single dark outlier suppressed by 3-point median */
  assert(light(&w, 4095u) == 756u);
  assert(light(&w, 1001u) == 756u);

  /* Dark limit: raw=4095 -> 0 permille */
  Window wd = {0};
  assert(light(&wd, 4095u) == 0u);
  /* Bright limit: raw=0 -> 1000 permille */
  Window wb = {0};
  assert(light(&wb, 0u) == 1000u);
  /* Midpoint */
  Window wm = {0};
  assert(light(&wm, 2048u) == 500u);
  /* Exercise all median ordering branches */
  assert(light(&wm, 1000u) == 500u);
  assert(light(&wm, 3000u) == 500u);
  assert(light(&wm, 500u) == 756u);
}

static void test_key_debounce(void) {
  Key k = {0};
  /* Short bounce < 20 ms ignored */
  assert(!pressed(&k, true, 10u));
  assert(!pressed(&k, true, 25u));
  assert(!pressed(&k, false, 29u));
  assert(!pressed(&k, false, 60u));

  /* Valid press >= 20 ms fires once; hold does not refire */
  assert(!pressed(&k, true, 100u));
  assert(!pressed(&k, true, 119u));
  assert(pressed(&k, true, 120u));
  assert(!pressed(&k, true, 200u));
  assert(!pressed(&k, true, 500u));

  /* Release and re-press across uint32_t wraparound */
  assert(!pressed(&k, false, 0xFFFFFFF0u));
  assert(!pressed(&k, false, 0x00000010u));
  assert(!pressed(&k, true, 0x00000020u));
  assert(pressed(&k, true, 0x00000034u));
}

/* ---------------- SPI microSD mock/fake ---------------- */
enum { MOCK_SECTORS = 4u, MOCK_BASE_LBA = 2048u };

typedef struct {
  bool cs_low;
  bool fast;
  bool sdhc;
  bool fail_cmd0;
  bool fail_cmd8;
  bool fail_acmd41;
  bool fail_write_resp;
  bool fail_read_tok;
  uint8_t cmd_log[32];
  unsigned cmd_count;
  uint8_t cmd_buf[6];
  unsigned cmd_pos;
  uint8_t resp[520];
  unsigned resp_len;
  unsigned resp_pos;
  bool rx_write_mode;
  uint8_t wr_buf[515];
  unsigned wr_pos;
  uint32_t wr_lba;
  uint8_t storage[MOCK_SECTORS][512];
} MockSd;

static MockSd g_sd;

static void mock_sd_reset(bool sdhc) {
  memset(&g_sd, 0, sizeof g_sd);
  g_sd.sdhc = sdhc;
}

static void mock_spi_select(bool low) {
  g_sd.cs_low = low;
  if (!low) {
    g_sd.cmd_pos = 0u;
    g_sd.resp_len = 0u;
    g_sd.resp_pos = 0u;
    g_sd.rx_write_mode = false;
    g_sd.wr_pos = 0u;
  }
}

static void mock_spi_fast(bool en) { g_sd.fast = en; }

static void queue_resp(const uint8_t *b, unsigned n) {
  memcpy(g_sd.resp, b, n);
  g_sd.resp_len = n;
  g_sd.resp_pos = 0u;
}

static uint8_t mock_spi_xfer(uint8_t tx) {
  if (!g_sd.cs_low)
    return 0xFFu;

  if (g_sd.resp_pos < g_sd.resp_len)
    return g_sd.resp[g_sd.resp_pos++];

  if (g_sd.rx_write_mode) {
    if (g_sd.wr_pos == 0u && tx == 0xFFu)
      return 0xFFu;
    g_sd.wr_buf[g_sd.wr_pos++] = tx;
    if (g_sd.wr_pos == 515u) {
      g_sd.rx_write_mode = false;
      if (g_sd.wr_buf[0] == 0xFEu && !g_sd.fail_write_resp) {
        if (g_sd.wr_lba >= MOCK_BASE_LBA &&
            g_sd.wr_lba < MOCK_BASE_LBA + MOCK_SECTORS) {
          memcpy(g_sd.storage[g_sd.wr_lba - MOCK_BASE_LBA], g_sd.wr_buf + 1,
                 512u);
        }
        uint8_t ok[3] = {0x05u, 0x00u, 0xFFu};
        queue_resp(ok, 3u);
      } else {
        uint8_t bad[2] = {0x0Bu, 0xFFu};
        queue_resp(bad, 2u);
      }
    }
    return 0xFFu;
  }

  if (g_sd.cmd_pos == 0u) {
    if (tx == 0xFFu)
      return 0xFFu;
    if ((tx & 0xC0u) == 0x40u) {
      g_sd.cmd_buf[g_sd.cmd_pos++] = tx;
      return 0xFFu;
    }
    return 0xFFu;
  }

  g_sd.cmd_buf[g_sd.cmd_pos++] = tx;
  if (g_sd.cmd_pos == 6u) {
    uint8_t cmd = g_sd.cmd_buf[0] & 0x3Fu;
    uint32_t arg = ((uint32_t)g_sd.cmd_buf[1] << 24) |
                   ((uint32_t)g_sd.cmd_buf[2] << 16) |
                   ((uint32_t)g_sd.cmd_buf[3] << 8) | g_sd.cmd_buf[4];
    g_sd.cmd_pos = 0u;
    if (g_sd.cmd_count < 32u)
      g_sd.cmd_log[g_sd.cmd_count++] = cmd;

    if (cmd == 0u) {
      assert(g_sd.cmd_buf[5] == 0x95u);
      uint8_t r = g_sd.fail_cmd0 ? 0xFFu : 0x01u;
      queue_resp(&r, 1u);
    } else if (cmd == 8u) {
      assert(g_sd.cmd_buf[5] == 0x87u);
      if (g_sd.fail_cmd8) {
        uint8_t r[5] = {0x01u, 0, 0, 0x01u, 0x55u};
        queue_resp(r, 5u);
      } else {
        uint8_t r[5] = {0x01u, 0, 0, 0x01u, 0xAAu};
        queue_resp(r, 5u);
      }
    } else if (cmd == 55u) {
      uint8_t r = 0x01u;
      queue_resp(&r, 1u);
    } else if (cmd == 41u) {
      uint8_t r = g_sd.fail_acmd41 ? 0x01u : 0x00u;
      queue_resp(&r, 1u);
    } else if (cmd == 58u) {
      uint8_t r[5] = {0x00u, (uint8_t)(g_sd.sdhc ? 0xC0u : 0x80u), 0xFFu, 0x80u,
                      0x00u};
      queue_resp(r, 5u);
    } else if (cmd == 16u) {
      assert(arg == 512u);
      uint8_t r = 0x00u;
      queue_resp(&r, 1u);
    } else if (cmd == 17u) {
      uint32_t lba = g_sd.sdhc ? arg : (arg >> 9);
      if (g_sd.fail_read_tok) {
        uint8_t r = 0x00u;
        queue_resp(&r, 1u);
      } else {
        g_sd.resp[0] = 0x00u;
        g_sd.resp[1] = 0xFEu;
        if (lba >= MOCK_BASE_LBA && lba < MOCK_BASE_LBA + MOCK_SECTORS)
          memcpy(g_sd.resp + 2, g_sd.storage[lba - MOCK_BASE_LBA], 512u);
        else
          memset(g_sd.resp + 2, 0, 512u);
        g_sd.resp[514] = 0xFFu;
        g_sd.resp[515] = 0xFFu;
        g_sd.resp_len = 516u;
        g_sd.resp_pos = 0u;
      }
    } else if (cmd == 24u) {
      g_sd.wr_lba = g_sd.sdhc ? arg : (arg >> 9);
      uint8_t r = 0x00u;
      queue_resp(&r, 1u);
      g_sd.rx_write_mode = true;
      g_sd.wr_pos = 0u;
    }
  }
  return 0xFFu;
}

static int mock_dev_read(void *ctx, uint32_t lba, uint8_t out[512]) {
  return sd_read_sector((SdCard *)ctx, lba, out);
}

static int mock_dev_write(void *ctx, uint32_t lba, const uint8_t in[512]) {
  return sd_write_sector((SdCard *)ctx, lba, in);
}

static void test_sd_spi_and_store(void) {
  SpiLink link = {mock_spi_select, mock_spi_xfer, mock_spi_fast};
  SdCard card = {0};

  /* Uninitialized card rejects read/write */
  uint8_t buf[512] = {0};
  assert(sd_read_sector(&card, STORE_SLOT_A_LBA, buf) != 0);
  assert(sd_write_sector(&card, STORE_SLOT_A_LBA, buf) != 0);

  /* SDHC init sequence: CMD0 -> CMD8 -> CMD55 -> ACMD41 -> CMD58 */
  mock_sd_reset(true);
  assert(sd_init(&card, link) == 0);
  assert(card.ready && card.high_cap && g_sd.fast);
  assert(g_sd.cmd_count == 5u);
  assert(g_sd.cmd_log[0] == 0u && g_sd.cmd_log[1] == 8u &&
         g_sd.cmd_log[2] == 55u && g_sd.cmd_log[3] == 41u &&
         g_sd.cmd_log[4] == 58u);

  /* Two-slot journal lifecycle + torn write recovery */
  BlockDev dev = {mock_dev_read, mock_dev_write, &card};
  StoreState st = {0};
  assert(store_load(&dev, &st) == 0);
  assert(!st.has_valid && st.damaged_slots == 0u);

  ExposureRecord r1 = {.specimen_id = 1u,
                       .dose_permille_ms = 1000000u,
                       .valid_ms = 2000u,
                       .skip_ms = 40u,
                       .temp_min_dc = 235,
                       .temp_max_dc = 242,
                       .flags = 1u};
  assert(store_commit(&dev, &st, &r1) == 0);
  assert(st.has_valid && st.active_slot == 0u && st.last.seq == 1u);

  ExposureRecord r2 = {.specimen_id = 2u,
                       .dose_permille_ms = 30000000u,
                       .valid_ms = 40000u,
                       .skip_ms = 120u,
                       .temp_min_dc = 230,
                       .temp_max_dc = 250,
                       .flags = 3u};
  assert(store_commit(&dev, &st, &r2) == 0);
  assert(st.active_slot == 1u && st.last.seq == 2u);

  /* Reload after reboot selects newer slot B (seq=2) */
  StoreState rebooted = {0};
  assert(store_load(&dev, &rebooted) == 0);
  assert(rebooted.has_valid && rebooted.active_slot == 1u &&
         rebooted.last.seq == 2u && rebooted.last.dose_permille_ms == 30000000u);

  /* Simulate power loss tearing tail of newer slot B: fallback to intact slot A */
  g_sd.storage[1][506] = 0x00u;
  StoreState recovered = {0};
  assert(store_load(&dev, &recovered) == 0);
  assert(recovered.has_valid && recovered.active_slot == 0u &&
         recovered.last.seq == 1u && recovered.damaged_slots == 1u);

  /* Single-bit flip in header payload caught by CRC-32 */
  g_sd.storage[0][12] ^= 0x01u;
  StoreState both_bad = {0};
  assert(store_load(&dev, &both_bad) == 0);
  assert(!both_bad.has_valid && both_bad.damaged_slots == 2u);

  /* SDSC card executes CMD16 (set block length 512) */
  mock_sd_reset(false);
  assert(sd_init(&card, link) == 0);
  assert(card.ready && !card.high_cap);
  assert(g_sd.cmd_count == 6u && g_sd.cmd_log[5] == 16u);

  /* Error branches: CMD0, CMD8, ACMD41, write resp, read token */
  mock_sd_reset(true);
  g_sd.fail_cmd0 = true;
  assert(sd_init(&card, link) == 1);
  mock_sd_reset(true);
  g_sd.fail_cmd8 = true;
  assert(sd_init(&card, link) == 2);
  mock_sd_reset(true);
  g_sd.fail_acmd41 = true;
  assert(sd_init(&card, link) == 3);

  mock_sd_reset(true);
  assert(sd_init(&card, link) == 0);
  g_sd.fail_write_resp = true;
  assert(sd_write_sector(&card, STORE_SLOT_A_LBA, buf) == 9);
  g_sd.fail_write_resp = false;
  g_sd.fail_read_tok = true;
  assert(sd_read_sector(&card, STORE_SLOT_A_LBA, buf) == 7);
}

static void test_luxdose_exposure_logic(void) {
  LuxApp app;
  StoreState st = {.has_valid = true, .last = {.specimen_id = 4u}};
  lux_init(&app, &st);
  assert(app.mode == LUX_IDLE && app.specimen_id == 4u);
  assert(strcmp(lux_mode_str(app.mode), "IDLE") == 0);

  /* Fresh temperature 24.0 C */
  lux_on_temp(&app, 240, 0, 1000u);
  assert(lux_open(&app, 1000u));
  assert(app.mode == LUX_ACTIVE && app.specimen_id == 5u);
  assert(!lux_open(&app, 1020u)); /* already active */

  /* FR-04 exact acceptance criterion: 500 permille * 2000 ms = 1,000,000 */
  /* raw=2048 -> 500 permille */
  uint32_t t = 1000u;
  for (unsigned i = 0; i < 100u; i++) {
    t += 20u;
    if (i == 50u)
      lux_on_temp(&app, 260, 0, t);
    assert(!lux_on_light(&app, 2048u, 0, t));
  }
  assert(app.dose_pms == 1000000u);
  assert(app.valid_ms == 2000u && app.skip_ms == 0u);
  assert(app.temp_min_dc == 240 && app.temp_max_dc == 260);
  assert(lux_remaining_pms(&app) == 29000000u);

  /* Pause does not add valid_ms or skip_ms */
  assert(lux_pause(&app));
  assert(strcmp(lux_mode_str(app.mode), "PAUSED") == 0);
  (void)lux_on_light(&app, 0u, 0, t + 500u);
  assert(app.dose_pms == 1000000u && app.valid_ms == 2000u && app.skip_ms == 0u);
  assert(lux_resume(&app, t + 600u));

  /* FR-05: gap > 40 ms counted in skip_ms, auto-recovers on next <= 40 ms */
  t += 600u;
  lux_on_temp(&app, 230, 0, t);
  assert(!lux_on_light(&app, 0u, 0, t + 100u)); /* dt=100 > 40 */
  assert(app.skip_ms == 100u && app.temp_min_dc == 230);
  t += 100u;
  assert(!lux_on_light(&app, 0u, 1, t + 20u)); /* ADC error */
  assert(app.skip_ms == 120u);
  t += 20u;
  lux_on_temp(&app, 0, 3, t); /* BMP error */
  assert(!lux_on_light(&app, 0u, 0, t + 20u));
  assert(app.skip_ms == 140u);
  t += 20u;
  lux_on_temp(&app, 240, 0, t); /* BMP recovers */
  /* Reach budget 30,000,000 with bright raw=0 (1000 permille) */
  bool hit = false;
  for (unsigned i = 0; i < 1500u && !hit; i++) {
    t += 20u;
    if (i % 40u == 0u)
      lux_on_temp(&app, 240, 0, t);
    hit = lux_on_light(&app, 0u, 0, t);
  }
  assert(hit && app.budget_reached && lux_remaining_pms(&app) == 0u);

  /* Close specimen & verify record */
  bool closed = false;
  ExposureRecord rec = {0};
  assert(lux_toggle_button(&app, t, &closed, &rec));
  assert(closed && app.mode == LUX_IDLE);
  assert(rec.specimen_id == 5u && rec.dose_permille_ms >= LUX_BUDGET_PMS &&
         rec.flags == 3u);

  /* Re-open via button resets budget_reached */
  assert(lux_toggle_button(&app, 0xFFFFFFF0u, &closed, &rec));
  assert(!closed && app.mode == LUX_ACTIVE && !app.budget_reached);
  /* Verify uint32_t tick wraparound integration */
  lux_on_temp(&app, 240, 0, 0xFFFFFFF0u);
  assert(!lux_on_light(&app, 2048u, 0, 0x00000004u)); /* dt = 20 ms across wrap */
  assert(app.valid_ms == 20u && app.dose_pms == 10000u);

  /* FR-07 command parser */
  assert(lux_parse_cmd("STATUS") == CMD_STATUS);
  assert(lux_parse_cmd("OPEN") == CMD_OPEN);
  assert(lux_parse_cmd("CLOSE") == CMD_CLOSE);
  assert(lux_parse_cmd("PAUSE") == CMD_PAUSE);
  assert(lux_parse_cmd("RESUME") == CMD_RESUME);
  assert(lux_parse_cmd("LAST") == CMD_LAST);
  assert(lux_parse_cmd("EXPORT") == CMD_EXPORT);
  assert(lux_parse_cmd("STATS") == CMD_STATS);
  assert(lux_parse_cmd("MEM") == CMD_MEM);
  assert(lux_parse_cmd("PING") == CMD_PING);
  assert(lux_parse_cmd("RSTSTAT") == CMD_RSTSTAT);
  assert(lux_parse_cmd("NOPE") == CMD_BAD);
  assert(lux_parse_cmd("") == CMD_NONE);
}

int main(void) {
  test_bmp180_datasheet_and_vcd();
  test_ldr_filter_and_units();
  test_key_debounce();
  test_sd_spi_and_store();
  test_luxdose_exposure_logic();
  printf("ALL HOST TESTS PASSED (5 suites)\n");
  return 0;
}
