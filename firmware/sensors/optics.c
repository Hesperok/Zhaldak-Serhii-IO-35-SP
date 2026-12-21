#include "optics.h"
static uint16_t word(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
int identify(Thermometer *t, Bus bus) {
  uint8_t data[22];
  int rc = bus(false, 0xd0, &t->id, 1);
  if (rc)
    return rc;
  if (t->id != 0x55)
    return 4;
  rc = bus(false, 0xaa, data, sizeof data);
  if (rc)
    return rc;
  t->ac5 = word(data + 8);
  t->ac6 = word(data + 10);
  t->mc = (int16_t)word(data + 18);
  t->md = (int16_t)word(data + 20);
  return t->ac5 && t->ac5 != 0xffff ? 0 : 5;
}
int request_temp(Bus bus) {
  uint8_t cmd = 0x2e;
  return bus(true, 0xf4, &cmd, 1);
}
int read_temp(Thermometer *t, Bus bus, int16_t *out) {
  uint8_t b[2];
  int rc = bus(false, 0xf6, b, 2);
  if (rc)
    return rc;
  t->ut = word(b);
  // Wider intermediate also accommodates corrupted trim words.
  int32_t x1 = ((int64_t)(t->ut - t->ac6) * t->ac5) >> 15;
  int32_t denom = x1 + t->md;
  if (!denom)
    return 6;
  int32_t temp = (x1 + t->mc * 2048 / denom + 8) >> 4;
  if (temp < -400 || temp > 850)
    return 7;
  *out = (int16_t)temp;
  return 0;
}
uint16_t light(Window *w, uint16_t raw) {
  if (!w->initialized) {
    w->previous = w->older = raw;
    w->initialized = true;
  }
  uint16_t a = w->older, b = w->previous;
  w->older = b;
  w->previous = raw;
  uint16_t lo = a < b ? a : b, hi = a > b ? a : b;
  uint16_t mid = raw < lo ? lo : raw > hi ? hi : raw;
  return ((4095u - mid) * 1000u + 2047u) / 4095u;
}
bool pressed(Key *k, bool down, uint32_t now) {
  if (k->edge != down) {
    k->edge = down;
    k->since = now;
  }
  if (k->stable == down || now - k->since < 20)
    return false;
  k->stable = down;
  return down;
}
