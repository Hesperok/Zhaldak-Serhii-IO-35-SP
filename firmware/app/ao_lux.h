#pragma once
#include "card_store.h"
#include "luxdose.h"
#include "qpc.h"

#ifndef TICK_HZ
#define TICK_HZ 1000U
#endif
#define MS_TICKS(ms_) \
  ((QTimeEvtCtr)((((uint32_t)(ms_) * (uint32_t)TICK_HZ) + 999U) / 1000U))

enum LuxSignals {
  SAMPLE_READY_SIG = Q_USER_SIG, /* Published by Sensor to Controller */
  MAX_PUB_SIG,

  /* Bus resource-owner request/reply */
  BUS_REQ_SIG = MAX_PUB_SIG,
  BUS_DONE_SIG,
  BUS_RECOVER_SIG,

  /* Sensor timers */
  SENSOR_TICK_SIG,
  SENSOR_RETRY_SIG,

  /* Controller inputs & commands */
  BUTTON_SIG,
  DEBOUNCE_SIG,
  CMD_OPEN_SIG,
  CMD_CLOSE_SIG,
  CMD_PAUSE_SIG,
  CMD_RESUME_SIG,
  CMD_STATUS_SIG,
  CMD_EXPORT_SIG,
  CMD_RESET_SIG,
  STARVE_SIG,

  /* Logger persistence & deferred recall */
  LOG_CARD_SIG,

  /* Export chunked RTC steps & timeout */
  EXP_START_SIG,
  EXP_CHUNK_SIG,
  EXP_TIMEOUT_SIG,
  EXP_DONE_SIG,
  EXP_SHORT_TIMEOUT_SIG,

  /* Console UART RX line & TX reply */
  LINE_SIG,
  REPLY_SIG,

  /* Diagnostics */
  PI_START_SIG,
  QFLOOD_SIG,
  FAULT_INJ_SIG,
  MAX_SIG
};

enum BusOp {
  BUS_OP_BMP_START = 1,
  BUS_OP_BMP_READ = 2,
  BUS_OP_SD_COMMIT = 3,
  BUS_OP_PI_HOLD = 4
};

/* Small event pool: SampleEvt / BusDoneEvt / BusReqEvt (<= 48 B) */
typedef struct {
  QEvt super;
  uint16_t raw;
  int16_t temp_dc;
  uint8_t adc_err;
  uint8_t temp_valid;
  uint8_t bmp_err;
  uint8_t emit_hb;
  uint32_t now_ms;
} SampleEvt;

typedef struct {
  QEvt super;
  QActive *replyTo;
  uint8_t op;
  uint32_t req_us;
  ExposureRecord rec;
} BusReqEvt;

typedef struct {
  QEvt super;
  uint8_t op;
  int8_t err;
  int16_t temp_dc;
  uint32_t seq;
  uint32_t wait_us;
} BusDoneEvt;

typedef struct {
  QEvt super;
  ExposureRecord rec;
} LogCardEvt;

/* Medium event pool: LineEvt / ReplyEvt (<= 64 B) */
typedef struct {
  QEvt super;
  uint32_t rx_us;
  char text[44];
} LineEvt;

typedef struct {
  QEvt super;
  uint8_t kind;
  uint8_t aux;
  uint16_t val16;
  int16_t temp_dc;
  int16_t tmin_dc;
  int16_t tmax_dc;
  uint32_t a;
  uint32_t b;
  uint32_t c;
  uint32_t d;
} ReplyEvt;

typedef struct {
  QEvt super;
  LuxApp snap;
  uint32_t seq;
  uint8_t short_timeout;
} ExpStartEvt;

enum ReplyKind {
  RPL_PONG = 1,
  RPL_STATUS,
  RPL_OK_OPEN,
  RPL_OK_CLOSE,
  RPL_OK_SIMPLE,
  RPL_ERR,
  RPL_EVT_OPEN,
  RPL_EVT_CLOSE,
  RPL_EVT_BUDGET,
  RPL_HB,
  RPL_EXP_BEGIN,
  RPL_EXP_ROW,
  RPL_EXP_END,
  RPL_LAST,
  RPL_STATS,
  RPL_MEM,
  RPL_QSTAT,
  RPL_PI_RES,
  RPL_QFLOOD,
  RPL_UNEXP
};

extern QActive * const AO_Bus;
extern QActive * const AO_Sensor;
extern QActive * const AO_Controller;
extern QActive * const AO_Console;
extern QActive * const AO_Logger;
extern QActive * const AO_Export;

void Bus_ctor(void);
void Sensor_ctor(void);
void Controller_ctor(void);
void Console_ctor(void);
void Logger_ctor(void);
void Export_ctor(void);

uint8_t Logger_defer_min_free(void);
uint32_t Logger_lost_count(void);
