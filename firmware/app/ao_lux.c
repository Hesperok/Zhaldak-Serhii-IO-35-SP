/*
 * LuxDose Lab 5 — QP/C v8.1.6 Active Objects (6 interacting state machines).
 * Zero FreeRTOS synchronization primitives, zero HAL calls, zero blocking waits.
 */
#include "ao_lux.h"
#include "bsp_qp.h"
#include <string.h>

Q_DEFINE_THIS_MODULE("ao_lux")

/* Static immutable events (in Flash, zero pool allocation) */
static QEvt const s_btnEvt = QEVT_INITIALIZER(BUTTON_SIG);
static QEvt const s_openEvt = QEVT_INITIALIZER(CMD_OPEN_SIG);
static QEvt const s_closeEvt = QEVT_INITIALIZER(CMD_CLOSE_SIG);
static QEvt const s_pauseEvt = QEVT_INITIALIZER(CMD_PAUSE_SIG);
static QEvt const s_resumeEvt = QEVT_INITIALIZER(CMD_RESUME_SIG);
static QEvt const s_statusEvt = QEVT_INITIALIZER(CMD_STATUS_SIG);
static QEvt const s_exportEvt = QEVT_INITIALIZER(CMD_EXPORT_SIG);
static QEvt const s_resetEvt = QEVT_INITIALIZER(CMD_RESET_SIG);
static QEvt const s_expChunkEvt = QEVT_INITIALIZER(EXP_CHUNK_SIG);
static QEvt const s_expDoneEvt = QEVT_INITIALIZER(EXP_DONE_SIG);
static QEvt const s_expShortEvt = QEVT_INITIALIZER(EXP_SHORT_TIMEOUT_SIG);
static QEvt const s_starveEvt = QEVT_INITIALIZER(STARVE_SIG);
static QEvt const s_piEvt = QEVT_INITIALIZER(PI_START_SIG);
static QEvt const s_qfloodEvt = QEVT_INITIALIZER(QFLOOD_SIG);

static void post_simple_reply(QActive *sender, uint8_t kind, uint8_t aux,
                              uint32_t a, uint32_t b) {
  (void)sender;
  ReplyEvt *r = Q_NEW_X(ReplyEvt, 2U, REPLY_SIG);
  if (r) {
    r->kind = kind;
    r->aux = aux;
    r->a = a;
    r->b = b;
    r->c = 0U;
    r->d = 0U;
    (void)QACTIVE_POST_X(AO_Console, &r->super, 1U, sender);
  }
}

/* =========================================================================
 * 1. AO_Bus (Priority 6 — sole owner of BMP180 I2C & microSD SPI1)
 *    States: serving, fault
 * ========================================================================= */
typedef struct {
  QActive super;
  QTimeEvt recover_te;
  uint8_t fails;
  StoreState store_copy;
} BusAO;

static BusAO l_bus;
QActive * const AO_Bus = &l_bus.super;

static QState Bus_initial(BusAO *me, void const *par);
static QState Bus_serving(BusAO *me, QEvt const *e);
static QState Bus_fault(BusAO *me, QEvt const *e);

void Bus_ctor(void) {
  QActive_ctor(&l_bus.super, Q_STATE_CAST(&Bus_initial));
  QTimeEvt_ctorX(&l_bus.recover_te, &l_bus.super, BUS_RECOVER_SIG, 0U);
}

static QState Bus_initial(BusAO *me, void const *par) {
  Q_UNUSED_PAR(par);
  me->fails = 0U;
  me->store_copy = *bsp_store_state();
  return Q_TRAN(&Bus_serving);
}

static void bus_send_done(BusAO *me, BusReqEvt const *req, int8_t err,
                          int16_t temp_dc, uint32_t seq) {
  (void)me;
  BusDoneEvt *done = Q_NEW(BusDoneEvt, BUS_DONE_SIG);
  done->op = req->op;
  done->err = err;
  done->temp_dc = temp_dc;
  done->seq = seq;
  done->wait_us = bsp_now_us() - req->req_us;
  QACTIVE_POST(req->replyTo, &done->super, &me->super);
}

static QState Bus_serving(BusAO *me, QEvt const *e) {
  switch (e->sig) {
  case Q_ENTRY_SIG:
    me->fails = 0U;
    return Q_HANDLED();
  case BUS_REQ_SIG: {
    BusReqEvt const *req = Q_EVT_CAST(BusReqEvt);
    uint32_t t0 = bsp_now_us();
    int8_t err = 0;
    int16_t temp_dc = 0;
    uint32_t seq = me->store_copy.last.seq;

    if (bsp_diag_bus_faulted()) {
      err = 3;
    } else if (req->op == BUS_OP_BMP_START) {
      err = (int8_t)bsp_bmp_start();
      bsp_stat_add(STAT_BMP, bsp_now_us() - t0);
    } else if (req->op == BUS_OP_BMP_READ) {
      err = (int8_t)bsp_bmp_read(&temp_dc);
      bsp_stat_add(STAT_BMP, bsp_now_us() - t0);
    } else if (req->op == BUS_OP_SD_COMMIT) {
      err = (int8_t)bsp_sd_commit(&req->rec, &me->store_copy);
      seq = me->store_copy.last.seq;
      bsp_stat_add(STAT_STORE, bsp_now_us() - t0);
    } else if (req->op == BUS_OP_PI_HOLD) {
      /* Short non-blocking step for PI comparison */
      bsp_busy_us(4000U);
      err = 0;
    }

#ifdef QP_DIAG_BLOCK
    /* Deliberate violation (§9.3 #2): blocking 5 ms inside Bus handler */
    bsp_diag_block_ms(5U);
#endif

    bus_send_done(me, req, err, temp_dc, seq);
    if (err != 0) {
      if (req->op == BUS_OP_SD_COMMIT)
        bsp_inc_store_err();
      else
        bsp_inc_bmp_err();
      if (++me->fails >= 3U)
        return Q_TRAN(&Bus_fault);
    } else {
      me->fails = 0U;
    }
    return Q_HANDLED();
  }
  default:
    return Q_SUPER(&QHsm_top);
  }
}

static QState Bus_fault(BusAO *me, QEvt const *e) {
  switch (e->sig) {
  case Q_ENTRY_SIG:
    QTimeEvt_armX(&me->recover_te, MS_TICKS(100U), 0U);
    return Q_HANDLED();
  case Q_EXIT_SIG:
    (void)QTimeEvt_disarm(&me->recover_te);
    return Q_HANDLED();
  case BUS_REQ_SIG: {
    /* Fail fast while bus is in fault so no client ever hangs */
    BusReqEvt const *req = Q_EVT_CAST(BusReqEvt);
    bus_send_done(me, req, 3, 0, me->store_copy.last.seq);
    return Q_HANDLED();
  }
  case BUS_RECOVER_SIG:
    return Q_TRAN(&Bus_serving);
  default:
    return Q_SUPER(&QHsm_top);
  }
}

/* =========================================================================
 * 2. AO_Sensor (Priority 5 — 20 ms LDR + 1 s BMP180 via AO_Bus)
 *    States: measuring, waiting_bmp, fault
 * ========================================================================= */
typedef struct {
  QActive super;
  QTimeEvt tick_te;
  QTimeEvt retry_te;
  uint32_t tick_cnt;
  int16_t last_temp_dc;
  uint8_t temp_valid;
  uint8_t bmp_err;
  uint8_t fails;
  uint8_t pi_active;
} SensorAO;

static SensorAO l_sensor;
QActive * const AO_Sensor = &l_sensor.super;

static QState Sensor_initial(SensorAO *me, void const *par);
static QState Sensor_measuring(SensorAO *me, QEvt const *e);
static QState Sensor_waiting_bmp(SensorAO *me, QEvt const *e);
static QState Sensor_fault(SensorAO *me, QEvt const *e);

void Sensor_ctor(void) {
  QActive_ctor(&l_sensor.super, Q_STATE_CAST(&Sensor_initial));
  QTimeEvt_ctorX(&l_sensor.tick_te, &l_sensor.super, SENSOR_TICK_SIG, 0U);
  QTimeEvt_ctorX(&l_sensor.retry_te, &l_sensor.super, SENSOR_RETRY_SIG, 0U);
}

static void sensor_sample_and_publish(SensorAO *me, uint8_t emit_hb) {
  uint32_t t0 = bsp_now_us();
  bsp_jitter_add(t0);
  uint16_t raw = 0U;
  int err = bsp_adc_sample(&raw);
  bsp_stat_add(STAT_LDR, bsp_now_us() - t0);

  SampleEvt *se = Q_NEW_X(SampleEvt, 2U, SAMPLE_READY_SIG);
  if (se) {
    se->raw = raw;
    se->adc_err = (uint8_t)(err != 0);
    se->temp_dc = me->last_temp_dc;
    se->temp_valid = me->temp_valid;
    se->bmp_err = me->bmp_err;
    se->emit_hb = emit_hb;
    se->now_ms = bsp_now_ms();
    QACTIVE_PUBLISH(&se->super, &me->super);
  }
}

static void sensor_req_bus(SensorAO *me, uint8_t op) {
#ifdef QP_DIAG_MUTEX
  uint32_t w0 = bsp_now_us();
  bsp_diag_mutex_take();
  bsp_stat_add(STAT_BUS_WAIT, bsp_now_us() - w0);
  int16_t tc = 0;
  int err = (op == BUS_OP_BMP_START) ? bsp_bmp_start() : bsp_bmp_read(&tc);
  bsp_diag_mutex_give();
  if (op == BUS_OP_BMP_READ && err == 0) {
    me->last_temp_dc = tc;
    me->temp_valid = 1U;
  }
  me->bmp_err = (uint8_t)err;
#else
  BusReqEvt *req = Q_NEW(BusReqEvt, BUS_REQ_SIG);
  req->replyTo = &me->super;
  req->op = op;
  req->req_us = bsp_now_us();
  QACTIVE_POST(AO_Bus, &req->super, &me->super);
#endif
}

static QState Sensor_initial(SensorAO *me, void const *par) {
  Q_UNUSED_PAR(par);
  me->tick_cnt = 0U;
  me->last_temp_dc = 240;
  me->temp_valid = 1U;
  me->bmp_err = 0U;
  me->fails = 0U;
  me->pi_active = 0U;
  QTimeEvt_armX(&me->tick_te, MS_TICKS(20U), MS_TICKS(20U));
  return Q_TRAN(&Sensor_measuring);
}

static QState Sensor_measuring(SensorAO *me, QEvt const *e) {
  switch (e->sig) {
  case SENSOR_TICK_SIG: {
    me->tick_cnt++;
    uint8_t hb = (uint8_t)((me->tick_cnt % 50U) == 0U);
    sensor_sample_and_publish(me, hb);
    if (hb) {
      sensor_req_bus(me, BUS_OP_BMP_START);
#ifndef QP_DIAG_MUTEX
      return Q_TRAN(&Sensor_waiting_bmp);
#else
      sensor_req_bus(me, BUS_OP_BMP_READ);
#endif
    }
    return Q_HANDLED();
  }
  case PI_START_SIG:
#ifdef QP_DIAG_MUTEX
    {
      uint32_t w0 = bsp_now_us();
      bsp_diag_mutex_take();
      uint32_t w = bsp_now_us() - w0;
      bsp_stat_add(STAT_BUS_WAIT, w);
      (void)bsp_bmp_start();
      bsp_diag_mutex_give();
      post_simple_reply(&me->super, RPL_PI_RES, 1U, w, 0U);
    }
#else
    me->pi_active = 1U;
    sensor_req_bus(me, BUS_OP_BMP_START);
#endif
    return Q_HANDLED();
  case BUS_DONE_SIG: {
    BusDoneEvt const *d = Q_EVT_CAST(BusDoneEvt);
    bsp_stat_add(STAT_BUS_WAIT, d->wait_us);
    if (me->pi_active) {
      me->pi_active = 0U;
      post_simple_reply(&me->super, RPL_PI_RES, 0U, d->wait_us, 0U);
    }
    return Q_HANDLED();
  }
  case STARVE_SIG:
    /* Deliberate starvation experiment (§9.2): self-post continuously */
    bsp_busy_us(2000U);
    QACTIVE_POST(&me->super, &s_starveEvt, &me->super);
    return Q_HANDLED();
  default:
    return Q_SUPER(&QHsm_top);
  }
}

static QState Sensor_waiting_bmp(SensorAO *me, QEvt const *e) {
  switch (e->sig) {
  case SENSOR_TICK_SIG:
    me->tick_cnt++;
    sensor_sample_and_publish(me, 0U);
    /* 20 ms elapsed since BUS_OP_BMP_START (>= 4.5 ms): read temperature */
    sensor_req_bus(me, BUS_OP_BMP_READ);
    return Q_HANDLED();
  case BUS_DONE_SIG: {
    BusDoneEvt const *d = Q_EVT_CAST(BusDoneEvt);
    bsp_stat_add(STAT_BUS_WAIT, d->wait_us);
    if (d->op == BUS_OP_BMP_START) {
      if (d->err != 0) {
        me->bmp_err = (uint8_t)d->err;
        me->temp_valid = 0U;
        if (++me->fails >= 3U)
          return Q_TRAN(&Sensor_fault);
        return Q_TRAN(&Sensor_measuring);
      }
      return Q_HANDLED();
    }
    if (d->op == BUS_OP_BMP_READ) {
      me->bmp_err = (uint8_t)d->err;
      if (d->err == 0) {
        me->last_temp_dc = d->temp_dc;
        me->temp_valid = 1U;
        me->fails = 0U;
      } else {
        me->temp_valid = 0U;
        if (++me->fails >= 3U)
          return Q_TRAN(&Sensor_fault);
      }
      return Q_TRAN(&Sensor_measuring);
    }
    return Q_HANDLED();
  }
  default:
    return Q_SUPER(&QHsm_top);
  }
}

static QState Sensor_fault(SensorAO *me, QEvt const *e) {
  switch (e->sig) {
  case Q_ENTRY_SIG:
    me->temp_valid = 0U;
    QTimeEvt_armX(&me->retry_te, MS_TICKS(100U), MS_TICKS(100U));
    return Q_HANDLED();
  case Q_EXIT_SIG:
    (void)QTimeEvt_disarm(&me->retry_te);
    return Q_HANDLED();
  case SENSOR_TICK_SIG:
    me->tick_cnt++;
    sensor_sample_and_publish(me, (uint8_t)((me->tick_cnt % 50U) == 0U));
    return Q_HANDLED();
  case SENSOR_RETRY_SIG:
    sensor_req_bus(me, BUS_OP_BMP_START);
    return Q_HANDLED();
  case BUS_DONE_SIG: {
    BusDoneEvt const *d = Q_EVT_CAST(BusDoneEvt);
    bsp_stat_add(STAT_BUS_WAIT, d->wait_us);
    if (d->err == 0) {
      me->fails = 0U;
      me->bmp_err = 0U;
      return Q_TRAN(&Sensor_waiting_bmp);
    }
    return Q_HANDLED();
  }
  default:
    return Q_SUPER(&QHsm_top);
  }
}

/* =========================================================================
 * 3. AO_Controller (Priority 4 — HIERARCHICAL State Machine!)
 *    Superstate `ready` -> substates: `idle`, `active`, `paused`, `debouncing`
 * ========================================================================= */
typedef struct {
  QActive super;
  QTimeEvt debounce_te;
  LuxApp app;
  uint32_t btn_edge_us;
  uint32_t last_seq;
  uint8_t bmp_err;
  QStateHandler pre_debounce;
  uint8_t unexp_ignored;
} ControllerAO;

static ControllerAO l_ctrl;
QActive * const AO_Controller = &l_ctrl.super;

static QState Ctrl_initial(ControllerAO *me, void const *par);
static QState Ctrl_ready(ControllerAO *me, QEvt const *e);
static QState Ctrl_idle(ControllerAO *me, QEvt const *e);
static QState Ctrl_active(ControllerAO *me, QEvt const *e);
static QState Ctrl_paused(ControllerAO *me, QEvt const *e);
static QState Ctrl_debouncing(ControllerAO *me, QEvt const *e);

void Controller_ctor(void) {
  QActive_ctor(&l_ctrl.super, Q_STATE_CAST(&Ctrl_initial));
  QTimeEvt_ctorX(&l_ctrl.debounce_te, &l_ctrl.super, DEBOUNCE_SIG, 0U);
}

static void ctrl_send_status(ControllerAO *me, uint8_t kind) {
  ReplyEvt *r = Q_NEW_X(ReplyEvt, 2U, REPLY_SIG);
  if (!r)
    return;
  r->kind = kind;
  r->aux = (uint8_t)((me->app.mode & 3U) | (me->app.temp_ok ? 4U : 0U) |
                     (me->app.budget_reached ? 8U : 0U) |
                     ((me->bmp_err & 0xFU) << 4));
  r->val16 = me->app.last_rel;
  r->temp_dc = me->app.temp_dc;
  r->tmin_dc = me->app.temp_min_dc;
  r->tmax_dc = me->app.temp_max_dc;
  r->a = me->app.specimen_id;
  r->b = me->app.dose_pms;
  r->c = me->app.valid_ms;
  r->d = me->app.skip_ms;
  (void)QACTIVE_POST_X(AO_Console, &r->super, 1U, &me->super);
}

static void ctrl_commit_close(ControllerAO *me, ExposureRecord const *rec,
                              uint8_t from_btn, uint32_t lat_us) {
  LogCardEvt *le = Q_NEW_X(LogCardEvt, 1U, LOG_CARD_SIG);
  if (le) {
    le->rec = *rec;
    QACTIVE_POST(AO_Logger, &le->super, &me->super);
  }
  post_simple_reply(&me->super, from_btn ? RPL_EVT_CLOSE : RPL_OK_CLOSE,
                    (uint8_t)me->last_seq, rec->specimen_id,
                    from_btn ? lat_us : rec->dose_permille_ms);
}

static QState Ctrl_initial(ControllerAO *me, void const *par) {
  Q_UNUSED_PAR(par);
  lux_init(&me->app, bsp_store_state());
  me->last_seq = bsp_store_state()->last.seq;
  me->bmp_err = 0U;
  me->unexp_ignored = 0U;
  QActive_subscribe(&me->super, SAMPLE_READY_SIG);
  return Q_TRAN(&Ctrl_idle);
}

/* Superstate `ready`: handles shared SAMPLE_READY, CMD_STATUS, CMD_EXPORT, CMD_RESET */
static QState Ctrl_ready(ControllerAO *me, QEvt const *e) {
  switch (e->sig) {
  case SAMPLE_READY_SIG: {
    SampleEvt const *se = Q_EVT_CAST(SampleEvt);
#ifdef QP_DIAG_LONG_RTC
    /* Deliberate violation (§9.3 #3): 30 ms CPU work inside Controller RTC step */
    bsp_busy_us(30000U);
#endif
    me->bmp_err = se->bmp_err;
    lux_on_temp(&me->app, se->temp_dc, se->temp_valid ? 0 : (se->bmp_err ? se->bmp_err : 1),
                se->now_ms);
    bool hit = lux_on_light(&me->app, se->raw, se->adc_err, se->now_ms);
    if (hit) {
      bsp_set_led(true);
      post_simple_reply(&me->super, RPL_EVT_BUDGET, 0U, me->app.specimen_id,
                        me->app.dose_pms);
    }
    if (se->emit_hb)
      ctrl_send_status(me, RPL_HB);
    return Q_HANDLED();
  }
  case CMD_STATUS_SIG:
    ctrl_send_status(me, RPL_STATUS);
    return Q_HANDLED();
  case CMD_EXPORT_SIG:
  case EXP_SHORT_TIMEOUT_SIG: {
    ExpStartEvt *ex = Q_NEW(ExpStartEvt, EXP_START_SIG);
    ex->snap = me->app;
    ex->seq = me->last_seq;
    ex->short_timeout = (e->sig == EXP_SHORT_TIMEOUT_SIG) ? 1U : 0U;
    QACTIVE_POST(AO_Export, &ex->super, &me->super);
    return Q_HANDLED();
  }
  case EXP_DONE_SIG:
    /* Unexpected/late completion discarded safely by HSM (§9.3 #6) */
    me->unexp_ignored++;
    post_simple_reply(&me->super, RPL_UNEXP, me->unexp_ignored, 0U, 0U);
    return Q_HANDLED();
  case BUS_DONE_SIG:
    me->last_seq = Q_EVT_CAST(BusDoneEvt)->seq;
    return Q_HANDLED();
  case CMD_RESET_SIG:
    bsp_set_led(false);
    lux_init(&me->app, bsp_store_state());
    post_simple_reply(&me->super, RPL_OK_SIMPLE, 4U, 0U, 0U);
    return Q_TRAN(&Ctrl_idle);
  default:
    return Q_SUPER(&QHsm_top);
  }
}

static QState Ctrl_idle(ControllerAO *me, QEvt const *e) {
  switch (e->sig) {
  case BUTTON_SIG:
    me->btn_edge_us = bsp_last_btn_edge_us();
    bsp_stat_add(STAT_ISR_TASK, bsp_now_us() - me->btn_edge_us);
    me->pre_debounce = Q_STATE_CAST(&Ctrl_idle);
    return Q_TRAN(&Ctrl_debouncing);
  case CMD_OPEN_SIG:
    if (lux_open(&me->app, bsp_now_ms())) {
      bsp_set_led(false);
      post_simple_reply(&me->super, RPL_OK_OPEN, 0U, me->app.specimen_id, 0U);
      return Q_TRAN(&Ctrl_active);
    }
    return Q_HANDLED();
  case CMD_CLOSE_SIG:
  case CMD_PAUSE_SIG:
  case CMD_RESUME_SIG:
    post_simple_reply(&me->super, RPL_ERR, 1U, 0U, 0U);
    return Q_HANDLED();
  default:
    return Q_SUPER(&Ctrl_ready);
  }
}

static QState Ctrl_active(ControllerAO *me, QEvt const *e) {
  switch (e->sig) {
  case BUTTON_SIG:
    me->btn_edge_us = bsp_last_btn_edge_us();
    bsp_stat_add(STAT_ISR_TASK, bsp_now_us() - me->btn_edge_us);
    me->pre_debounce = Q_STATE_CAST(&Ctrl_active);
    return Q_TRAN(&Ctrl_debouncing);
  case CMD_CLOSE_SIG: {
    ExposureRecord rec = {0};
    if (lux_close(&me->app, &rec)) {
      ctrl_commit_close(me, &rec, 0U, 0U);
      return Q_TRAN(&Ctrl_idle);
    }
    return Q_HANDLED();
  }
  case CMD_PAUSE_SIG:
    if (lux_pause(&me->app)) {
      post_simple_reply(&me->super, RPL_OK_SIMPLE, 1U, 0U, 0U);
      return Q_TRAN(&Ctrl_paused);
    }
    return Q_HANDLED();
  case CMD_OPEN_SIG:
  case CMD_RESUME_SIG:
    post_simple_reply(&me->super, RPL_ERR, 2U, 0U, 0U);
    return Q_HANDLED();
  default:
    return Q_SUPER(&Ctrl_ready);
  }
}

static QState Ctrl_paused(ControllerAO *me, QEvt const *e) {
  switch (e->sig) {
  case BUTTON_SIG:
    me->btn_edge_us = bsp_last_btn_edge_us();
    bsp_stat_add(STAT_ISR_TASK, bsp_now_us() - me->btn_edge_us);
    me->pre_debounce = Q_STATE_CAST(&Ctrl_paused);
    return Q_TRAN(&Ctrl_debouncing);
  case CMD_RESUME_SIG:
    if (lux_resume(&me->app, bsp_now_ms())) {
      post_simple_reply(&me->super, RPL_OK_SIMPLE, 2U, 0U, 0U);
      return Q_TRAN(&Ctrl_active);
    }
    return Q_HANDLED();
  case CMD_CLOSE_SIG: {
    ExposureRecord rec = {0};
    if (lux_close(&me->app, &rec)) {
      ctrl_commit_close(me, &rec, 0U, 0U);
      return Q_TRAN(&Ctrl_idle);
    }
    return Q_HANDLED();
  }
  case CMD_OPEN_SIG:
  case CMD_PAUSE_SIG:
    post_simple_reply(&me->super, RPL_ERR, 2U, 0U, 0U);
    return Q_HANDLED();
  default:
    return Q_SUPER(&Ctrl_ready);
  }
}

static QState Ctrl_debouncing(ControllerAO *me, QEvt const *e) {
  switch (e->sig) {
  case Q_ENTRY_SIG:
    QTimeEvt_armX(&me->debounce_te, MS_TICKS(20U), 0U);
    return Q_HANDLED();
  case Q_EXIT_SIG:
    (void)QTimeEvt_disarm(&me->debounce_te);
    return Q_HANDLED();
  case BUTTON_SIG:
    /* Ignore bounce edges while stability timer runs */
    return Q_HANDLED();
  case DEBOUNCE_SIG: {
    uint32_t t0 = bsp_now_us();
    if (!bsp_key_is_down())
      return Q_TRAN(me->pre_debounce);
    bsp_set_event_pin(true);
    uint32_t lat_us = t0 - me->btn_edge_us;
    bsp_stat_add(STAT_BTN_LAT, lat_us);
    bool closed = false;
    ExposureRecord rec = {0};
    lux_toggle_button(&me->app, bsp_now_ms(), &closed, &rec);
    if (!closed) {
      bsp_set_led(false);
      post_simple_reply(&me->super, RPL_EVT_OPEN, 0U, me->app.specimen_id,
                        lat_us);
      bsp_set_event_pin(false);
      bsp_stat_add(STAT_KEY, bsp_now_us() - t0);
      return Q_TRAN(&Ctrl_active);
    } else {
      ctrl_commit_close(me, &rec, 1U, lat_us);
      bsp_set_event_pin(false);
      bsp_stat_add(STAT_KEY, bsp_now_us() - t0);
      return Q_TRAN(&Ctrl_idle);
    }
  }
  default:
    return Q_SUPER(&Ctrl_ready);
  }
}

/* =========================================================================
 * 4. AO_Logger (Priority 2 — FR-08 persistence via AO_Bus + QActive_defer)
 *    States: idle, writing
 * ========================================================================= */
typedef struct {
  QActive super;
  QEQueue deferQ;
  QEvtPtr deferSto[4];
  uint32_t lost_logs;
} LoggerAO;

static LoggerAO l_logger;
QActive * const AO_Logger = &l_logger.super;

static QState Logger_initial(LoggerAO *me, void const *par);
static QState Logger_idle(LoggerAO *me, QEvt const *e);
static QState Logger_writing(LoggerAO *me, QEvt const *e);

void Logger_ctor(void) {
  QActive_ctor(&l_logger.super, Q_STATE_CAST(&Logger_initial));
  QEQueue_init(&l_logger.deferQ, l_logger.deferSto, Q_DIM(l_logger.deferSto));
  l_logger.lost_logs = 0U;
}

uint8_t Logger_defer_min_free(void) { return (uint8_t)l_logger.deferQ.nMin; }
uint32_t Logger_lost_count(void) { return l_logger.lost_logs; }

static QState Logger_initial(LoggerAO *me, void const *par) {
  Q_UNUSED_PAR(par);
  return Q_TRAN(&Logger_idle);
}

static QState Logger_idle(LoggerAO *me, QEvt const *e) {
  switch (e->sig) {
  case Q_ENTRY_SIG:
    (void)QActive_recall(&me->super, &me->deferQ);
    return Q_HANDLED();
  case LOG_CARD_SIG: {
    LogCardEvt const *le = Q_EVT_CAST(LogCardEvt);
#ifdef QP_DIAG_MUTEX
    uint32_t t0 = bsp_now_us();
    bsp_diag_mutex_take();
    static StoreState tmp; tmp = *bsp_store_state();
    (void)bsp_sd_commit(&le->rec, &tmp);
    bsp_diag_mutex_give();
    bsp_stat_add(STAT_STORE, bsp_now_us() - t0);
    return Q_HANDLED();
#else
    BusReqEvt *req = Q_NEW(BusReqEvt, BUS_REQ_SIG);
    req->replyTo = &me->super;
    req->op = BUS_OP_SD_COMMIT;
    req->req_us = bsp_now_us();
    req->rec = le->rec;
    QACTIVE_POST(AO_Bus, &req->super, &me->super);
    return Q_TRAN(&Logger_writing);
#endif
  }
  case PI_START_SIG: {
#ifdef QP_DIAG_MUTEX
    bsp_diag_mutex_take();
    QACTIVE_POST(AO_Sensor, &s_piEvt, &me->super);
    volatile uint32_t acc = 0U;
    for (uint32_t k = 0U; k < 48000U; k++)
      acc += k;
    bsp_diag_mutex_give();
#else
    BusReqEvt *req = Q_NEW(BusReqEvt, BUS_REQ_SIG);
    req->replyTo = &me->super;
    req->op = BUS_OP_PI_HOLD;
    req->req_us = bsp_now_us();
    QACTIVE_POST(AO_Bus, &req->super, &me->super);
    QACTIVE_POST(AO_Sensor, &s_piEvt, &me->super);
#endif
    return Q_HANDLED();
  }
  case QFLOOD_SIG: {
    /* Flood 12 log cards into Logger to test defer queue saturation */
    uint32_t ok = 0U, lost = 0U;
    for (unsigned i = 0U; i < 12U; i++) {
      LogCardEvt *le = Q_NEW_X(LogCardEvt, 2U, LOG_CARD_SIG);
      if (le && QACTIVE_POST_X(&me->super, &le->super, 1U, &me->super)) {
        ok++;
      } else {
        lost++;
        me->lost_logs++;
      }
    }
    post_simple_reply(&me->super, RPL_QFLOOD, 0U, ok, lost);
    return Q_HANDLED();
  }
  default:
    return Q_SUPER(&QHsm_top);
  }
}

static QState Logger_writing(LoggerAO *me, QEvt const *e) {
  switch (e->sig) {
  case LOG_CARD_SIG:
    if (!QActive_defer(&me->super, &me->deferQ, e))
      me->lost_logs++;
    return Q_HANDLED();
  case BUS_DONE_SIG: {
    /* Forward updated seq to Controller */
    BusDoneEvt const *d = Q_EVT_CAST(BusDoneEvt);
    BusDoneEvt *fwd = Q_NEW_X(BusDoneEvt, 2U, BUS_DONE_SIG);
    if (fwd) {
      fwd->op = d->op;
      fwd->err = d->err;
      fwd->temp_dc = d->temp_dc;
      fwd->seq = d->seq;
      fwd->wait_us = d->wait_us;
      (void)QACTIVE_POST_X(AO_Controller, &fwd->super, 1U, &me->super);
    }
    return Q_TRAN(&Logger_idle);
  }
  default:
    return Q_SUPER(&QHsm_top);
  }
}

/* =========================================================================
 * 5. AO_Export (Priority 1 — chunked 32-step RTC EXPORT with OP_TIMEOUT)
 *    States: idle, streaming
 * ========================================================================= */
typedef struct {
  QActive super;
  QTimeEvt timeout_te;
  LuxApp snap;
  uint32_t seq;
  uint32_t t0_us;
  uint8_t row;
} ExportAO;

static ExportAO l_export;
QActive * const AO_Export = &l_export.super;

static QState Export_initial(ExportAO *me, void const *par);
static QState Export_idle(ExportAO *me, QEvt const *e);
static QState Export_streaming(ExportAO *me, QEvt const *e);

void Export_ctor(void) {
  QActive_ctor(&l_export.super, Q_STATE_CAST(&Export_initial));
  QTimeEvt_ctorX(&l_export.timeout_te, &l_export.super, EXP_TIMEOUT_SIG, 0U);
}

static QState Export_initial(ExportAO *me, void const *par) {
  Q_UNUSED_PAR(par);
  return Q_TRAN(&Export_idle);
}

static QState Export_idle(ExportAO *me, QEvt const *e) {
  switch (e->sig) {
  case EXP_START_SIG: {
    ExpStartEvt const *ex = Q_EVT_CAST(ExpStartEvt);
    me->snap = ex->snap;
    me->seq = ex->seq;
    me->row = 0U;
    me->t0_us = bsp_now_us();
    post_simple_reply(&me->super, RPL_EXP_BEGIN, (uint8_t)me->snap.mode,
                      me->snap.specimen_id, me->snap.dose_pms);
    QTimeEvt_armX(&me->timeout_te,
                  MS_TICKS(ex->short_timeout ? 15U : 1500U), 0U);
    QACTIVE_POST(&me->super, &s_expChunkEvt, &me->super);
    return Q_TRAN(&Export_streaming);
  }
  default:
    return Q_SUPER(&QHsm_top);
  }
}

static QState Export_streaming(ExportAO *me, QEvt const *e) {
  switch (e->sig) {
  case Q_EXIT_SIG:
    (void)QTimeEvt_disarm(&me->timeout_te);
    return Q_HANDLED();
  case EXP_CHUNK_SIG: {
#ifdef TEST_STACK_OVERFLOW
    volatile uint8_t overflow_pad[180];
    for (unsigned i = 0U; i < sizeof(overflow_pad); i++)
      overflow_pad[i] = (uint8_t)i;
#endif
    ReplyEvt *r = Q_NEW_X(ReplyEvt, 2U, REPLY_SIG);
    if (r) {
      r->kind = RPL_EXP_ROW;
      r->aux = me->row;
      r->val16 = me->snap.last_rel;
      r->temp_dc = me->snap.temp_dc;
      r->a = me->snap.specimen_id;
      r->b = me->snap.dose_pms;
      r->c = me->snap.valid_ms;
      r->d = me->seq;
      (void)QACTIVE_POST_X(AO_Console, &r->super, 1U, &me->super);
    }
    me->row++;
#ifdef QP_DIAG_LONG_RTC
    /* Deliberate violation (§9.3 #3): monolithic loop in one RTC step */
    while (me->row < 32U) {
      bsp_busy_us(6000U);
      me->row++;
    }
#endif
    if (me->row < 32U) {
      QACTIVE_POST(&me->super, &s_expChunkEvt, &me->super);
      return Q_HANDLED();
    }
    uint32_t dur = bsp_now_us() - me->t0_us;
    bsp_stat_add(STAT_EXPORT, dur);
    post_simple_reply(&me->super, RPL_EXP_END, 0U, dur, 0U);
    return Q_TRAN(&Export_idle);
  }
  case EXP_TIMEOUT_SIG:
    /* Timeout aborts streaming and posts late EXP_DONE to test Controller HSM (§9.3 #6) */
    QACTIVE_POST(AO_Controller, &s_expDoneEvt, &me->super);
    return Q_TRAN(&Export_idle);
  default:
    return Q_SUPER(&QHsm_top);
  }
}

/* =========================================================================
 * 6. AO_Console (Priority 3 — sole owner of UART TX & command dispatcher)
 *    States: ready (1-state owner as recommended in §7.2)
 * ========================================================================= */
typedef struct {
  QActive super;
  uint32_t lost_lines;
} ConsoleAO;

static ConsoleAO l_console;
QActive * const AO_Console = &l_console.super;

static QState Console_initial(ConsoleAO *me, void const *par);
static QState Console_ready(ConsoleAO *me, QEvt const *e);

void Console_ctor(void) {
  QActive_ctor(&l_console.super, Q_STATE_CAST(&Console_initial));
  l_console.lost_lines = 0U;
}

static QState Console_initial(ConsoleAO *me, void const *par) {
  Q_UNUSED_PAR(par);
  return Q_TRAN(&Console_ready);
}

static QState Console_ready(ConsoleAO *me, QEvt const *e) {
  switch (e->sig) {
  case LINE_SIG: {
    LineEvt const *le = Q_EVT_CAST(LineEvt);
    uint32_t t0 = bsp_now_us();
    uint32_t clat = t0 - le->rx_us;
    bsp_stat_add(STAT_CMD_LAT, clat);
    char const *cmd = le->text;

    if (strcmp(cmd, "PING") == 0) {
      bsp_uart_print("PONG t_us=%lu lat_us=%lu\r\n", (unsigned long)bsp_now_us(),
                     (unsigned long)clat);
    } else if (strcmp(cmd, "STATUS") == 0) {
      QACTIVE_POST(AO_Controller, &s_statusEvt, &me->super);
    } else if (strcmp(cmd, "OPEN") == 0) {
      QACTIVE_POST(AO_Controller, &s_openEvt, &me->super);
    } else if (strcmp(cmd, "CLOSE") == 0) {
      QACTIVE_POST(AO_Controller, &s_closeEvt, &me->super);
    } else if (strcmp(cmd, "PAUSE") == 0) {
      QACTIVE_POST(AO_Controller, &s_pauseEvt, &me->super);
    } else if (strcmp(cmd, "RESUME") == 0) {
      QACTIVE_POST(AO_Controller, &s_resumeEvt, &me->super);
    } else if (strcmp(cmd, "RESET") == 0) {
      QACTIVE_POST(AO_Controller, &s_resetEvt, &me->super);
    } else if (strcmp(cmd, "EXPORT") == 0) {
      QACTIVE_POST(AO_Controller, &s_exportEvt, &me->super);
    } else if (strcmp(cmd, "UNEXP_EVT") == 0) {
      QACTIVE_POST(AO_Controller, &s_expShortEvt, &me->super);
    } else if (strcmp(cmd, "LAST") == 0) {
      StoreState const *st = bsp_store_state();
      bsp_uart_print("LAST ok=%u slot=%u dmg=%u seq=%lu id=%lu dose=%lu "
                     "valid=%lu skip=%lu tmin=%d tmax=%d flags=%u\r\n",
                     st->has_valid ? 1U : 0U, (unsigned)st->active_slot,
                     (unsigned)st->damaged_slots, (unsigned long)st->last.seq,
                     (unsigned long)st->last.specimen_id,
                     (unsigned long)st->last.dose_permille_ms,
                     (unsigned long)st->last.valid_ms,
                     (unsigned long)st->last.skip_ms, (int)st->last.temp_min_dc,
                     (int)st->last.temp_max_dc, (unsigned)st->last.flags);
    } else if (strcmp(cmd, "STATS") == 0) {
      bsp_print_stats();
    } else if (strcmp(cmd, "MEM") == 0 || strcmp(cmd, "TASKS") == 0 ||
               strcmp(cmd, "STACK") == 0) {
      bsp_print_tasks_mem();
    } else if (strcmp(cmd, "QSTAT") == 0) {
      bsp_print_qstat(Logger_defer_min_free(), me->lost_lines,
                      Logger_lost_count());
    } else if (strcmp(cmd, "RSTSTAT") == 0) {
      bsp_stats_reset();
      bsp_uart_print("OK RSTSTAT\r\n");
    } else if (strcmp(cmd, "TRACEPINS") == 0) {
      bsp_toggle_trace_pins();
    } else if (strcmp(cmd, "PI_QPC") == 0) {
      QACTIVE_POST(AO_Logger, &s_piEvt, &me->super);
    } else if (strcmp(cmd, "STARVE") == 0) {
      QACTIVE_POST(AO_Sensor, &s_starveEvt, &me->super);
    } else if (strcmp(cmd, "QFLOOD") == 0) {
      QACTIVE_POST(AO_Logger, &s_qfloodEvt, &me->super);
    } else if (strcmp(cmd, "QOVERFLOW_X") == 0) {
      bsp_diag_qflood_isr_test(false);
    } else if (strcmp(cmd, "QOVERFLOW") == 0) {
      bsp_diag_qflood_isr_test(true);
    } else if (strcmp(cmd, "BUS_FAULT_ON") == 0) {
      bsp_diag_bus_fault_inject(true);
      bsp_uart_print("OK BUS_FAULT=1\r\n");
    } else if (strcmp(cmd, "BUS_FAULT_OFF") == 0) {
      bsp_diag_bus_fault_inject(false);
      bsp_uart_print("OK BUS_FAULT=0\r\n");
    } else {
      bsp_inc_bad_cmd();
      bsp_uart_print("ERR unknown\r\n");
    }
    bsp_stat_add(STAT_CMD, bsp_now_us() - t0);
    return Q_HANDLED();
  }
  case REPLY_SIG: {
    ReplyEvt const *r = Q_EVT_CAST(ReplyEvt);
    switch (r->kind) {
    case RPL_STATUS:
      bsp_uart_print(
          "STATUS mode=%s id=%lu dose=%lu rem=%lu valid=%lu skip=%lu rel=%u "
          "temp=%d tmin=%d tmax=%d tok=%u berr=%u led=%u seq=%lu t_us=%lu\r\n",
          lux_mode_str((LuxMode)(r->aux & 3U)), (unsigned long)r->a,
          (unsigned long)r->b,
          (unsigned long)(r->b >= LUX_BUDGET_PMS ? 0U : LUX_BUDGET_PMS - r->b),
          (unsigned long)r->c, (unsigned long)r->d, (unsigned)r->val16,
          (int)r->temp_dc, (int)r->tmin_dc, (int)r->tmax_dc,
          (r->aux & 4U) ? 1U : 0U, (unsigned)(r->aux >> 4),
          (r->aux & 8U) ? 1U : 0U, (unsigned long)bsp_store_state()->last.seq,
          (unsigned long)bsp_now_us());
      break;
    case RPL_HB:
      bsp_uart_print("HB ms=%lu mode=%s id=%lu dose=%lu valid=%lu skip=%lu "
                     "rel=%u temp=%d err=%u seq=%lu ore=%lu\r\n",
                     (unsigned long)bsp_now_ms(),
                     lux_mode_str((LuxMode)(r->aux & 3U)), (unsigned long)r->a,
                     (unsigned long)r->b, (unsigned long)r->c,
                     (unsigned long)r->d, (unsigned)r->val16, (int)r->temp_dc,
                     (unsigned)(r->aux >> 4),
                     (unsigned long)bsp_store_state()->last.seq,
                     (unsigned long)bsp_uart_ore());
      break;
    case RPL_OK_OPEN:
      bsp_uart_print("OK OPEN id=%lu\r\n", (unsigned long)r->a);
      break;
    case RPL_OK_CLOSE:
      bsp_uart_print("OK CLOSE id=%lu dose=%lu commit=0 seq=%lu\r\n",
                     (unsigned long)r->a, (unsigned long)r->b,
                     (unsigned long)bsp_store_state()->last.seq);
      break;
    case RPL_OK_SIMPLE:
      bsp_uart_print("OK code=%u\r\n", (unsigned)r->aux);
      break;
    case RPL_ERR:
      bsp_uart_print("ERR state\r\n");
      break;
    case RPL_EVT_OPEN:
      bsp_uart_print("EVT t_us=%lu name=btn_open id=%lu lat_us=%lu\r\n",
                     (unsigned long)bsp_now_us(), (unsigned long)r->a,
                     (unsigned long)r->b);
      break;
    case RPL_EVT_CLOSE:
      bsp_uart_print("EVT t_us=%lu name=btn_close id=%lu lat_us=%lu seq=%u\r\n",
                     (unsigned long)bsp_now_us(), (unsigned long)r->a,
                     (unsigned long)r->b, (unsigned)r->aux);
      break;
    case RPL_EVT_BUDGET:
      bsp_uart_print("EVT t_us=%lu name=budget_hit id=%lu dose=%lu\r\n",
                     (unsigned long)bsp_now_us(), (unsigned long)r->a,
                     (unsigned long)r->b);
      break;
    case RPL_EXP_BEGIN:
      bsp_uart_print("EXPORT_BEGIN id=%lu mode=%s dose=%lu\r\n",
                     (unsigned long)r->a, lux_mode_str((LuxMode)(r->aux & 3U)),
                     (unsigned long)r->b);
      break;
    case RPL_EXP_ROW:
      bsp_uart_print("EXP row=%02u id=%lu dose=%lu valid=%lu rel=%u temp=%d "
                     "seq=%lu t=%lu\r\n",
                     (unsigned)r->aux, (unsigned long)r->a, (unsigned long)r->b,
                     (unsigned long)r->c, (unsigned)r->val16, (int)r->temp_dc,
                     (unsigned long)r->d, (unsigned long)bsp_now_us());
      break;
    case RPL_EXP_END:
      bsp_uart_print("EXPORT_END dur_us=%lu\r\n", (unsigned long)r->a);
      break;
    case RPL_PI_RES:
      bsp_uart_print("PI_RESULT kind=%s wait_us=%lu\r\n",
                     r->aux ? "mutex" : "ao_owner", (unsigned long)r->a);
      break;
    case RPL_QFLOOD:
      bsp_uart_print("QFLOOD sent=%lu lost=%lu\r\n", (unsigned long)r->a,
                     (unsigned long)r->b);
      break;
    case RPL_UNEXP:
      bsp_uart_print("UNEXP_IGNORED count=%u\r\n", (unsigned)r->aux);
      break;
    default:
      break;
    }
    return Q_HANDLED();
  }
  default:
    return Q_SUPER(&QHsm_top);
  }
}

/* Helper pointer to static BUTTON event for BSP EXTI ISR */
QEvt const *ao_button_evt(void) { return &s_btnEvt; }
