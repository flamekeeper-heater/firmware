/* The safety MCU's side of the link: see safety.h. */
#include "safety.h"

#include <string.h>

/* One "not known" temperature everywhere: the CO module and the link use their own names for it. */
typedef char unknown_temps_agree[CO_UNKNOWN_TEMP == UNKNOWN_TEMP && LINK_UNKNOWN_I16 == UNKNOWN_TEMP ? 1 : -1];

/* The parameters the link lists: the table without its factory values (read-only, such as CO
 * sensor fitted, CO-1). The apps see the CO sensor in the telemetry, not as a setting. GET by id
 * still reads every entry. */
static size_t listed_count(void) {
  size_t n = 0;
  for (size_t i = 0; i < PARAM_COUNT; i++)
    n += (PARAM_TABLE[i].flags & PARAM_FLAG_READ_ONLY) ? 0 : 1;
  return n;
}

/* The table entry of the index-th listed parameter; NULL past the end. */
static const param_def *listed_at(uint8_t index) {
  for (size_t i = 0; i < PARAM_COUNT; i++) {
    if (PARAM_TABLE[i].flags & PARAM_FLAG_READ_ONLY)
      continue;
    if (index-- == 0)
      return &PARAM_TABLE[i];
  }
  return NULL;
}

static void on_info(void *ctx, link_info *out) {
  safety *s = (safety *) ctx;
  out->kind = LINK_KIND_STM32;
  out->capabilities = SAFETY_CAPABILITIES;
  out->param_count = (uint8_t) listed_count();
  out->reset_reason = s->reset_reason;
  out->checks = (uint8_t) (s->checks | (s->params_default ? LINK_CHECK_PARAMS_DEFAULT : 0u));
  out->self_test_failed = s->power_up_failed;
  out->self_test_peak_ma = s->power_up_peak_ma;
#ifdef SAFETY_BENCH
  /* Version 0.0.0, which no release has: the board's updater compares only the version, so it
     replaces this image with its own once the heater is off and cold. */
  memset(out->version, 0, sizeof out->version);
  strncpy(out->text, "Flamekeeper bring-up " SAFETY_VERSION_TEXT, LINK_TEXT_MAX); /* not for a heater in use */
#else
  out->version[0] = SAFETY_VERSION_MAJOR;
  out->version[1] = SAFETY_VERSION_MINOR;
  out->version[2] = SAFETY_VERSION_PATCH;
  strncpy(out->text, "Flamekeeper safety " SAFETY_VERSION_TEXT, LINK_TEXT_MAX);
#endif
  out->text[LINK_TEXT_MAX] = 0;
}

static int starts_refused(const safety *s) {
  return s->no_starts || (s->latch_test != LINK_LATCH_NONE && s->latch_test != LINK_LATCH_PASSED) || s->esp_updating || s->checks != 0 || !s->chk.power_up_done;
}

static void fill_status(safety *s, link_status *o) {
  const burn *b = &s->burn;
  o->state = burn_state(b);
  o->detail = b->step;
  o->fault = b->fault;
  o->fault_detail = b->why;
  o->flags = 0;
  if (b->fault_latched)
    o->flags |= LINK_STATUS_FAULT_LATCHED;
  if (s->in.supply_cv >= SUPPLY_PRESENT_CV)
    o->flags |= LINK_STATUS_SUPPLY_PRESENT;
  if (s->in.overheat_latch)
    o->flags |= LINK_STATUS_OVERHEAT_TRIPPED;
  if (b->why == BURN_WHY_DEADMAN)
    o->flags |= LINK_STATUS_DEADMAN_STOP;
  if (starts_refused(s))
    o->flags |= LINK_STATUS_NO_STARTS;
  if (s->params.staged_mask)
    o->flags |= LINK_STATUS_PARAMS_STAGED;
  if (s->plug_warning)
    o->flags |= LINK_STATUS_PLUG_WARNING;
  o->start_ack = s->gate.last;
  o->start_result = s->start_result;
  o->power = burn_power_pct(b);
  o->heat_exchanger = s->in.hx_c10;
  o->supply = s->in.supply_cv;
  o->fan_rpm = s->in.fan_rpm;
  o->pump = b->out.pump_cHz;
  o->glow_w = b->out.glow_w < s->glow_limit_w ? b->out.glow_w : s->glow_limit_w; /* PWR-2 */
  o->prime_left_s = burn_prime_left_s(b, s->now);
  o->run_time_s = s->run_time_s;
  o->log_seq = faultlog_newest_seq(&s->log);
  o->power_reason = b->power_reason;
  o->overheat_trim = b->overheat_trim;
  o->fuel_trim = b->fuel_trim_applied;
}

/* ---------------------------------------------------------------- the check up (CHK-5) */

static void checkup_begin(safety *s) {
  link_checkup *k = &s->checkup;
  memset(k, 0, sizeof(*k));
  k->step = k->at = LINK_CHECKUP_SELF_TEST;
  k->plug_verdict = LINK_UNKNOWN_U8;
  k->fan_min_target = k->fan_min_rpm = k->fan_max_target = k->fan_max_rpm = LINK_UNKNOWN_U16;
  k->fan_max_ca = k->plug_mohm = k->glow_cv = k->glow_ca = k->stroke_ma = LINK_UNKNOWN_U16;
  k->rise_ma = s->pump.p.rise_ma;
  k->supply_min_cv = s->in.supply_cv;
  k->hx_c10 = s->in.hx_c10;
  k->board_c10 = s->in.board_c10;
  s->checkup_on = 1;
  memset(s->checkup_rpm_sum, 0, sizeof(s->checkup_rpm_sum));
  memset(s->checkup_rpm_n, 0, sizeof(s->checkup_rpm_n));
}

static uint8_t checkup_wire_step(uint8_t step) {
  switch (step) {
    case BURN_STEP_PRE_CHECK: return LINK_CHECKUP_SELF_TEST;
    case BURN_STEP_CHECK_FAN: return LINK_CHECKUP_FAN;
    case BURN_STEP_CHECK_GLOW: return LINK_CHECKUP_GLOW;
    case BURN_STEP_CHECK_SWEEP: return LINK_CHECKUP_SWEEP;
    case BURN_STEP_CHECK_PUMP: return LINK_CHECKUP_PUMP;
    case BURN_STEP_CHECK_PURGE: return LINK_CHECKUP_PURGE;
    default: return LINK_CHECKUP_NONE;
  }
}

static uint16_t checkup_mean(const safety *s, int i) {
  return s->checkup_rpm_n[i] ? (uint16_t) (s->checkup_rpm_sum[i] / s->checkup_rpm_n[i]) : LINK_UNKNOWN_U16;
}

/* After each pass of the sequencer: the readings of the step that runs, and the end. A stop from the
 * link comes between passes, thus the end is found here from the step the record shows. */
static void checkup_note(safety *s, uint32_t now) {
  link_checkup *k = &s->checkup;
  const burn *b = &s->burn;
  uint8_t was = k->step, is = checkup_wire_step(b->step);
  uint32_t in_step = since(now, b->step_ms);
  if (s->in.supply_cv < k->supply_min_cv)
    k->supply_min_cv = s->in.supply_cv;
  if (was == LINK_CHECKUP_SELF_TEST && is != LINK_CHECKUP_SELF_TEST)
    k->self_test_failed = s->chk.failed;
  if (is == LINK_CHECKUP_GLOW && s->detail.glow_a != 0 && s->detail.glow_a != LINK_UNKNOWN_U16)
    k->glow_cv = s->detail.glow_v, k->glow_ca = s->detail.glow_a; /* the last pulse */
  if (is == LINK_CHECKUP_SWEEP) {
    /* CHK-2: the mean of the end of each hold. */
    uint32_t max_end = 2u * CHECKUP_HOLD_MS + CHECKUP_SWEEP_MS;
    int i = in_step >= CHECKUP_HOLD_MS - CHECKUP_MEAN_MS && in_step < CHECKUP_HOLD_MS ? 0
            : in_step >= max_end - CHECKUP_MEAN_MS                                    ? 1
                                                                                      : -1;
    if (i >= 0) {
      s->checkup_rpm_sum[i] += s->in.fan_rpm;
      s->checkup_rpm_n[i]++;
      if (i == 1)
        k->fan_max_ca = s->detail.fan_a;
    }
    k->fan_min_target = b->p.fan_min_rpm, k->fan_min_rpm = checkup_mean(s, 0);
    k->fan_max_target = b->p.fan_max_rpm, k->fan_max_rpm = checkup_mean(s, 1);
  }
  if (is == LINK_CHECKUP_PUMP && was != LINK_CHECKUP_PUMP)
    s->checkup_strokes = s->pump.strokes;
  if (was == LINK_CHECKUP_PUMP && is != LINK_CHECKUP_PUMP) {
    k->strokes = (uint8_t) (s->pump.strokes - s->checkup_strokes);
    k->stroke_ma = k->strokes ? s->pump.end_ma : LINK_UNKNOWN_U16;
  }
  if (is == LINK_CHECKUP_PURGE && was != LINK_CHECKUP_PURGE)
    s->checkup_purge_ms = now;
  if (is != LINK_CHECKUP_NONE) {
    k->step = k->at = is;
    return;
  }
  /* The end: done after the whole purge, else ended by a stop (no fault) or a fault. */
  s->checkup_on = 0;
  if (was == LINK_CHECKUP_PURGE && b->fault == BURN_FAULT_NONE && since(now, s->checkup_purge_ms) >= CHECKUP_PURGE_MS) {
    k->step = LINK_CHECKUP_DONE;
    return;
  }
  k->step = LINK_CHECKUP_ENDED;
  k->fault = b->fault;
  k->why = b->why;
}

static void on_checkup(void *ctx, link_checkup *out) { *out = ((safety *) ctx)->checkup; }

static void on_poll(void *ctx, const link_desired *want, link_status *out) {
  safety *s = (safety *) ctx;
  burn *b = &s->burn;
  uint8_t step = b->step;
  /* Only an accepted POLL is a sign of life (the dead-man). A client that does not get the replies
   * sends only HELLO, and HELLO must not keep a run that the client cannot stop. */
  link_deadman_feed(&s->deadman, s->now);
  s->esp_updating = (want->flags & LINK_WANT_UPDATING) != 0;

  if (link_start_gate_check(&s->gate, want->start, want->mode)) {
    /* A new start number counts as handled in all cases, so a refused start gets no second try. */
    uint32_t cap_a2s = glow_bucket_cap_a2s(&s->glow);
    uint32_t free_a2s = glow_bucket_a2s(&s->glow) < cap_a2s ? cap_a2s - glow_bucket_a2s(&s->glow) : 0;
    if (starts_refused(s)) {
      s->start_result = LINK_BUSY;
      if (burn_is_off(b) && !b->fault_latched) /* the reason that Status shows */
        b->fault = BURN_FAULT_NONE, b->why = BURN_WHY_NO_STARTS;
    } else if ((want->mode == LINK_MODE_HEAT || want->mode == LINK_MODE_CHECKUP) &&
             free_a2s * 100u < cap_a2s * SAFETY_GLOW_START_FREE_PERCENT) {
      s->start_result = LINK_BUSY; /* the glow stage still needs time to cool */
      if (burn_is_off(b) && !b->fault_latched) /* the reason that Status shows, as burn_start sets it */
        b->fault = BURN_FAULT_NONE, b->why = BURN_WHY_GLOW_COOLING;
    } else {
      s->start_result = (uint8_t) burn_start(b, want->mode, want->power, s->now, &s->in);
      if (s->start_result == LINK_OK) {
        pump_new_run(&s->pump); /* a new run: the high side gets its one re-arm again */
        /* Record the plug's cold state now, before any glow of this start. */
        plug_begin(&s->plug, s->now, s->in.hx_c10, s->in.board_c10);
        s->plug_judged = 0;
        s->plug_refused = 0;
        s->plug_warning = 0;
        if (want->mode == LINK_MODE_CHECKUP)
          checkup_begin(s);
      }
    }
  }
  if (want->mode == LINK_MODE_OFF) {
    if (burn_active(b))
      burn_stop(b, BURN_WHY_ASKED, s->now);
  } else {
    burn_set_power(b, want->power);
  }
  burn_set_fuel_trim(b, want->fuel_trim);
  burn_set_fan_trim(b, want->fan_trim);
  faultlog_note(&s->log, s->now, b->fault, b->why, step, &s->in); /* a refused start */
  fill_status(s, out);
}

static void on_detail(void *ctx, link_detail *out) {
  safety *s = (safety *) ctx;
  const co_alarm *c = &s->co;
  *out = s->detail;
  out->pump_fault = s->pump.fault;
  out->pump_end_ma = s->pump.end_ma;
  out->pump_mid_ma = s->pump.mid_ma;
  out->pump_decay_ma = s->pump.decay_ma;
  out->pump_low_strokes = s->pump.low_strokes;
  out->pump_low_v = s->pump.low_v_cv;
  out->glow_w = s->glow_w;
  out->fan_target = s->fan.target == 0xFFFFu ? LINK_UNKNOWN_U16 : s->fan.target;
  out->co_state = c->state;
  if (c->check_try) {
    out->co_check_try = c->check_try;
    out->co_check_passed = c->check_passed;
    out->co_check_before = c->check_shown_before;
    out->co_check_after = c->check_adc_after;
    out->co_check_board = c->check_c10;
    out->co_check_recover = c->check_recover;
  }
  out->co_ppm = s->co_shown_n ? (uint16_t) ((s->co_shown_sum + s->co_shown_n / 2u) / s->co_shown_n)
                               : LINK_UNKNOWN_U16;
}

/* ---------------------------------------------------------------- the CO alarm */

/* The table's parameters take effect: the sequencer uses them. Only the CO-fitted parameter tells
 * whether the sensor is there (CO-1). A change (heater off only) starts the alarm again. */
static void take_params(safety *s) {
  burn_set_params(&s->burn, &s->params.live);
  s->fan.p.ff_pct = s->burn.p.fan_ramp_pct;
  s->chk.p.rearm_max_c10 = s->burn.p.overheat_derate_c10; /* OVH-2: the latch re-arms below Overheat derate */
  co_set_fitted(&s->co, s->burn.p.co_fitted);
}

void safety_co_step(safety *s, uint32_t now, uint16_t adc, int16_t board_c10) {
  const co_alarm *c = &s->co;
  co_step(&s->co, now, adc, board_c10);
  /* CO-10: the shown ppm averages the last 30 readings. With no reading the mean starts again. */
  uint16_t ppm = LINK_UNKNOWN_U16;
  if (c->state == CO_LEARNING || c->state == CO_OK || c->state == CO_ALARM || c->state == CO_TOO_COLD) {
    if (c->ppm != CO_UNKNOWN_PPM)
      ppm = c->ppm;
    else if (c->ratio != 0xFFFFu)
      ppm = 0; /* cleaner than the end of the curve (about 25 ppm): no CO that it can see */
  }
  if (ppm == LINK_UNKNOWN_U16) {
    s->co_shown_n = 0, s->co_shown_sum = 0, s->co_shown_at = 0;
    return;
  }
  if (s->co_shown_n == SAFETY_CO_SHOWN_S)
    s->co_shown_sum -= s->co_shown[s->co_shown_at];
  else
    s->co_shown_n++;
  s->co_shown[s->co_shown_at] = ppm;
  s->co_shown_sum += ppm;
  s->co_shown_at = (uint8_t) ((s->co_shown_at + 1u) % SAFETY_CO_SHOWN_S);
}

void safety_load_co_r0(safety *s, uint32_t r0_ohm) {
  s->co_r0_saved = r0_ohm;
  co_load_r0(&s->co, r0_ohm);
}

uint32_t safety_co_r0_to_save(const safety *s) {
  const co_alarm *c = &s->co;
  uint32_t r0 = c->r0, old = s->co_r0_saved;
  if (c->state != CO_OK || r0 == 0) /* learnt, warm enough, no alarm or fault */
    return 0;
  if (old == 0)
    return r0;
  uint32_t diff = r0 > old ? r0 - old : old - r0;
  if (diff < old / 16u || (uint32_t) (s->now - s->co_r0_saved_ms) < SAFETY_CO_R0_SAVE_MIN_MS)
    return 0;
  return r0;
}

void safety_co_r0_saved(safety *s, uint32_t r0_ohm) {
  s->co_r0_saved = r0_ohm;
  s->co_r0_saved_ms = s->now;
}

/* ---------------------------------------------------------------- parameters */

static int on_param_describe(void *ctx, uint8_t index, link_param_desc *out) {
  (void) ctx;
  const param_def *d = listed_at(index);
  if (d == NULL)
    return LINK_OUT_OF_RANGE;
  burn_params defaults;
  burn_params_default(&defaults);
  out->index = index;
  out->count = (uint8_t) listed_count();
  out->id = d->id;
  out->flags = (uint8_t) (d->flags | LINK_PARAM_HAS_DEFAULT);
  out->unit = d->unit;
  out->decimals = d->decimals;
  out->min = d->min, out->max = d->max, out->step = d->step;
  out->group = d->group;
  out->level = d->level;
  out->def = params_read_field(&defaults, d);
  strncpy(out->name, d->name, LINK_PARAM_NAME_MAX);
  out->name[LINK_PARAM_NAME_MAX] = 0;
  return LINK_OK;
}

static int on_param_get(void *ctx, uint16_t id, link_param_value *out) {
  safety *s = (safety *) ctx;
  const param_def *d = params_find(id);
  if (d == NULL)
    return LINK_OUT_OF_RANGE;
  size_t i = (size_t) (d - PARAM_TABLE);
  out->id = id;
  out->value = params_value(&s->params, i);
  out->flags = LINK_PARAM_KNOWN;
  out->staged = out->value;
  if (s->params.staged_mask & (1u << i)) {
    out->flags |= LINK_PARAM_STAGED;
    out->staged = params_staged(&s->params, i);
  }
  return LINK_OK;
}

/* Over the link, the MCU never writes a factory value (read-only, CO-1). The bring-up console does. */
static int on_param_set(void *ctx, uint16_t id, int32_t value) {
  const param_def *d = params_find(id);
  if (d != NULL && (d->flags & PARAM_FLAG_READ_ONLY))
    return LINK_REFUSED;
  return params_set(&((safety *) ctx)->params, id, value);
}

/* The sequencer takes new parameters only while the heater is off. */
static int heater_off(const safety *s) { return burn_is_off(&s->burn); }

/* FAN-13: every row with the heater off; the rows without the off flag while it runs, runs fan only
 * or primes; none while it starts or stops. */
static int params_now(const safety *s) {
  uint8_t step = s->burn.step;
  return heater_off(s)                                                                       ? PARAM_NOW_ALL
         : step == BURN_STEP_RUNNING || step == BURN_STEP_FAN_ONLY || step == BURN_STEP_PRIMING ? PARAM_NOW_LIVE
                                                                                             : PARAM_NOW_NONE;
}

/* 1 when the staged changes mark a fitted CO sensor as not fitted. */
static int co_unfit_staged(const safety *s) {
  for (size_t i = 0; i < PARAM_COUNT; i++)
    if (PARAM_TABLE[i].offset == offsetof(burn_params, co_fitted))
      return (s->params.staged_mask & (1u << i)) && params_staged(&s->params, i) == 0 && s->burn.p.co_fitted;
  return 0;
}

static int on_param_apply(void *ctx, uint8_t save) {
  safety *s = (safety *) ctx;
  /* "Not fitted" starts the CO alarm again. The apply refuses it while the alarm is on, because a
   * latched alarm then clears without its minute of clean air. The change stays staged. A sensor
   * fault can clear this way: a board without the sensor shows a sensor fault until the parameter
   * is set (CO-1). */
  if (s->co.alarm && co_unfit_staged(s))
    return LINK_REFUSED;
  int r = params_apply(&s->params, params_now(s), save);
  if (r == LINK_OK)
    take_params(s);
  if (r == LINK_OK && save)
    s->params_default = 0; /* the values that run are saved */
  return r;
}

static int on_param_discard(void *ctx) {
  params_discard(&((safety *) ctx)->params);
  return LINK_OK;
}

static int on_param_defaults(void *ctx) {
  safety *s = (safety *) ctx;
  if (!heater_off(s))
    return LINK_NOT_OFF;
  params_defaults(&s->params);
  take_params(s);
  return LINK_OK;
}

#ifdef SAFETY_BENCH
int safety_bench_tune(safety *s, const param_def *d, int32_t value) {
  if (!heater_off(s))
    return LINK_NOT_OFF;
  params_write_field(&s->params.live, d, value);
  take_params(s);
  return LINK_OK;
}
#endif

static int on_glow_new_plug(void *ctx) {
  safety *s = (safety *) ctx;
  plug_new_plug(&s->plug);
  s->plug_warning = 0;
  return LINK_OK;
}

static int on_param_help(void *ctx, uint16_t id, const char **text) {
  (void) ctx;
  const param_def *d = params_find(id);
  if (d == NULL)
    return LINK_OUT_OF_RANGE;
  *text = d->help;
  return LINK_OK;
}

void safety_load_plug(safety *s, const uint8_t *image, size_t len) { plug_unpack(&s->plug, image, len); }

void safety_load_params(safety *s, const uint8_t *image, size_t len) {
  /* At boot, before any start. After a reset with a hot heat exchanger, the sequencer can already
   * be in its cooldown. It then also uses the saved values. */
  int r = params_unpack(&s->params, image, len);
  s->params_default = r != PARAMS_LOADED;
  if (r != PARAMS_REJECTED)
    take_params(s);
}

/* ---------------------------------------------------------------- faults */

/* The monitor's fault as the sequencer's why (0: none). */
static uint8_t mcu_why(const monitor *m) {
  switch (m->fault) {
    case MONITOR_VDDA_HIGH: return BURN_WHY_VDDA_HIGH;
    case MONITOR_VDDA_LOW: return BURN_WHY_VDDA_LOW;
    case MONITOR_TICK: return BURN_WHY_TICK;
    default: return 0;
  }
}

void safety_vdda(safety *s, uint32_t now, uint16_t vdda_mv) { monitor_vdda(&s->mon, now, vdda_mv); }

void safety_clock_check(safety *s, uint32_t now, uint32_t count) { monitor_clock(&s->mon, now, count); }

static int on_fault_reset(void *ctx) {
  safety *s = (safety *) ctx;
  /* The CO alarm's latches first. An alarm clears after a minute of clean air. A sensor fault
   * (CO-2: an alert only, it stops nothing) clears when the reading is plausible, and its heater
   * check runs again. */
  int co_sensor_cleared = s->co.fault;
  if (s->co.alarm || s->co.fault)
    (void) co_reset(&s->co, s->now);
  co_sensor_cleared = co_sensor_cleared && !s->co.fault;
  /* The MCU's own supply or tick: when its cause is gone. */
  if (s->mon.fault != MONITOR_OK)
    (void) monitor_clear(&s->mon);
  /* A user reset also clears the stages' own faults, if the burn accepts the reset. */
  burn_inputs in = s->in;
  const uint8_t was_latched = s->burn.fault_latched;
  in.mcu_fault = mcu_why(&s->mon);
  in.co_alarm = s->co.alarm;
  in.glow_fault = 0;
  in.fan_fault = 0;
  in.pump_fault = 0;
  int r = burn_fault_reset(&s->burn, &in);
  if (r == LINK_OK && was_latched) {
    if (s->glow.fault != GLOW_FAULT_NONE)
      glow_clear_fault(&s->glow); /* the heat budget stays as used (GLW-21) */
    if (s->fan.fault != FAN_FAULT_NONE)
      fan_clear_fault(&s->fan, s->now);
    if (s->pump.fault != PUMP_FAULT_NONE)
      pump_clear_fault(&s->pump);
    s->in.glow_fault = 0;
    s->in.fan_fault = 0;
    s->in.pump_fault = 0;
    s->in.co_alarm = 0;
    s->in.mcu_fault = 0;
  }
  /* The fault that the reset cleared can come back at once: that makes a new entry. */
  faultlog_note(&s->log, s->now, s->burn.fault, s->burn.why, s->burn.step, &s->in);
  /* A reset that cleared only the CO sensor fault, with no fault latched, did its work. */
  return co_sensor_cleared && !s->burn.fault_latched ? LINK_OK : r;
}

/* ---------------------------------------------------------------- the fault log */

static uint8_t on_fault_log(void *ctx, uint8_t from, link_fault_entry *out, uint8_t *total) {
  safety *s = (safety *) ctx;
  *total = s->log.count;
  return faultlog_read(&s->log, from, out, LINK_FAULT_LOG_PAGE);
}

static int on_snapshot(void *ctx, uint8_t which, link_snapshot *out) {
  const safety *s = (const safety *) ctx;
  if (which > LINK_SNAPSHOT_TEST || s->snap[which].kind == 0)
    return LINK_OUT_OF_RANGE;
  *out = s->snap[which];
  return LINK_OK;
}

static int on_fault_log_clear(void *ctx) {
  faultlog_clear(&((safety *) ctx)->log);
  return LINK_OK;
}

void safety_log_reset(safety *s) { faultlog_reset(&s->log, s->reset_reason, s->burn.step, &s->in); }

/* OVH-18: from its start, only a pass or an MCU reset allows starts again. */
static int on_latch_test(void *ctx, int start, link_latch_test *out) {
  safety *s = (safety *) ctx;
  checks *c = &s->chk;
  int result = LINK_OK;
  if (start) {
    if (!burn_is_off(&s->burn))
      result = LINK_NOT_OFF;
    else if (starts_refused(s) || checks_busy(c))
      result = LINK_BUSY;
    else if (s->burn.fault_latched || !s->latch_armed || s->in.supply_cv < SUPPLY_PRESENT_CV)
      result = LINK_REFUSED;
    if (result == LINK_OK) {
      s->latch_test = s->latch_at = LINK_LATCH_ARMED;
      s->latch_failed = 0;
      checks_begin_latch(c, s->now);
    }
  }
  memset(out, 0, sizeof(*out));
  out->hold = c->hold;
  if (s->latch_test != LINK_LATCH_NONE) {
    out->at = s->latch_at;
    out->step = s->latch_test == LINK_LATCH_ARMED ? s->latch_at : s->latch_test;
    out->failed = s->latch_failed;
    out->armed_ma = c->armed_ma, out->armed_cv = c->armed_cv;
    out->stopped_cv = c->stopped_cv;
    out->tripped_ma = c->tripped_ma, out->tripped_cv = c->tripped_cv;
  }
  return result;
}

static int on_update_prepare(void *ctx, uint8_t *method) {
  safety *s = (safety *) ctx;
  const burn *b = &s->burn;
  /* Only with the heater off and cold (DESIGN.md): the MCU then refuses starts until it resets. */
  if (!burn_is_off(b))
    return LINK_NOT_OFF;
  if (s->in.hx_c10 == BURN_UNKNOWN_TEMP || s->in.hx_c10 >= b->p.cool_c10)
    return LINK_NOT_OFF;
  s->no_starts = 1;
  *method = 1; /* the STM32 ROM bootloader on this link */
  return LINK_OK;
}

void safety_init(safety *s, uint32_t now, const burn_inputs *in, uint8_t reset_reason, uint8_t checks) {
  memset(s, 0, sizeof(*s));
  s->now = now;
  s->in = *in;
  s->reset_reason = reset_reason;
  s->checks = checks;
  /* Every stage's own figures are its defaults; the sequencer's are the parameter table's. */
  union {
    plug_params plug;
    glow_params glow;
    fan_params fan;
    checks_params chk;
    pump_params pump;
    co_config co;
    monitor_params mon;
    budget_params budget;
  } d;
  plug_params_default(&d.plug);
  plug_init(&s->plug, &d.plug, now);
  glow_params_default(&d.glow);
  glow_init(&s->glow, &d.glow, now);
  fan_params_default(&d.fan);
  fan_init(&s->fan, &d.fan, now);
  checks_params_default(&d.chk);
  checks_init(&s->chk, &d.chk, now);
  pump_params_default(&d.pump);
  pump_init(&s->pump, &d.pump);
  monitor_params_default(&d.mon, SAFETY_CLOCK_HZ, SAFETY_CLOCK_WRAP);
  monitor_init(&s->mon, &d.mon, now);
  budget_params_default(&d.budget);
  budget_init(&s->budget, &d.budget, now);
  s->glow_limit_w = 0xFFFFu;
  s->glow_w_ms = now;
  params_init(&s->params);
  burn_init(&s->burn, &s->params.live, now, in);
  s->chk.p.rearm_max_c10 = s->burn.p.overheat_derate_c10; /* until the stored settings are taken */
  co_default_config(&d.co);
  d.co.fitted = s->params.live.co_fitted ? 1u : 0u;
  co_init(&s->co, &d.co);
  s->co_r0_saved_ms = now;
  link_parser_init(&s->parser, LINK_REQUEST);
  link_start_gate_init(&s->gate);
  link_deadman_init(&s->deadman);
  link_detail_unknown(&s->detail);
  s->mcu.ctx = s;
  s->mcu.info = on_info;
  s->mcu.poll = on_poll;
  s->mcu.detail = on_detail;
  s->mcu.fault_reset = on_fault_reset;
  s->mcu.update_prepare = on_update_prepare;
  s->mcu.param_describe = on_param_describe;
  s->mcu.param_get = on_param_get;
  s->mcu.param_set = on_param_set;
  s->mcu.param_apply = on_param_apply;
  s->mcu.param_discard = on_param_discard;
  s->mcu.param_defaults = on_param_defaults;
  s->mcu.param_help = on_param_help;
  s->mcu.glow_new_plug = on_glow_new_plug;
  s->mcu.fault_log = on_fault_log;
  s->mcu.fault_log_clear = on_fault_log_clear;
  s->mcu.snapshot = on_snapshot;
  s->mcu.checkup = on_checkup;
  s->mcu.latch_test = on_latch_test;
  faultlog_init(&s->log, now);
  s->mcu.client_major = &s->client_major;
}

size_t safety_receive(safety *s, uint8_t byte, uint32_t now, uint8_t *reply) {
  if (!link_parser_feed(&s->parser, byte))
    return 0;
  s->now = now;
  return link_server_handle(&s->mcu, s->parser.buf, reply);
}

void safety_step(safety *s, uint32_t now, const burn_inputs *in) {
  uint8_t step = s->burn.step;
  uint32_t dt = (uint32_t) (now - s->now);
  s->now = now;
  s->in = *in;
  if (in->supply_cv > LINK_SUPPLY_24V_ABOVE_CV)
    s->burn.supply_24v = s->glow.supply_24v = 1; /* GLW-1, GLW-21: the 24 V caps until the next reset */
  s->in.glow_fault = (uint8_t) (in->glow_fault || s->glow.fault != GLOW_FAULT_NONE);
  s->in.fan_fault = in->fan_fault ? in->fan_fault : s->fan.fault;
  s->in.precheck = s->precheck_result;
  s->in.pump_fault = in->pump_fault ? in->pump_fault : s->pump.fault;
  s->in.plug_refused = s->plug_refused;
  s->in.co_alarm = (uint8_t) (in->co_alarm || s->co.alarm);
  /* OVH-1: after every power-up, the latch reads tripped until the self-test re-arms it. Only a
   * fall after that is a hardware overheat trip. The latch test trips it on purpose (OVH-18). */
  s->in.overheat_latch = (uint8_t) (in->overheat_latch || (s->latch_was_armed && !s->latch_armed &&
                                                           s->latch_test != LINK_LATCH_ARMED));
  s->in.mcu_fault = in->mcu_fault ? in->mcu_fault : mcu_why(&s->mon);
  if (burn_burning(&s->burn)) {
    s->run_ms += dt;
    s->run_time_s += s->run_ms / 1000u;
    s->run_ms %= 1000u;
  }
  s->burn.fan_budget_ma = budget_fan_allowed_ma(&s->budget); /* PWR-2: then the fan budget */
  if (link_deadman_expired(&s->deadman, now, burn_active(&s->burn)))
    burn_stop(&s->burn, BURN_WHY_DEADMAN, now); /* a full burn-off and cooldown, on its own */
  burn_step(&s->burn, now, &s->in);
  if (s->checkup_on)
    checkup_note(s, now);
  faultlog_note(&s->log, now, s->burn.fault, s->burn.why, step, &s->in);
  /* Latched: the first fault stays the one shown; a later cause gets its own entry in the log. */
  if (s->burn.fault_latched) {
    burn_cause c[BURN_CAUSES_MAX];
    int n = burn_latch_causes(&s->in, c);
    for (int i = 0; i < n; i++)
      faultlog_note(&s->log, now, c[i].fault, c[i].why, step, &s->in);
  }
}

const burn_outputs *safety_outputs(const safety *s) { return &s->burn.out; }

safety_io safety_ms(safety *s, uint32_t now, const checks_obs *o, pump_meas *pm) {
  checks *c = &s->chk;
  s->latch_armed = o->latch_armed;
  budget_pump_ms(&s->budget, pm->i_ma); /* PWR-1: the pump's share */
  if (pm->overcurrent)
    pump_cut(&s->pump); /* the watchdog cut already; the fault latches now, whatever runs */
  /* The power-up test waits until VDDA is up (PWR-5: the rail can still rise after the reset). */
  if (!s->power_up_started && !monitor_holding(&s->mon)) {
    s->power_up_started = 1;
    checks_begin_power_up(c, now, o);
  }
  /* A new start that waits for its pre-start test. */
  if (s->burn.step == BURN_STEP_PRE_CHECK && !s->precheck_started && !checks_busy(c)) {
    s->precheck_started = 1;
    s->precheck_result = BURN_PRECHECK_RUNNING;
    checks_begin_pre_start(c, now);
  }
  if (s->burn.step != BURN_STEP_PRE_CHECK)
    s->precheck_started = 0, s->precheck_result = BURN_PRECHECK_RUNNING;

  int was_power_up = c->kind == CHECKS_POWER_UP, was_pre_start = c->kind == CHECKS_PRE_START;
  int was_latch = c->kind == CHECKS_LATCH;
  if (was_latch)
    s->latch_at = checks_latch_step(c);
  checks_out out = checks_step(c, now, o);
  if (was_power_up && !checks_busy(c)) {
    s->power_up_failed = c->failed;
    s->power_up_peak_ma = c->peak_ma;
    if (c->failed)
      s->checks |= LINK_CHECK_SELF_TEST; /* no starts until the MCU resets */
  }
  if (was_latch && !checks_busy(c)) {
    s->latch_failed = c->failed;
    s->latch_test = c->failed ? LINK_LATCH_FAILED : LINK_LATCH_PASSED;
  }
  if (c->power_up_done && s->power_up_failed == 0 && o->latch_armed)
    s->latch_was_armed = 1;
  if (was_pre_start && !checks_busy(c))
    s->precheck_result = c->failed == 0                      ? BURN_PRECHECK_PASSED
                         : (c->failed & CHECK_FAILS_PUMP) != 0 ? BURN_PRECHECK_FAILED_PUMP
                         : (c->failed & CHECK_FAILS_GLOW) != 0 ? BURN_PRECHECK_FAILED_GLOW
                                                               : BURN_PRECHECK_FAILED;
  safety_io io = {out.heartbeat, out.glow_en, out.latch_reset, out.pump_pulse_us, 0, 0};
  if (!checks_busy(c) && !was_power_up && !was_pre_start && !was_latch) {
    /* The pump strokes, and the heartbeat the burn needs unless the pump holds it off. */
    pm->hb_running_ms = s->hb_running_ms;
    uint16_t rate = s->burn.out.pump_cHz;
    int hb = burn_heartbeat_wanted(&s->burn); /* it enables both high sides */
#ifdef SAFETY_BENCH
    if (s->burn.step == BURN_STEP_OFF) {
      rate = s->bench.pump_cHz;
      hb = s->bench.heartbeat;
    }
#endif
    pump_out po = pump_ms(&s->pump, now, rate, s->burn.step == BURN_STEP_PRIMING, pm);
    io.pump_duty = po.duty;
    io.pump_oc_armed = po.oc_armed;
    io.heartbeat = hb && !po.hb_hold_off ? CHECKS_HB_RUNNING : CHECKS_HB_STOPPED;
  }
  if (monitor_holding(&s->mon)) {
    /* PWR-5: VDDA out of its window (or the rail still rises): every enable off, the heartbeat stopped. */
    memset(&io, 0, sizeof(io));
    io.heartbeat = CHECKS_HB_STOPPED;
  }
  if (io.heartbeat == CHECKS_HB_RUNNING)
    s->hb_running_ms = (uint16_t) (s->hb_running_ms < 60000u ? s->hb_running_ms + 1u : 60000u);
  else
    s->hb_running_ms = 0;
  return io;
}

uint16_t safety_fan_step(safety *s, uint32_t now, const fan_meas *m) {
  budget_pass(&s->budget, now, m->isense_ma, s->in.supply_cv); /* PWR-1: the fan and logic shares */
#ifdef SAFETY_BENCH
  if (s->burn.step == BURN_STEP_OFF && s->bench.fan_duty > 0)
    return fan_step_open(&s->fan, now, s->bench.fan_duty, m);
  if (s->burn.step == BURN_STEP_OFF)
    return fan_step(&s->fan, now, s->bench.fan_rpm, m);
#endif
  return fan_step(&s->fan, now, s->burn.out.fan_rpm, m);
}

glow_cmd safety_glow_period(safety *s, uint32_t now, glow_meas *m) {
  /* Airflow as the sequencer sees it too: both must agree (GLW-14). */
  if (s->in.fan_rpm < s->burn.p.glow_min_fan_rpm)
    m->airflow_ok = 0;
  uint16_t power_w = s->burn.out.glow_w;
#ifdef SAFETY_BENCH
  int bench_probe = s->burn.step == BURN_STEP_OFF && s->bench.glow_probe && !checks_busy(&s->chk) &&
                    s->hb_running_ms >= PUMP_HS_ARM_MS;
  if (bench_probe)
    power_w = (uint16_t) (s->burn.p.glow_pct * GLOW_P_MAX_W / 100u); /* the first pulse is a probe (GLW-5) */
#endif
  if (monitor_holding(&s->mon))
    power_w = 0; /* PWR-5: GLOW_EN low, no pulse */
  /* PWR-2: the glow first, held to what the input budget leaves after the fan, pump and logic. */
  s->glow_limit_w = budget_glow_limit_w(&s->budget, m->vin_cv);
  if (power_w > s->glow_limit_w)
    power_w = s->glow_limit_w;
  uint16_t last_width = s->glow.last_width_us; /* the pulse that went out last period */
  glow_cmd c = glow_period(&s->glow, now, power_w, m);
  if (last_width > 0)
    budget_glow_pulse(&s->budget, m->pulse_ca, last_width); /* PWR-1: its share, as read in it */
  uint32_t window = since(now, s->glow_w_ms);
  if (window >= 1000u) { /* the delivered power: 0.01 V x 0.01 A x us per ms is 10^7 W */
    uint64_t w = (s->glow.energy + 5000000ull * window) / (10000000ull * window);
    s->glow_w = (uint16_t) (w > 0xFFFEu ? 0xFFFEu : w);
    s->glow.energy = 0;
    s->glow_w_ms = now;
  }
#ifdef SAFETY_BENCH
  if (bench_probe && c.width_us > 0)
    s->bench.glow_probe = 0; /* one pulse, then the plug is off again */
#endif
  /* The plug-type check (GLW-10 to GLW-13), once per start, from the first probe's reading. */
  if ((s->burn.step == BURN_STEP_PREHEAT || s->burn.step == BURN_STEP_CHECK_GLOW) && !s->plug_judged &&
      s->glow.have_reading) {
    s->plug_judged = 1;
    uint8_t v = plug_judge(&s->plug, s->glow.vin_then_cv, s->glow.i_ca);
    if (s->checkup_on) {
      s->checkup.plug_verdict = v;
      s->checkup.plug_mohm = plug_r_mohm(s->glow.vin_then_cv, s->glow.i_ca);
      s->checkup.plug_type = plug_type_of(&s->plug.p, s->checkup.plug_mohm);
    }
    if (v >= PLUG_REFUSE_RANGE)
      s->plug_refused = v;
    else if (v == PLUG_WARN)
      s->plug_warning = 1;
  }
  if (c.width_us > 0)
    plug_glow_seen(&s->plug, now);
  return c;
}
