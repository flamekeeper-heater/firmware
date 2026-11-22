/* The safety MCU's side of the link: see safety.h. */
#include "safety.h"

#include <string.h>

static void on_info(void *ctx, link_info *out) {
  safety *s = (safety *) ctx;
  out->kind = LINK_KIND_STM32;
  out->version[0] = SAFETY_VERSION_MAJOR;
  out->version[1] = SAFETY_VERSION_MINOR;
  out->version[2] = SAFETY_VERSION_PATCH;
  out->capabilities = SAFETY_CAPABILITIES | (s->co.cfg.fitted ? LINK_CAP_CO : 0u);
  out->param_count = (uint8_t) PARAM_COUNT;
  out->reset_reason = s->reset_reason;
  out->checks = s->checks;
#ifdef SAFETY_BENCH
  strncpy(out->text, "Flamekeeper bring-up 0.1.0", LINK_TEXT_MAX); /* not for a heater in use */
#else
  strncpy(out->text, "Flamekeeper safety 0.1.0", LINK_TEXT_MAX);
#endif
  out->text[LINK_TEXT_MAX] = 0;
}

static int starts_refused(const safety *s) {
  return s->no_starts || s->esp_updating || s->checks != 0 || !s->chk.power_up_done;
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
  if (s->in.supply_cv >= SAFETY_SUPPLY_PRESENT_CV)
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
  o->power = b->running_power;
  o->heat_exchanger = s->in.hx_c10;
  o->supply = s->in.supply_cv;
  o->fan_rpm = s->in.fan_rpm;
  o->pump = b->out.pump_cHz;
  o->glow_w = b->out.glow_w;
  o->prime_left_s = burn_prime_left_s(b, s->now);
  o->run_time_s = s->run_time_s;
}

static void on_poll(void *ctx, const link_desired *want, link_status *out) {
  safety *s = (safety *) ctx;
  burn *b = &s->burn;
  s->esp_updating = (want->flags & LINK_WANT_UPDATING) != 0;

  if (link_start_gate_check(&s->gate, want->start, want->mode)) {
    /* A new start number counts as handled in all cases, so a refused start gets no second try. */
    uint32_t free_a2s = s->glow.p.bucket_cap_a2s - glow_bucket_a2s(&s->glow);
    if (starts_refused(s))
      s->start_result = LINK_BUSY;
    else if (want->mode == LINK_MODE_HEAT &&
             free_a2s * 100u < s->glow.p.bucket_cap_a2s * SAFETY_GLOW_START_FREE_PERCENT)
      s->start_result = LINK_BUSY; /* the glow stage still needs time to cool */
    else {
      s->start_result = (uint8_t) burn_start(b, want->mode, want->power, s->now, &s->in);
      if (s->start_result == LINK_OK) {
        pump_new_run(&s->pump); /* a new run: the high side gets its one re-arm again */
        /* Record the plug's cold state now, before any glow of this start. */
        plug_begin(&s->plug, s->now, s->in.hx_c10, s->in.board_c10);
        s->plug_judged = 0;
        s->plug_refused = 0;
        s->plug_warning = 0;
      }
    }
  }
  if (want->mode == LINK_MODE_OFF) {
    if (burn_active(b))
      burn_stop(b, BURN_WHY_ASKED, s->now);
  } else {
    burn_set_power(b, want->power);
  }
  fill_status(s, out);
}

static void on_detail(void *ctx, link_detail *out) {
  safety *s = (safety *) ctx;
  const co_alarm *c = &s->co;
  *out = s->detail;
  out->co_state = c->state;
  out->co_ppm = LINK_UNKNOWN_U16;
  if (c->state == CO_LEARNING || c->state == CO_OK || c->state == CO_ALARM || c->state == CO_TOO_COLD) {
    if (c->ppm != CO_UNKNOWN_PPM)
      out->co_ppm = c->ppm;
    else if (c->ratio != 0xFFFFu)
      out->co_ppm = 0; /* cleaner than the end of the curve (about 25 ppm): no CO that it can see */
  }
}

/* ---------------------------------------------------------------- the CO alarm */

/* CO-1: the CO-fitted parameter alone says whether the sensor is there. A change (heater off only)
 * starts the alarm afresh: warm-up, heater check, the R0 from flash. */
static void co_follow_params(safety *s) {
  if (s->co.cfg.fitted == s->burn.p.co_fitted)
    return;
  co_config cfg = s->co.cfg;
  cfg.fitted = s->burn.p.co_fitted ? 1u : 0u;
  co_init(&s->co, &cfg);
  co_load_r0(&s->co, s->co_r0_saved);
}

void safety_co_step(safety *s, uint32_t now, uint16_t adc, int16_t board_c10) {
  co_step(&s->co, now, adc, board_c10);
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
  if (index >= PARAM_COUNT)
    return LINK_OUT_OF_RANGE;
  const param_def *d = &PARAM_TABLE[index];
  out->index = index;
  out->count = (uint8_t) PARAM_COUNT;
  out->id = d->id;
  out->flags = d->flags;
  out->unit = d->unit;
  out->decimals = d->decimals;
  out->min = d->min, out->max = d->max, out->step = d->step;
  out->group = d->group;
  out->level = d->level;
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
    out->staged = s->params.staged[i];
  }
  return LINK_OK;
}

static int on_param_set(void *ctx, uint16_t id, int32_t value) {
  return params_set(&((safety *) ctx)->params, id, value);
}

/* The sequencer takes new parameters only while the heater is off. */
static int heater_off(const safety *s) { return s->burn.step == BURN_STEP_OFF; }

/* 1 when the staged changes mark a fitted CO sensor as not fitted. */
static int co_unfit_staged(const safety *s) {
  for (size_t i = 0; i < PARAM_COUNT; i++)
    if (PARAM_TABLE[i].offset == offsetof(burn_params, co_fitted))
      return (s->params.staged_mask & (1u << i)) && s->params.staged[i] == 0 && s->burn.p.co_fitted;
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
  int r = params_apply(&s->params, heater_off(s), save);
  if (r == LINK_OK) {
    s->burn.p = s->params.live;
    co_follow_params(s);
  }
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
  s->burn.p = s->params.live;
  co_follow_params(s);
  return LINK_OK;
}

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
  /* At boot, before any start: the sequencer may already be cooling down after a reset with a hot
   * heat exchanger, and does that with the saved values too. */
  if (params_unpack(&s->params, image, len)) {
    s->burn.p = s->params.live;
    co_follow_params(s);
  }
}

/* ---------------------------------------------------------------- faults */

static int on_fault_reset(void *ctx) {
  safety *s = (safety *) ctx;
  /* The CO alarm's latches first. An alarm clears after a minute of clean air. A sensor fault
   * clears when the reading is plausible, and its heater check runs again. */
  if (s->co.alarm || s->co.fault)
    (void) co_reset(&s->co, s->now);
  /* The stages' own faults clear with a user reset too, once the burn agrees. */
  burn_inputs in = s->in;
  in.co_alarm = s->co.alarm;
  in.co_fault = s->co.fault;
  in.glow_fault = 0;
  in.fan_fault = 0;
  in.pump_fault = 0;
  int r = burn_fault_reset(&s->burn, &in);
  if (r == LINK_OK) {
    if (s->glow.fault != GLOW_FAULT_NONE)
      glow_init(&s->glow, &s->glow.p, s->now);
    if (s->fan.fault != FAN_FAULT_NONE)
      fan_init(&s->fan, &s->fan.p, s->now);
    if (s->pump.fault != PUMP_FAULT_NONE)
      pump_init(&s->pump, &s->pump.p);
    s->in.glow_fault = 0;
    s->in.fan_fault = 0;
    s->in.pump_fault = 0;
    s->in.co_alarm = 0;
    s->in.co_fault = 0;
  }
  return r;
}

static int on_update_prepare(void *ctx, uint8_t *method) {
  safety *s = (safety *) ctx;
  const burn *b = &s->burn;
  /* Only with the heater off and cold (DESIGN.md): the MCU then refuses starts until it resets. */
  if (b->step != BURN_STEP_OFF)
    return LINK_NOT_OFF;
  if (s->in.hx_c10 == BURN_UNKNOWN_TEMP || s->in.hx_c10 >= b->p.hot_start_c10)
    return LINK_NOT_OFF;
  s->no_starts = 1;
  *method = 1; /* the STM32 ROM bootloader on this link */
  return LINK_OK;
}

void safety_init(safety *s, const burn_params *p, const glow_params *gp, const fan_params *fp,
                 const checks_params *cp, const pump_params *pp, uint32_t now, const burn_inputs *in,
                 uint8_t reset_reason, uint8_t checks) {
  memset(s, 0, sizeof(*s));
  s->now = now;
  s->in = *in;
  s->reset_reason = reset_reason;
  s->checks = checks;
  params_init(&s->params);
  plug_params pl;
  plug_params_default(&pl);
  plug_init(&s->plug, &pl, now);
  s->params.live = *p;
  burn_init(&s->burn, p, now, in);
  co_config co;
  co_default_config(&co);
  co.fitted = p->co_fitted ? 1u : 0u;
  co_init(&s->co, &co);
  s->co_r0_saved_ms = now;
  glow_init(&s->glow, gp, now);
  fan_init(&s->fan, fp, now);
  checks_init(&s->chk, cp, now);
  pump_init(&s->pump, pp);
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
  s->mcu.client_major = &s->client_major;
}

size_t safety_receive(safety *s, uint8_t byte, uint32_t now, uint8_t *reply) {
  if (!link_parser_feed(&s->parser, byte))
    return 0;
  /* Any valid frame is a sign of life (the dead-man), whatever it asks. */
  link_deadman_feed(&s->deadman, now);
  s->now = now;
  return link_server_handle(&s->mcu, s->parser.buf, reply);
}

void safety_step(safety *s, uint32_t now, const burn_inputs *in) {
  uint32_t dt = (uint32_t) (now - s->now);
  s->now = now;
  s->in = *in;
  s->in.glow_fault = (uint8_t) (in->glow_fault || s->glow.fault != GLOW_FAULT_NONE);
  s->in.fan_fault = in->fan_fault ? in->fan_fault : s->fan.fault;
  s->in.precheck = s->precheck_result;
  s->in.pump_fault = in->pump_fault ? in->pump_fault : s->pump.fault;
  s->in.plug_refused = s->plug_refused;
  s->in.co_alarm = (uint8_t) (in->co_alarm || s->co.alarm);
  s->in.co_fault = (uint8_t) (in->co_fault || s->co.fault);
  if (burn_fuel_steps(&s->burn) && s->burn.step != BURN_STEP_PRIMING) {
    s->run_ms += dt;
    s->run_time_s += s->run_ms / 1000u;
    s->run_ms %= 1000u;
  }
  if (link_deadman_expired(&s->deadman, now, burn_active(&s->burn)))
    burn_stop(&s->burn, BURN_WHY_DEADMAN, now); /* a full burn-off and cooldown, on its own */
  burn_step(&s->burn, now, &s->in);
  if (s->burn.out.fan_reset) /* a stall the burn retries: the fan stage starts afresh */
    fan_init(&s->fan, &s->fan.p, now);
}

const burn_outputs *safety_outputs(const safety *s) { return &s->burn.out; }

/* The heartbeat enables both high sides: it runs from the fan check before preheat (so the glow
 * enable comes at least 20 ms after it, GLW-7) through burn-off, and while priming. */
static int heartbeat_wanted(const burn *b) {
  switch (b->step) {
    case BURN_STEP_SELF_TEST:
    case BURN_STEP_PREHEAT:
    case BURN_STEP_IGNITION:
    case BURN_STEP_PURGE:
    case BURN_STEP_WARM_UP:
    case BURN_STEP_RUNNING:
    case BURN_STEP_BURN_OFF:
    case BURN_STEP_PRIMING:
      return 1;
    default:
      return 0;
  }
}

safety_io safety_ms(safety *s, uint32_t now, const checks_obs *o, pump_meas *pm) {
  checks *c = &s->chk;
  if (!s->power_up_started) {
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
  checks_out out = checks_step(c, now, o);
  if (was_power_up && !checks_busy(c)) {
    s->power_up_failed = c->failed;
    if (c->failed)
      s->checks |= LINK_CHECK_SELF_TEST; /* no starts until the MCU resets */
  }
  if (was_pre_start && !checks_busy(c))
    s->precheck_result = c->failed == 0                      ? BURN_PRECHECK_PASSED
                         : (c->failed & CHECK_FAILS_PUMP) != 0 ? BURN_PRECHECK_FAILED_PUMP
                         : (c->failed & CHECK_FAILS_GLOW) != 0 ? BURN_PRECHECK_FAILED_GLOW
                                                               : BURN_PRECHECK_FAILED;
  safety_io io = {out.heartbeat, out.glow_en, out.latch_reset, out.pump_pulse_us, 0, 0};
  if (!checks_busy(c) && !was_power_up && !was_pre_start) {
    /* The pump strokes, and the heartbeat the burn needs unless the pump holds it off. */
    pm->hb_running_ms = s->hb_running_ms;
    uint16_t rate = s->burn.out.pump_cHz;
    int hb = heartbeat_wanted(&s->burn);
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
  if (io.heartbeat == CHECKS_HB_RUNNING)
    s->hb_running_ms = (uint16_t) (s->hb_running_ms < 60000u ? s->hb_running_ms + 1u : 60000u);
  else
    s->hb_running_ms = 0;
  return io;
}

uint16_t safety_fan_step(safety *s, uint32_t now, const fan_meas *m) {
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
                    s->hb_running_ms >= SAFETY_BENCH_GLOW_HB_MS;
  if (bench_probe)
    power_w = s->burn.p.glow_w; /* the planner's first pulse is always a probe (GLW-5) */
#endif
  glow_cmd c = glow_period(&s->glow, now, power_w, m);
#ifdef SAFETY_BENCH
  if (bench_probe && c.width_us > 0)
    s->bench.glow_probe = 0; /* one pulse, then the plug is off again */
#endif
  /* The plug-type check (GLW-10 to GLW-13), once per start, from the first probe's reading. */
  if (s->burn.step == BURN_STEP_PREHEAT && !s->plug_judged && s->glow.have_reading) {
    s->plug_judged = 1;
    uint8_t v = plug_judge(&s->plug, s->burn.p.plug_v, s->glow.vin_then_cv, s->glow.i_ca);
    if (v >= PLUG_REFUSE_RANGE)
      s->plug_refused = v;
    else if (v == PLUG_WARN)
      s->plug_warning = 1;
  }
  if (c.width_us > 0)
    plug_glow_seen(&s->plug, now);
  return c;
}
