/* The board layer: see board.h. */
#include "board.h"

#include <string.h>

#include "analog.h"

/* The second clock the driver gives is the one the core checks the tick against (GLW-1). */
typedef char second_clock_agrees[HAL_SECOND_CLOCK_HZ == SAFETY_CLOCK_HZ && HAL_SECOND_CLOCK_WRAP == SAFETY_CLOCK_WRAP ? 1 : -1];

/* The sequencer's measurements, from the last scan (vin_cv: VIN_SENSE from it). */
static burn_inputs read_inputs(board *b, uint16_t vin_cv) {
  burn_inputs in;
  memset(&in, 0, sizeof(in));
  in.hx_c10 = analog_hx_c10_x32(b->ntc_x32, b->s.burn.p.hx_ntc_k);
  in.fan_rpm = hal_hall_rpm();
  in.supply_cv = vin_cv;
  /* The core sets overheat_latch from the latch readings (OVH-1). It sets co_alarm from its own CO
   * alarm (safety_co_step). */
  in.board_c10 = analog_board_c10(b->raw[HAL_ADC_BOARD]);
  return in;
}

/* OVH-14, PWR-9: ripple on VDDA moves one NTC_ADC sample by up to 16 counts near full scale. The
 * slow inputs use the mean of the last BOARD_MEAN_N scans; the fast current cuts do not. */
static uint16_t mean_add(board_mean *m, uint8_t at, uint16_t raw) {
  m->sum = m->sum - m->last[at] + raw;
  m->last[at] = raw;
  return (uint16_t) ((m->sum + BOARD_MEAN_N / 2u) / BOARD_MEAN_N);
}

/* OVH-14: each full block of BOARD_MEAN_N scans replaces the oldest block of the 1 s mean. */
static void slow_add(board *b) {
  board_slow *s = &b->ntc_slow;
  s->total = s->total - s->block[s->at] + b->ntc.sum;
  s->block[s->at] = b->ntc.sum;
  s->at = (uint8_t) ((s->at + 1u) % BOARD_SLOW_N);
  b->ntc_x32 = (s->total + BOARD_SLOW_N / 2u) / BOARD_SLOW_N;
}

static void scan(board *b) {
  hal_adc_scan(b->raw);
  b->ntc_raw = mean_add(&b->ntc, b->mean_at, b->raw[HAL_ADC_NTC]);
  b->vin_raw = mean_add(&b->vin, b->mean_at, b->raw[HAL_ADC_VIN]);
  b->mean_at = (uint8_t) ((b->mean_at + 1u) % BOARD_MEAN_N);
  b->co_sum += b->raw[HAL_ADC_CO], b->co_n++;
  if (b->mean_at == 0)
    slow_add(b);
}

/* ---------------------------------------------------------------- the CO sensor's R0 log */

/* A slot: 'R' '0', R0 in ohm (4 bytes, little-endian), CRC16 of those six. Erased: all 0xFF. */
static int slot_erased(const uint8_t *e) {
  for (unsigned i = 0; i < BOARD_CO_LOG_SLOT; i++)
    if (e[i] != 0xFFu)
      return 0;
  return 1;
}

/* Returns the last valid R0 in the log (0: none). Records the next free slot. */
static uint32_t co_log_scan(board *b) {
  const uint8_t *page = hal_flash_page(HAL_PAGE_PLUG);
  uint32_t r0 = 0;
  b->co_log_next = 0;
  for (unsigned i = 0; i < BOARD_CO_LOG_SLOTS; i++) {
    const uint8_t *e = page + BOARD_CO_LOG_START + i * BOARD_CO_LOG_SLOT;
    if (slot_erased(e))
      continue;
    b->co_log_next = (uint16_t) (i + 1u); /* written or torn: the next write goes after it */
    if (e[0] == 'R' && e[1] == '0' && link_crc16(e, 6) == (uint16_t) (e[6] | (e[7] << 8)))
      r0 = (uint32_t) e[2] | ((uint32_t) e[3] << 8) | ((uint32_t) e[4] << 16) | ((uint32_t) e[5] << 24);
  }
  return r0;
}

/* Erases the plug page and writes the plug record back. */
static int plug_page_rewrite(board *b) {
  uint8_t img[PLUG_IMAGE_SIZE];
  size_t n = plug_pack(&b->s.plug, img, sizeof(img));
  if (n == 0 || hal_flash_write(HAL_PAGE_PLUG, img, n) != 0)
    return -1;
  b->co_log_next = 0;
  return 0;
}

static int co_log_append(board *b, uint32_t r0) {
  if (b->co_log_next >= BOARD_CO_LOG_SLOTS && plug_page_rewrite(b) != 0)
    return -1;
  uint8_t e[BOARD_CO_LOG_SLOT] = {'R', '0', (uint8_t) r0, (uint8_t) (r0 >> 8), (uint8_t) (r0 >> 16),
                                  (uint8_t) (r0 >> 24), 0, 0};
  uint16_t crc = link_crc16(e, 6);
  e[6] = (uint8_t) crc, e[7] = (uint8_t) (crc >> 8);
  uint16_t at = (uint16_t) (BOARD_CO_LOG_START + b->co_log_next * BOARD_CO_LOG_SLOT);
  b->co_log_next++;
  return hal_flash_program(HAL_PAGE_PLUG, at, e, sizeof(e));
}

/* ---------------------------------------------------------------- the fault log (parameter page) */

/* The parameter image must end before the log. */
typedef char params_before_fault_log[PARAMS_IMAGE_MAX <= BOARD_FAULT_LOG_START ? 1 : -1];

static int fault_slot_erased(const uint8_t *e) {
  for (unsigned i = 0; i < FAULTLOG_SLOT; i++)
    if (e[i] != 0xFFu)
      return 0;
  return 1;
}

/* At boot: loads the log's slots into the core's log, oldest first. Records the next free slot. */
static void fault_log_scan(board *b) {
  const uint8_t *page = hal_flash_page(HAL_PAGE_PARAMS);
  b->log_next = 0;
  for (unsigned i = 0; i < BOARD_FAULT_LOG_SLOTS; i++) {
    const uint8_t *e = page + BOARD_FAULT_LOG_START + i * FAULTLOG_SLOT;
    if (fault_slot_erased(e))
      continue;
    b->log_next = (uint16_t) (i + 1u); /* written or torn: the next write goes after it */
    (void) faultlog_load_slot(&b->s.log, e);
  }
}

/* A failed write also uses its slot: the next write goes after it. */
static void fault_log_program(board *b, const uint8_t *slot) {
  uint16_t at = (uint16_t) (BOARD_FAULT_LOG_START + b->log_next * FAULTLOG_SLOT);
  b->log_next++;
  (void) hal_flash_program(HAL_PAGE_PARAMS, at, slot, FAULTLOG_SLOT);
}

/* Erases the parameter page and writes img there, then the whole fault log after it. */
static int params_page_write(board *b, const uint8_t *img, size_t n) {
  if (hal_flash_write(HAL_PAGE_PARAMS, img, n) != 0)
    return -1;
  b->log_next = 0;
  uint8_t slot[FAULTLOG_SLOT];
  for (unsigned i = 0; i < b->s.log.count; i++) {
    faultlog_slot(&b->s.log, i, slot);
    fault_log_program(b, slot);
  }
  faultlog_saved(&b->s.log);
  return 0;
}

/* Writes the entries recorded since the last write or clear, with the heater off. When the log is
 * full, the function rewrites the page with the parameter image that is in flash. It does not use
 * the applied values, because they can be unsaved. */
static __attribute__((noinline)) void fault_log_flush(board *b) {
  faultlog *l = &b->s.log;
  unsigned n = faultlog_unsaved_slots(l);
  if (n == 0)
    return;
  if (b->log_next + n > BOARD_FAULT_LOG_SLOTS) {
    if (l->uptime_s - b->log_erased_s < BOARD_FAULT_LOG_ERASE_S)
      return; /* the entries wait in RAM */
    b->log_erased_s = l->uptime_s;
    uint8_t img[PARAMS_IMAGE_MAX];
    size_t len = hal_flash_read(HAL_PAGE_PARAMS, img, sizeof(img));
    while (len > 0 && img[len - 1u] == 0xFFu)
      len--;
    (void) params_page_write(b, img, len);
    return;
  }
  uint8_t slot[FAULTLOG_SLOT];
  for (unsigned i = 0; i < n; i++) {
    faultlog_unsaved_slot(l, i, slot);
    fault_log_program(b, slot);
  }
  faultlog_saved(l);
}

/* noinline here and in save(): the page buffer stays out of the stack frame of board_ms, under the
 * link's frame. */
static __attribute__((noinline)) void load(board *b) {
  uint8_t buf[PARAMS_IMAGE_MAX];
  /* After a double ECC error in the page (hal_flash_unreadable), the board trusts nothing from it.
   * The defaults stay, and the next save erases and rewrites the page. */
  size_t n = hal_flash_read(HAL_PAGE_PARAMS, buf, sizeof(buf));
  if (hal_flash_unreadable(HAL_PAGE_PARAMS))
    b->s.params.save_pending = 1, b->s.params_default = 1;
  else
    safety_load_params(&b->s, buf, n);
  /* The fault log: the scan skips a slot that fails its CRC. An ECC error in the log (a torn slot)
   * also causes a rewrite of the page, with the loaded parameters and the good log entries. */
  fault_log_scan(b);
  if (hal_flash_unreadable(HAL_PAGE_PARAMS))
    b->s.params.save_pending = 1;
  n = hal_flash_read(HAL_PAGE_PLUG, buf, sizeof(buf));
  uint32_t r0 = co_log_scan(b);
  if (hal_flash_unreadable(HAL_PAGE_PLUG)) {
    b->s.plug.save_pending = 1;
    r0 = 0;
  } else if (n > 0) {
    safety_load_plug(&b->s, buf, n);
  }
  safety_load_co_r0(&b->s, r0);
}

void board_init(board *b, uint32_t now, uint8_t reset_reason, uint8_t option_faults) {
  memset(b, 0, sizeof(*b));
  b->now = now;
  b->vrefint_cal = hal_vrefint_cal();
  hal_adc_scan(b->raw);
  for (uint8_t i = 0; i < BOARD_MEAN_N; i++) { /* the means start full, at the first scan */
    b->ntc_raw = mean_add(&b->ntc, i, b->raw[HAL_ADC_NTC]);
    b->vin_raw = mean_add(&b->vin, i, b->raw[HAL_ADC_VIN]);
  }
  for (uint8_t i = 0; i < BOARD_SLOW_N; i++)
    slow_add(b);
  b->vdda_mv = analog_vdda_mv(b->raw[HAL_ADC_VREF], b->vrefint_cal);
  burn_inputs in = read_inputs(b, analog_vin_cv(b->vin_raw, b->vdda_mv));
  safety_init(&b->s, now, &in, reset_reason, option_faults);
  safety_vdda(&b->s, now, analog_vdda_check_mv(b->raw[HAL_ADC_VREF], b->vrefint_cal));
  load(b);
  safety_log_reset(&b->s); /* after the log's slots: the reset's entry is the newest */
  b->last_glow_ms = b->last_loop_ms = b->last_co_ms = now;
  hal_co_heater(safety_co_heater(&b->s)); /* CO-5: heated whenever the board is awake, if fitted */
}

/* The slow readings for the link's Detail record, with the pass's own conversions. */
static void fill_detail(board *b, const burn_inputs *in, uint16_t fan_ma, uint16_t pump_ma) {
  link_detail *d = &b->s.detail;
  uint16_t v = b->vdda_mv;
  d->board = in->board_c10;
  /* The plug's voltage and current inside its pulse, from the glow timer's picks: a scan at any
   * other time can fall in the gap. Held 1 s, because a low duty sends a pulse only every few
   * periods, and a pulse shorter than the pick gives no reading. */
  int pulsed = since(b->now, b->glow_pulse_ms) < 1000u;
  d->glow_v = pulsed ? analog_glow_pulse_cv(b->glow_pulse_v, b->glow_gap_v, v) : 0;
  d->glow_a = pulsed ? analog_glow_ca(b->glow_pulse_i, v) : 0;
  d->fan_a = (uint16_t) (fan_ma / 10u);
  d->fan_v = (uint16_t) ((uint32_t) b->s.fan.duty * in->supply_cv / 1000u); /* the average drive voltage */
  d->hall_edges = hal_hall_edges();
  d->pump_ma = pump_ma;
  d->vdda_mv = v;
}

/* LNK-13: this millisecond's inputs into a snapshot slot. The input lines are read now; the output
 * lines are the ones driven in the last millisecond, while the inputs settled. */
typedef char board_snap_adc_fits[(HAL_ADC_COUNT == LINK_SNAP_ADC) ? 1 : -1];
static void snapshot(board *b, uint8_t which, uint8_t kind, uint8_t step, uint16_t failed, uint16_t peak_ma,
                     uint16_t hb_ms) {
  safety *s = &b->s;
  link_snapshot *r = &s->snap[which];
  memset(r, 0, sizeof(*r));
  r->kind = kind;
  r->step = step;
  r->failed = failed;
  if (kind == LINK_SNAP_RUN_FAULT) {
    r->code = s->burn.fault;
    r->why = s->burn.why;
    r->log_seq = faultlog_newest_seq(&s->log);
    uint32_t t = since(b->now, s->burn.step_ms) / 1000u;
    r->step_s = (uint16_t) (t < 0xFFFFu ? t : 0xFFFFu);
  }
  r->lines = (uint8_t) ((b->out_lines & (uint8_t) ~(LINK_SNAP_OVERHEAT_N | LINK_SNAP_PUMP_HS_FLT_N)) |
                        (hal_overheat_n() ? LINK_SNAP_OVERHEAT_N : 0u) | (hal_pump_hs_flt_n() ? LINK_SNAP_PUMP_HS_FLT_N : 0u));
  r->uptime_ms = since(b->now, s->chk.boot_ms);
  r->hb_ms = hb_ms;
  memcpy(r->adc, b->raw, sizeof(r->adc));
  r->pump_peak_ma = peak_ma;
  r->hx_x16 = (uint16_t) (b->ntc_x32 / 2u);
  r->vin = b->vin_raw;
  r->stroke_ma = s->pump.end_ma;
  r->decay_ma = s->pump.decay_ma;
  r->low_strokes = s->pump.low_strokes;
  r->fan_rpm = hal_hall_rpm();
  r->fan_target = s->burn.out.fan_rpm;
  r->vdda_mv = b->vdda_mv;
}

/* The board writes the parameters, the plug record, R0 and the fault log to flash only with the heater off.
 * A flash erase stalls the CPU for longer than a heartbeat burst lasts. One pass erases one page at
 * most: an erase takes up to 40 ms, and the watchdog allows about 80 ms (WDG-16). The work that is
 * left stays pending for the next pass. */
static __attribute__((noinline)) void save(board *b) {
  if (!burn_is_off(&b->s.burn))
    return;
  /* A save that fails stays pending. When both pages wait, the two take turns, so a page that
   * fails each time does not hold back the other. */
  int params = safety_params_save_pending(&b->s), plug = safety_plug_save_pending(&b->s);
  if (params && (!plug || !b->plug_turn)) {
    uint8_t buf[PARAMS_IMAGE_MAX];
    size_t n = params_pack(&b->s.params, buf, sizeof(buf));
    if (n > 0 && params_page_write(b, buf, n) == 0) /* the fault log goes back after the image */
      safety_params_saved(&b->s);
    b->plug_turn = 1;
    return;
  }
  /* The erase also removes the R0 log: the board writes the saved R0 back first (no erase). */
  if (plug) {
    b->plug_turn = 0;
    if (plug_page_rewrite(b) == 0) {
      safety_plug_saved(&b->s);
      if (b->s.co_r0_saved != 0)
        (void) co_log_append(b, b->s.co_r0_saved);
    }
    return;
  }
  /* A failed write also counts as saved. The next try waits for the next change, so the board does
   * not erase a bad page again and again. */
  uint32_t r0 = safety_co_r0_to_save(&b->s);
  if (r0 != 0) {
    int erases = b->co_log_next >= BOARD_CO_LOG_SLOTS; /* a full log: the append rewrites the page */
    (void) co_log_append(b, r0);
    safety_co_r0_saved(&b->s, r0);
    if (erases)
      return;
  }
  fault_log_flush(b);
}

void board_ms(board *b, uint32_t now) {
  b->now = now;
  scan(b);
  b->vdda_mv = analog_vdda_mv(b->raw[HAL_ADC_VREF], b->vrefint_cal);
  uint16_t v = b->vdda_mv;
  uint16_t vin = analog_vin_cv(b->vin_raw, v);
  /* PWR-5: this millisecond's VDDA, before anything is driven from it. */
  safety_vdda(&b->s, now, analog_vdda_check_mv(b->raw[HAL_ADC_VREF], b->vrefint_cal));

  /* The link: read every received byte, and send each reply at once. */
  int c;
  uint8_t reply[LINK_FRAME_MAX];
  while ((c = hal_uart_getc()) >= 0) {
    size_t n = safety_receive(&b->s, (uint8_t) c, now, reply);
    if (n > 0)
      hal_uart_write(reply, n);
  }

  /* Every millisecond: the self-tests and the pump strokes. The board reads the test inputs only
   * while a test runs or can start. It reads the latch every time (OVH-1). */
  checks_obs o;
  memset(&o, 0, sizeof(o));
  o.latch_armed = hal_overheat_n();
  o.pump_hs_ok = hal_pump_hs_flt_n();
  if (safety_checks_may_run(&b->s)) {
    o.vin_cv = vin;
    o.pump_v_cv = analog_div19_cv(b->raw[HAL_ADC_PUMP_V], v);
    o.glow_v_cv = analog_div19_cv(b->raw[HAL_ADC_GLOW_V], v);
    o.pump_peak_ma = analog_pump_ma(hal_pump_peak_raw(), v);
    o.glow_ca = analog_glow_ca(b->raw[HAL_ADC_GLOW_I], v);
    o.hx_c10 = analog_hx_c10_x32(b->ntc_x32, b->s.burn.p.hx_ntc_k);
  }
  pump_meas pm;
  pm.vin_cv = vin;
  pm.i_ma = analog_pump_ma(b->raw[HAL_ADC_PUMP_I], v);
  pm.v_cv = analog_div19_cv(b->raw[HAL_ADC_PUMP_V], v);
  pm.overcurrent = hal_pump_overcurrent(); /* PMP-7: the watchdog interrupt already cut the pump */
  pm.hs_ok = o.pump_hs_ok;
  pm.hb_running_ms = 0;
  /* LNK-13: a test that fails in this step leaves the readings it judged, with the heartbeat's time
   * before the step stopped it. */
  const uint8_t test_kind = b->s.chk.kind, test_stage = b->s.chk.stage;
  const uint16_t hb_ms = b->s.hb_running_ms;
  safety_io io = safety_ms(&b->s, now, &o, &pm);
  /* The latch test's own record tells its result (OVH-18). */
  if (test_kind != CHECKS_IDLE && test_kind != CHECKS_LATCH && !checks_busy(&b->s.chk) && b->s.chk.failed)
    snapshot(b, LINK_SNAPSHOT_TEST, test_kind == CHECKS_POWER_UP ? LINK_SNAP_POWER_UP : LINK_SNAP_PRE_START,
             test_stage, b->s.chk.failed, b->s.chk.peak_ma, hb_ms);

  /* The loop pass below re-arms a running heartbeat. A static level or a stop applies at once.
   * When the heartbeat goes from stopped to running, the first burst starts now: the last pass
   * completed. */
  if (io.heartbeat == CHECKS_HB_RUNNING) {
    if (!b->want_burst) {
      hal_heartbeat(HAL_HB_BURST);
      b->bursts++;
    }
    b->want_burst = 1;
  } else {
    b->want_burst = 0;
    hal_heartbeat(io.heartbeat == CHECKS_HB_STATIC_HIGH  ? HAL_HB_STATIC_HIGH
                  : io.heartbeat == CHECKS_HB_STATIC_LOW ? HAL_HB_STATIC_LOW
                                                         : HAL_HB_STOPPED);
  }
  hal_latch_reset(io.latch_reset);
  if (io.pump_oc_armed) /* while armed, the threshold follows VDDA; while not armed, it is not used */
    b->oc_raw = analog_pump_oc_raw(b->s.pump.p.oc_ma, v);
  hal_pump_oc_arm(io.pump_oc_armed, b->oc_raw, b->s.pump.p.oc_hold_us);
  hal_pump_duty(io.pump_duty);
  if (io.pump_pulse_us)
    hal_pump_test_pulse_us(io.pump_pulse_us);
  b->glow_en_test = io.glow_en;

  /* Every glow period (5 ms): the planner sets the next pulse from the readings that the period's
   * timer took in its pulse and in the gap before it (GLW-6). If the periods stop (the timer
   * interrupt is lost), the planner still steps every 10 ms with no readings. Thus GLOW_EN
   * continues to follow the burn, and only probes go out. */
  hal_glow_sample gs;
  int period = hal_glow_period(&gs);
  if (period || since(now, b->last_glow_ms) >= 10u) {
    b->last_glow_ms = now;
    if (period && gs.pulse_i != 0) {
      b->glow_pulse_i = gs.pulse_i, b->glow_pulse_v = gs.pulse_v, b->glow_gap_v = gs.gap_v;
      b->glow_pulse_ms = now;
    }
    glow_meas gm;
    gm.vin_cv = period ? analog_vin_cv(gs.gap_vin, v) : vin;
    gm.pulse_ca = period ? analog_glow_ca(gs.pulse_i, v) : 0;
    gm.pulse_cv = period ? analog_glow_pulse_cv(gs.pulse_v, gs.gap_v, v) : 0;
    gm.gap_ca = period ? analog_glow_ca(gs.gap_i, v) : 0;
    gm.airflow_ok = (uint8_t) (hal_hall_rpm() >= b->s.burn.p.glow_min_fan_rpm);
    gm.board_c10 = analog_board_c10(b->raw[HAL_ADC_BOARD]);
    gm.high_side_trip = (uint8_t) !hal_pwr_flt_n();
    glow_cmd gc = safety_glow_period(&b->s, now, &gm);
    b->glow_en_planner = gc.enable;
    hal_glow_next_pulse_us(gc.width_us);
  }
  if (safety_held(&b->s) && b->glow_en_planner) { /* PWR-5: at once, not at the next glow period */
    b->glow_en_planner = 0;
    hal_glow_next_pulse_us(0);
  }
  hal_glow_en((uint8_t) (b->glow_en_test || b->glow_en_planner));

  /* The safety loop pass. */
  if (since(now, b->last_loop_ms) >= BURN_LOOP_MS) {
    b->last_loop_ms = now;
    burn_inputs in = read_inputs(b, vin);
    /* Once a second: the CO alarm reading (ratiometric: VDDA cancels), with the sensor heater as
     * the CO alarm set it. An alarm or a sensor fault reaches the sequencer in this same pass. */
    if (since(now, b->last_co_ms) >= 1000u) {
      b->last_co_ms = now;
      /* CO-10: the mean of the scans of the last second. */
      uint16_t co = b->co_n ? (uint16_t) ((b->co_sum + b->co_n / 2u) / b->co_n) : b->raw[HAL_ADC_CO];
      b->co_sum = 0, b->co_n = 0;
      safety_co_step(&b->s, now, co, in.board_c10);
    }
    hal_co_heater(safety_co_heater(&b->s));
    safety_clock_check(&b->s, now, hal_second_clock()); /* GLW-1: a fault reaches this pass */
    const uint8_t was_latched = b->s.burn.fault_latched;
    safety_step(&b->s, now, &in);
    if (!was_latched && b->s.burn.fault_latched)
      snapshot(b, LINK_SNAPSHOT_RUN, LINK_SNAP_RUN_FAULT, b->s.burn.step, b->s.pump.fault, b->s.pump.stroke_peak_ma,
               b->s.hb_running_ms);
    fan_meas fm;
    fm.rpm = in.fan_rpm;
    fm.vin_cv = vin;
    /* FAN_ISENSE has no amplifier (1 mV is 67 mA), and the ADC's sampling current through R_FAN_IS
     * lifts it by some mV. Its reading at rest is its zero, moved one count a pass, at most
     * BOARD_FAN_ZERO_MAX_RAW. */
    uint16_t fan_raw = b->raw[HAL_ADC_FAN_I];
    if (b->s.fan.duty == 0 && in.fan_rpm == 0) {
      uint16_t z = fan_raw < BOARD_FAN_ZERO_MAX_RAW ? fan_raw : BOARD_FAN_ZERO_MAX_RAW;
      if (!b->fan_zero_set) {
        b->fan_zero = z;
        b->fan_zero_set = 1;
      } else if (z > b->fan_zero) {
        b->fan_zero++;
      } else if (z < b->fan_zero) {
        b->fan_zero--;
      }
    }
    fm.isense_ma = analog_fan_ma(fan_raw > b->fan_zero ? (uint16_t) (fan_raw - b->fan_zero) : 0u, v);
    hal_fan_duty(safety_fan_step(&b->s, now, &fm));
    fill_detail(b, &in, fm.isense_ma, pm.i_ma);
    save(b);
    /* The pass is complete: start the next heartbeat burst (PMP-1) and refresh the watchdog
     * (WDG-16). Only this point does these two steps. */
    if (b->want_burst) {
      hal_heartbeat(HAL_HB_BURST);
      b->bursts++;
    }
    hal_iwdg_refresh();
    b->loops++;
  }
  b->out_lines = (uint8_t) ((io.heartbeat << LINK_SNAP_HB_SHIFT) | (io.pump_duty || io.pump_pulse_us ? LINK_SNAP_PUMP_CMD : 0u) |
                            (b->glow_en_test || b->glow_en_planner ? LINK_SNAP_GLOW_EN : 0u) |
                            (io.latch_reset ? LINK_SNAP_LATCH_RESET : 0u) | (safety_co_heater(&b->s) ? LINK_SNAP_CO_HEATER : 0u));
}
