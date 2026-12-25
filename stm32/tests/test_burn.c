/* The burn sequencer against the heater model: whole cycles, every way a run can end, and the
 * board's rules (glow only with airflow, glow on-time caps, nothing restarts by itself). */
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "../core/burn.h"
#include "../core/fan.h"
#include "heater_model.h"
#include "../../common/test/check.h"

enum { HEAT = 1, FAN = 2, PRIME = 3, CHECKUP = 4 };
#define SEC 1000u
#define MIN (60u * SEC)
#define TICK 100u

typedef struct {
  burn b;
  heater_model m;
  uint32_t now;
  uint8_t latch, co, glow_fault, fan_fault, pump_fault, plug_refused, mcu_fault;
  uint8_t precheck; /* what the pre-start self-test reports (passes by default) */
  int16_t board_c10; /* the board thermistor */
  int hx_stuck;      /* 1: the heat exchanger sensor reads hx_stuck_c10, whatever the heater does */
  int16_t hx_stuck_c10;
  int air_below_fuel; /* passes where the fan's level fell below the fuel's */
  /* What the run did. */
  uint32_t glow_ms, glow_no_air_ms, pump_ms, max_glow_attempt_ms;
  uint8_t max_step_seen;
} rig;

static burn_inputs inputs(const rig *r) {
  burn_inputs in;
  in.hx_c10 = r->hx_stuck ? r->hx_stuck_c10 : heater_model_hx(&r->m);
  in.fan_rpm = (uint16_t) (r->m.fan_rpm + 0.5);
  in.supply_cv = r->m.supply_cv;
  in.overheat_latch = r->latch;
  in.co_alarm = r->co;
  in.glow_fault = r->glow_fault;
  in.fan_fault = r->fan_fault;
  in.precheck = r->precheck;
  in.pump_fault = r->pump_fault;
  in.board_c10 = r->board_c10;
  in.plug_refused = r->plug_refused;
  in.mcu_fault = r->mcu_fault;
  return in;
}

static void rig_init(rig *r, uint32_t start, double ambient_c) {
  memset(r, 0, sizeof(*r));
  heater_model_init(&r->m, ambient_c);
  r->now = start;
  r->precheck = BURN_PRECHECK_PASSED;
  r->board_c10 = 400;
  burn_params p;
  burn_params_default(&p);
  /* The fan and pump lines that the heater model and these figures were made for. */
  p.fan_min_rpm = 1800;
  p.fan_max_rpm = 4500;
  p.pump_min_cHz = 160;
  p.pump_max_cHz = 550;
  burn_inputs in = inputs(r);
  burn_init(&r->b, &p, r->now, &in);
}

static void tick(rig *r) {
  const burn_outputs *o = &r->b.out;
  if (o->glow_w > 0) {
    r->glow_ms += TICK;
    if (r->m.fan_rpm < r->b.p.glow_min_fan_rpm)
      r->glow_no_air_ms += TICK;
  }
  if (o->pump_cHz > 0)
    r->pump_ms += TICK;
  if (r->b.glow_attempt_ms > r->max_glow_attempt_ms)
    r->max_glow_attempt_ms = r->b.glow_attempt_ms;
  heater_model_step(&r->m, TICK, o->fan_rpm, o->pump_cHz, o->glow_w);
  r->now += TICK;
  burn_inputs in = inputs(r);
  burn_step(&r->b, r->now, &in);
  if (r->fan_fault == 1 && r->b.out.fan_rpm == 0) /* the fan stage's stall clears at command 0 */
    r->fan_fault = 0;
  if (r->b.step > r->max_step_seen)
    r->max_step_seen = r->b.step;
  if (r->b.step == BURN_STEP_RUNNING && r->b.air_mp < r->b.fuel_mp)
    r->air_below_fuel++;
}

static void run(rig *r, uint32_t ms) {
  for (uint32_t t = 0; t < ms; t += TICK)
    tick(r);
}

/* Runs until the step is `step` (returns 1) or ms passes (returns 0). */
static int run_until_step(rig *r, uint8_t step, uint32_t ms) {
  for (uint32_t t = 0; t < ms; t += TICK) {
    if (r->b.step == step)
      return 1;
    tick(r);
  }
  return r->b.step == step;
}

static int start(rig *r, uint8_t mode, uint8_t power) {
  burn_inputs in = inputs(r);
  return burn_start(&r->b, mode, power, r->now, &in);
}

/* ---------------------------------------------------------------- tests */

static void test_full_cycle(uint32_t t0) {
  rig r;
  rig_init(&r, t0, 5);
  CHECK_EQ(burn_state(&r.b), BURN_STATE_OFF);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK_EQ(burn_state(&r.b), BURN_STATE_STARTING);
  CHECK_EQ(r.b.step, BURN_STEP_PRE_CHECK);
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_SELF_TEST);
  CHECK(run_until_step(&r, BURN_STEP_PREHEAT, 10 * SEC));
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_min_rpm);
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 40 * SEC));
  CHECK_EQ(r.b.out.pump_cHz, r.b.p.pump_min_cHz);
  /* The ignition ramp: 20 % of the power line each minute, from 0 %. */
  run(&r, 15 * SEC);
  CHECK_EQ(r.b.out.fan_rpm, 1800 + (4500 - 1800) * 5 / 100);
  CHECK(run_until_step(&r, BURN_STEP_WARM_UP, 100 * SEC));
  CHECK(r.m.lit);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 70 * SEC));
  CHECK_EQ(burn_state(&r.b), BURN_STATE_HEATING);
  run(&r, 10 * MIN);
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
  CHECK_EQ(r.b.fault, BURN_FAULT_NONE);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK(r.glow_ms <= (r.b.p.preheat_s + r.b.p.ignition_s + r.b.p.glow_after_flame_s) * SEC); /* GLW-1: one attempt */
  CHECK_EQ(r.glow_no_air_ms, 0);   /* GLW-14 */
  CHECK_EQ(r.b.running_power, 50);
  CHECK(r.m.hx_c10 > 900 && r.m.hx_c10 < 2400);

  /* More power (FAN-11): fan and fuel rise together at 2.5 %/s, the fuel never above what the
   * measured fan carries. */
  burn_set_power(&r.b, 100);
  int fuel_ahead = 0;
  for (int i = 0; i < (int) (24 * SEC / TICK); i++) {
    run(&r, TICK);
    int carried = (int) r.m.fan_rpm <= 1800 ? 0 : (int) ((r.m.fan_rpm - 1800) * 100 / (4500 - 1800));
    if (r.b.running_power > carried + 3) /* the 2 % margin, and the model's own rounding */
      fuel_ahead++;
    if (i == 8 * SEC / TICK)
      CHECK(r.b.out.fan_rpm < r.b.p.fan_max_rpm && r.b.running_power < 80);
  }
  CHECK_EQ(fuel_ahead, 0);
  run(&r, 6 * SEC);
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_max_rpm);
  CHECK_EQ(r.b.out.pump_cHz, r.b.p.pump_max_cHz);
  /* Less power: both fall together at 2.5 %/s. */
  burn_set_power(&r.b, 20);
  run(&r, 8 * SEC);
  CHECK(r.b.running_power > 70 && r.b.running_power < 85);
  run(&r, 28 * SEC);
  CHECK_EQ(r.b.running_power, 20);
  CHECK_EQ(r.b.out.fan_rpm, 1800 + (4500 - 1800) * 20 / 100);
  CHECK_EQ(r.air_below_fuel, 0);

  /* FAN-13: a higher fan and pump curve while it runs: no jump, the fan first, then the fuel, each at
   * the FAN-11 rate of its line. */
  {
    burn_params q = r.b.p;
    uint16_t fan0 = r.b.out.fan_rpm, pump0 = r.b.out.pump_cHz;
    q.fan_min_rpm = (uint16_t) (q.fan_min_rpm + 600);
    q.pump_min_cHz = (uint16_t) (q.pump_min_cHz + 60);
    burn_set_params(&r.b, &q);
    int jumps = 0, fuel_first = 0;
    uint16_t fan_was = fan0, pump_was = pump0;
    for (int i = 0; i < (int) (20 * SEC / TICK); i++) {
      run(&r, TICK);
      jumps += abs((int) r.b.out.fan_rpm - fan_was) > 100 || abs((int) r.b.out.pump_cHz - pump_was) > 10;
      fuel_first += r.b.out.pump_cHz > pump0 && r.b.out.fan_rpm < 1800 + 600 + (4500 - 1800 - 600) * 20 / 100;
      fan_was = r.b.out.fan_rpm, pump_was = r.b.out.pump_cHz;
    }
    CHECK_EQ(jumps, 0);
    CHECK_EQ(fuel_first, 0);
    CHECK_EQ(r.b.out.fan_rpm, 1800 + 600 + (4500 - 1800 - 600) * 20 / 100);
    CHECK(!r.b.reshape && r.b.out.pump_cHz > pump0);
    /* Back down: the fuel first, then the fan. */
    q.fan_min_rpm = (uint16_t) (q.fan_min_rpm - 600);
    q.pump_min_cHz = (uint16_t) (q.pump_min_cHz - 60);
    burn_set_params(&r.b, &q);
    run(&r, TICK);
    CHECK(r.b.out.fan_rpm == fan_was && r.b.out.pump_cHz < pump_was);
    run(&r, 20 * SEC);
    CHECK(r.b.out.fan_rpm == fan0 && r.b.out.pump_cHz == pump0 && !r.b.reshape);
    CHECK_EQ(r.air_below_fuel, 0);
    /* Pump max alone starts the reshape too; a setting off the two curves does not. */
    q.pump_max_cHz = (uint16_t) (q.pump_max_cHz - 50);
    burn_set_params(&r.b, &q);
    CHECK(r.b.reshape);
    run(&r, 20 * SEC);
    CHECK(!r.b.reshape);
    q.glow_after_flame_s = 30;
    burn_set_params(&r.b, &q);
    CHECK(!r.b.reshape);
    q.pump_max_cHz = (uint16_t) (q.pump_max_cHz + 50);
    burn_set_params(&r.b, &q);
    run(&r, 20 * SEC);
  }
  burn_set_power(&r.b, 100);
  run(&r, 50 * SEC);

  /* The sequencer refuses a second start while the heater runs. */
  CHECK_EQ(start(&r, HEAT, 30), 0x20);

  burn_stop(&r.b, BURN_WHY_ASKED, r.now);
  CHECK_EQ(burn_state(&r.b), BURN_STATE_STOPPING);
  run(&r, TICK);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(r.b.out.fan_rpm > 0);
  /* The glow at an asked stop: from low up to the set power over 30 s, then off. The burn-off holds
   * the fan of the run (100 %). */
  uint16_t w0 = r.b.out.glow_w;
  run(&r, 25 * SEC);
  CHECK(w0 > 0 && w0 <= 12 && r.b.out.glow_w > 70);
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_max_rpm);
  run(&r, 6 * SEC);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK(run_until_step(&r, BURN_STEP_COOLDOWN, 40 * SEC));
  /* The cooldown fan falls at 20 % of the line each minute, down to the cooldown speed (25 %). */
  run(&r, 60 * SEC); /* the cooldown began during the last 6 s: up to 2 s more of fall (9 rpm/s) */
  CHECK(r.b.out.fan_rpm <= 3960 && r.b.out.fan_rpm >= 3960 - 18);
  /* At the derate limit the fan runs at max, and leaves it 10 C below. */
  r.hx_stuck = 1, r.hx_stuck_c10 = r.b.p.overheat_derate_c10;
  run(&r, TICK);
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_max_rpm);
  r.hx_stuck_c10 = (int16_t) (r.b.p.overheat_derate_c10 - 90);
  run(&r, 4 * MIN);
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_max_rpm);
  r.hx_stuck_c10 = (int16_t) (r.b.p.overheat_derate_c10 - 110);
  run(&r, TICK);
  CHECK_EQ(r.b.out.fan_rpm, 1800 + (4500 - 1800) * 25 / 100);
  r.hx_stuck = 0;
  CHECK_EQ(burn_state(&r.b), BURN_STATE_COOLING);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 20 * MIN));
  CHECK(r.m.hx_c10 < r.b.p.cool_c10);
  CHECK_EQ(r.b.fault, BURN_FAULT_NONE);
  run(&r, TICK);
  CHECK_EQ(r.b.out.fan_rpm, 0);

  /* Off stays off: nothing starts by itself. */
  run(&r, 5 * MIN);
  CHECK_EQ(r.b.step, BURN_STEP_OFF);
  CHECK_EQ(r.b.out.pump_cHz, 0);
}

/* A stop for any cause other than the user's (here the link's dead-man) burns off with no glow. */
static void test_glow_caps_by_supply(void) {
  /* GLW-1: on 12 V an attempt glows as long as its settings ask (270 s preheat, then a slow flame in
   * the 240 s ignition); once the supply has been above 18 V, it stops at 280 s. */
  for (int v24 = 0; v24 < 2; v24++) {
    rig r;
    rig_init(&r, 0, 10);
    r.m.heat_gain = 0.0075;
    r.b.p.preheat_s = 270;
    r.b.p.ignition_s = 240;
    r.b.supply_24v = (uint8_t) v24;
    CHECK_EQ(start(&r, HEAT, 50), 0);
    CHECK(run_until_step(&r, BURN_STEP_RUNNING, 10 * MIN));
    if (v24)
      CHECK(r.max_glow_attempt_ms >= 279 * SEC && r.max_glow_attempt_ms <= 280 * SEC);
    else
      CHECK(r.max_glow_attempt_ms > 300 * SEC);
  }
}

static void test_no_stop_glow_unasked(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  burn_stop(&r.b, BURN_WHY_DEADMAN, r.now);
  uint32_t glow_ms = r.glow_ms;
  run(&r, 40 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_COOLDOWN);
  CHECK_EQ(r.glow_ms, glow_ms);
}

static void test_glow_needs_airflow(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.m.fan_max_rpm = 800; /* below the glow's minimum speed */
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_FAN_RETRY, 15 * SEC)); /* two more tries (FAN-5) ... */
  CHECK(run_until_step(&r, BURN_STEP_OFF, 60 * SEC));       /* ... then a lockout */
  CHECK_EQ(r.b.fan_stalls, 3);
  CHECK(r.b.fault_latched);
  CHECK_EQ(r.b.fault, BURN_FAULT_FAN);
  CHECK_EQ(r.b.why, BURN_WHY_FAN_SPIN_UP);
  CHECK_EQ(r.glow_ms, 0);
  CHECK_EQ(r.pump_ms, 0);
}

/* The flame never catches: the reading rises (the sensor works, OVH-7), but less than the flame
 * rise. */
static void test_no_ignition(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.m.heat_gain = 0.0075;
  r.b.p.ignition_pct = 10;
  CHECK_EQ(start(&r, HEAT, 50), 0);
  /* Before the flame, fan and fuel rise only to the ignition power, however much is asked. */
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 2 * MIN));
  run(&r, 85 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_IGNITION);
  CHECK_EQ(r.b.out.fan_rpm, 1800 + (4500 - 1800) * 10 / 100);
  CHECK_EQ(r.b.out.pump_cHz, 160 + (550 - 160) * 10 / 100);
  CHECK(run_until_step(&r, BURN_STEP_PURGE, 3 * MIN));
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_max_rpm);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK(run_until_step(&r, BURN_STEP_PREHEAT, 2 * MIN));
  CHECK_EQ(r.b.attempt, 2);
  rig s = r; /* a stop in the second preheat: burn-off and cooldown, not straight to off */
  burn_stop(&s.b, BURN_WHY_ASKED, s.now);
  CHECK_EQ(s.b.step, BURN_STEP_BURN_OFF);
  CHECK(run_until_step(&s, BURN_STEP_COOLDOWN, 3 * MIN));
  CHECK(run_until_step(&r, BURN_STEP_BURN_OFF, 3 * MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_START);
  CHECK_EQ(r.b.why, BURN_WHY_NO_FLAME);
  CHECK(r.max_glow_attempt_ms <= r.b.p.glow_attempt_max_s * SEC);
  CHECK(r.glow_ms <= r.b.p.glow_window_max_s * SEC);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 5 * MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_START); /* the fault shows until the next start */

  /* 24 V supply: what is left of the plug's 10-minute allowance does not hold a full preheat, so a
   * new start waits (GLW-1). */
  r.b.supply_24v = 1;
  r.b.p.preheat_s = 90;
  CHECK_EQ(start(&r, HEAT, 50), 0x2F);
  CHECK(r.b.fault == BURN_FAULT_NONE && r.b.why == BURN_WHY_GLOW_WINDOW); /* the reason Status shows */
  run(&r, 10 * MIN);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(r.b.fault == BURN_FAULT_NONE && r.b.why == BURN_WHY_NONE);
}

/* OVH-7: a sensor that does not see the chamber. The flame lights, the reading stays the same.
 * Both attempts run (a dry first attempt looks the same), then it is a sensor fault. */
static void test_no_temp_rise(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.hx_stuck = 1;
  r.hx_stuck_c10 = 100;
  CHECK_EQ(start(&r, HEAT, 50), 0);
  /* OVH-7: a flame rise that holds less than 5 s is noise, not a flame and not a rise. */
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 2 * MIN));
  r.hx_stuck_c10 = 100 + 200;
  run(&r, 4 * SEC);
  r.hx_stuck_c10 = 100;
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_IGNITION);
  CHECK(!r.b.rise_seen);
  CHECK(run_until_step(&r, BURN_STEP_PURGE, 3 * MIN));
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 2 * MIN));
  CHECK_EQ(r.b.attempt, 2);
  run(&r, 30 * SEC);
  CHECK(r.m.lit); /* a flame that the sensor does not see */
  CHECK_EQ(r.b.step, BURN_STEP_IGNITION);
  CHECK(run_until_step(&r, BURN_STEP_BURN_OFF, 2 * MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_SENSOR);
  CHECK_EQ(r.b.why, BURN_WHY_NO_TEMP_RISE);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 5 * MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_SENSOR);
}

static void test_flame_out(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 80), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  run(&r, 5 * MIN);
  r.m.kill_flame = 1;
  CHECK(run_until_step(&r, BURN_STEP_BURN_OFF, 3 * MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_FLAME_OUT);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 20 * MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_FLAME_OUT);
}

/* OVH-11: in the warm-up, a fall of 30 C below the top of the last 2 minutes (two samples 10 s
 * apart) is a flame-out; a slower fall of the same size is not. In the run, a fall of 40 C below the
 * run's peak is. */
static void test_flame_out_limits(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.b.p.warm_up_s = 600; /* room for the slow fall */
  CHECK_EQ(start(&r, HEAT, 0), 0);
  CHECK(run_until_step(&r, BURN_STEP_WARM_UP, 10 * MIN));
  r.hx_stuck = 1;
  int16_t top = (int16_t) (r.b.start_c10 + 900); /* the falls stay above the floor (start + 25 C) */
  r.hx_stuck_c10 = top;
  run(&r, 2 * MIN + 10 * SEC);
  for (int k = 1; k <= 8; k++) { /* 32 C in 4 minutes: 8 C a minute */
    r.hx_stuck_c10 = (int16_t) (top - 40 * k);
    run(&r, 30 * SEC);
  }
  CHECK_EQ(r.b.step, BURN_STEP_WARM_UP);
  run(&r, 2 * MIN + 10 * SEC); /* steady: the slow fall leaves the 2-minute window */
  top = r.hx_stuck_c10;
  r.hx_stuck_c10 = (int16_t) (top - 290);
  run(&r, 30 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_WARM_UP);
  r.hx_stuck_c10 = (int16_t) (top - 310);
  run(&r, 25 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK(r.b.fault == BURN_FAULT_FLAME_OUT && r.b.why == BURN_WHY_FLAME_LOST);
  CHECK_EQ(r.b.out.pump_cHz, 0);

  rig q;
  rig_init(&q, 0, 10);
  CHECK_EQ(start(&q, HEAT, 0), 0);
  CHECK(run_until_step(&q, BURN_STEP_RUNNING, 10 * MIN));
  q.hx_stuck = 1;
  q.hx_stuck_c10 = (int16_t) q.m.hx_c10;
  run(&q, 2 * SEC);
  int16_t peak = q.b.peak_c10;
  q.hx_stuck_c10 = (int16_t) (peak - 390);
  run(&q, 2 * SEC);
  CHECK_EQ(q.b.step, BURN_STEP_RUNNING);
  q.hx_stuck_c10 = (int16_t) (peak - 410);
  run(&q, TICK);
  CHECK_EQ(q.b.step, BURN_STEP_BURN_OFF);
  CHECK(q.b.fault == BURN_FAULT_FLAME_OUT && q.b.why == BURN_WHY_FLAME_LOST);
}

/* OVH-11, the floor: a flame seen at start + 28 C dies, and the reading falls slowly back to the start
 * reading. That fall is too small for the two rules above. Under start + 25 C in two samples 10 s
 * apart is a flame-out: the stop comes within 30 s of the crossing. */
static void test_flame_out_low_peak(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 0), 0);
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 2 * MIN));
  r.hx_stuck = 1;
  r.hx_stuck_c10 = (int16_t) (r.b.start_c10 + 280);
  CHECK(run_until_step(&r, BURN_STEP_WARM_UP, 10 * SEC));
  const int16_t floor_c10 = (int16_t) (r.b.start_c10 + r.b.p.flame_rise_c10);
  uint32_t crossed = 0;
  for (int i = 0; i < 300 && r.b.step != BURN_STEP_BURN_OFF; i++) { /* 0.1 C a second */
    if (r.hx_stuck_c10 > r.b.start_c10)
      r.hx_stuck_c10--;
    if (crossed == 0 && r.hx_stuck_c10 < floor_c10)
      crossed = r.now;
    run(&r, SEC);
  }
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK(r.b.fault == BURN_FAULT_FLAME_OUT && r.b.why == BURN_WHY_FLAME_LOST);
  CHECK(crossed != 0 && r.now - crossed <= 30 * SEC);
  CHECK_EQ(r.b.out.pump_cHz, 0);
}

/* The floor at the lowest power, from a cold and from a warm start: a normal run never trips it. */
static void test_floor_at_lowest_power(void) {
  const double ambient[] = {-20, 25};
  for (unsigned k = 0; k < 2; k++) {
    rig r;
    rig_init(&r, 0, ambient[k]);
    r.board_c10 = (int16_t) (ambient[k] * 10);
    CHECK_EQ(start(&r, HEAT, 0), 0);
    CHECK(run_until_step(&r, BURN_STEP_RUNNING, 10 * MIN));
    run(&r, 60 * MIN);
    CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
    CHECK_EQ(r.b.fault, BURN_FAULT_NONE);
    CHECK(r.m.hx_c10 > r.b.start_c10 + 3 * r.b.p.flame_rise_c10);
  }
}

static void test_flame_out_after_cut(void) {
  /* A big power cut cools the heat exchanger by itself: no flame-out. A flame that dies just
   * after the cut, or long after, still stops the run. */
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 100), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  run(&r, 10 * MIN);
  int16_t hot = r.m.hx_c10 > 0 ? (int16_t) r.m.hx_c10 : 0;
  burn_set_power(&r.b, 10);
  run(&r, 15 * MIN);
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
  CHECK_EQ(r.b.fault, BURN_FAULT_NONE);
  CHECK(hot - (int16_t) r.m.hx_c10 > r.b.p.flame_lost_c10); /* a drop past the flame-out limit */
  r.m.kill_flame = 1;
  CHECK(run_until_step(&r, BURN_STEP_BURN_OFF, 3 * MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_FLAME_OUT);

  rig q;
  rig_init(&q, 0, 10);
  CHECK_EQ(start(&q, HEAT, 100), 0);
  CHECK(run_until_step(&q, BURN_STEP_RUNNING, 5 * MIN));
  run(&q, 10 * MIN);
  burn_set_power(&q.b, 10);
  run(&q, 20 * SEC);
  q.m.kill_flame = 1;
  CHECK(run_until_step(&q, BURN_STEP_BURN_OFF, 3 * MIN));
  CHECK_EQ(q.b.fault, BURN_FAULT_FLAME_OUT);
}

/* PMP-20, FAN-12: the board's fuel trim scales the pump rate of the asked power and never takes it
 * past the pump's maximum. The fan trim scales the fan speed; the fuel is not held back by the slower
 * fan (FAN-11 reads the measured speed on the untrimmed line). */
static void test_board_trims(void) {
  rig r;
  rig_init(&r, 0, 30);
  r.m.heat_gain = 0.0213; /* below Overheat derate also with the pump at 6 Hz: no overheat trim */
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_PREHEAT, MIN));
  CHECK_EQ(burn_power_pct(&r.b), 0); /* nothing on the power line before the ignition */
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, MIN));
  run(&r, 10 * SEC);
  CHECK(burn_power_pct(&r.b) > 1 && burn_power_pct(&r.b) <= 26); /* the ignition ramp, up to 25 % */
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  for (int i = 0; i < 3000; i++)
    tick(&r);
  uint16_t pump = r.b.out.pump_cHz, fan = r.b.out.fan_rpm;
  burn_set_fuel_trim(&r.b, -20);
  tick(&r);
  CHECK_EQ(r.b.out.pump_cHz, pump * 80 / 100);
  CHECK_EQ(r.b.out.fan_rpm, fan);
  CHECK_EQ(r.b.running_power, 50);
  burn_set_fuel_trim(&r.b, 0);
  burn_set_fan_trim(&r.b, -20);
  for (int i = 0; i < 3000; i++)
    tick(&r);
  CHECK_EQ(r.b.out.fan_rpm, fan * 80 / 100);
  CHECK_EQ(r.b.out.pump_cHz, pump);
  CHECK_EQ(r.b.power_reason, BURN_POWER_AT_ASKED);
  /* Fan max and Pump max do not hold the trims: the fan goes past its maximum up to its speed at
   * 10 V, the pump up to its 6 Hz limit, and the applied fuel trim says so. */
  burn_set_fan_trim(&r.b, 30);
  burn_set_fuel_trim(&r.b, 30);
  burn_set_power(&r.b, 100);
  for (int i = 0; i < 3000; i++)
    tick(&r);
  CHECK(r.b.p.fan_max_rpm * 130 / 100 > FAN_RPM_AT_10V);
  CHECK_EQ(r.b.out.fan_rpm, FAN_RPM_AT_10V);
  CHECK_EQ(r.b.out.pump_cHz, 600);
  CHECK(r.b.fuel_trim_applied > 0 && r.b.fuel_trim_applied < 30);
  CHECK_EQ(r.b.power_reason, BURN_POWER_FAN_BEHIND); /* FAN-11: the fuel follows the air the fan carries */
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
  /* Pump min does not hold a fuel trim down. */
  burn_set_fan_trim(&r.b, 0);
  burn_set_fuel_trim(&r.b, -30);
  burn_set_power(&r.b, 1);
  for (int i = 0; i < 6000; i++)
    tick(&r);
  CHECK(r.b.out.pump_cHz < r.b.p.pump_min_cHz);
  CHECK_EQ(r.b.fuel_trim_applied, -30);
}

/* The power (%) that the model's fan carries on the fan line. */
static double carried(const rig *r) {
  double c = (r->m.fan_rpm - r->b.p.fan_min_rpm) * 100.0 / (r->b.p.fan_max_rpm - r->b.p.fan_min_rpm);
  return c < 0 ? 0 : c;
}

/* Runs for ms. Returns the most that the fuel was above what the fan carries (%), and the largest pump
 * step up of one tick in *up. */
static double fuel_lead(rig *r, uint32_t ms, int *up) {
  double lead = -100;
  for (uint32_t t = 0; t < ms; t += TICK) {
    double c = carried(r); /* what the pass reads: the speed of the tick before */
    int was = r->b.out.pump_cHz;
    tick(r);
    if (r->b.fuel_mp / 1000.0 - c > lead)
      lead = r->b.fuel_mp / 1000.0 - c;
    if (r->b.out.pump_cHz - was > *up)
      *up = r->b.out.pump_cHz - was;
  }
  return lead;
}

/* FAN-11: the fuel stays behind the measured fan in the ignition, the warm-up and the run. */
static void test_fuel_behind_fan(void) {
  rig r;
  int up = 0;
  rig_init(&r, 0, 10);
  /* Ignition: a fan that comes only to 1900 rpm holds the fuel; free again, the fuel catches up on a
   * ramp. The reason tells the ignition. */
  r.m.no_ignition = 1;
  r.m.fan_max_rpm = 1900;
  CHECK_EQ(start(&r, HEAT, 20), 0);
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 2 * MIN));
  CHECK(fuel_lead(&r, 45 * SEC, &up) < 2.5);
  CHECK(r.b.fuel_mp < 7000 && r.b.air_mp > 14000);
  CHECK_EQ(r.b.power_reason, BURN_POWER_IGNITION);
  r.m.fan_max_rpm = 6000;
  up = 0;
  CHECK(fuel_lead(&r, 15 * SEC, &up) < 2.5);
  CHECK(r.b.fuel_mp >= 19000 && up <= 3); /* 2.5 % a second: 1 cHz a tick */

  /* Warm-up: a new asked power near its end, up and down, makes no step. */
  r.m.no_ignition = 0;
  CHECK(run_until_step(&r, BURN_STEP_WARM_UP, 2 * MIN));
  run(&r, 50 * SEC);
  burn_set_power(&r.b, 100);
  up = 0;
  CHECK(fuel_lead(&r, 5 * SEC, &up) < 2.5);
  CHECK(r.b.step == BURN_STEP_WARM_UP && up <= 3 && r.b.fuel_mp < 40000);
  uint16_t pump = r.b.out.pump_cHz;
  burn_set_power(&r.b, 1);
  tick(&r);
  CHECK(pump - r.b.out.pump_cHz <= 3);
  burn_set_power(&r.b, 100);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, MIN));
  CHECK(fuel_lead(&r, 2 * MIN, &up) < 2.5);
  CHECK(r.b.running_power == 100 && r.b.power_reason == BURN_POWER_AT_ASKED);

  /* A steady run: the speed loop's error and a dip of 0.9 s change nothing. */
  pump = r.b.out.pump_cHz;
  int moved = 0;
  for (int i = 0; i < 600; i++) {
    r.m.fan_rpm = i >= 300 && i < 309 ? 3500 : i % 4 < 2 ? 4454 : 4546;
    tick(&r);
    moved += r.b.out.pump_cHz != pump;
  }
  CHECK_EQ(moved, 0);
  /* The fan drops to the middle of its line and stays there: the fuel follows 1 s later. */
  r.m.fan_rpm = r.m.fan_max_rpm = 3150;
  run(&r, SEC);
  CHECK_EQ(r.b.out.pump_cHz, pump);
  run(&r, 2 * TICK);
  CHECK(r.b.fuel_mp <= 52000 && r.b.fuel_mp >= 50000);
  CHECK_EQ(r.b.power_reason, BURN_POWER_FAN_BEHIND);
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_max_rpm); /* the command stays up */
  CHECK(r.b.fuel_cut_ms != 0);                  /* OVH-11: its allowance runs */
  pump = r.b.out.pump_cHz;
  run(&r, 10 * MIN);
  CHECK(r.b.out.pump_cHz == pump && r.b.step == BURN_STEP_RUNNING && r.b.fault == BURN_FAULT_NONE);
  /* It recovers: the fuel rises on the ramp. */
  r.m.fan_max_rpm = 6000;
  up = 0;
  CHECK(fuel_lead(&r, 10 * SEC, &up) < 2.5);
  CHECK(up <= 11 && r.b.running_power < 80); /* 2.5 % a second, in steps of 1 % */
  run(&r, 20 * SEC);
  CHECK_EQ(r.b.running_power, 100);
}

/* OVH-15: a heater that runs too hot at full power. Above 235 C the fuel is trimmed on a line, up to
 * 30 % at 250 C, with no step; the fan keeps its full speed. It holds short of the stop. */
static void test_overheat_derate_holds(void) {
  rig r;
  rig_init(&r, 0, 30);
  r.m.heat_gain = 0.034;
  CHECK_EQ(start(&r, HEAT, 100), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  double peak = 0;
  int pump_step = 0, prev = r.b.out.pump_cHz;
  for (int i = 0; i < 20000; i++) {
    tick(&r);
    if (r.m.hx_c10 > peak)
      peak = r.m.hx_c10;
    if (prev - (int) r.b.out.pump_cHz > pump_step)
      pump_step = prev - (int) r.b.out.pump_cHz;
    prev = r.b.out.pump_cHz;
  }
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
  CHECK(peak > 2350 && peak < 2500);
  CHECK_EQ(r.b.running_power, 100); /* the power before the trim, the fan's */
  CHECK(r.b.power_reason == BURN_POWER_OVERHEAT_TRIM && r.b.overheat_trim > 0 && r.b.overheat_trim <= 30);
  CHECK(r.b.out.pump_cHz < r.b.p.pump_max_cHz && r.b.out.pump_cHz >= r.b.p.pump_max_cHz * 7 / 10);
  CHECK_EQ(r.b.out.fan_rpm, r.b.p.fan_max_rpm);
  CHECK(pump_step <= 10); /* 0.1 Hz in a tick at most: a slope */
  CHECK_EQ(r.air_below_fuel, 0);
  /* Cooler fuel: the trim comes off and the full power returns. */
  r.m.heat_gain = 0.02;
  run(&r, 10 * MIN);
  CHECK_EQ(r.b.running_power, 100);
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
}

/* OVH-15: the overheat trim stops at Pump min. */
static void test_overheat_trim_floor(void) {
  rig r;
  rig_init(&r, 0, 30);
  CHECK_EQ(start(&r, HEAT, 10), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  run(&r, 30 * SEC);
  r.hx_stuck = 1;
  r.hx_stuck_c10 = (int16_t) (r.b.p.overheat_stop_c10 - 10); /* a trim of about 29 % */
  run(&r, TICK);
  CHECK_EQ(r.b.out.pump_cHz, r.b.p.pump_min_cHz);
  CHECK(r.b.overheat_trim > 0 && r.b.power_reason == BURN_POWER_OVERHEAT_TRIM);
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
}

static void test_overheat_limit(void) {
  rig r;
  rig_init(&r, 0, 30);
  r.m.heat_gain = 0.12; /* a heater that overheats even at the lowest fuel with full air */
  CHECK_EQ(start(&r, HEAT, 100), 0);
  int trimmed = 0;
  for (int i = 0; i < 6000 && r.b.step != BURN_STEP_BURN_OFF; i++) {
    tick(&r);
    if (r.m.hx_c10 >= 2500 && r.b.out.pump_cHz < r.b.p.pump_max_cHz)
      trimmed = 1;
  }
  CHECK(trimmed);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.fault, BURN_FAULT_OVERHEAT);
  CHECK_EQ(r.b.why, BURN_WHY_OVERHEAT_LIMIT);
  CHECK(r.m.hx_c10 < 2700); /* the stop comes well before the hardware latch */
}

static void test_overheat_latch(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.latch = 1;
  run(&r, TICK);
  /* OVH-4: fuel off at once, the fan keeps going to cool it. */
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(r.b.out.fan_rpm > 0);
  CHECK_EQ(r.b.fault, BURN_FAULT_OVERHEAT);
  CHECK(r.b.fault_latched);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN));
  CHECK_EQ(start(&r, HEAT, 50), 0x2F);
  burn_inputs in = inputs(&r);
  CHECK_EQ(burn_fault_reset(&r.b, &in), 0x2F); /* still tripped */
  r.latch = 0;
  in = inputs(&r);
  CHECK_EQ(burn_fault_reset(&r.b, &in), 0);
  CHECK_EQ(start(&r, HEAT, 50), 0);
}

/* Five latched causes at once: the fault that stopped the run stays the one shown, pass after pass,
 * until a fault reset; each other cause still blocks the reset. A later stop of another kind (a fan
 * stall) does not replace it either. */
static void test_latched_fault_stays(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.latch = 1;
  run(&r, TICK);
  CHECK(r.b.fault_latched && r.b.fault == BURN_FAULT_OVERHEAT && r.b.why == BURN_WHY_OVERHEAT_LATCH);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  r.glow_fault = 1;
  r.pump_fault = 1;
  r.co = 1;
  r.mcu_fault = BURN_WHY_TICK;
  int changed = 0;
  for (int i = 0; i < 50; i++) {
    tick(&r);
    changed += r.b.fault != BURN_FAULT_OVERHEAT || r.b.why != BURN_WHY_OVERHEAT_LATCH;
  }
  CHECK_EQ(changed, 0);
  CHECK(r.b.fault_latched && r.b.out.pump_cHz == 0 && r.b.out.glow_w == 0);
  /* The burn-off and cooldown that the first fault started go on: the fan runs. */
  CHECK(r.b.step == BURN_STEP_BURN_OFF || r.b.step == BURN_STEP_COOLDOWN);
  CHECK(r.b.out.fan_rpm > 0);
  /* Every cause blocks the reset, the first gone or not. */
  burn_inputs in;
  const uint8_t *causes[] = {&r.latch, &r.glow_fault, &r.pump_fault, &r.co, &r.mcu_fault};
  for (unsigned k = 0; k < 5; k++) {
    in = inputs(&r);
    CHECK_EQ(burn_fault_reset(&r.b, &in), 0x2F);
    *(uint8_t *) causes[k] = 0;
  }
  CHECK_EQ(r.b.fault, BURN_FAULT_OVERHEAT);
  /* A fan stall in the cooldown: the usual retries, then a lockout, but the fault shown stays. */
  CHECK(run_until_step(&r, BURN_STEP_COOLDOWN, 5 * MIN));
  r.m.fan_stalled = 1;
  CHECK(run_until_step(&r, BURN_STEP_FAN_RETRY, 10 * SEC));
  CHECK(r.b.fault == BURN_FAULT_OVERHEAT && r.b.why == BURN_WHY_OVERHEAT_LATCH);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 2 * MIN));
  CHECK_EQ(r.b.fan_stalls, 3);
  CHECK(r.b.fault == BURN_FAULT_OVERHEAT && r.b.why == BURN_WHY_OVERHEAT_LATCH);
  r.m.fan_stalled = 0;
  CHECK(r.b.fault == BURN_FAULT_OVERHEAT && r.b.why == BURN_WHY_OVERHEAT_LATCH);
  in = inputs(&r);
  CHECK_EQ(burn_fault_reset(&r.b, &in), 0);
  CHECK(r.b.fault == BURN_FAULT_NONE && !r.b.fault_latched);
  /* One cause latches with the heater off, and a second cause comes later: the first stays. */
  r.co = 1;
  tick(&r);
  CHECK(r.b.fault_latched && r.b.fault == BURN_FAULT_CO);
  r.latch = 1;
  run(&r, 10 * TICK);
  CHECK(r.b.fault == BURN_FAULT_CO && r.b.why == BURN_WHY_CO);
}

/* burn_latch_causes names each latched cause present as the fault and reason latch() gives it alone. */
static void test_latch_causes(void) {
  struct {
    uint8_t *flag;
    uint8_t value;
  } one[6];
  rig r;
  uint8_t *flags[] = {&r.latch, &r.glow_fault, &r.fan_fault, &r.pump_fault, &r.co, &r.mcu_fault};
  const uint8_t values[] = {1, 1, 2, 1, 1, BURN_WHY_VDDA_LOW};
  for (unsigned k = 0; k < 6; k++)
    one[k].flag = flags[k], one[k].value = values[k];
  burn_cause c[BURN_CAUSES_MAX];
  for (unsigned k = 0; k < 6; k++) {
    rig_init(&r, 0, 10);
    *one[k].flag = one[k].value;
    burn_inputs in = inputs(&r);
    CHECK_EQ(burn_latch_causes(&in, c), 1);
    tick(&r);
    CHECK(r.b.fault_latched && c[0].fault == r.b.fault && c[0].why == r.b.why);
  }
  /* None, and all at once. */
  rig_init(&r, 0, 10);
  burn_inputs in = inputs(&r);
  CHECK_EQ(burn_latch_causes(&in, c), 0);
  in.fan_fault = 1; /* a stall: the sequencer retries it and does not latch it */
  CHECK_EQ(burn_latch_causes(&in, c), 0);
  for (unsigned k = 0; k < 6; k++)
    *one[k].flag = one[k].value;
  in = inputs(&r);
  CHECK_EQ(burn_latch_causes(&in, c), 6);
  CHECK(c[0].fault == BURN_FAULT_MCU && c[0].why == BURN_WHY_VDDA_LOW);
}

static void test_co_alarm(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.co = 1;
  run(&r, TICK);
  CHECK_EQ(r.b.fault, BURN_FAULT_CO);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  r.co = 0;
  CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN));
  CHECK_EQ(start(&r, HEAT, 50), 0x2F); /* latched until a user reset */
}

/* PWR-5, GLW-1: the supply or the clock of the safety MCU fails. The run ends at once: fuel and
 * glow off, then burn-off and cooldown if fuel went in. The fault stays latched until the cause
 * goes and the user resets it. Nothing starts until then. */
static void test_mcu_fault(void) {
  static const uint8_t whys[] = {BURN_WHY_VDDA_HIGH, BURN_WHY_VDDA_LOW, BURN_WHY_TICK};
  for (unsigned i = 0; i < sizeof(whys); i++) {
    rig r;
    rig_init(&r, 0, 10);
    CHECK_EQ(start(&r, HEAT, 50), 0);
    CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
    r.mcu_fault = whys[i];
    run(&r, TICK);
    CHECK_EQ(r.b.fault, BURN_FAULT_MCU);
    CHECK_EQ(r.b.why, whys[i]);
    CHECK(r.b.fault_latched);
    CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
    CHECK_EQ(r.b.out.pump_cHz, 0);
    CHECK_EQ(r.b.out.glow_w, 0);
    CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN));
    burn_inputs in = inputs(&r);
    CHECK_EQ(burn_fault_reset(&r.b, &in), 0x2F); /* the cause is still there */
    CHECK_EQ(start(&r, FAN, 50), 0x2F);
    r.mcu_fault = 0;
    CHECK_EQ(start(&r, HEAT, 50), 0x2F); /* latched until a user reset */
    in = inputs(&r);
    CHECK_EQ(burn_fault_reset(&r.b, &in), 0);
    CHECK_EQ(start(&r, HEAT, 50), 0);
  }
  /* In preheat (no fuel yet): directly to off. Off: latched at once, and no start. */
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_PREHEAT, 30 * SEC));
  r.mcu_fault = BURN_WHY_VDDA_LOW;
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_OFF);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK_EQ(r.b.out.fan_rpm, 0);
  rig_init(&r, 0, 10);
  r.mcu_fault = BURN_WHY_TICK;
  run(&r, TICK);
  CHECK_EQ(r.b.fault, BURN_FAULT_MCU);
  CHECK(r.b.fault_latched);
  CHECK_EQ(start(&r, PRIME, 50), 0x2F);
}

static void test_glow_stage_fault(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 1 * MIN));
  r.glow_fault = 1; /* for example, current between pulses: the low side is stuck on */
  run(&r, TICK);
  CHECK_EQ(r.b.fault, BURN_FAULT_GLOW);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN));
  CHECK_EQ(start(&r, HEAT, 50), 0x2F); /* no restart: someone must inspect the board */
}

static void test_fan_stage_faults(void) {
  /* The fan switch sticks on during the run: fuel off, then burn-off and cooldown (the fan runs). */
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.fan_fault = 2;
  run(&r, TICK);
  CHECK_EQ(r.b.fault, BURN_FAULT_FAN);
  CHECK_EQ(r.b.why, BURN_WHY_FAN_STAGE);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(r.b.fault_latched);

  /* The fan stage reports a stall: everything goes off at once (no air) and the fan stage clears.
   * Then the fan tries again and cools the heater down (FAN-5). */
  rig r2;
  rig_init(&r2, 0, 10);
  CHECK_EQ(start(&r2, HEAT, 50), 0);
  CHECK(run_until_step(&r2, BURN_STEP_RUNNING, 5 * MIN));
  r2.fan_fault = 1;
  run(&r2, TICK);
  CHECK_EQ(r2.b.step, BURN_STEP_FAN_RETRY);
  CHECK_EQ(burn_state(&r2.b), BURN_STATE_STOPPING);
  CHECK_EQ(r2.b.why, BURN_WHY_FAN_STALL);
  CHECK_EQ(r2.b.out.fan_rpm, 0);
  CHECK_EQ(r2.b.out.pump_cHz, 0);
  CHECK_EQ(r2.b.out.glow_w, 0);
  CHECK_EQ(r2.fan_fault, 0);
  CHECK(!r2.b.fault_latched);
  CHECK(run_until_step(&r2, BURN_STEP_COOLDOWN, 6 * SEC));
  CHECK(run_until_step(&r2, BURN_STEP_OFF, 20 * MIN));
  CHECK_EQ(r2.b.why, BURN_WHY_FAN_STALL);
  CHECK(!r2.b.fault_latched);
  CHECK_EQ(start(&r2, HEAT, 50), 0); /* the user may start again */
}

static void test_precheck(void) {
  /* Nothing runs until the self-test passes. */
  rig r;
  rig_init(&r, 0, 10);
  r.precheck = BURN_PRECHECK_RUNNING;
  CHECK_EQ(start(&r, HEAT, 50), 0);
  run(&r, 1 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_PRE_CHECK);
  CHECK_EQ(r.b.out.fan_rpm, 0);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK_EQ(r.b.out.glow_w, 0);
  r.precheck = BURN_PRECHECK_PASSED;
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_SELF_TEST);

  /* A failed self-test: a pump fault, no restart until a reset. */
  rig r2;
  rig_init(&r2, 0, 10);
  r2.precheck = BURN_PRECHECK_FAILED_PUMP;
  CHECK_EQ(start(&r2, HEAT, 50), 0);
  run(&r2, TICK);
  CHECK_EQ(r2.b.step, BURN_STEP_OFF);
  CHECK_EQ(r2.b.fault, BURN_FAULT_PUMP);
  CHECK_EQ(r2.b.why, BURN_WHY_SELF_TEST);
  CHECK_EQ(start(&r2, HEAT, 50), 0x2F);
  CHECK_EQ(r2.pump_ms, 0);

  /* One that never ends: a start fault after its time. */
  rig r3;
  rig_init(&r3, 0, 10);
  r3.precheck = BURN_PRECHECK_RUNNING;
  CHECK_EQ(start(&r3, PRIME, 0), 0);
  run(&r3, 3 * SEC);
  CHECK_EQ(r3.b.step, BURN_STEP_OFF);
  CHECK_EQ(r3.b.fault, BURN_FAULT_START);
  CHECK_EQ(r3.pump_ms, 0);
}

static void test_pump_stage_fault(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.pump_fault = 2; /* current between strokes: the low side conducts */
  run(&r, TICK);
  CHECK_EQ(r.b.fault, BURN_FAULT_PUMP);
  CHECK_EQ(r.b.why, BURN_WHY_PUMP_STAGE);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(r.b.out.fan_rpm > 0); /* the fan still cools it */
  r.pump_fault = 0;
  CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN));
  CHECK_EQ(start(&r, HEAT, 50), 0x2F); /* latched until a reset */
}

static void test_board_derate(void) {
  rig r;
  rig_init(&r, 0, 10);
  /* The cap: no derate up to 85 C; then the highest level whose fan current fits. */
  CHECK_EQ(burn_power_cap(&r.b, 850), 100);
  CHECK_EQ(burn_power_cap(&r.b, BURN_UNKNOWN_TEMP), 100);
  CHECK_EQ(burn_power_cap(&r.b, 900), 77);  /* 2.8 A allowed: level 8 (2.73 A) fits, 9 (3.31) not */
  CHECK_EQ(burn_power_cap(&r.b, 950), 55);  /* 1.7 A: level 6 (1.55 A) */
  CHECK_EQ(burn_power_cap(&r.b, 1000), 0);  /* the lowest level */
  CHECK_EQ(burn_power_cap(&r.b, 1200), 0);

  CHECK_EQ(start(&r, HEAT, 100), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  run(&r, 20 * SEC);
  CHECK_EQ(r.b.running_power, 100);
  r.board_c10 = 900;
  run(&r, TICK);
  CHECK_EQ(r.b.running_power, 77); /* the fuel steps down at once */
  CHECK(r.b.out.fan_rpm > 1800 + (4500 - 1800) * 77 / 100); /* the air follows */
  run(&r, 15 * SEC);
  CHECK_EQ(r.b.out.fan_rpm, 1800 + (4500 - 1800) * 77 / 100);
  r.board_c10 = 600; /* cooled again: fan and fuel back up together (FAN-11) */
  run(&r, 30 * SEC);
  CHECK_EQ(r.b.running_power, 100);
  CHECK_EQ(r.air_below_fuel, 0);

  /* The cap holds a fan-only run down the same way. */
  rig r2;
  rig_init(&r2, 0, 10);
  r2.board_c10 = 950;
  CHECK_EQ(start(&r2, FAN, 100), 0);
  run(&r2, TICK);
  CHECK_EQ(r2.b.out.fan_rpm, 1800 + (4500 - 1800) * 55 / 100);
}

/* PWR-2: when the input budget leaves the fan less than its recorded current, the sequencer caps
 * the run at the highest level whose fan current fits, as for a hot board. The fuel follows the
 * air. The tighter of the two caps holds. */
static void test_budget_fan_cap(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(burn_power_cap(&r.b, 400), 100); /* no limit by default */
  r.b.fan_budget_ma = 3900;
  CHECK_EQ(burn_power_cap(&r.b, 400), 100);
  r.b.fan_budget_ma = 1400;
  CHECK_EQ(burn_power_cap(&r.b, 400), 44); /* level 5 (1.36 A) */
  r.b.fan_budget_ma = 0;
  CHECK_EQ(burn_power_cap(&r.b, 400), 0);  /* the lowest level */
  r.b.fan_budget_ma = 1400;
  CHECK_EQ(burn_power_cap(&r.b, 980), 22); /* the board's 1.04 A is tighter */
  CHECK_EQ(burn_power_cap(&r.b, 880), 44); /* the budget's 1.4 A is */

  r.b.fan_budget_ma = 0xFFFFu;
  CHECK_EQ(start(&r, HEAT, 100), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  run(&r, 20 * SEC);
  CHECK_EQ(r.b.running_power, 100);
  r.b.fan_budget_ma = 1400;
  run(&r, TICK);
  CHECK_EQ(r.b.running_power, 44); /* the fuel steps down at once */
  run(&r, 40 * SEC);
  CHECK_EQ(r.b.out.fan_rpm, 1800 + (4500 - 1800) * 44 / 100);
  r.b.fan_budget_ma = 0xFFFFu;
  run(&r, 60 * SEC);
  CHECK_EQ(r.b.running_power, 100);
  CHECK_EQ(r.air_below_fuel, 0);
}

static void test_board_too_hot(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 60), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.board_c10 = 1060;
  run(&r, 9 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING); /* at the lowest power, for a while */
  CHECK_EQ(r.b.running_power, 0);
  run(&r, 2 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.fault, BURN_FAULT_OVERHEAT);
  CHECK_EQ(r.b.why, BURN_WHY_BOARD_HOT);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN)); /* the cooldown keeps its full fan */
}

static void test_plug_refused(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_PREHEAT, 10 * SEC));
  r.plug_refused = 3; /* the probe says a 12 V plug, set as 24 V, on a 24 V supply */
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_OFF);
  CHECK_EQ(r.b.fault, BURN_FAULT_GLOW);
  CHECK_EQ(r.b.why, BURN_WHY_PLUG_TYPE);
  CHECK_EQ(r.pump_ms, 0); /* no fuel went in */
  CHECK(!r.b.fault_latched); /* fix the setting and start again */
  /* A fault reset clears the shown fault, though none was latched. */
  burn_inputs in = inputs(&r);
  CHECK_EQ(burn_fault_reset(&r.b, &in), 0);
  CHECK(r.b.fault == BURN_FAULT_NONE && r.b.why == BURN_WHY_NONE && r.b.step == BURN_STEP_OFF);
  CHECK_EQ(burn_fault_reset(&r.b, &in), 0x2F); /* nothing shown: nothing to reset */
  r.plug_refused = 0;
  CHECK_EQ(start(&r, HEAT, 50), 0);
}

/* CHK-4: a check up with the fan stuck at 0 rpm ends with the fan fault, with no glow and no pump. */
static void test_checkup_fan_stuck(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.m.fan_stalled = 1;
  CHECK_EQ(start(&r, CHECKUP, 0), 0);
  CHECK(run_until_step(&r, BURN_STEP_CHECK_FAN, SEC));
  CHECK(run_until_step(&r, BURN_STEP_OFF, 30 * SEC));
  CHECK(r.b.fault == BURN_FAULT_FAN && r.b.why == BURN_WHY_FAN_SPIN_UP);
  run(&r, MIN);
  CHECK_EQ(r.b.step, BURN_STEP_OFF);
  CHECK_EQ(r.glow_ms, 0);
  CHECK_EQ(r.pump_ms, 0);
}

/* GLW-10: a plug that the check refuses after its first pulse glows no more. The check up goes on to
 * the fan sweep. */
static void test_checkup_plug_refused(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, CHECKUP, 0), 0);
  CHECK(run_until_step(&r, BURN_STEP_CHECK_GLOW, 20 * SEC));
  for (int i = 0; i < 20 && r.b.out.glow_w == 0; i++)
    tick(&r);
  CHECK(r.b.out.glow_w > 0);
  r.plug_refused = 3;
  uint32_t glow_ms = r.glow_ms;
  tick(&r);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK_EQ(r.b.step, BURN_STEP_CHECK_SWEEP);
  CHECK(run_until_step(&r, BURN_STEP_CHECK_PUMP, 2 * MIN));
  CHECK_EQ(r.glow_ms, glow_ms + TICK); /* only the pulse that was out when the plug was refused */
  CHECK(run_until_step(&r, BURN_STEP_OFF, MIN));
  CHECK_EQ(r.b.fault, BURN_FAULT_NONE);
}

static void test_fan_stall(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.m.fan_stalled = 1;
  uint32_t t = r.now;
  CHECK(run_until_step(&r, BURN_STEP_FAN_RETRY, 10 * SEC));
  CHECK((uint32_t) (r.now - t) <= 6 * SEC); /* fan slows (inertia), then 1 s below the stall speed */
  CHECK_EQ(r.b.fault, BURN_FAULT_FAN);
  CHECK_EQ(r.b.why, BURN_WHY_FAN_STALL);
  run(&r, TICK);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK_EQ(r.b.out.fan_rpm, 0);
  /* The fan never frees: two retries (each a cooldown with no rotation), then a lockout. */
  uint32_t pump = r.pump_ms, glow = r.glow_ms;
  CHECK(run_until_step(&r, BURN_STEP_OFF, 60 * SEC));
  CHECK_EQ(r.b.fan_stalls, 3);
  CHECK(r.b.fault_latched);
  CHECK_EQ(r.pump_ms, pump);
  CHECK_EQ(r.glow_ms, glow);
  CHECK_EQ(start(&r, HEAT, 50), 0x2F);
  run(&r, 5 * MIN);
  CHECK_EQ(r.b.step, BURN_STEP_OFF); /* no more tries */
  CHECK_EQ(r.b.out.fan_rpm, 0);
  /* A fault reset clears it. */
  r.m.fan_stalled = 0;
  burn_inputs in = inputs(&r);
  CHECK_EQ(burn_fault_reset(&r.b, &in), 0);
  CHECK_EQ(r.b.fan_stalls, 0);
}

/* FAN-14: a fan that turns under 900 rpm for 5 s while fuel burns is a stall. The least speed that the
 * burn asks for, 1000 rpm (Fan min 1200 with a fan trim of -30 %), is not. */
static void test_fan_too_slow_for_fuel(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.b.p.fan_min_rpm = 1200;
  burn_set_fan_trim(&r.b, -30);
  CHECK_EQ(start(&r, HEAT, 0), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  CHECK_EQ(r.b.out.fan_rpm, 1000);
  for (int i = 0; i < 6000; i++) {
    r.m.fan_rpm = 954; /* the largest logged error */
    tick(&r);
  }
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING);
  for (int i = 0; i < 49; i++) {
    r.m.fan_rpm = 600;
    tick(&r);
  }
  CHECK(r.b.step == BURN_STEP_RUNNING && r.b.out.pump_cHz > 0);
  run(&r, SEC); /* back at its speed: the time starts again */
  r.m.fan_max_rpm = 600;
  CHECK(run_until_step(&r, BURN_STEP_FAN_RETRY, 8 * SEC));
  CHECK(r.b.fault == BURN_FAULT_FAN && r.b.why == BURN_WHY_FAN_STALL);
  run(&r, TICK);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(run_until_step(&r, BURN_STEP_COOLDOWN, 10 * SEC)); /* the run ends */
  CHECK(run_until_step(&r, BURN_STEP_OFF, 30 * MIN));
}

static void test_fan_stall_frees(void) {
  /* A stall before any fuel: the start carries on once the fan turns again. */
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_PREHEAT, 10 * SEC));
  r.m.fan_stalled = 1;
  CHECK(run_until_step(&r, BURN_STEP_FAN_RETRY, 10 * SEC));
  CHECK_EQ(burn_state(&r.b), BURN_STATE_STARTING);
  CHECK_EQ(r.b.out.glow_w, 0);
  r.m.fan_stalled = 0;
  CHECK(run_until_step(&r, BURN_STEP_SELF_TEST, 6 * SEC));
  CHECK_EQ(r.b.fault, BURN_FAULT_NONE);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  CHECK_EQ(r.b.fan_stalls, 1);
  /* After ten minutes of normal rotation, the count goes back to zero. */
  run(&r, 10 * MIN + SEC);
  CHECK_EQ(r.b.fan_stalls, 0);

  /* A fan-only run carries on too; a stop during the wait ends it at once. */
  rig f;
  rig_init(&f, 0, 10);
  CHECK_EQ(start(&f, FAN, 50), 0);
  run(&f, 20 * SEC);
  f.m.fan_stalled = 1;
  CHECK(run_until_step(&f, BURN_STEP_FAN_RETRY, 10 * SEC));
  CHECK_EQ(burn_state(&f.b), BURN_STATE_FAN_ONLY);
  f.m.fan_stalled = 0;
  CHECK(run_until_step(&f, BURN_STEP_FAN_ONLY, 6 * SEC));
  f.m.fan_stalled = 1;
  CHECK(run_until_step(&f, BURN_STEP_FAN_RETRY, 20 * SEC));
  burn_stop(&f.b, BURN_WHY_ASKED, f.now);
  CHECK_EQ(f.b.step, BURN_STEP_OFF);
}

static void test_sensor_open(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.m.sensor_open = 1;
  CHECK_EQ(start(&r, HEAT, 50), 0x2F);
  CHECK_EQ(r.b.fault, BURN_FAULT_SENSOR);
  r.m.sensor_open = 0;
  /* OVH-6: an open input that reads just above -30 C, on a 40 C board: refused. On a cold morning
   * (board -10 C) the same reading is a cold heater, and it starts. */
  r.hx_stuck = 1;
  r.hx_stuck_c10 = -250;
  CHECK_EQ(start(&r, HEAT, 50), 0x2F);
  CHECK_EQ(r.b.why, BURN_WHY_SENSOR_OPEN);
  rig cold;
  rig_init(&cold, 0, 10);
  cold.hx_stuck = 1;
  cold.hx_stuck_c10 = -250;
  cold.board_c10 = -100;
  CHECK_EQ(start(&cold, HEAT, 50), 0);
  r.hx_stuck = 0;
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.m.sensor_open = 1;
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.fault, BURN_FAULT_SENSOR);
  /* Without a reading the cooldown runs its full length, then stops. */
  CHECK(run_until_step(&r, BURN_STEP_OFF, 21 * MIN));
}

/* TS-1: the board thermistor out of range refuses every start and stops a run. A burn still gets
 * its burn-off and cooldown. */
static void test_board_sensor(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.board_c10 = BURN_UNKNOWN_TEMP;
  CHECK_EQ(start(&r, HEAT, 50), 0x2F);
  CHECK_EQ(r.b.fault, BURN_FAULT_INTAKE_SENSOR);
  CHECK_EQ(start(&r, FAN, 50), 0x2F);
  CHECK_EQ(start(&r, PRIME, 0), 0x2F);
  r.board_c10 = 400;
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK_EQ(r.b.fault, BURN_FAULT_NONE);
  CHECK(run_until_step(&r, BURN_STEP_IGNITION, 2 * MIN));
  r.board_c10 = BURN_UNKNOWN_TEMP;
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_BURN_OFF);
  CHECK_EQ(r.b.fault, BURN_FAULT_INTAKE_SENSOR);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK(r.b.out.fan_rpm > 0);
  CHECK(run_until_step(&r, BURN_STEP_COOLDOWN, 40 * SEC));
  CHECK(r.b.out.fan_rpm > 0);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 5 * MIN));
  /* Fan only stops too. */
  r.board_c10 = 400;
  CHECK_EQ(start(&r, FAN, 50), 0);
  run(&r, 5 * SEC);
  r.board_c10 = BURN_UNKNOWN_TEMP;
  run(&r, TICK);
  CHECK_EQ(r.b.step, BURN_STEP_OFF);
  CHECK_EQ(r.b.fault, BURN_FAULT_INTAKE_SENSOR);
}

static void test_reset_while_hot(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 100), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  run(&r, 5 * MIN);
  /* The MCU resets: the heater is hot and nobody asked for anything. */
  burn_params p;
  burn_params_default(&p);
  burn_inputs in = inputs(&r);
  burn_init(&r.b, &p, r.now, &in);
  CHECK_EQ(r.b.step, BURN_STEP_COOLDOWN);
  CHECK_EQ(start(&r, HEAT, 50), 0x20);
  run(&r, TICK);
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK(r.b.out.fan_rpm > 0);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN));
  CHECK_EQ(r.pump_ms > 0, 1);
}

/* Starts refused before anything runs. OVH-16: a hot heat exchanger refuses a heat start and a
 * priming with "not off" and names the cause; fan only still starts. A cause present at the start
 * refuses every start: an unknown intake reading with no latch, an MCU fault or the overheat latch
 * latched at once (U9). */
static void test_start_refused(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.hx_stuck = 1;
  r.hx_stuck_c10 = (int16_t) r.b.p.cool_c10;
  CHECK_EQ(start(&r, HEAT, 50), 0x20);
  CHECK(r.b.fault == BURN_FAULT_NONE && r.b.why == BURN_WHY_STILL_HOT && r.b.step == BURN_STEP_OFF);
  CHECK_EQ(start(&r, PRIME, 0), 0x20);
  CHECK(r.b.why == BURN_WHY_STILL_HOT && r.b.step == BURN_STEP_OFF);
  CHECK_EQ(start(&r, FAN, 40), 0);
  burn_stop(&r.b, BURN_WHY_ASKED, r.now);
  r.hx_stuck_c10 = (int16_t) (r.b.p.cool_c10 - 10);
  CHECK_EQ(start(&r, PRIME, 0), 0);
  burn_stop(&r.b, BURN_WHY_ASKED, r.now);

  r.board_c10 = BURN_UNKNOWN_TEMP;
  CHECK_EQ(start(&r, FAN, 40), 0x2F);
  CHECK(r.b.fault == BURN_FAULT_INTAKE_SENSOR && !r.b.fault_latched);
  r.board_c10 = 400;
  CHECK_EQ(start(&r, FAN, 40), 0);
  burn_stop(&r.b, BURN_WHY_ASKED, r.now);

  r.mcu_fault = BURN_WHY_TICK;
  CHECK_EQ(start(&r, FAN, 40), 0x2F);
  CHECK(r.b.fault == BURN_FAULT_MCU && r.b.why == BURN_WHY_TICK && r.b.fault_latched);
  r.mcu_fault = 0;
  burn_inputs in = inputs(&r);
  CHECK_EQ(burn_fault_reset(&r.b, &in), 0);
  r.latch = 1;
  CHECK_EQ(start(&r, PRIME, 0), 0x2F);
  CHECK(r.b.fault == BURN_FAULT_OVERHEAT && r.b.why == BURN_WHY_OVERHEAT_LATCH && r.b.fault_latched);
  CHECK_EQ(start(&r, FAN, 40), 0x2F); /* latched: refused until a fault reset */
}

/* The cooldown limit: a heat exchanger still at or above "Cooldown to" after Cooldown max is a sensor
 * fault. One that reads within 10 K of the board thermistor has cooled to a hot ambient: no fault. */
static void test_cooldown_limit(void) {
  for (int hot_ambient = 0; hot_ambient < 2; hot_ambient++) {
    rig r;
    rig_init(&r, 0, 10);
    r.hx_stuck = 1;
    r.hx_stuck_c10 = 600;
    r.board_c10 = hot_ambient ? 520 : 400;
    burn_inputs in = inputs(&r);
    burn_params p = r.b.p;
    burn_init(&r.b, &p, r.now, &in); /* a reset with the heat exchanger hot: a cooldown */
    CHECK_EQ(r.b.step, BURN_STEP_COOLDOWN);
    run(&r, r.b.p.cooldown_max_s * SEC - SEC);
    CHECK_EQ(r.b.step, BURN_STEP_COOLDOWN);
    CHECK(run_until_step(&r, BURN_STEP_OFF, 2 * SEC));
    if (hot_ambient)
      CHECK(r.b.fault == BURN_FAULT_NONE && r.b.why == BURN_WHY_NONE);
    else
      CHECK(r.b.fault == BURN_FAULT_SENSOR && r.b.why == BURN_WHY_COOLDOWN_LIMIT);
  }
}

static void test_fan_only_and_priming(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, FAN, 40), 0);
  CHECK_EQ(burn_state(&r.b), BURN_STATE_FAN_ONLY);
  run(&r, 30 * SEC);
  CHECK_EQ(r.b.out.fan_rpm, 1800 + (4500 - 1800) * 40 / 100);
  CHECK_EQ(burn_power_pct(&r.b), 41); /* level 40: the fan's own power */
  CHECK_EQ(r.b.out.pump_cHz, 0);
  CHECK_EQ(r.glow_ms, 0);
  burn_stop(&r.b, BURN_WHY_ASKED, r.now);
  CHECK_EQ(r.b.step, BURN_STEP_OFF);

  CHECK_EQ(start(&r, PRIME, 0), 0);
  CHECK_EQ(r.b.step, BURN_STEP_PRE_CHECK); /* priming strokes the pump: the interlocks first */
  run(&r, TICK);
  CHECK_EQ(burn_state(&r.b), BURN_STATE_PRIMING);
  run(&r, 10 * SEC);
  CHECK_EQ(burn_prime_left_s(&r.b, r.now), 50);
  CHECK_EQ(r.b.out.pump_cHz, r.b.p.pump_prime_cHz);
  CHECK_EQ(r.b.out.fan_rpm, 0);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 60 * SEC));
  CHECK_EQ(burn_prime_left_s(&r.b, r.now), 0);
  CHECK_EQ(start(&r, 7, 0), 0x13);
}

static void test_supply(void) {
  rig r;
  rig_init(&r, 0, 10);
  r.m.supply_cv = 1000;
  CHECK_EQ(start(&r, HEAT, 50), 0x2F);
  CHECK_EQ(r.b.fault, BURN_FAULT_SUPPLY_LOW);
  r.m.supply_cv = 1260;
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  r.m.supply_cv = 1000;
  run(&r, 4 * SEC);
  CHECK_EQ(r.b.step, BURN_STEP_RUNNING); /* the sequencer tolerates a dip */
  r.m.supply_cv = 1260;
  run(&r, 2 * SEC);
  r.m.supply_cv = 3100;
  CHECK(run_until_step(&r, BURN_STEP_BURN_OFF, 6 * SEC));
  CHECK_EQ(r.b.fault, BURN_FAULT_SUPPLY_HIGH);
}

static void test_stop_before_fuel(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_PREHEAT, 10 * SEC));
  run(&r, 5 * SEC);
  burn_stop(&r.b, BURN_WHY_ASKED, r.now);
  CHECK_EQ(r.b.step, BURN_STEP_OFF); /* no fuel went in: nothing to burn off */
  run(&r, TICK);
  CHECK_EQ(r.b.out.glow_w, 0);
  CHECK_EQ(r.b.out.fan_rpm, 0);
  CHECK_EQ(r.pump_ms, 0);
}

static void test_dead_man_stop(void) {
  rig r;
  rig_init(&r, 0, 10);
  CHECK_EQ(start(&r, HEAT, 50), 0);
  CHECK(run_until_step(&r, BURN_STEP_RUNNING, 5 * MIN));
  CHECK(burn_active(&r.b));
  burn_stop(&r.b, BURN_WHY_DEADMAN, r.now);
  CHECK(!burn_active(&r.b));
  CHECK_EQ(r.b.why, BURN_WHY_DEADMAN);
  CHECK(run_until_step(&r, BURN_STEP_OFF, 25 * MIN)); /* a full burn-off and cooldown */
}

int main(void) {
  test_full_cycle(0);
  test_full_cycle(0xFFFF0000u); /* across the 49-day wrap of the millisecond clock */
  test_glow_caps_by_supply();
  test_no_stop_glow_unasked();
  test_glow_needs_airflow();
  test_no_ignition();
  test_no_temp_rise();
  test_flame_out();
  test_flame_out_limits();
  test_flame_out_after_cut();
  test_flame_out_low_peak();
  test_floor_at_lowest_power();
  test_board_trims();
  test_fuel_behind_fan();
  test_overheat_derate_holds();
  test_overheat_trim_floor();
  test_overheat_limit();
  test_overheat_latch();
  test_latched_fault_stays();
  test_latch_causes();
  test_co_alarm();
  test_mcu_fault();
  test_glow_stage_fault();
  test_fan_stage_faults();
  test_precheck();
  test_pump_stage_fault();
  test_board_derate();
  test_budget_fan_cap();
  test_board_too_hot();
  test_plug_refused();
  test_checkup_fan_stuck();
  test_checkup_plug_refused();
  test_fan_stall();
  test_fan_stall_frees();
  test_fan_too_slow_for_fuel();
  test_sensor_open();
  test_board_sensor();
  test_reset_while_hot();
  test_start_refused();
  test_cooldown_limit();
  test_fan_only_and_priming();
  test_supply();
  test_stop_before_fuel();
  test_dead_man_stop();
  return check_report("burn");
}
