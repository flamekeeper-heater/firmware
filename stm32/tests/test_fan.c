/* The fan stage controller against a DC fan motor model: spin-up on the ramp, the 10 V cap, the
 * start current limit (a frozen fan must never reach the 8 A fuse), the speed loop, and every
 * fault. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../core/fan.h"
#include "../../common/test/check.h"

#define TICK 10u /* the safety loop's pass, ms */

/* A brushed DC fan: 0.9 Ohm, full speed 5000 rpm at 10 V and 4.3 A. */
typedef struct {
  double r, ke, kt, load, inertia, friction_a;
  double rpm, i;
  double vin;
  int frozen;       /* the rotor does not turn (ice, debris) */
  int switch_stuck; /* the low-side switch is shorted: the motor sees the full supply */
  double pushed_rpm; /* > 0: something else turns the fan at this speed */
} motor;

static void motor_init(motor *mo, double r, double vin) {
  memset(mo, 0, sizeof(*mo));
  mo->r = r;
  mo->ke = (10.0 - 4.3 * 0.9) / 5000.0;
  mo->kt = 1.0;
  mo->load = 4.3 / (5000.0 * 5000.0);
  mo->inertia = 0.003;
  mo->friction_a = 0.2;
  mo->vin = vin;
}

/* One step at this duty (permille); returns the average switch current the shunt reads, mA. */
static double motor_step(motor *mo, uint16_t duty, double dt_s) {
  double d = mo->switch_stuck ? 1.0 : duty / 1000.0;
  double v = d * mo->vin;
  double e = mo->ke * mo->rpm;
  mo->i = (v - e) / mo->r;
  if (mo->i < 0)
    mo->i = 0; /* the freewheel diode: no current back into the supply */
  if (mo->pushed_rpm > 0)
    mo->rpm = mo->pushed_rpm;
  else if (mo->frozen)
    mo->rpm = 0;
  else {
    /* Torque: the motor's, less the fan's air load and the bearings' friction. */
    double friction = mo->rpm > 0 ? mo->friction_a : 0;
    mo->rpm += (mo->kt * mo->i - mo->load * mo->rpm * mo->rpm - friction) / mo->inertia * dt_s;
    if (mo->rpm < 0)
      mo->rpm = 0;
  }
  /* The shunt sees the motor current only while the switch conducts; one ADC step is 54 mA. */
  double sw = mo->i * d * 1000.0;
  return floor(sw / 54.0) * 54.0;
}

typedef struct {
  fan f;
  motor mo;
  uint32_t now;
  uint16_t duty;
  double isense;
  double max_i;            /* the true motor current: the fuse's view */
  double max_i_limited;    /* ... once the start limit can act (duty at or above 10 %) */
  uint16_t max_duty;
  int slew_violations;
} rig;

/* The model fan reaches 5000 rpm at 10 V, and the loop is set for that fan. */
static void rig_init(rig *r, double ohms, double vin) {
  memset(r, 0, sizeof(*r));
  fan_params p;
  fan_params_default(&p);
  p.rpm_at_v_max = 5000;
  fan_init(&r->f, &p, 0);
  motor_init(&r->mo, ohms, vin);
}

/* A fan that turns `strength` times faster than the model at the same voltage, with the loop set for
 * a fan of rpm_at_10v. */
static void rig_init_strong(rig *r, double strength, uint16_t rpm_at_10v) {
  memset(r, 0, sizeof(*r));
  fan_params p;
  fan_params_default(&p);
  p.rpm_at_v_max = rpm_at_10v;
  fan_init(&r->f, &p, 0);
  motor_init(&r->mo, 0.9, 12.0);
  r->mo.ke /= strength;
  r->mo.load /= strength * strength;
}

static void tick(rig *r, uint16_t target) {
  fan_meas m;
  m.rpm = (uint16_t) (r->mo.rpm + 0.5);
  m.vin_cv = (uint16_t) (r->mo.vin * 100 + 0.5);
  m.isense_ma = (uint16_t) r->isense;
  uint16_t before = r->duty;
  r->duty = fan_step(&r->f, r->now, target, &m);
  uint16_t cap = fan_duty_cap(&r->f, m.vin_cv);
  if (r->duty > before && r->duty - before > cap * TICK / 1000 + 1)
    r->slew_violations++;
  if (r->duty > r->max_duty)
    r->max_duty = r->duty;
  r->isense = motor_step(&r->mo, r->duty, TICK / 1000.0);
  if (r->mo.i > r->max_i)
    r->max_i = r->mo.i;
  /* The start limit's domain: duty high enough to estimate, fan below half its command. */
  if (r->duty >= 100 && r->mo.rpm * 2 < target && r->mo.i > r->max_i_limited)
    r->max_i_limited = r->mo.i;
  r->now += TICK;
}

static void run(rig *r, uint32_t ms, uint16_t target) {
  for (uint32_t t = 0; t < ms; t += TICK)
    tick(r, target);
}

static void test_spin_up(void) {
  rig r;
  rig_init(&r, 0.9, 12.6);
  run(&r, 500, 3000);
  CHECK(r.duty <= fan_duty_cap(&r.f, 1260) / 2 + 2); /* half a second: at most half way up */
  run(&r, 7500, 3000);
  CHECK(fabs(r.mo.rpm - 3000) < 150);
  run(&r, 5000, 3000);
  CHECK(fabs(r.mo.rpm - 3000) < 60);
  CHECK(r.slew_violations == 0);
  CHECK(r.max_duty <= fan_duty_cap(&r.f, 1260));
  CHECK(r.max_i_limited < 6.6); /* the start limit, while below half speed */
  CHECK(r.f.fault == FAN_FAULT_NONE);
  /* Full speed: above half speed the start limit is off, the fuse still never sees 8 A. */
  run(&r, 10000, 4800);
  CHECK(fabs(r.mo.rpm - 4800) < 150);
  CHECK(r.max_i < 8.0);
  /* The feed-forward carries the fan there, and the integral only trims. Above 4294 rpm, the
   * feed-forward must not overflow 32 bits. */
  CHECK(r.f.integ < 100 * 1000 && r.f.integ > -100 * 1000);
}

static void test_24v_cap(void) {
  rig r;
  rig_init(&r, 0.9, 26.0);
  run(&r, 15000, 4500);
  CHECK(r.max_duty <= 1000 * 10.0 / 26.0 + 1); /* 10 V at the motor at most */
  CHECK(fabs(r.mo.rpm - 4500) < 150);
  CHECK(r.max_i_limited < 6.6);
  CHECK(r.max_i < 8.0);
  CHECK(r.f.fault == FAN_FAULT_NONE);
  if (check_failures)
    printf("  24 V spin-up: start %.2f A, max %.2f A\n", r.max_i_limited, r.max_i);
}

static void test_frozen(double ohms, double vin) {
  rig r;
  rig_init(&r, ohms, vin);
  r.mo.frozen = 1;
  uint32_t t = 0;
  while (r.f.fault == FAN_FAULT_NONE && t < 10000) {
    tick(&r, 4500);
    t += TICK;
  }
  CHECK(r.f.fault == FAN_FAULT_STALL);
  CHECK(t < 2500); /* the stall rule ends it soon after current flows */
  CHECK(r.max_i < 8.0); /* never the fuse */
  CHECK(r.max_i_limited < 6.6);
  run(&r, 1000, 4500);
  CHECK(r.duty == 0); /* and it stays off while the command still asks it to turn */
  CHECK(r.f.fault == FAN_FAULT_STALL);
  /* The burn's answer, the command at 0, clears the stall; a freed fan turns on the next command. */
  tick(&r, 0);
  CHECK(r.f.fault == FAN_FAULT_NONE && r.duty == 0);
  r.mo.frozen = 0;
  run(&r, 8000, 3000);
  CHECK(r.f.fault == FAN_FAULT_NONE && fabs(r.mo.rpm - 3000) < 150);
  if (check_failures)
    printf("  frozen %.1f Ohm at %.1f V: max %.2f A, limited %.2f A, fault after %u ms\n", ohms, vin, r.max_i,
           r.max_i_limited, t);
}

static void test_spin_down_is_not_a_fault(void) {
  rig r;
  rig_init(&r, 0.9, 12.6);
  run(&r, 12000, 4800);
  run(&r, 15000, 1500); /* the fan slows from 4800 to 1500 */
  CHECK(r.f.fault == FAN_FAULT_NONE);
  CHECK(fabs(r.mo.rpm - 1500) < 100);
  run(&r, 35000, 0); /* off: it coasts down */
  CHECK(r.f.fault == FAN_FAULT_NONE);
  CHECK(r.duty == 0);
}

static void test_stuck_on(void) {
  rig r;
  rig_init(&r, 0.9, 12.6);
  run(&r, 5000, 2000);
  r.mo.switch_stuck = 1;
  run(&r, 2000, 0); /* the command is stop: duty 0, but current flows */
  CHECK(r.f.fault == FAN_FAULT_STUCK_ON);
  run(&r, 1000, 0);
  CHECK(r.f.fault == FAN_FAULT_STUCK_ON); /* only a fault reset clears it */
  fan_clear_fault(&r.f, r.now);
  CHECK(r.f.fault == FAN_FAULT_NONE);
}

static void test_uncommanded_and_overspeed(void) {
  rig r;
  rig_init(&r, 0.9, 12.6);
  r.mo.pushed_rpm = 2000; /* an outside force turns it with no command */
  run(&r, 29000, 0);
  CHECK(r.f.fault == FAN_FAULT_NONE); /* still inside the spin-down allowance */
  run(&r, 2000, 0);
  CHECK(r.f.fault == FAN_FAULT_UNCOMMANDED);

  rig r2;
  rig_init(&r2, 0.9, 12.6);
  run(&r2, 10000, 2000);
  r2.mo.pushed_rpm = 3000; /* 50 % over the command */
  run(&r2, 35000, 2000);
  CHECK(r2.f.fault == FAN_FAULT_OVERSPEED);
}

static void test_freed_after_a_short_freeze(void) {
  /* The fan is frozen for 3 s at the start speed, and frees before the stall check acts. The
   * integral does not wind up while the fan is far below its command. Thus the freed fan does not
   * overshoot into an overspeed fault (and a short overshoot does not latch one either). */
  rig r;
  rig_init(&r, 0.9, 12.6);
  run(&r, 40000, 1500);
  CHECK(fabs(r.mo.rpm - 1500) < 60);
  r.mo.frozen = 1;
  run(&r, 900, 1500); /* the stall check needs 1 s of current with no rotation */
  r.mo.frozen = 0;
  double peak = 0;
  for (int i = 0; i < 1000; i++) {
    tick(&r, 1500);
    if (r.mo.rpm > peak)
      peak = r.mo.rpm;
  }
  CHECK(r.f.fault == FAN_FAULT_NONE);
  CHECK(peak < 1500 * 1.2);
  CHECK(fabs(r.mo.rpm - 1500) < 60);
}

/* The first board's fan, fitted to its readings at 12 V and 2 Hall pulses each turn: 725 rpm at 2.0 V,
 * 1378 at 3.01 V, 1546 at 3.2 V and 2425 at 4.66 V. It has about 1 V of friction. It coasts from
 * 1750 to about 500 rpm in 2.5 s. */
static void rig_init_first_board(rig *r) {
  memset(r, 0, sizeof(*r));
  fan_params p;
  fan_params_default(&p);
  fan_init(&r->f, &p, 0);
  motor_init(&r->mo, 0.9, 12.0);
  r->mo.ke = 0.001336;
  r->mo.load = 4.0 * 1.78e-8 / 0.9;
  r->mo.friction_a = 1.0 / 0.9;
  r->mo.inertia = 0.003;
}

/* From rest, with the overspeed check armed (off longer than the spin-down time): the peak speed. */
static double start_peak(rig *r, uint16_t target) {
  run(r, 31000, 0);
  double peak = 0;
  for (int i = 0; i < 1000 && r->f.fault == FAN_FAULT_NONE; i++) {
    tick(r, target);
    if (r->mo.rpm > peak)
      peak = r->mo.rpm;
  }
  return peak;
}

/* A fan much stronger than the 5000 rpm model, set for its own speed at 10 V, stays near its
 * command at a start; a fan 30 % stronger than its setting stays under the overspeed limit. */
static void test_strong_fan(void) {
  const uint16_t targets[] = {1500, 3091, 4800};
  for (int i = 0; i < 3; i++) {
    rig r2;
    rig_init_strong(&r2, 1.8, 9000);
    double peak = start_peak(&r2, targets[i]);
    CHECK(r2.f.fault == FAN_FAULT_NONE);
    CHECK(peak < targets[i] * 1.1);
    CHECK(fabs(r2.mo.rpm - targets[i]) < 60);
  }
  /* A fan 30 % stronger than the setting: still under the overspeed limit. */
  rig r3;
  rig_init_strong(&r3, 1.3, 5000);
  CHECK(start_peak(&r3, 3091) < 3091 * 1.2);
  CHECK(r3.f.fault == FAN_FAULT_NONE);
}

/* Down from the purge speed to the start speed, as between two ignition attempts, with the supply
 * at 11.1 V under the glow plug's load. The slow-down pulls the integral negative, and the first board's fan
 * fell to about 1050 rpm: the integral must still rise, or it holds the fan below its command. */
static void test_step_down(void) {
  rig r;
  rig_init_first_board(&r);
  r.mo.vin = 11.1;
  run(&r, 40000, 3500);
  CHECK(fabs(r.mo.rpm - 3500) < 60);
  run(&r, 10000, 1500);
  CHECK(r.f.fault == FAN_FAULT_NONE);
  CHECK(fabs(r.mo.rpm - 1500) < 60);

  /* From rest to his Fan max, 4800 rpm, under the 10 V cap at 12 V: no overshoot. */
  rig q;
  rig_init_first_board(&q);
  double peak = start_peak(&q, 4800);
  run(&q, 10000, 4800);
  CHECK(q.f.fault == FAN_FAULT_NONE);
  CHECK(peak < 4800 * 1.1);
  CHECK(fabs(q.mo.rpm - 4800) < 60);
}

/* "Fan ramp-up" scales the feed-forward: from 1500 to 3500 rpm, 150 % gets near the new speed
 * sooner than 50 %, and both settle on it (the integral finishes what the feed-forward leaves). */
static uint32_t ms_to_near(uint8_t ff_pct) {
  rig r;
  rig_init_first_board(&r);
  r.f.p.ff_pct = ff_pct;
  run(&r, 20000, 1500);
  uint32_t ms = 0;
  while (r.mo.rpm < 3500 * 0.95 && ms < 30000) {
    tick(&r, 3500);
    ms += TICK;
  }
  run(&r, 20000, 3500);
  CHECK(r.f.fault == FAN_FAULT_NONE);
  CHECK(fabs(r.mo.rpm - 3500) < 60);
  return ms;
}

static void test_ramp_up(void) { CHECK(ms_to_near(150) < ms_to_near(50)); }

static void test_off_is_off(void) {
  rig r;
  rig_init(&r, 0.9, 12.6);
  run(&r, 5000, 0);
  CHECK(r.max_duty == 0);
  CHECK(r.f.fault == FAN_FAULT_NONE);
}

int main(void) {
  test_spin_up();
  test_24v_cap();
  test_frozen(0.9, 12.6);
  test_frozen(0.9, 26.0);
  test_frozen(0.6, 26.0); /* a low-resistance winding on 24 V: the worst case for the fuse */
  test_spin_down_is_not_a_fault();
  test_stuck_on();
  test_uncommanded_and_overspeed();
  test_freed_after_a_short_freeze();
  test_off_is_off();
  test_strong_fan();
  test_ramp_up();
  test_step_down();
  return check_report("fan");
}
