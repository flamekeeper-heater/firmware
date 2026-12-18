/* The fan stage controller: see fan.h. */
#include "fan.h"

#include <string.h>

void fan_params_default(fan_params *p) {
  memset(p, 0, sizeof(*p));
  p->v_max_cv = 1000;
  p->rpm_at_v_max = FAN_RPM_AT_10V;
  p->ff_pct = 100;
  p->kp_permille_per_krpm = 300;
  p->ki_permille_per_krpm_s = 300;
  p->ramp_ms = 1000;
  p->start_limit_ma = 6000; /* FAN-9: below the fan's 8 A fuse */
  p->start_limit_ms = 50;
  p->back_off_permille = 20;
  p->estimate_min_permille = 100;
  p->turning_rpm = 100;
  p->stall_ma = NO_CURRENT_MA;
  p->stall_ms = FAN_STALL_MS;
  p->stuck_on_ma = 200;
  p->stuck_on_ms = 100;
  p->spin_down_ms = 30000;
  p->overspeed_percent = 20;
  p->overspeed_ms = 500;
}

void fan_init(fan *f, const fan_params *p, uint32_t now_ms) {
  memset(f, 0, sizeof(*f));
  f->p = *p;
  f->last_ms = now_ms;
  f->target_dropped_ms = now_ms; /* a fan that still coasts after a reset gets its spin-down time */
}

void fan_clear_fault(fan *f, uint32_t now_ms) {
  f->fault = FAN_FAULT_NONE;
  f->duty = 0;
  f->integ = 0;
  f->target = 0;
  f->target_dropped_ms = now_ms; /* a fan that still coasts gets its spin-down time again */
  f->over.on = 0;
  f->stall.on = 0;
  f->stuck.on = 0;
  f->overspeed.on = 0;
}

uint16_t fan_duty_cap(const fan *f, uint16_t vin_cv) { return duty_permille_for(f->p.v_max_cv, vin_cv); }

static uint16_t set(fan *f, uint16_t duty) {
  f->duty = duty;
  return duty;
}

static uint16_t fail(fan *f, uint8_t fault) {
  f->fault = fault;
  f->integ = 0;
  return set(f, 0);
}

/* One pass. open_permille > 0: open loop at that duty (fan_step_open), else the speed loop. */
static uint16_t step(fan *f, uint32_t now_ms, uint16_t target_rpm, uint16_t open_permille, const fan_meas *m) {
  const fan_params *p = &f->p;
  uint32_t dt = since(now_ms, f->last_ms);
  f->last_ms = now_ms;
  /* A stall holds the duty at 0 until the command drops to 0. Then the burn sequencer has handled
   * the stall: it controls the retries and the lockout (FAN-5). Every other fault waits for a fault
   * reset. */
  if (f->fault == FAN_FAULT_STALL && target_rpm == 0 && open_permille == 0)
    f->fault = FAN_FAULT_NONE;
  if (f->fault != FAN_FAULT_NONE)
    return set(f, 0);

  /* Current while the switch was off: it is stuck on (FAN-6). */
  if (held_for(&f->stuck, f->duty == 0 && m->isense_ma > p->stuck_on_ma, now_ms, p->stuck_on_ms))
    return fail(f, FAN_FAULT_STUCK_ON);

  if (open_permille > 0) {
    /* No speed to compare with: the start limit always applies. The speed checks wait for the
     * next command. That command counts as a drop, and its spin-down time starts then. */
    target_rpm = 0xFFFFu;
    f->target = 0xFFFFu;
    f->integ = 0;
  } else {
    if (target_rpm < f->target)
      f->target_dropped_ms = now_ms;
    f->target = target_rpm;
    int spun_down = since(now_ms, f->target_dropped_ms) >= p->spin_down_ms;

    /* Speed without a command, or well above it, after the spin-down time (FAN-3). */
    if (target_rpm == 0 && m->rpm >= p->turning_rpm && spun_down)
      return fail(f, FAN_FAULT_UNCOMMANDED);
    int fast = target_rpm > 0 && spun_down &&
               (uint32_t) m->rpm * 100u > (uint32_t) target_rpm * (100u + p->overspeed_percent);
    if (held_for(&f->overspeed, fast, now_ms, p->overspeed_ms))
      return fail(f, FAN_FAULT_OVERSPEED);

    if (target_rpm == 0) {
      f->integ = 0;
      f->over.on = 0;
      f->stall.on = 0;
      return set(f, 0);
    }
  }

  /* Stalled: current flows but the Hall shows no turning (FAN-3: off within 1 s). */
  if (held_for(&f->stall, f->duty > 0 && m->isense_ma > p->stall_ma && m->rpm < p->turning_rpm, now_ms,
               p->stall_ms))
    return fail(f, FAN_FAULT_STALL);

  /* The speed loop: feed-forward from the 10 V point, plus PI on the Hall error. */
  int32_t cap = fan_duty_cap(f, m->vin_cv);
  int32_t err = 0, integ = 0, want = open_permille;
  if (open_permille == 0) {
    int32_t ff = (int32_t) ((uint64_t) target_rpm * p->v_max_cv * 10u * p->ff_pct /
                            ((uint64_t) p->rpm_at_v_max * (m->vin_cv ? m->vin_cv : 1u)));
    err = (int32_t) target_rpm - (int32_t) m->rpm;
    integ = f->integ + (int32_t) p->ki_permille_per_krpm_s * err * (int32_t) dt / 1000;
    if (integ > cap * 1000)
      integ = cap * 1000;
    if (integ < -cap * 1000)
      integ = -cap * 1000;
    want = ff + (int32_t) p->kp_permille_per_krpm * err / 1000 + integ / 1000;
  }
  int32_t free_want = want;
  if (want > cap)
    want = cap;
  if (want < 0)
    want = 0;

  /* The ramp: from 0 to the cap in no less than ramp_ms (FAN-9). */
  int32_t up = cap * (int32_t) dt / (int32_t) (p->ramp_ms ? p->ramp_ms : 1);
  if (up < 1)
    up = 1;
  if (want > (int32_t) f->duty + up)
    want = (int32_t) f->duty + up;

  /* The start limit: while the fan turns below half its command, the motor current (average
   * switch current / duty) stays at or below the limit (FAN-9). */
  int above = (uint32_t) m->rpm * 2u < target_rpm && f->duty >= p->estimate_min_permille &&
              (uint32_t) m->isense_ma * 1000u / f->duty > p->start_limit_ma;
  if (above && want > (int32_t) f->duty)
    want = f->duty; /* no rise while above */
  if (held_for(&f->over, above, now_ms, p->start_limit_ms)) {
    want = (int32_t) f->duty - (int32_t) p->back_off_permille;
    if (want < 0)
      want = 0;
    f->over.since_ms = now_ms; /* back off again if the current stays above for start_limit_ms more */
  }

  /* No integral wind-up while the ramp, a limit or zero holds the duty away from what the loop
   * wants. No upward wind-up above 0 while the fan turns more than a quarter below its command (it
   * spins up, or it is slow or blocked). The feed-forward brings the fan to speed. A wind-up makes the
   * fan overshoot when it comes free from a block. A negative integral (after a slow-down from a
   * higher speed) still rises to 0: else it holds the fan below its command. */
  int far_below = err > 0 && (uint32_t) err * 4u > target_rpm;
  if (far_below && integ > f->integ && integ > 0)
    integ = f->integ > 0 ? f->integ : 0;
  if (open_permille == 0 && !(err > 0 && want < free_want) && !(err < 0 && want > free_want))
    f->integ = integ;
  return set(f, (uint16_t) want);
}

uint16_t fan_step(fan *f, uint32_t now_ms, uint16_t target_rpm, const fan_meas *m) {
  return step(f, now_ms, target_rpm, 0, m);
}

uint16_t fan_step_open(fan *f, uint32_t now_ms, uint16_t duty_permille, const fan_meas *m) {
  if (duty_permille == 0)
    return step(f, now_ms, 0, 0, m);
  return step(f, now_ms, 0, duty_permille > 1000u ? 1000u : duty_permille, m);
}
