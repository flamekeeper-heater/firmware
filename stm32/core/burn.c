/* The burn sequencer: see burn.h. */
#include "burn.h"
#include "fan.h"
#include "glow.h"
#include "pump.h"
#include "../../common/link/link.h"

#include <string.h>

enum { R_OK = 0x00, R_NOT_SUPPORTED = 0x13, R_NOT_OFF = 0x20, R_REFUSED = 0x2F };
enum { MODE_OFF = 0, MODE_HEAT = 1, MODE_FAN = 2, MODE_PRIME = 3, MODE_CHECKUP = 4 };

/* Glow on-time in one-minute buckets: the current bucket and the ten before it. A minute's glow
 * leaves the count only when all of it is more than 10 minutes old. Thus GLW-1 holds in any 10
 * minutes, not only on the bucket boundaries. */
#define BUCKET_MS 60000u
#define BUCKETS 11u

/* OVH-7: the smallest rise that shows a working heat exchanger sensor in an ignition attempt, as a
 * divisor of the flame rise (a third: 5 C with the default 15 C). */
#define OVH7_RISE_DIVISOR 3
/* OVH-7: a rise counts only when it holds this long (noise near the cold end of the scale). */
#define RISE_HOLD_MS 5000u
/* The cooldown fan leaves max this far below the derate limit (0.1 C). */
#define COOL_BOOST_BAND_C10 100
/* FAN-11: the fuel may lead the measured fan by this much (0.001 %): the speed loop's own error. */
#define CARRIED_MARGIN_MP 2000u
/* FAN-11: the fuel goes down to what the measured fan carries when it leads by more than this share of
 * the line (0.001 %) and this speed, for this time. PROVISIONAL, from the logs of one fan: in a steady
 * run its speed was at most 46 rpm (1.4 % of the line) low, and a dip took 0.6 s at most. */
#define AHEAD_MP 4000u
#define AHEAD_RPM 100u
#define AHEAD_MS 1000u
/* FAN-14: a fan slower than this while fuel burns is a stall. 100 rpm below the least speed that the
 * burn asks for (glow_min_fan_rpm, 1000 rpm: a fan trim can ask for it). PROVISIONAL. */
#define FUEL_FAN_MIN_RPM 900u
#define FUEL_FAN_MIN_MS 5000u
/* OVH-6: at a start from off, an exchanger reading below 0 C and this far below the board
 * thermistor is an open sensor (it reads -30 C or colder). Below 0 C only: after a hard run the
 * board can stay warmer than a cooled exchanger. */
#define OVH6_BELOW_BOARD_C10 200
/* At the cooldown limit, a heat exchanger this near the board thermistor (the intake air) has cooled
 * to a hot ambient: the cooldown ends with no fault. */
#define COOL_NEAR_BOARD_C10 100

/* The properties of each step (indexed by BURN_STEP_*). A fan retry (step 12) is all 0 here. For
 * the state and the ACTIVE flag, it uses the step that it continues with (effective_step). */
enum {
  ACTIVE = 1u << 0,    /* a requested run that is not stopping yet (the dead-man watches it) */
  FUEL = 1u << 1,      /* fuel went in after the start: a stop needs a burn-off and a cooldown */
  HEARTBEAT = 1u << 2, /* the high sides' heartbeat runs */
};
static const struct {
  uint8_t state, flags;
} STEPS[] = {
    {BURN_STATE_OFF, 0},                              /* OFF */
    {BURN_STATE_STARTING, ACTIVE | HEARTBEAT},        /* SELF_TEST */
    {BURN_STATE_STARTING, ACTIVE | HEARTBEAT},        /* PREHEAT */
    {BURN_STATE_STARTING, ACTIVE | FUEL | HEARTBEAT}, /* IGNITION */
    {BURN_STATE_STARTING, ACTIVE | FUEL | HEARTBEAT}, /* PURGE */
    {BURN_STATE_STARTING, ACTIVE | FUEL | HEARTBEAT}, /* WARM_UP */
    {BURN_STATE_HEATING, ACTIVE | FUEL | HEARTBEAT},  /* RUNNING */
    {BURN_STATE_STOPPING, HEARTBEAT},                 /* BURN_OFF */
    {BURN_STATE_COOLING, 0},                          /* COOLDOWN */
    {BURN_STATE_FAN_ONLY, ACTIVE},                    /* FAN_ONLY */
    {BURN_STATE_PRIMING, ACTIVE | HEARTBEAT},         /* PRIMING */
    {BURN_STATE_STARTING, ACTIVE},                    /* PRE_CHECK */
    {0, 0},                                           /* FAN_RETRY */
    {BURN_STATE_FAN_ONLY, ACTIVE | HEARTBEAT},        /* CHECK_FAN */
    {BURN_STATE_FAN_ONLY, ACTIVE | HEARTBEAT},        /* CHECK_GLOW */
    {BURN_STATE_FAN_ONLY, ACTIVE | HEARTBEAT},        /* CHECK_SWEEP */
    {BURN_STATE_FAN_ONLY, ACTIVE | HEARTBEAT},        /* CHECK_PUMP */
    {BURN_STATE_FAN_ONLY, ACTIVE | HEARTBEAT},        /* CHECK_PURGE */
};
typedef char steps_cover_every_step[sizeof(STEPS) / sizeof(STEPS[0]) == BURN_STEPS ? 1 : -1];

static int checkup_step(uint8_t step) { return step >= BURN_STEP_CHECK_FAN && step <= BURN_STEP_CHECK_PURGE; }

void burn_params_default(burn_params *p) {
  memset(p, 0, sizeof(*p));
  /* The fan and pump lines of the 2 kW heater (0.022 mL pump): the leaner of the two heater sizes,
   * for a board whose saved settings are missing or refused. */
  p->fan_min_rpm = 1400;
  p->fan_max_rpm = 4800;
  p->fan_cool_pct = 25;
  p->fan_ramp_pct = 100;
  p->glow_min_fan_rpm = 1000;
  p->fan_stall_rpm = 200;
  p->fan_spin_up_ms = 10000;
  p->fan_stall_ms = FAN_STALL_MS;
  p->fan_retries = 2;
  p->fan_retry_wait_s = 5;
  p->fan_retry_forget_s = 600;
  p->pump_min_cHz = 75;
  p->ignition_pct = 25;
  p->pump_max_cHz = 360;
  p->pump_prime_cHz = 800;
  p->prime_s = 60;
  p->glow_pct = 100;
  p->preheat_s = 30;
  p->ignition_s = 120;
  p->glow_after_flame_s = 30;
  p->glow_at_stop_s = 30;
  p->glow_attempt_max_s = 280;
  p->glow_window_max_s = 300;
  p->attempts = 2;
  p->purge_s = 60;
  p->flame_rise_c10 = 250;
  p->flame_lost_c10 = 400;
  p->flame_fall_c10 = 300;
  p->flame_settle_s = 600;
  p->flame_follow_c10_min = 100;
  p->warm_up_s = 60;
  p->overheat_derate_c10 = 2350;
  p->overheat_stop_c10 = 2500;
  p->overheat_trim_pct = 30;
  p->cool_c10 = 600;
  p->cooldown_min_s = 60;
  p->cooldown_max_s = 1200;
  p->burn_off_s = 30;
  p->supply_low_cv = 1050;  /* PWR-10 */
  p->supply_high_cv = 3000; /* PWR-10: the board's maximum rating */
  p->supply_fault_ms = 5000;
  p->precheck_max_ms = CHECKS_TIMEOUT_MS + BURN_LOOP_MS; /* the self-test starts one pass later */
  p->derate_start_c10 = BOARD_HOT_C10;
  p->derate_full_c10 = 1000;
  p->level1_fan_ma = 600;
  p->level6_fan_ma = 1550;
  p->level10_fan_ma = 3900;
  p->board_stop_c10 = 1050;
  p->board_stop_ms = 10000;
  p->change_mp_s = 2500;
  p->co_fitted = 1; /* the safe side: a board without the sensor shows a sensor fault until set */
  p->hx_ntc_k = 50;
}

static void enter(burn *b, uint8_t step, uint32_t now) {
  /* The cooldown fan starts from the fan of the run: from the burn-off when there is one. */
  if (step == BURN_STEP_BURN_OFF || (step == BURN_STEP_COOLDOWN && b->step != BURN_STEP_BURN_OFF))
    b->stop_fan_rpm = b->fan_prev, b->cool_boost = 0;
  b->step = step;
  b->step_ms = now;
  b->reshape = 0;
}

/* OVH-16: the heat exchanger too hot for a start (at or above "Cooldown to"): it cools down first. */
static int hot(const burn *b, const burn_inputs *in) {
  return temp_known(in->hx_c10) && in->hx_c10 >= b->p.cool_c10;
}

static uint16_t lerp16(uint16_t lo, uint16_t hi, uint32_t num, uint32_t den) {
  if (den == 0 || num >= den)
    return hi;
  return (uint16_t) (lo + (int32_t) ((int32_t) hi - (int32_t) lo) * (int32_t) num / (int32_t) den);
}

static uint16_t fan_for(const burn_params *p, uint8_t power) {
  return lerp16(p->fan_min_rpm, p->fan_max_rpm, power, 100);
}

static uint16_t pump_for(const burn_params *p, uint8_t power) {
  return lerp16(p->pump_min_cHz, p->pump_max_cHz, power, 100);
}

/* The power (0.001 %) that the measured fan speed carries on the fan line. */
static uint32_t air_carried_mp(const burn_params *p, uint16_t rpm) {
  if (rpm <= p->fan_min_rpm || p->fan_max_rpm <= p->fan_min_rpm)
    return 0;
  if (rpm >= p->fan_max_rpm)
    return 100000u;
  return (uint32_t) (rpm - p->fan_min_rpm) * 100000u / (uint32_t) (p->fan_max_rpm - p->fan_min_rpm);
}

/* FAN-12: a fan speed of the burn with the board's fan trim. Fan min and max do not hold it: it
 * stops at this fan's speed at 10 V (the drive's top) and at the least speed the glow accepts. */
static uint16_t trimmed_fan(const burn *b, uint16_t rpm) {
  uint32_t t = (uint32_t) rpm * (uint32_t) (100 + b->fan_trim) / 100u;
  if (t > FAN_RPM_AT_10V)
    t = FAN_RPM_AT_10V;
  return (uint16_t) (t > b->p.glow_min_fan_rpm ? t : b->p.glow_min_fan_rpm);
}

/* v moved toward to by at most by. */
static uint16_t toward16(uint16_t v, uint16_t to, uint32_t by) {
  if (v < to)
    return (uint32_t) (to - v) <= by ? to : (uint16_t) (v + by);
  return (uint32_t) (v - to) <= by ? to : (uint16_t) (v - by);
}

/* The ramp of ignition and cooldown: 0.001 % of the power line after ms. */
static uint32_t ramp_mp(uint32_t ms) { return ms * BURN_RAMP_PERCENT_MIN / 60u; }

/* ---------------------------------------------------------------- board temperature */

/* The fan current recorded at a power level (1..10), between the three recorded points. */
static uint32_t level_fan_ma(const burn_params *p, uint32_t level) {
  if (level <= 6)
    return p->level1_fan_ma + (uint32_t) (p->level6_fan_ma - p->level1_fan_ma) * (level - 1u) / 5u;
  return p->level6_fan_ma + (uint32_t) (p->level10_fan_ma - p->level6_fan_ma) * (level - 6u) / 4u;
}

/* The requested power, under the board's cap (FAN-4). */
static uint8_t capped_power(const burn *b, const burn_inputs *in) {
  uint8_t cap = burn_power_cap(b, in->board_c10);
  return b->power < cap ? b->power : cap;
}

/* The cap's reason when it holds the asked power down, else 0. */
static uint8_t cap_reason(const burn *b, const burn_inputs *in) {
  if (burn_power_cap(b, in->board_c10) >= b->power)
    return 0;
  return temp_known(in->board_c10) && in->board_c10 > b->p.derate_start_c10 ? BURN_POWER_BOARD_HOT
                                                                            : BURN_POWER_BUDGET;
}

/* OVH-15: the fuel trim of a hot heat exchanger, 1/1000 of the pump rate: none at the derate
 * setting, a straight line up to overheat_trim_pct at the overheat stop. */
static uint32_t overheat_trim_permille(const burn_params *p, int16_t hx_c10) {
  if (!temp_known(hx_c10) || hx_c10 <= p->overheat_derate_c10)
    return 0;
  uint32_t full = (uint32_t) p->overheat_trim_pct * 10u;
  if (hx_c10 >= p->overheat_stop_c10)
    return full;
  return full * (uint32_t) (hx_c10 - p->overheat_derate_c10) /
         (uint32_t) (p->overheat_stop_c10 - p->overheat_derate_c10);
}

/* The pump rate with the board's fuel trim (PMP-20), then less the overheat trim (OVH-15). Pump
 * min and max do not hold the fuel trim: only the pump's 6 Hz limit (PMP-4) does. The overheat trim
 * stops at Pump min, or at the trimmed rate when that is lower. The fan keeps its speed. Records the
 * trims as applied. */
static uint16_t trimmed_pump(burn *b, uint16_t cHz, int16_t hx_c10) {
  const burn_params *p = &b->p;
  uint32_t t = (uint32_t) cHz * (uint32_t) (100 + b->fuel_trim) / 100u;
  if (t > PUMP_MAX_CHZ)
    t = PUMP_MAX_CHZ;
  if (cHz != 0)
    b->fuel_trim_applied = (int8_t) ((int32_t) ((t * 100u + cHz / 2u) / cHz) - 100);
  uint32_t floor = t < p->pump_min_cHz ? t : p->pump_min_cHz;
  uint32_t u = t - t * overheat_trim_permille(p, hx_c10) / 1000u;
  if (u < floor)
    u = floor;
  if (t != 0)
    b->overheat_trim = (uint8_t) (((t - u) * 100u + t - 1u) / t);
  return (uint16_t) u;
}

/* A pump rate as a place on the power line, 0.001 %. */
static uint32_t pump_mp(const burn_params *p, uint16_t cHz) {
  if (cHz <= p->pump_min_cHz || p->pump_max_cHz <= p->pump_min_cHz)
    return 0;
  return (uint32_t) (cHz - p->pump_min_cHz) * 100000u / (uint32_t) (p->pump_max_cHz - p->pump_min_cHz);
}

uint8_t burn_power_pct(const burn *b) {
  int on_line = b->step == BURN_STEP_IGNITION || b->step == BURN_STEP_WARM_UP || b->step == BURN_STEP_RUNNING ||
                b->step == BURN_STEP_FAN_ONLY;
  return on_line ? (uint8_t) (1u + ((uint32_t) b->running_power * 99u + 50u) / 100u) : 0u;
}

uint8_t burn_power_cap(const burn *b, int16_t board_c10) {
  const burn_params *p = &b->p;
  int board_hot = temp_known(board_c10) && board_c10 > p->derate_start_c10;
  if (!board_hot && b->fan_budget_ma == 0xFFFFu)
    return 100;
  uint32_t allowed = 0xFFFFFFFFu;
  if (board_hot) {
    allowed = p->level1_fan_ma;
    if (board_c10 < p->derate_full_c10)
      allowed = p->level10_fan_ma - (uint32_t) (p->level10_fan_ma - p->level1_fan_ma) *
                                        (uint32_t) (board_c10 - p->derate_start_c10) /
                                        (uint32_t) (p->derate_full_c10 - p->derate_start_c10);
  }
  if (b->fan_budget_ma < allowed) /* PWR-2: then the fan budget */
    allowed = b->fan_budget_ma;
  uint32_t level = 1;
  for (uint32_t n = 10; n >= 1; n--)
    if (b->level_ma[n - 1u] <= allowed) {
      level = n;
      break;
    }
  return (uint8_t) ((level - 1u) * 100u / 9u);
}

/* FAN-11: one pass of the fuel and the air toward want (0.001 %), change_mp_s at most. The fuel rises
 * only as far as the measured fan carries it, and goes down at once to that when it leads for AHEAD_MS.
 * Above cap (FAN-4, PWR-1) it goes down at once. The air never goes below the fuel. Returns 1 while the
 * fan holds the fuel back. */
static int fuel_follows_air(burn *b, uint32_t want, uint32_t cap, uint32_t now, uint32_t dt, const burn_inputs *in) {
  const burn_params *p = &b->p;
  uint32_t step = (uint32_t) p->change_mp_s * dt + b->ramp_rest;
  b->ramp_rest = step % 1000u;
  step /= 1000u;
  /* The measured speed on the untrimmed fan line (FAN-12). */
  uint16_t untrimmed = (uint16_t) ((uint32_t) in->fan_rpm * 100u / (uint32_t) (100 + b->fan_trim));
  uint32_t carries = air_carried_mp(p, untrimmed), top = carries + CARRIED_MARGIN_MP;
  uint32_t line_rpm = p->fan_max_rpm > p->fan_min_rpm ? (uint32_t) (p->fan_max_rpm - p->fan_min_rpm) : 1u;
  uint32_t ahead = AHEAD_RPM * 100000u / line_rpm;
  if (ahead < AHEAD_MP)
    ahead = AHEAD_MP;
  if (b->fuel_mp > cap)
    b->fuel_mp = cap;
  /* Not during a reshape (FAN-13): the fan is not on its new line yet. The reshape moves the air first. */
  if (held_for(&b->fuel_ahead, !b->reshape && b->fuel_mp > carries + ahead, now, AHEAD_MS))
    b->fuel_mp = top;
  int behind = 0;
  if (b->fuel_mp > want) {
    b->fuel_mp = b->fuel_mp > want + step ? b->fuel_mp - step : want;
  } else {
    behind = top < want && b->fuel_mp + step >= top;
    uint32_t to = want < top ? want : top;
    if (b->fuel_mp < to)
      b->fuel_mp = b->fuel_mp + step < to ? b->fuel_mp + step : to;
  }
  if (b->air_mp < want)
    b->air_mp = b->air_mp + step < want ? b->air_mp + step : want;
  else
    b->air_mp = b->air_mp > want + step ? b->air_mp - step : want;
  if (b->air_mp < b->fuel_mp)
    b->air_mp = b->fuel_mp;
  return behind;
}

/* The pump rate sent. The flame-out allowance (OVH-11) runs from the end of a fuel decrease. */
static void pump_sent(burn *b, uint32_t now) {
  uint32_t before = b->fuel_sent_mp;
  b->fuel_sent_mp = pump_mp(&b->p, b->out.pump_cHz);
  if (b->fuel_sent_mp < before)
    b->fuel_cut_ms = now == 0 ? 1 : now;
}

/* ---------------------------------------------------------------- glow bookkeeping */

static void glow_buckets_advance(burn *b, uint32_t now) {
  uint32_t gap = since(now, b->glow_bucket_start);
  if (gap >= BUCKET_MS * BUCKETS) {
    memset(b->glow_bucket, 0, sizeof(b->glow_bucket));
    b->glow_bucket_start = now;
    return;
  }
  while (since(now, b->glow_bucket_start) >= BUCKET_MS) {
    b->glow_bucket_i = (uint8_t) ((b->glow_bucket_i + 1) % BUCKETS);
    b->glow_bucket[b->glow_bucket_i] = 0;
    b->glow_bucket_start += BUCKET_MS;
  }
}

static uint32_t glow_window_ms(const burn *b) {
  uint32_t sum = 0;
  for (unsigned i = 0; i < BUCKETS; i++)
    sum += b->glow_bucket[i];
  return sum;
}

/* GLW-1: on a 12 V supply an attempt may glow as long as its settings ask, the stop glow included;
 * on 24 V, glow_attempt_max_s. */
static uint32_t glow_attempt_cap_ms(const burn *b) {
  const burn_params *p = &b->p;
  if (b->supply_24v)
    return MS(p->glow_attempt_max_s);
  return MS((uint32_t) p->preheat_s + p->ignition_s + p->glow_after_flame_s + p->glow_at_stop_s);
}

/* ---------------------------------------------------------------- requests */

/* Off with the heat exchanger hot: it cools down first. */
static void cool_if_hot(burn *b, const burn_inputs *in, uint32_t now) {
  if (b->step == BURN_STEP_OFF && hot(b, in)) {
    b->fan_on_ms = now;
    enter(b, BURN_STEP_COOLDOWN, now);
  }
}

void burn_set_params(burn *b, const burn_params *p) {
  /* FAN-13: a new fan or pump curve during a run is reached at the FAN-11 rate, not at once. */
  if (b->step == BURN_STEP_RUNNING &&
      (p->fan_min_rpm != b->p.fan_min_rpm || p->fan_max_rpm != b->p.fan_max_rpm ||
       p->pump_min_cHz != b->p.pump_min_cHz || p->pump_max_cHz != b->p.pump_max_cHz))
    b->reshape = 1;
  b->p = *p;
  for (uint32_t n = 1; n <= 10; n++)
    b->level_ma[n - 1u] = level_fan_ma(p, n);
}

void burn_init(burn *b, const burn_params *p, uint32_t now, const burn_inputs *in) {
  memset(b, 0, sizeof(*b));
  burn_set_params(b, p);
  b->last_ms = now;
  b->glow_bucket_start = now;
  b->fan_budget_ma = 0xFFFFu;
  enter(b, BURN_STEP_OFF, now);
  /* A reset in the middle of a burn: the heat exchanger can be hot, and the chamber can hold fuel.
   * Cool it down before anything else. */
  if (in != NULL)
    cool_if_hot(b, in, now);
}

/* Returns 1 for a cause that blocks every start, and sets fault and why. */
static int start_blocked(burn *b, const burn_inputs *in) {
  if (b->fault_latched)
    return 1;
  if (in->mcu_fault) {
    b->fault = BURN_FAULT_MCU, b->why = in->mcu_fault, b->fault_latched = 1;
    return 1;
  }
  if (in->overheat_latch) {
    b->fault = BURN_FAULT_OVERHEAT, b->why = BURN_WHY_OVERHEAT_LATCH, b->fault_latched = 1;
    return 1;
  }
  if (in->co_alarm) {
    b->fault = BURN_FAULT_CO, b->why = BURN_WHY_CO, b->fault_latched = 1;
    return 1;
  }
  if (in->supply_cv < b->p.supply_low_cv) {
    b->fault = BURN_FAULT_SUPPLY_LOW, b->why = BURN_WHY_SUPPLY;
    return 1;
  }
  if (in->supply_cv > b->p.supply_high_cv) {
    b->fault = BURN_FAULT_SUPPLY_HIGH, b->why = BURN_WHY_SUPPLY;
    return 1;
  }
  /* TS-1: no start of any kind. BOARD_NTC is the only temperature of the board (TS-3), and the
   * fan derate and the glow limit need it (FAN-4, GLW-15). */
  if (!temp_known(in->board_c10)) {
    b->fault = BURN_FAULT_INTAKE_SENSOR, b->why = BURN_WHY_NONE;
    return 1;
  }
  return 0;
}

int burn_start(burn *b, uint8_t mode, uint8_t power, uint32_t now, const burn_inputs *in) {
  if (mode != MODE_HEAT && mode != MODE_FAN && mode != MODE_PRIME && mode != MODE_CHECKUP)
    return R_NOT_SUPPORTED;
  if (b->step != BURN_STEP_OFF)
    return R_NOT_OFF;
  if (!b->fault_latched)
    b->fault = BURN_FAULT_NONE, b->why = BURN_WHY_NONE;
  if (start_blocked(b, in))
    return R_REFUSED;
  if (mode == MODE_HEAT) {
    if (!temp_known(in->hx_c10)) {
      b->fault = BURN_FAULT_SENSOR, b->why = BURN_WHY_SENSOR_OPEN;
      return R_REFUSED;
    }
    if (temp_known(in->board_c10) && in->hx_c10 < 0 && in->hx_c10 < in->board_c10 - OVH6_BELOW_BOARD_C10) {
      b->fault = BURN_FAULT_SENSOR, b->why = BURN_WHY_SENSOR_OPEN;
      return R_REFUSED;
    }
  }
  /* OVH-16: still hot: for a heat start or a priming, the heater is not off yet. Fuel primed into a
   * hot chamber can collect there. */
  if (mode != MODE_FAN && hot(b, in)) {
    b->why = BURN_WHY_STILL_HOT;
    return R_NOT_OFF;
  }
  if (mode == MODE_HEAT || mode == MODE_CHECKUP) {
    /* 24 V supply: the glow plug needs at least a full preheat (the check up: its glow) left in its
     * 10-minute allowance. */
    glow_buckets_advance(b, now);
    uint32_t glow_ms = mode == MODE_HEAT ? MS(b->p.preheat_s) : CHECKUP_GLOW_MS;
    if (b->supply_24v && glow_window_ms(b) + glow_ms > MS(b->p.glow_window_max_s)) {
      b->why = BURN_WHY_GLOW_WINDOW;
      return R_REFUSED;
    }
  }
  b->mode = mode;
  b->power = power > 100 ? 100 : power;
  b->attempt = 1;
  b->rise_seen = 0;
  b->stop_glow = 0;
  b->fan_low.on = 0;
  b->supply_bad.on = 0;
  b->glow_attempt_ms = 0;
  b->fan_on_ms = now;
  /* Heat, priming and the check up can stroke the pump or heat the plug: the self-test checks the
   * interlocks first. */
  enter(b, mode == MODE_FAN ? BURN_STEP_FAN_ONLY : BURN_STEP_PRE_CHECK, now);
  return R_OK;
}

/* The step that a fan retry stands for: the step that it continues with after its wait. */
static uint8_t effective_step(const burn *b) {
  return b->step == BURN_STEP_FAN_RETRY ? b->retry_step : b->step;
}

static int fuel_delivered(const burn *b) { return (STEPS[b->step].flags & FUEL) != 0; }

/* The step for a stop from here: a burn-off after fuel went in, off before that. A step that is
 * off, or that is already a stop step, does not change. This includes a retry that goes to a
 * cooldown. */
/* The preheat of a later attempt follows an attempt with fuel: the chamber can hold fuel, and the
 * plug is hot. A stop there burns off and cools down as from an attempt with fuel. */
static uint8_t stop_route(const burn *b) {
  uint8_t s = effective_step(b);
  if (fuel_delivered(b) || (b->step == BURN_STEP_PREHEAT && b->attempt > 1))
    return BURN_STEP_BURN_OFF;
  if (s == BURN_STEP_OFF || s == BURN_STEP_BURN_OFF || s == BURN_STEP_COOLDOWN)
    return b->step;
  return BURN_STEP_OFF;
}

static void stop_now(burn *b, uint32_t now) {
  uint8_t to = stop_route(b);
  if (to != b->step)
    enter(b, to, now);
}

void burn_stop(burn *b, uint8_t why, uint32_t now) {
  if (why != BURN_WHY_ASKED && b->why == BURN_WHY_NONE)
    b->why = why;
  /* A stop from the link comes between passes. Fuel and glow end now, not at the next pass,
   * because the pump and the glow planner use these outputs every millisecond and every 5 ms. */
  b->out.pump_cHz = 0;
  b->out.glow_w = 0;
  b->fan_prev = b->out.fan_rpm;
  /* An asked stop after the flame glows the plug in burn-off (GLW-24), as the stock controller
   * does: it burns the fuel left on the plug. A stop for any other cause does not glow. */
  if (why == BURN_WHY_ASKED && (b->step == BURN_STEP_WARM_UP || b->step == BURN_STEP_RUNNING))
    b->stop_glow = 1, b->stop_ms = now;
  stop_now(b, now);
}

/* A fault that ends the run: fuel off at once, and the fan cools the heater if it still can. When
 * the heater is off, the fault is only recorded. A latched fault stays the fault shown until a fault
 * reset: a later stop only acts and does not change the fault shown. */
static void fault_stop(burn *b, uint8_t fault, uint8_t why, uint32_t now) {
  if (!b->fault_latched)
    b->fault = fault, b->why = why;
  stop_now(b, now);
}

/* A fault that needs a fault reset, when cond is true. Returns 1 when it latched in this call. If a
 * fault is already latched (this one or another), the first fault stays the one shown until a fault
 * reset. A further cause keeps the stop going and blocks the reset (burn_fault_reset), but does not
 * replace the first fault. Without this rule, two causes swap places every pass. */
static int latch(burn *b, int cond, uint8_t fault, uint8_t why, uint32_t now) {
  if (!cond)
    return 0;
  if (b->fault_latched) {
    stop_now(b, now);
    return 0;
  }
  fault_stop(b, fault, why, now);
  b->fault_latched = 1;
  return 1;
}

/* The fan stalled or did not turn (FAN-3, FAN-5): fuel, glow and fan off at once. The fan tries
 * again after a wait, up to fan_retries times. One more stall locks it out until a fault reset. */
static void fan_stalled(burn *b, uint8_t why, uint32_t now, const burn_inputs *in) {
  if (!b->fault_latched) /* a latched fault stays the one shown (latch) */
    b->fault = BURN_FAULT_FAN, b->why = why;
  b->fan_ok_ms = 0;
  b->fan_low.on = 0;
  if (++b->fan_stalls > b->p.fan_retries) {
    b->fault_latched = 1;
    enter(b, BURN_STEP_OFF, now);
    return;
  }
  if (b->step == BURN_STEP_OFF)
    return;
  if (checkup_step(b->step)) { /* the check up ends: its result shows the stall (CHK-4) */
    enter(b, BURN_STEP_OFF, now);
    return;
  }
  if (fuel_delivered(b) || b->step == BURN_STEP_BURN_OFF || b->step == BURN_STEP_COOLDOWN || hot(b, in))
    b->retry_step = BURN_STEP_COOLDOWN;
  else if (b->step == BURN_STEP_FAN_ONLY)
    b->retry_step = BURN_STEP_FAN_ONLY;
  else
    b->retry_step = BURN_STEP_SELF_TEST;
  enter(b, BURN_STEP_FAN_RETRY, now);
}

void burn_set_power(burn *b, uint8_t power) { b->power = power > 100 ? 100 : power; }

void burn_set_fuel_trim(burn *b, int8_t pct) {
  b->fuel_trim = (int8_t) (pct < -LINK_TRIM_MAX_PCT ? -LINK_TRIM_MAX_PCT : pct > LINK_TRIM_MAX_PCT ? LINK_TRIM_MAX_PCT : pct);
}

void burn_set_fan_trim(burn *b, int16_t pct) {
  b->fan_trim = (int8_t) (pct < -LINK_TRIM_MAX_PCT ? -LINK_TRIM_MAX_PCT : pct > LINK_TRIM_MAX_PCT ? LINK_TRIM_MAX_PCT : pct);
}

int burn_latch_causes(const burn_inputs *in, burn_cause out[BURN_CAUSES_MAX]) {
  /* The same as checks() latches them (a CO alarm hides the sensor fault). A fan stall (fan_fault 1)
   * gets a retry, so it is not here. */
  const struct {
    int on;
    uint8_t fault, why;
  } c[] = {
      {in->mcu_fault != 0, BURN_FAULT_MCU, in->mcu_fault},
      {in->overheat_latch, BURN_FAULT_OVERHEAT, BURN_WHY_OVERHEAT_LATCH},
      {in->glow_fault, BURN_FAULT_GLOW, BURN_WHY_GLOW_STAGE},
      {in->fan_fault > 1, BURN_FAULT_FAN, BURN_WHY_FAN_STAGE},
      {in->pump_fault, BURN_FAULT_PUMP, BURN_WHY_PUMP_STAGE},
      {in->co_alarm, BURN_FAULT_CO, BURN_WHY_CO},
  };
  int n = 0;
  for (unsigned i = 0; i < sizeof(c) / sizeof(c[0]) && n < BURN_CAUSES_MAX; i++)
    if (c[i].on)
      out[n].fault = c[i].fault, out[n].why = c[i].why, n++;
  return n;
}

int burn_fault_reset(burn *b, const burn_inputs *in) {
  if (!b->fault_latched) {
    /* A fault that needs no reset (a refused start, a flame-out): the reset clears what is shown.
     * A stop that the fault began goes on as it was, with no glow at the stop. */
    if (b->fault == BURN_FAULT_NONE)
      return R_REFUSED;
    b->fault = BURN_FAULT_NONE;
    b->why = BURN_WHY_NONE;
    b->stop_glow = 0;
    return R_OK;
  }
  if (in->overheat_latch || in->co_alarm || in->glow_fault || in->fan_fault || in->pump_fault ||
      in->mcu_fault)
    return R_REFUSED; /* the cause is still there */
  b->fault_latched = 0;
  b->fault = BURN_FAULT_NONE;
  b->why = BURN_WHY_NONE;
  b->fan_stalls = 0;
  /* Off with the heat exchanger still hot (a fan lockout stops everything at once): it cools down
   * first, as after an MCU reset. A fan that is still jammed stalls and locks out again. */
  cool_if_hot(b, in, b->last_ms);
  return R_OK;
}

/* ---------------------------------------------------------------- the loop */

uint8_t burn_state(const burn *b) {
  if (b->step == BURN_STEP_FAN_RETRY && b->retry_step == BURN_STEP_COOLDOWN)
    return BURN_STATE_STOPPING; /* a fan retry on its way to the cooldown */
  return STEPS[effective_step(b)].state;
}

int burn_active(const burn *b) { return (STEPS[effective_step(b)].flags & ACTIVE) != 0; }

int burn_burning(const burn *b) { return fuel_delivered(b); }

int burn_heartbeat_wanted(const burn *b) { return (STEPS[b->step].flags & HEARTBEAT) != 0; }

uint16_t burn_prime_left_s(const burn *b, uint32_t now) {
  if (b->step != BURN_STEP_PRIMING)
    return 0;
  uint32_t done = since(now, b->step_ms) / 1000u;
  return done >= b->p.prime_s ? 0 : (uint16_t) (b->p.prime_s - done);
}

/* Safety checks that apply in every step. They can end the run. */
static void checks(burn *b, uint32_t now, uint32_t dt, const burn_inputs *in) {
  const burn_params *p = &b->p;
  int burning = fuel_delivered(b);

  /* The latched faults: no restart until a fault reset. The MCU's own supply or clock comes first,
   * because every other reading and timing depends on them (PWR-5, GLW-1). */
  if (latch(b, in->mcu_fault != 0, BURN_FAULT_MCU, in->mcu_fault, now))
    return;
  if (in->mcu_fault && b->fault == BURN_FAULT_MCU)
    b->why = in->mcu_fault; /* a VDDA fault replaces a tick fault: the reason changes with it */
  if (latch(b, in->overheat_latch, BURN_FAULT_OVERHEAT, BURN_WHY_OVERHEAT_LATCH, now))
    return; /* OVH-4: fuel off, fan on */
  if (latch(b, in->glow_fault, BURN_FAULT_GLOW, BURN_WHY_GLOW_STAGE, now))
    return; /* the board needs a check (GLW-6, GLW-9) */
  if (in->fan_fault == 1 && !b->fault_latched && b->step != BURN_STEP_FAN_RETRY) {
    /* The fan stage saw current but the fan did not turn (FAN-3): a stall, with a retry (FAN-5). */
    fan_stalled(b, BURN_WHY_FAN_STALL, now, in);
    return;
  }
  /* FAN-3, FAN-6: the switch stuck on, or the fan turns against its command. Fuel and plug off at
   * once, and an alarm. The fan continues to turn by itself (the safe side) during the burn-off. */
  if (latch(b, in->fan_fault > 1, BURN_FAULT_FAN, BURN_WHY_FAN_STAGE, now))
    return;
  /* The pump stage stopped itself (and the heartbeat): burn off and cool. */
  if (latch(b, in->pump_fault, BURN_FAULT_PUMP, BURN_WHY_PUMP_STAGE, now))
    return;
  if (latch(b, in->co_alarm, BURN_FAULT_CO, BURN_WHY_CO, now))
    return;
  if (b->step == BURN_STEP_OFF)
    return;

  /* The heat exchanger sensor is open while fuel can burn. */
  if (burning && !temp_known(in->hx_c10)) {
    fault_stop(b, BURN_FAULT_SENSOR, BURN_WHY_SENSOR_OPEN, now);
    return;
  }
  if (burning && in->hx_c10 >= p->overheat_stop_c10) {
    fault_stop(b, BURN_FAULT_OVERHEAT, BURN_WHY_OVERHEAT_LIMIT, now);
    return;
  }
  /* TS-1: the board thermistor reads out of range during a run. The run stops as for an open heat
   * exchanger sensor (OVH-6). A burn continues to its burn-off and cooldown, which do not stop. */
  if (burn_active(b) && !temp_known(in->board_c10)) {
    fault_stop(b, BURN_FAULT_INTAKE_SENSOR, BURN_WHY_NONE, now);
    return;
  }

  /* Board too hot even at the lowest power (FAN-4). */
  int board_hot = temp_known(in->board_c10) && in->board_c10 >= p->board_stop_c10 && burn_active(b);
  if (held_for(&b->board_hot, board_hot, now, p->board_stop_ms)) {
    fault_stop(b, BURN_FAULT_OVERHEAT, BURN_WHY_BOARD_HOT, now);
    return;
  }

  /* Supply out of range for a time. The timer runs whether or not a run is active. */
  int bad = in->supply_cv < p->supply_low_cv || in->supply_cv > p->supply_high_cv;
  if (held_for(&b->supply_bad, bad, now, p->supply_fault_ms) && burn_active(b)) {
    fault_stop(b, in->supply_cv < p->supply_low_cv ? BURN_FAULT_SUPPLY_LOW : BURN_FAULT_SUPPLY_HIGH,
               BURN_WHY_SUPPLY, now);
    return;
  }

  /* Fan stall (FAN-3): the fan must turn, its spin-up time is over, and it still does not turn. */
  int asked = b->out.fan_rpm > 0 && since(now, b->fan_on_ms) >= p->fan_spin_up_ms;
  if (held_for(&b->fan_low, asked && in->fan_rpm < p->fan_stall_rpm, now, p->fan_stall_ms)) {
    fan_stalled(b, BURN_WHY_FAN_STALL, now, in); /* no air: everything off at once */
    return;
  }
  /* FAN-14: the fan turns, but too slowly for the lowest fuel. */
  int pumping = b->step == BURN_STEP_IGNITION || b->step == BURN_STEP_WARM_UP || b->step == BURN_STEP_RUNNING;
  if (held_for(&b->fan_slow, pumping && in->fan_rpm < FUEL_FAN_MIN_RPM, now, FUEL_FAN_MIN_MS)) {
    fan_stalled(b, BURN_WHY_FAN_STALL, now, in);
    return;
  }
  if (asked && in->fan_rpm >= p->fan_stall_rpm && b->fan_stalls > 0) {
    /* The fan turns as requested: after a time, the stall count goes back to zero (FAN-5). */
    b->fan_ok_ms += dt;
    if (b->fan_ok_ms >= MS(p->fan_retry_forget_s))
      b->fan_stalls = 0, b->fan_ok_ms = 0;
  }
}

/* The flame's loss (OVH-11), returns 1 when it stops the run. In the warm-up, a fall of flame_fall_c10
 * below the top of the last 2 minutes, in two samples in a row, is a flame-out: a rate, so the fuel
 * that the warm-up takes off gets no allowance. In the run, a fall of flame_lost_c10 below the run's
 * peak is a flame-out. Less fuel cools the heat exchanger by itself. Thus, for flame_settle_s after a
 * fuel cut, the peak follows the temperature down, at most flame_follow_c10_min a minute. A flame that
 * goes out cools much faster, so the temperature still falls flame_lost_c10 below the peak. */
static int flame_lost(burn *b, uint32_t now, uint32_t dt, const burn_inputs *in) {
  /* The floor: a flame that dies with a low peak cools only to about the start reading. That fall is
   * too small for the two rules below. The floor applies in the run, and in the warm-up from
   * glow_after_flame_s after the flame. A reading under the flame rise in two samples in a row is a
   * flame-out. */
  if ((b->step == BURN_STEP_RUNNING || since(now, b->flame_ms) >= MS(b->p.glow_after_flame_s)) &&
      since(now, b->floor_ms) >= FALL_SAMPLE_MS) {
    b->floor_ms = now;
    b->floor_low = in->hx_c10 < b->start_c10 + b->p.flame_rise_c10 ? (uint8_t) (b->floor_low + 1) : 0;
    if (b->floor_low >= 2) {
      fault_stop(b, BURN_FAULT_FLAME_OUT, BURN_WHY_FLAME_LOST, now);
      return 1;
    }
  }
  if (b->step == BURN_STEP_WARM_UP) {
    if (in->hx_c10 > b->peak_c10)
      b->peak_c10 = in->hx_c10;
    if (b->fall_n != 0 && since(now, b->fall_ms) < FALL_SAMPLE_MS)
      return 0;
    int16_t top = in->hx_c10;
    for (uint8_t i = 0; i < b->fall_n; i++)
      if (b->fall_ring[i] > top)
        top = b->fall_ring[i];
    b->fall_low = top - in->hx_c10 >= b->p.flame_fall_c10 ? (uint8_t) (b->fall_low + 1) : 0;
    b->fall_ring[b->fall_i] = in->hx_c10;
    b->fall_i = (uint8_t) ((b->fall_i + 1) % FALL_SAMPLES);
    if (b->fall_n < FALL_SAMPLES)
      b->fall_n++;
    b->fall_ms = now;
    if (b->fall_low >= 2) {
      fault_stop(b, BURN_FAULT_FLAME_OUT, BURN_WHY_FLAME_LOST, now);
      return 1;
    }
    return 0;
  }
  if (b->fuel_cut_ms != 0 && since(now, b->fuel_cut_ms) < MS(b->p.flame_settle_s) && b->peak_c10 > in->hx_c10) {
    b->follow_acc += (uint32_t) b->p.flame_follow_c10_min * dt;
    int32_t step = (int32_t) (b->follow_acc / 60000u);
    b->follow_acc %= 60000u;
    int32_t peak = (int32_t) b->peak_c10 - step;
    b->peak_c10 = (int16_t) (peak > in->hx_c10 ? peak : in->hx_c10);
  }
  if (in->hx_c10 > b->peak_c10)
    b->peak_c10 = in->hx_c10;
  if (in->hx_c10 < b->peak_c10 - b->p.flame_lost_c10) {
    fault_stop(b, BURN_FAULT_FLAME_OUT, BURN_WHY_FLAME_LOST, now);
    return 1;
  }
  return 0;
}

static void sequence(burn *b, uint32_t now, uint32_t dt, const burn_inputs *in) {
  const burn_params *p = &b->p;
  uint32_t in_step = since(now, b->step_ms);
  burn_outputs *o = &b->out;
  int want_glow = 0;

  o->fan_rpm = 0, o->pump_cHz = 0, o->glow_w = 0;
  b->running_power = 0;
  b->overheat_trim = 0;
  b->fuel_trim_applied = b->fuel_trim;
  uint8_t reason = BURN_POWER_NOT_HEATING;

  switch (b->step) {
    case BURN_STEP_OFF:
      break;

    case BURN_STEP_PRE_CHECK: /* nothing runs while the self-test checks the interlocks */
      reason = b->mode == MODE_HEAT ? BURN_POWER_STARTING : BURN_POWER_NOT_HEATING;
      if (in->precheck == BURN_PRECHECK_PASSED) {
        enter(b, b->mode == MODE_PRIME      ? BURN_STEP_PRIMING
                 : b->mode == MODE_CHECKUP ? BURN_STEP_CHECK_FAN
                                           : BURN_STEP_SELF_TEST,
              now);
      } else if (in->precheck != BURN_PRECHECK_RUNNING || in_step >= p->precheck_max_ms) {
        b->fault = in->precheck == BURN_PRECHECK_FAILED_PUMP   ? BURN_FAULT_PUMP
                   : in->precheck == BURN_PRECHECK_FAILED_GLOW ? BURN_FAULT_GLOW
                                                               : BURN_FAULT_START;
        b->why = BURN_WHY_SELF_TEST;
        b->fault_latched = 1;
        enter(b, BURN_STEP_OFF, now);
      }
      break;

    case BURN_STEP_SELF_TEST: {
      reason = BURN_POWER_STARTING;
      o->fan_rpm = p->fan_min_rpm;
      if (in->fan_rpm >= p->glow_min_fan_rpm) {
        b->glow_attempt_ms = 0;
        enter(b, BURN_STEP_PREHEAT, now);
      } else if (in_step >= p->fan_spin_up_ms) {
        fan_stalled(b, BURN_WHY_FAN_SPIN_UP, now, in);
        o->fan_rpm = 0;
      }
      break;
    }

    case BURN_STEP_FAN_RETRY:
      reason = BURN_POWER_STARTING;
      if (in_step >= MS(p->fan_retry_wait_s)) {
        if (b->retry_step != BURN_STEP_COOLDOWN)
          b->fault = BURN_FAULT_NONE, b->why = BURN_WHY_NONE; /* the run continues */
        enter(b, b->retry_step, now);
      }
      break;

    case BURN_STEP_PREHEAT:
      reason = BURN_POWER_STARTING;
      o->fan_rpm = p->fan_min_rpm;
      want_glow = 1;
      if (in->plug_refused) { /* GLW-10 to GLW-13: not this plug, or not checked */
        b->fault = BURN_FAULT_GLOW, b->why = BURN_WHY_PLUG_TYPE;
        enter(b, BURN_STEP_OFF, now);
        break;
      }
      if (in_step >= MS(p->preheat_s)) {
        b->start_c10 = in->hx_c10;
        b->peak_c10 = in->hx_c10;
        b->rise_held.on = b->flame_held.on = b->fuel_ahead.on = 0;
        b->fuel_mp = b->air_mp = b->fuel_sent_mp = 0;
        enter(b, BURN_STEP_IGNITION, now);
      }
      break;

    case BURN_STEP_IGNITION: {
      reason = BURN_POWER_IGNITION;
      /* Fan and pump on the power line, from 0 % up to the ignition power (PMP-19). */
      uint32_t mp = ramp_mp(in_step), top = (uint32_t) p->ignition_pct * 1000u;
      if (mp > top)
        mp = top;
      (void) fuel_follows_air(b, mp, 100000u, now, dt, in);
      o->fan_rpm = trimmed_fan(b, lerp16(p->fan_min_rpm, p->fan_max_rpm, b->air_mp, 100000u));
      o->pump_cHz = trimmed_pump(b, lerp16(p->pump_min_cHz, p->pump_max_cHz, b->fuel_mp, 100000u), in->hx_c10);
      pump_sent(b, now);
      b->running_power = (uint8_t) (b->fuel_mp / 1000u);
      want_glow = 1;
      /* OVH-7: the reading must rise by a share of the flame rise in some attempt of the start. Each
       * rise counts only when it holds RISE_HOLD_MS. */
      if (in->hx_c10 > b->peak_c10)
        b->peak_c10 = in->hx_c10;
      if (held_for(&b->rise_held, in->hx_c10 - b->start_c10 >= p->flame_rise_c10 / OVH7_RISE_DIVISOR, now,
                   RISE_HOLD_MS))
        b->rise_seen = 1;
      if (held_for(&b->flame_held, in->hx_c10 >= b->start_c10 + p->flame_rise_c10, now, RISE_HOLD_MS)) {
        b->flame_ms = now;
        b->ignition_mp = b->air_mp;
        b->peak_c10 = in->hx_c10;
        b->fuel_cut_ms = 0, b->follow_acc = 0;
        b->fall_n = b->fall_i = b->fall_low = 0;
        b->floor_low = 0, b->floor_ms = now;
        enter(b, BURN_STEP_WARM_UP, now);
      } else if (in_step >= MS(p->ignition_s)) {
        /* A dry first attempt (air in the fuel line) also shows no rise: it gets its retry. After
         * the last attempt, no rise in the whole start is a sensor that does not see the chamber. */
        if (b->attempt < p->attempts)
          enter(b, BURN_STEP_PURGE, now);
        else if (!b->rise_seen)
          fault_stop(b, BURN_FAULT_SENSOR, BURN_WHY_NO_TEMP_RISE, now);
        else
          fault_stop(b, BURN_FAULT_START, BURN_WHY_NO_FLAME, now);
      }
      break;
    }

    case BURN_STEP_PURGE:
      reason = BURN_POWER_PURGE;
      o->fan_rpm = p->fan_max_rpm;
      if (in_step >= MS(p->purge_s)) {
        b->attempt++;
        b->glow_attempt_ms = 0;
        enter(b, BURN_STEP_PREHEAT, now);
      }
      break;

    case BURN_STEP_WARM_UP: {
      uint32_t ramp = MS(p->warm_up_s), want = (uint32_t) capped_power(b, in) * 1000u;
      /* From where the ignition ramp was to the asked power, up or down. */
      if (in_step < ramp) {
        int32_t from = (int32_t) b->ignition_mp, permille = (int32_t) (in_step / p->warm_up_s);
        want = (uint32_t) (from + ((int32_t) want - from) * permille / 1000);
      }
      int behind = fuel_follows_air(b, want, (uint32_t) burn_power_cap(b, in->board_c10) * 1000u, now, dt, in);
      reason = behind ? BURN_POWER_FAN_BEHIND : BURN_POWER_WARM_UP;
      o->fan_rpm = trimmed_fan(b, lerp16(p->fan_min_rpm, p->fan_max_rpm, b->air_mp, 100000u));
      o->pump_cHz = trimmed_pump(b, lerp16(p->pump_min_cHz, p->pump_max_cHz, b->fuel_mp, 100000u), in->hx_c10);
      pump_sent(b, now);
      b->running_power = (uint8_t) (b->fuel_mp / 1000u);
      want_glow = since(now, b->flame_ms) < MS(p->glow_after_flame_s);
      if (!flame_lost(b, now, dt, in) && in_step >= ramp)
        enter(b, BURN_STEP_RUNNING, now);
      break;
    }

    case BURN_STEP_RUNNING: {
      uint32_t want = (uint32_t) capped_power(b, in) * 1000u;
      int fan_behind = fuel_follows_air(b, want, (uint32_t) burn_power_cap(b, in->board_c10) * 1000u, now, dt, in);
      /* OVH-15: the trim of a hot heat exchanger follows the temperature: a slope, not a cut. The
       * running power is the one before the trim, the fan's. */
      uint16_t fan = fan_for(p, (uint8_t) ((b->air_mp + 999u) / 1000u));
      uint16_t pump = pump_for(p, (uint8_t) (b->fuel_mp / 1000u));
      if (b->reshape) {
        /* FAN-13: to the new curve at the FAN-11 rate of each line. Air first: the pump goes up only
         * once the fan is on its curve, and the fan goes down only once the pump is on its curve. */
        uint32_t step = (uint32_t) p->change_mp_s * dt / 1000u;
        uint32_t fan_step = (uint32_t) (p->fan_max_rpm - p->fan_min_rpm) * step / 100000u + 1u;
        uint32_t pump_step = (uint32_t) (p->pump_max_cHz - p->pump_min_cHz) * step / 100000u + 1u;
        int fan_there = b->fan_cmd >= fan, pump_there = b->pump_cmd <= pump;
        if (b->pump_cmd > pump || fan_there)
          b->pump_cmd = toward16(b->pump_cmd, pump, pump_step);
        if (b->fan_cmd < fan || pump_there)
          b->fan_cmd = toward16(b->fan_cmd, fan, fan_step);
        b->reshape = b->fan_cmd != fan || b->pump_cmd != pump;
        fan = b->fan_cmd;
        pump = b->pump_cmd;
      }
      b->fan_cmd = fan;
      b->pump_cmd = pump;
      o->fan_rpm = trimmed_fan(b, fan);
      o->pump_cHz = trimmed_pump(b, pump, in->hx_c10);
      pump_sent(b, now);
      b->running_power = (uint8_t) (b->fuel_mp / 1000u);
      reason = cap_reason(b, in);
      if (reason == 0)
        reason = b->overheat_trim ? BURN_POWER_OVERHEAT_TRIM
                 : fan_behind     ? BURN_POWER_FAN_BEHIND
                 : b->fuel_mp != want || b->air_mp != want ? BURN_POWER_RAMPING
                                                           : BURN_POWER_AT_ASKED;
      (void) flame_lost(b, now, dt, in);
      break;
    }

    case BURN_STEP_BURN_OFF:
      if (in_step >= MS(p->burn_off_s))
        enter(b, BURN_STEP_COOLDOWN, now);
      break;

    case BURN_STEP_COOLDOWN:
      if (in_step >= MS(p->cooldown_min_s) && temp_known(in->hx_c10) &&
          in->hx_c10 < p->cool_c10) {
        enter(b, BURN_STEP_OFF, now);
      } else if (in_step >= MS(p->cooldown_max_s)) {
        int ambient = temp_known(in->hx_c10) && temp_known(in->board_c10) &&
                      in->hx_c10 - in->board_c10 <= COOL_NEAR_BOARD_C10 &&
                      in->board_c10 - in->hx_c10 <= COOL_NEAR_BOARD_C10;
        if (temp_known(in->hx_c10) && !ambient && b->fault == BURN_FAULT_NONE)
          b->fault = BURN_FAULT_SENSOR, b->why = BURN_WHY_COOLDOWN_LIMIT;
        enter(b, BURN_STEP_OFF, now);
      }
      break;

    case BURN_STEP_FAN_ONLY: /* untrimmed; the running power is the fan's */
      b->running_power = capped_power(b, in);
      o->fan_rpm = fan_for(p, b->running_power);
      reason = cap_reason(b, in);
      break;

    case BURN_STEP_PRIMING:
      o->pump_cHz = p->pump_prime_cHz;
      if (in_step >= MS(p->prime_s))
        enter(b, BURN_STEP_OFF, now);
      break;

    /* The check up (CHK-1): no fuel burns, the fan untrimmed on the heat line. */
    case BURN_STEP_CHECK_FAN:
      o->fan_rpm = p->fan_min_rpm;
      if (in->fan_rpm >= p->glow_min_fan_rpm) {
        b->glow_attempt_ms = 0;
        enter(b, BURN_STEP_CHECK_GLOW, now);
      } else if (in_step >= p->fan_spin_up_ms) {
        fan_stalled(b, BURN_WHY_FAN_SPIN_UP, now, in);
        o->fan_rpm = 0;
      }
      break;

    case BURN_STEP_CHECK_GLOW: /* GLW-1, GLW-14, GLW-21 and the plug check apply as in a preheat */
      o->fan_rpm = p->fan_min_rpm;
      want_glow = !in->plug_refused; /* a plug the check refuses glows no more (GLW-10) */
      if (in_step >= CHECKUP_GLOW_MS || in->plug_refused)
        enter(b, BURN_STEP_CHECK_SWEEP, now);
      break;

    case BURN_STEP_CHECK_SWEEP: {
      uint32_t ramp_ms = CHECKUP_SWEEP_MS; /* CHK-2 */
      if (in_step < CHECKUP_HOLD_MS)
        o->fan_rpm = p->fan_min_rpm;
      else if (in_step < CHECKUP_HOLD_MS + ramp_ms)
        o->fan_rpm = lerp16(p->fan_min_rpm, p->fan_max_rpm, in_step - CHECKUP_HOLD_MS, ramp_ms);
      else
        o->fan_rpm = p->fan_max_rpm;
      if (in_step >= 2u * CHECKUP_HOLD_MS + ramp_ms)
        enter(b, BURN_STEP_CHECK_PUMP, now);
      break;
    }

    case BURN_STEP_CHECK_PUMP:
      o->fan_rpm = p->fan_max_rpm;
      o->pump_cHz = in_step < CHECKUP_PUMP_MS ? CHECKUP_PUMP_CHZ : 0;
      if (in_step >= CHECKUP_PUMP_MS)
        enter(b, BURN_STEP_CHECK_PURGE, now);
      break;

    case BURN_STEP_CHECK_PURGE:
      o->fan_rpm = p->fan_max_rpm;
      if (in_step >= CHECKUP_PURGE_MS)
        enter(b, BURN_STEP_OFF, now);
      break;
  }

  /* A step change above may have ended the run: nothing may burn in the pass that stopped it. */
  if (b->step == BURN_STEP_OFF || b->step == BURN_STEP_FAN_RETRY)
    o->fan_rpm = 0, o->pump_cHz = 0, want_glow = 0;
  if (b->step == BURN_STEP_OFF || b->step == BURN_STEP_BURN_OFF || b->step == BURN_STEP_COOLDOWN)
    reason = b->fault != BURN_FAULT_NONE ? BURN_POWER_FAULT
             : b->step == BURN_STEP_OFF  ? BURN_POWER_NOT_HEATING
                                         : BURN_POWER_STOPPING;
  b->power_reason = reason;
  uint32_t glow_w = p->glow_pct * GLOW_P_MAX_W / 100u;
  if (b->step == BURN_STEP_BURN_OFF || b->step == BURN_STEP_COOLDOWN) {
    o->pump_cHz = 0;
    /* The glow at an asked stop: from a tenth of the set power up to all of it over glow_at_stop_s,
     * counted from the stop, whatever the burn-off time. A fault ends it. */
    uint32_t t = since(now, b->stop_ms);
    want_glow = b->stop_glow && b->fault == BURN_FAULT_NONE && t < MS(p->glow_at_stop_s);
    if (want_glow)
      glow_w = glow_w / 10u + (uint32_t) ((uint64_t) (glow_w - glow_w / 10u) * t / MS(p->glow_at_stop_s));
    /* The fan of the run holds through the burn-off, then falls to the cooldown speed at the ramp
     * rate. It is never below the cooldown speed. At the derate limit it runs at max (FAN-10). */
    uint16_t cool = fan_for(p, (uint8_t) p->fan_cool_pct);
    uint32_t fan = b->stop_fan_rpm > cool ? b->stop_fan_rpm : cool;
    if (b->step == BURN_STEP_COOLDOWN) {
      uint32_t fall = (uint32_t) (p->fan_max_rpm - p->fan_min_rpm) * ramp_mp(in_step) / 100000u;
      fan = fan > cool + fall ? fan - fall : cool;
    }
    if (temp_known(in->hx_c10) && in->hx_c10 >= p->overheat_derate_c10)
      b->cool_boost = 1;
    else if (!temp_known(in->hx_c10) || in->hx_c10 < p->overheat_derate_c10 - COOL_BOOST_BAND_C10)
      b->cool_boost = 0;
    o->fan_rpm = b->cool_boost ? p->fan_max_rpm : (uint16_t) fan;
  }

  /* Glow: only with measured airflow (GLW-14) and inside the on-time caps (GLW-1). */
  int glow = want_glow && in->fan_rpm >= p->glow_min_fan_rpm && b->glow_attempt_ms < glow_attempt_cap_ms(b) &&
             (!b->supply_24v || glow_window_ms(b) < MS(p->glow_window_max_s));
  o->glow_w = glow ? (uint16_t) glow_w : 0;
  b->glow_on = (uint8_t) glow;
}

void burn_step(burn *b, uint32_t now, const burn_inputs *in) {
  uint32_t dt = since(now, b->last_ms);
  b->last_ms = now;
  glow_buckets_advance(b, now);
  if (b->glow_on) {
    b->glow_attempt_ms += dt;
    b->glow_bucket[b->glow_bucket_i] += dt;
  }
  uint16_t fan_before = b->out.fan_rpm;
  b->fan_prev = fan_before;
  checks(b, now, dt, in);
  /* A step that ends in this pass gives control to the next step at once: the outputs are always
   * the new step's outputs. */
  for (int i = 0; i < 4; i++) {
    uint8_t step = b->step;
    sequence(b, now, dt, in);
    if (b->step == step)
      break;
  }
  if (fan_before == 0 && b->out.fan_rpm > 0)
    b->fan_on_ms = now;
}
