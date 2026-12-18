/* The glow pulse planner against a plug model: every pulse inside its current caps and the rms
 * cap, a steady power as the plug heats, the gentle start, probes, the heat budget, and the
 * faults that stop the glow at once. 12 V and 24 V plugs on 12 V and 24 V supplies. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../core/glow.h"
#include "../../common/test/check.h"

#define PERIOD_MS 5u

/* A glow plug: resistance from cold to hot as it heats; 0.02 Ohm of wiring in series. The supply
 * has r_src of its own (and its cables): it drops under the pulse, and the board reads the plug's
 * + side (GLOW_VSENSE) after that drop. */
typedef struct {
  double r_cold, r_hot, heat; /* heat 0 cold .. 1 at full power */
  double vin, r_src;
} plug;

static double plug_r(const plug *pl) { return pl->r_cold + (pl->r_hot - pl->r_cold) * pl->heat; }
static double plug_i(const plug *pl) { return pl->vin / (plug_r(pl) + 0.02 + pl->r_src); }

typedef struct {
  glow g;
  plug pl;
  uint32_t now;
  uint16_t last_width;
  double last_i, last_v;
  double v_sense_scale; /* the GLOW_VSENSE reading against the true value (1: correct) */
  int airflow, trip;
  double gap_a;
  int16_t board_c10;
  /* Results. */
  int cap_violations, rms_violations;
  double energy_j, window_j; /* plug energy: total, and since the last window reset */
  double sense_j;            /* energy at the plug's + side (as GLOW_VSENSE sees it) */
  double max_bucket;
  uint32_t pulses, probes;
  uint32_t last_pulse_ms;
  /* The current squared x on-time of the last 10 periods (A2 x us), and the passes where its rms
   * was above 15 A. The longest pulse above 100 A, above 22 A, and of all. */
  double win_a2us[10];
  int win_at, window_violations;
  uint16_t max_w_100a, max_w_22a, max_w;
} rig;

static void rig_init(rig *r, double r_cold, double r_hot, double vin) {
  memset(r, 0, sizeof(*r));
  glow_params p;
  glow_params_default(&p);
  glow_init(&r->g, &p, 0);
  r->g.bucket_a2us = 0; /* tests start with an empty budget unless they say otherwise */
  r->pl.r_cold = r_cold, r->pl.r_hot = r_hot, r->pl.vin = vin;
  r->airflow = 1;
  r->board_c10 = 300;
  r->v_sense_scale = 1.0;
}

static void period(rig *r, uint16_t power_w) {
  glow_meas m;
  m.vin_cv = (uint16_t) (r->pl.vin * 100 + 0.5);
  m.pulse_ca = (uint16_t) (r->last_i * 100 + 0.5);
  m.pulse_cv = (uint16_t) (r->last_v * r->v_sense_scale * 100 + 0.5);
  m.gap_ca = (uint16_t) (r->gap_a * 100 + 0.5);
  m.airflow_ok = (uint8_t) r->airflow;
  m.board_c10 = r->board_c10;
  m.high_side_trip = (uint8_t) r->trip;
  glow_cmd c = glow_period(&r->g, r->now, power_w, &m);
  double i = plug_i(&r->pl);
  if (c.width_us > 0) {
    r->pulses++;
    if (c.width_us == r->g.p.min_pulse_us && !r->g.have_reading)
      r->probes++;
    else {
      /* The current caps hold for the real current, not only the predicted one. */
      if ((i > 100 && c.width_us > 300) || (i > 22 && c.width_us > 1500) || c.width_us > 4950)
        r->cap_violations++;
      /* rms over this pulse's share of time: since the previous pulse. */
      double span = (double) (r->now - r->last_pulse_ms) * 1000.0;
      if (span < 5000)
        span = 5000;
      if (sqrt(c.width_us / span) * i > 15.0 * 1.001)
        r->rms_violations++;
    }
  }
  if (c.width_us > 0)
    r->last_pulse_ms = r->now;
  r->win_a2us[r->win_at] = c.width_us > 0 ? i * i * c.width_us : 0;
  r->win_at = (r->win_at + 1) % 10;
  double win = 0;
  for (int k = 0; k < 10; k++)
    win += r->win_a2us[k];
  if (win > 15.0 * 15.0 * 10 * PERIOD_MS * 1000 * 1.001)
    r->window_violations++;
  if (i > 100 && c.width_us > r->max_w_100a)
    r->max_w_100a = c.width_us;
  if (i > 22 && c.width_us > r->max_w_22a)
    r->max_w_22a = c.width_us;
  if (c.width_us > r->max_w)
    r->max_w = c.width_us;
  r->last_width = c.width_us;
  r->last_i = c.width_us > 0 ? i : 0;
  r->last_v = c.width_us > 0 ? r->pl.vin - i * r->pl.r_src : 0;
  r->sense_j += r->last_v * i * c.width_us / 1e6;
  double e = i * i * plug_r(&r->pl) * c.width_us / 1e6;
  r->energy_j += e;
  r->window_j += e;
  /* The plug heats with its average power (90 W = full heat), over about 8 s. */
  double p_avg = e / (PERIOD_MS / 1000.0);
  r->pl.heat += (p_avg / 90.0 - r->pl.heat) * (PERIOD_MS / 8000.0);
  if (r->pl.heat < 0)
    r->pl.heat = 0;
  if (glow_bucket_a2s(&r->g) > r->max_bucket)
    r->max_bucket = glow_bucket_a2s(&r->g);
  r->now += PERIOD_MS;
}

static void run(rig *r, uint32_t ms, uint16_t power_w) {
  for (uint32_t t = 0; t < ms; t += PERIOD_MS)
    period(r, power_w);
}

/* Average plug power over the next ms. */
static double avg_power(rig *r, uint32_t ms, uint16_t power_w) {
  r->window_j = 0;
  run(r, ms, power_w);
  return r->window_j / (ms / 1000.0);
}

static void test_plug(double r_cold, double r_hot, double vin, double want_w) {
  rig r;
  rig_init(&r, r_cold, r_hot, vin);
  /* The first pulse is a probe. */
  period(&r, 90);
  CHECK(r.last_width == 150);
  /* Gentle start: the first half second stays near the starting voltage. */
  double early = avg_power(&r, 500, 90);
  double v_rms_early = sqrt(early * plug_r(&r.pl));
  CHECK(v_rms_early < 4.5);
  /* After the ramp the power is the requested power, and it holds while the plug heats. */
  run(&r, 6000, 90);
  double mid = avg_power(&r, 2000, 90);
  run(&r, 20000, 90);
  double late = avg_power(&r, 2000, 90);
  if (want_w > 0) {
    CHECK(mid > want_w * 0.85 && mid < want_w * 1.05);
    CHECK(late > want_w * 0.85 && late < want_w * 1.05);
  } else {
    CHECK(mid < 90 * 1.05 && late < 90 * 1.05); /* cannot reach it, never above it */
  }
  CHECK(r.cap_violations == 0);
  CHECK(r.rms_violations == 0);
  CHECK(r.probes == 1);
  if (check_failures)
    printf("  plug %.2f-%.2f Ohm at %.1f V: early %.1f V rms, mid %.1f W, late %.1f W\n", r_cold, r_hot,
           vin, v_rms_early, mid, late);
}

/* A cold 12 V plug on a 24 V supply: 0.15 and 0.3 Ohm at 28 V, about 165 A and 88 A with the wiring.
 * Every pulse stays at 300 us or less above 100 A, at 1500 us or less above 22 A, at 99 % of the
 * period or less, and the rms of any 10 periods stays at 15 A or less (GLW-4, GLW-5). The board
 * text names this rule as the only protection of the glow FETs from such a plug. */
static void test_cold_12v_plug_on_24v(void) {
  const double ohms[2] = {0.15, 0.3};
  for (int k = 0; k < 2; k++) {
    rig r;
    rig_init(&r, ohms[k], ohms[k], 28.0);
    r.g.supply_24v = 1;
    run(&r, 10000, 90);
    CHECK(r.pulses > 100);
    CHECK(r.cap_violations == 0 && r.rms_violations == 0 && r.window_violations == 0);
    CHECK(r.max_w_100a <= 300 && r.max_w_22a <= 1500 && r.max_w <= 4950);
  }
  /* The per-pulse caps alone: with the rms cap and the power out of the way, each still holds, at
   * exactly its limit. */
  const double plug_ohm[3] = {0.15, 0.3, 1.5};
  const uint16_t cap_us[3] = {300, 1500, 4950};
  for (int k = 0; k < 3; k++) {
    rig r;
    rig_init(&r, plug_ohm[k], plug_ohm[k], 28.0);
    r.g.p.i_rms_max_ca = 0xFFFF;
    r.g.p.p_max_w = 0xFFFF;
    r.g.p.ramp_ms = 0;
    run(&r, 500, 0xFFFF);
    CHECK_EQ(k == 0 ? r.max_w_100a : k == 1 ? r.max_w_22a : r.max_w, cap_us[k]);
    CHECK(r.max_w <= cap_us[k]);
  }
}

static void test_rms_limited(void) {
  /* A 12 V plug at 12 V: 90 W would need over 15 A rms while cold, so the rms cap rules. */
  rig r;
  rig_init(&r, 0.15, 0.9, 12.6);
  run(&r, 6000, 90);
  double pw = avg_power(&r, 1000, 90);
  double i_rms = sqrt(pw / plug_r(&r.pl));
  CHECK(i_rms <= 15.2);
  CHECK(r.rms_violations == 0);
}

static void test_low_supply(void) {
  rig r;
  rig_init(&r, 1.5, 4.0, 10.5); /* a 24 V plug on a weak 12 V supply cannot reach 75 W anyway */
  run(&r, 6000, 90);
  rig r2;
  rig_init(&r2, 0.6, 1.2, 10.8);
  run(&r2, 6000, 90);
  double pw = avg_power(&r2, 2000, 90);
  CHECK(pw < 75 * 1.05);
}

static void test_probe_after_gap(void) {
  rig r;
  rig_init(&r, 0.2, 1.0, 12.6);
  run(&r, 3000, 90);
  uint32_t probes = r.probes;
  run(&r, 100, 0); /* off for 100 ms */
  period(&r, 90);
  CHECK(r.probes == probes + 1);
  CHECK(r.last_width == 150);
}

static void test_supply_jump(void) {
  /* The supply rises between pulses: the planner uses the new voltage for the next pulse, so
   * the caps still hold for the real current. */
  rig r;
  rig_init(&r, 0.2, 1.0, 12.0);
  run(&r, 6000, 90);
  r.pl.vin = 28.0;
  run(&r, 2000, 90);
  CHECK(r.cap_violations == 0);
  CHECK(r.rms_violations == 0);
}

static void test_sagging_supply(void) {
  /* GLW-2: a supply that drops 1.2 V under each pulse. The duty follows the plug's voltage in the
   * pulse, so the plug still gets the requested power, and the delivered energy the planner counts
   * matches it. */
  rig r;
  rig_init(&r, 0.2, 1.0, 13.8);
  r.pl.r_src = 0.1;
  run(&r, 26000, 90);
  r.sense_j = 0;
  r.g.energy = 0;
  run(&r, 2000, 90);
  double delivered = r.sense_j / 2.0;
  double counted = (double) r.g.energy / 1e7 / 2000.0;
  CHECK(delivered > 90 * 0.97 && delivered < 90 * 1.03);
  CHECK(fabs(counted - delivered) < delivered * 0.03);
  CHECK(r.rms_violations == 0);
  /* A dead GLOW_VSENSE line: the voltage counts as 75 % of the supply, no less. */
  r.v_sense_scale = 0;
  run(&r, 2000, 90);
  r.sense_j = 0;
  run(&r, 2000, 90);
  CHECK(r.sense_j / 2.0 < 90 / 0.75 * 1.03);
  if (check_failures)
    printf("  sagging supply: delivered %.1f W, counted %.1f W\n", delivered, counted);
}

static void test_stuck_low_side(void) {
  rig r;
  rig_init(&r, 0.2, 1.0, 12.6);
  r.g.supply_24v = 1;
  run(&r, 1000, 90);
  r.gap_a = 30;
  period(&r, 90);
  CHECK(r.g.fault == GLOW_FAULT_STUCK_LOW_SIDE);
  CHECK(r.last_width == 0);
  r.gap_a = 0;
  run(&r, 1000, 90);
  CHECK(r.last_width == 0); /* never again until a reset */
  /* The user's fault reset: pulses again, from a probe; the heat budget stays (GLW-21). The 24 V
   * budget drains only while the plug is off, so the used amount shows. */
  uint32_t used = glow_bucket_a2s(&r.g);
  CHECK(used > 0);
  glow_clear_fault(&r.g);
  CHECK(r.g.fault == GLOW_FAULT_NONE && glow_bucket_a2s(&r.g) == used);
  period(&r, 90);
  CHECK(r.last_width == r.g.p.min_pulse_us);
  run(&r, 1000, 90);
  CHECK(r.g.fault == GLOW_FAULT_NONE && r.last_width > 0);
}

static void test_high_side_trips(void) {
  rig r;
  rig_init(&r, 0.2, 1.0, 12.6);
  run(&r, 1000, 90);
  /* One trip: enable low for 0.5 s, then a probe and on again. */
  r.trip = 1;
  period(&r, 90);
  r.trip = 0;
  CHECK(r.last_width == 0);
  run(&r, 400, 90);
  CHECK(r.last_width == 0);
  run(&r, 200, 90);
  CHECK(r.pulses > 0 && r.g.fault == 0);
  run(&r, 3000, 90); /* well past the count's memory */
  /* Three in a row: a fault. */
  for (int k = 0; k < 3; k++) {
    r.trip = 1;
    period(&r, 90);
    r.trip = 0;
    run(&r, 600, 90);
  }
  CHECK(r.g.fault == GLOW_FAULT_HIGH_SIDE_TRIPS);
  glow_clear_fault(&r.g); /* the user's reset: the trip count starts again */
  CHECK(r.g.trips == 0 && !r.g.holding);
  run(&r, 1000, 90);
  CHECK(r.g.fault == GLOW_FAULT_NONE && r.last_width > 0);
}

static void test_airflow_and_board(void) {
  rig r;
  rig_init(&r, 0.2, 1.0, 12.6);
  run(&r, 2000, 90);
  r.airflow = 0;
  glow_meas m = {1260, 0, 0, 0, 0, 300, 0};
  glow_cmd c = glow_period(&r.g, r.now, 90, &m);
  CHECK(c.enable == 0 && c.width_us == 0); /* in the same period */
  r.airflow = 1;
  r.now += 5;
  run(&r, 1000, 90);
  r.board_c10 = 900;
  period(&r, 90);
  CHECK(r.last_width == 0);
  r.board_c10 = 300;
  run(&r, 1000, 90);
  r.board_c10 = UNKNOWN_TEMP; /* TS-1: no board reading is no glow */
  period(&r, 90);
  CHECK(r.last_width == 0);
}

static void test_heat_budget(void) {
  /* 12 V: a 750 s glow at the full 90 W into a 12 V plug (0.3 Ohm cold, 0.9 Ohm hot) at 11.4 V is not
   * cut: about 100 A2 is under the 110 A2 drain (GLW-1, GLW-21). */
  rig r;
  rig_init(&r, 0.3, 0.9, 11.4);
  run(&r, 749000, 90);
  uint32_t late = r.pulses;
  run(&r, 1000, 90);
  CHECK(r.pulses - late >= 150); /* still a pulse in most periods at 749-750 s */
  CHECK(r.max_bucket < 16000);

  /* A 0.4 Ohm plug at 12.6 V, asked for more than it can take: the rms cap holds it near 13.6 A rms
   * (15 A less the 10 % margin, about 186 A2). The bucket fills in about 3.5 minutes, then the glow
   * goes on at the 110 A2 that drains: a pulse in every period, the bucket at its cap. */
  rig_init(&r, 0.4, 0.4, 12.6);
  uint32_t t = 0;
  while (t < 300000 && !(r.pulses > 0 && glow_bucket_a2s(&r.g) >= 15980)) {
    period(&r, 400); /* ask for more than the plug can take */
    t += PERIOD_MS;
  }
  CHECK(t > 180000 && t < 240000);
  uint32_t pulses = r.pulses;
  run(&r, 10000, 400);
  CHECK(r.pulses - pulses >= 1900 && glow_bucket_a2s(&r.g) >= 15900);
  CHECK(r.max_bucket <= 16000);
  /* Off for 150 s: empty again. */
  run(&r, 150000, 0);
  CHECK(glow_bucket_a2s(&r.g) == 0);

  /* 24 V: 32000 A2s that drain only while the plug is off. The same plug stops after under three
   * minutes. */
  rig_init(&r, 0.4, 0.4, 12.6);
  r.g.supply_24v = 1;
  t = 0;
  while (t < 300000 && !(r.pulses > 0 && glow_bucket_a2s(&r.g) >= 31980)) {
    period(&r, 400);
    t += PERIOD_MS;
  }
  CHECK(t > 120000 && t < 180000);
  pulses = r.pulses;
  run(&r, 5000, 400);
  CHECK(r.pulses - pulses <= 40); /* the last few A2s, then nothing fits */
  pulses = r.pulses;
  run(&r, 5000, 400);
  CHECK(r.pulses == pulses);
  CHECK(r.max_bucket <= 32000);
  /* Off for 800 s: empty again (40.5 A2s each second). */
  run(&r, 800000, 0);
  CHECK(glow_bucket_a2s(&r.g) == 0);
}

static void test_no_reading_no_long_pulses(void) {
  /* The current sense reads nothing (a dead line, a missed sample): only 150 us probes, ever. */
  glow g;
  glow_params p;
  glow_params_default(&p);
  glow_init(&g, &p, 0);
  g.bucket_a2us = 0;
  uint16_t longest = 0;
  for (uint32_t t = 0; t < 5000; t += 5) {
    glow_meas m = {2600, 0, 0, 0, 1, 300, 0}; /* 26 V, a reading of 0 A */
    glow_cmd c = glow_period(&g, t, 90, &m);
    if (c.width_us > longest)
      longest = c.width_us;
  }
  CHECK(longest == 150);
}

static void test_reset_starts_empty(void) {
  /* The budget starts empty after a reset (GLW-21). */
  glow g;
  glow_params p;
  glow_params_default(&p);
  glow_init(&g, &p, 1000);
  CHECK(glow_bucket_a2s(&g) == 0);
  glow_meas m = {1260, 0, 0, 0, 1, 300, 0};
  glow_cmd c = glow_period(&g, 1005, 90, &m);
  CHECK(c.width_us == 150); /* a probe at once */
}

int main(void) {
  test_plug(0.2, 1.0, 12.6, 90);   /* 12 V plug, 12 V supply */
  test_plug(0.2, 1.0, 26.0, 90);   /* 12 V plug, 24 V supply: short pulses at high current */
  test_plug(1.5, 4.5, 26.0, 90);   /* 24 V plug, 24 V supply */
  test_plug(1.5, 4.5, 12.6, 0);    /* 24 V plug, 12 V supply: under-heats, never over */
  test_cold_12v_plug_on_24v();
  test_rms_limited();
  test_low_supply();
  test_probe_after_gap();
  test_supply_jump();
  test_sagging_supply();
  test_stuck_low_side();
  test_high_side_trips();
  test_airflow_and_board();
  test_heat_budget();
  test_no_reading_no_long_pulses();
  test_reset_starts_empty();
  return check_report("glow");
}
