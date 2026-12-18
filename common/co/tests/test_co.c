/* The CO alarm (co_alarm.c): warm-up, heater check, learning R0, the two alarm levels with their
 * time filters, latching and reset, the open-sensor fault, a reading at the rail, the cold flag. */
#include <stdio.h>
#include <string.h>

#include "../co_alarm.h"
#include "../../test/check.h"

#define SEC 1000u
#define MIN (60u * SEC)

/* The ADC count the divider gives for a sensing-layer resistance. */
static uint16_t adc_for(uint32_t rs) {
  return (uint16_t) ((uint64_t) CO_ADC_FULL * CO_LOAD_OHM / ((uint64_t) CO_LOAD_OHM + rs));
}

/* A sensor in air: 300 k in clean air (heated). With the heater off, Rs is off_x1000 / 1000 times
 * higher (5 x: the reading falls). */
typedef struct {
  co_alarm c;
  uint32_t now;
  uint32_t r0;
  uint32_t ratio_x1000; /* the air: Rs / R0 */
  int16_t temp;
  int stuck_adc;        /* -1: follows the air */
  uint32_t off_x1000;
} sim;

static void sim_init(sim *s, int fitted) {
  co_config cfg;
  co_default_config(&cfg);
  cfg.fitted = (uint8_t) fitted;
  co_init(&s->c, &cfg);
  s->now = 1000;
  s->r0 = 300000;
  s->ratio_x1000 = 1000;
  s->temp = 200;
  s->stuck_adc = -1;
  s->off_x1000 = 5000;
}

static void run(sim *s, uint32_t ms) {
  uint32_t end = s->now + ms;
  while ((int32_t) (end - s->now) > 0) {
    uint32_t rs = (uint32_t) ((uint64_t) s->r0 * s->ratio_x1000 / 1000u);
    if (!co_heater_on(&s->c))
      rs = (uint32_t) ((uint64_t) rs * s->off_x1000 / 1000u); /* the layer cools */
    co_step(&s->c, s->now, s->stuck_adc >= 0 ? (uint16_t) s->stuck_adc : adc_for(rs), s->temp);
    s->now += SEC;
  }
}

static void test_not_fitted(void) {
  sim s;
  sim_init(&s, 0);
  run(&s, 5 * MIN);
  CHECK_EQ(s.c.state, CO_NOT_FITTED);
  CHECK_EQ(co_heater_on(&s.c), 0);
}

static void test_start_up(void) {
  sim s;
  sim_init(&s, 1);
  run(&s, 2 * MIN);
  CHECK_EQ(s.c.state, CO_WARMING_UP);
  CHECK_EQ(co_heater_on(&s.c), 1);
  run(&s, 61 * SEC); /* end of warm-up: the readings count, the heater stays on */
  CHECK_EQ(co_heater_on(&s.c), 1);
  CHECK_EQ(s.c.state, CO_LEARNING);
  run(&s, 7 * MIN); /* CO-4: the heater check at CO_LEARN_MS switches it off */
  CHECK_EQ(co_heater_on(&s.c), 0);
  run(&s, 21 * SEC);
  CHECK_EQ(co_heater_on(&s.c), 1);
  CHECK(s.c.checked);
  run(&s, 4 * MIN);
  CHECK_EQ(s.c.state, CO_OK);
  CHECK_EQ(s.c.r0, co_rs_ohm(adc_for(300000)));
  CHECK_EQ(s.c.ratio, 1000);
  CHECK_EQ(s.c.ppm, CO_UNKNOWN_PPM); /* clean air: nothing on the curve */
}

static void ok_sensor(sim *s) {
  sim_init(s, 1);
  run(s, 14 * MIN);
  CHECK_EQ(s->c.state, CO_OK);
}

static void test_alarm_levels(void) {
  sim s;
  ok_sensor(&s);
  /* About 400 ppm for 50 s: no alarm. For 60 s: the alarm, latched. */
  s.ratio_x1000 = 25;
  run(&s, 50 * SEC);
  CHECK_EQ(s.c.state, CO_OK);
  CHECK(s.c.ppm > 300 && s.c.ppm < 500);
  /* Clean air for 5 s takes back 5 s of credit (CO-6), it does not restart the count. */
  s.ratio_x1000 = 1000;
  run(&s, 5 * SEC);
  s.ratio_x1000 = 25;
  run(&s, 14 * SEC);
  CHECK_EQ(s.c.state, CO_OK);
  run(&s, 2 * SEC);
  CHECK_EQ(s.c.state, CO_ALARM);
  CHECK(s.c.alarm);
  /* The reset fails while the CO stays, and until the air is clean for a minute. */
  CHECK_EQ(co_reset(&s.c, s.now), 0);
  s.ratio_x1000 = 1000;
  run(&s, 30 * SEC);
  CHECK_EQ(co_reset(&s.c, s.now), 0);
  CHECK_EQ(s.c.state, CO_ALARM);
  run(&s, 31 * SEC);
  CHECK_EQ(co_reset(&s.c, s.now), 1);
  run(&s, 2 * SEC);
  CHECK_EQ(s.c.state, CO_OK);
  /* About 1200 ppm: alarm after 10 s. */
  s.ratio_x1000 = 8;
  run(&s, 9 * SEC);
  CHECK_EQ(s.c.state, CO_OK);
  run(&s, 2 * SEC);
  CHECK_EQ(s.c.state, CO_ALARM);
}

/* CO-6: a reading that jumps around the level. Over it 4 s in every 5: the alarm at about 100 s
 * (a hold that restarts never gives it). Over it half the time: no alarm. */
static void test_noise_at_the_level(void) {
  sim s;
  ok_sensor(&s);
  int t = 0;
  while (!s.c.alarm && t < 300) {
    s.ratio_x1000 = t % 5 == 4 ? 35 : 25;
    run(&s, SEC);
    t++;
  }
  CHECK(s.c.alarm && t >= 95 && t <= 105);

  sim h;
  ok_sensor(&h);
  for (int i = 0; i < 600; i++) {
    h.ratio_x1000 = i % 2 ? 35 : 25;
    run(&h, SEC);
  }
  CHECK(!h.c.alarm);
}

static void test_rail_and_open(void) {
  sim s;
  ok_sensor(&s);
  /* Shorted sensor or open load: the rail reads as very high CO, which causes the alarm. */
  s.stuck_adc = CO_ADC_FULL;
  run(&s, 11 * SEC);
  CHECK_EQ(s.c.state, CO_ALARM);

  ok_sensor(&s);
  /* Open sensor or heater off: below 0.5 % of full scale for 5 s is a sensor fault. */
  s.stuck_adc = 10;
  run(&s, 4 * SEC);
  CHECK(!s.c.fault);
  run(&s, 2 * SEC);
  CHECK(s.c.fault);
  CHECK_EQ(s.c.state, CO_SENSOR_FAULT);
  CHECK_EQ(co_reset(&s.c, s.now), 0); /* still open */
  s.stuck_adc = -1;
  run(&s, 2 * SEC);
  CHECK_EQ(s.c.state, CO_SENSOR_FAULT); /* latched */
  CHECK_EQ(co_reset(&s.c, s.now), 1);
  run(&s, 2 * SEC);
  CHECK_EQ(s.c.state, CO_OK);
}

/* CO-3: a reading at the rail from the first reading on (no R0 learned yet) is very high CO too. A
 * sensor fault that comes after an alarm shows, and the alarm stays latched. */
static void test_rail_from_start(void) {
  sim s;
  sim_init(&s, 1);
  s.stuck_adc = CO_ADC_FULL;
  run(&s, 3 * MIN + 11 * SEC);
  CHECK(s.c.r0 == 0 && s.c.alarm);
  CHECK_EQ(s.c.state, CO_ALARM);
  s.stuck_adc = 10;
  run(&s, 8 * MIN);
  CHECK(s.c.fault && s.c.alarm);
  CHECK_EQ(s.c.state, CO_SENSOR_FAULT);
}

static void test_heater_check_fails(void) {
  sim s;
  sim_init(&s, 1);
  s.stuck_adc = adc_for(300000); /* the reading does not move with the heater: broken heater */
  run(&s, 10 * MIN - 2 * SEC);
  CHECK(!s.c.fault); /* no check before CO_LEARN_MS */
  run(&s, 25 * SEC);
  CHECK(!s.c.fault && s.c.check_failed && co_heater_on(&s.c)); /* the first try failed: no fault yet */
  run(&s, 10 * MIN - 10 * SEC);
  CHECK(!s.c.fault && co_heater_on(&s.c));
  run(&s, 35 * SEC); /* the second try fails too */
  CHECK(s.c.fault);
  CHECK_EQ(s.c.state, CO_SENSOR_FAULT);
  run(&s, 30 * SEC);
  CHECK_EQ(s.c.state, CO_SENSOR_FAULT);
  /* Repaired: a reset checks again. */
  s.stuck_adc = -1;
  CHECK_EQ(co_reset(&s.c, s.now), 1);
  run(&s, 23 * SEC);
  CHECK(s.c.checked);
  CHECK(!s.c.fault);
}

/* A sensor at 11.6 C: with the heater off, Rs falls to 0.4 x and the reading rises. It passes. */
static void test_heater_check_reading_rises(void) {
  sim s;
  sim_init(&s, 1);
  s.off_x1000 = 400;
  run(&s, 10 * MIN + 25 * SEC);
  CHECK(s.c.checked && !s.c.fault && s.c.check_try == 1 && s.c.check_passed);
  CHECK(s.c.check_adc_after > s.c.check_shown_before);
}

/* A margin case: the first try changes too little, the second passes. */
static void test_heater_check_passes_on_retry(void) {
  sim s;
  sim_init(&s, 1);
  s.stuck_adc = adc_for(300000);
  run(&s, 10 * MIN + 25 * SEC);
  CHECK(s.c.check_failed && !s.c.fault);
  CHECK(s.c.check_try == 1 && !s.c.check_passed && s.c.check_adc_after == s.c.check_shown_before);
  CHECK_EQ(s.c.check_c10, 200);
  s.stuck_adc = -1; /* warmer: the reading falls as it should */
  s.temp = 250;
  run(&s, 10 * MIN + 5 * SEC);
  CHECK(s.c.checking); /* the second try runs: the record still shows the first */
  CHECK(s.c.check_try == 1 && s.c.check_c10 == 200 && s.c.check_shown_before == s.c.check_adc_after);
  run(&s, 20 * SEC);
  CHECK_EQ(s.c.check_c10, 250);
  CHECK(s.c.checked && !s.c.fault);
  CHECK(s.c.check_try == 2 && s.c.check_passed && s.c.check_adc_after < s.c.check_shown_before);
  CHECK(s.c.state != CO_SENSOR_FAULT);
}

/* A slow sensor on a cold board reads open for minutes after power-up: no fault before CO_LEARN_MS,
 * the state stays "warming up". Still open then: a fault. */
static void test_open_while_warming(void) {
  sim s;
  sim_init(&s, 1);
  s.stuck_adc = 10;
  run(&s, 10 * MIN - 2 * SEC);
  CHECK(!s.c.fault);
  CHECK_EQ(s.c.state, CO_WARMING_UP);
  run(&s, 50 * SEC); /* the 20 s of the heater check, then 30 s of recovery: not judged */
  CHECK(!s.c.fault);
  run(&s, 9 * SEC); /* then 5 s open */
  CHECK(s.c.fault);
  CHECK_EQ(s.c.state, CO_SENSOR_FAULT);
}

/* CO-4: after the heater check the sensor warms again for 30 s. A high Rs then does not teach R0.
 * The reading at 30 s is the try's recover reading, unknown until then. */
static void test_heater_check_recovery(void) {
  sim s;
  sim_init(&s, 1);
  run(&s, 10 * MIN + 10 * SEC);
  CHECK(s.c.checking);
  uint32_t r0 = s.c.r0;
  run(&s, 11 * SEC);
  CHECK(!s.c.checking && s.c.checked && co_heater_on(&s.c));
  CHECK_EQ(s.c.check_recover, 0xFFFFu);
  s.ratio_x1000 = 3000; /* a cool layer: a higher Rs */
  run(&s, 10 * SEC);
  CHECK_EQ(s.c.r0, r0);
  s.ratio_x1000 = 1000;
  run(&s, 18 * SEC);
  CHECK_EQ(s.c.check_recover, 0xFFFFu);
  run(&s, 2 * SEC);
  CHECK_EQ(s.c.check_recover, adc_for(300000));
  CHECK_EQ(s.c.r0, r0);
}

/* CO-4: the alarm count stops while the heater is off for the check. Thus the check waits until the
 * count is 0. */
static void test_heater_check_waits_for_count(void) {
  sim s;
  sim_init(&s, 1);
  run(&s, 9 * MIN + 30 * SEC);
  s.ratio_x1000 = 25; /* about 400 ppm for 30 s: half of the time to the alarm */
  run(&s, 30 * SEC);
  s.ratio_x1000 = 1000;
  run(&s, 5 * SEC);
  CHECK(!s.c.checking && co_heater_on(&s.c) && s.c.low_credit_ms > 0);
  run(&s, 30 * SEC); /* the count falls to 0: the check starts */
  CHECK(s.c.checking && !co_heater_on(&s.c));
  CHECK(!s.c.alarm);

  /* About 1000 ppm from 5 s before the check: the count goes on, and the alarm latches 10 s after
   * the start of the reading. */
  sim f;
  sim_init(&f, 1);
  run(&f, 9 * MIN + 55 * SEC);
  f.ratio_x1000 = 10;
  run(&f, 9 * SEC);
  CHECK(!f.c.alarm && !f.c.checking);
  run(&f, 2 * SEC);
  CHECK(f.c.alarm && !f.c.checking);
  CHECK_EQ(f.c.state, CO_ALARM);
}

/* A latched alarm across the 49-day wrap of the millisecond clock: no second warm-up. The state stays
 * ALARM, and a new 1000 ppm reading still counts. */
static void test_clock_wrap(void) {
  sim s;
  ok_sensor(&s);
  s.ratio_x1000 = 8;
  run(&s, 11 * SEC);
  CHECK(s.c.alarm);
  s.ratio_x1000 = 1000;
  run(&s, 2 * MIN);
  CHECK_EQ(co_reset(&s.c, s.now), 1);
  s.now = s.c.start_ms - 5u * SEC; /* 5 s before the 2^32 ms since the start */
  s.c.last_ms = s.now - SEC;
  s.ratio_x1000 = 8;
  run(&s, 11 * SEC);
  CHECK(s.c.alarm);
  CHECK_EQ(s.c.state, CO_ALARM);
  run(&s, 3 * MIN);
  CHECK_EQ(s.c.state, CO_ALARM);
  CHECK(co_heater_on(&s.c));
}

static void test_cold_and_r0(void) {
  sim s;
  ok_sensor(&s);
  s.temp = -350;
  run(&s, 2 * SEC);
  CHECK_EQ(s.c.state, CO_TOO_COLD);
  s.ratio_x1000 = 8; /* still alarms when cold: the safe side */
  run(&s, 11 * SEC);
  CHECK_EQ(s.c.state, CO_ALARM);

  /* R0 from flash: no learning time. A high spike ages out slowly. */
  co_config cfg;
  co_default_config(&cfg);
  co_init(&s.c, &cfg);
  co_load_r0(&s.c, co_rs_ohm(adc_for(300000)));
  s.temp = 200;
  s.ratio_x1000 = 1000;
  s.now = 5000;
  run(&s, 3 * MIN + 10 * SEC);
  CHECK_EQ(s.c.state, CO_OK);
  uint32_t r0 = s.c.r0;
  s.ratio_x1000 = 3000; /* a dry, cold gust: higher than clean air */
  run(&s, 2 * SEC);
  CHECK(s.c.r0 > r0 * 2);
  s.ratio_x1000 = 1000;
  run(&s, 120 * MIN);
  CHECK(s.c.r0 < r0 * 3); /* R0 decays by 1/64 per 10 min */
  CHECK(s.c.r0 > r0);
}

static void test_curve(void) {
  CHECK_EQ(co_ppm_from_ratio(30), 300);
  CHECK_EQ(co_ppm_from_ratio(10), 1000);
  CHECK_EQ(co_ppm_from_ratio(3), 2140);
  CHECK_EQ(co_ppm_from_ratio(400), CO_UNKNOWN_PPM);
  CHECK(co_ppm_from_ratio(20) > co_ppm_from_ratio(25));
  CHECK_EQ(co_rs_ohm(0), UINT32_MAX);
  CHECK_EQ(co_rs_ohm(CO_ADC_FULL), 0);
  CHECK(co_rs_ohm(adc_for(1000000)) > 990000 && co_rs_ohm(adc_for(1000000)) < 1010000);
}

static void test_set_fitted(void) {
  /* A learnt sensor set to "not fitted": no heater, no state, and no alarm. Set to fitted again:
   * a new warm-up and heater check, with the learnt R0 (no new learning time). */
  sim s;
  ok_sensor(&s);
  uint32_t r0 = s.c.r0;
  co_set_fitted(&s.c, 1); /* unchanged: nothing happens */
  CHECK_EQ(s.c.state, CO_OK);
  s.c.alarm = 1;
  co_set_fitted(&s.c, 0);
  CHECK_EQ(s.c.state, CO_NOT_FITTED);
  CHECK_EQ(co_heater_on(&s.c), 0);
  CHECK(!s.c.alarm && !s.c.cfg.fitted);
  run(&s, MIN);
  CHECK_EQ(s.c.state, CO_NOT_FITTED);
  co_set_fitted(&s.c, 1);
  CHECK_EQ(s.c.state, CO_WARMING_UP);
  CHECK_EQ(co_heater_on(&s.c), 1);
  CHECK_EQ(s.c.r0, r0);
  CHECK_EQ(s.c.cfg.warmup_ms, 3u * MIN); /* the configuration is kept */
  run(&s, 3 * MIN + 10 * SEC);
  CHECK_EQ(s.c.state, CO_OK); /* the learnt R0 counts at once */
  run(&s, 7 * MIN + 20 * SEC);
  CHECK(s.c.checked);
}

int main(void) {
  test_not_fitted();
  test_start_up();
  test_alarm_levels();
  test_noise_at_the_level();
  test_rail_and_open();
  test_open_while_warming();
  test_rail_from_start();
  test_heater_check_fails();
  test_heater_check_passes_on_retry();
  test_heater_check_reading_rises();
  test_heater_check_recovery();
  test_heater_check_waits_for_count();
  test_clock_wrap();
  test_cold_and_r0();
  test_curve();
  test_set_fitted();
  return check_report("co");
}
