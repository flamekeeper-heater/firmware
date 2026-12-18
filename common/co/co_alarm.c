#include "co_alarm.h"

#include <string.h>

/* R0 decays towards the current reading by 1/64 every 10 minutes. Thus one high reading (for
 * example from a hand-fitted part that still burns in) does not hold R0 high for ever. */
#define CO_R0_AGE_MS (10u * 60u * 1000u)

void co_default_config(co_config *cfg) {
  memset(cfg, 0, sizeof(*cfg));
  cfg->fitted = 1;
  cfg->warmup_ms = 3u * 60u * 1000u;
  cfg->learn_ms = CO_LEARN_MS;
  cfg->check_after_ms = CO_LEARN_MS;
  cfg->alarm_ratio = 30;
  cfg->alarm_ms = 60u * 1000u;
  cfg->alarm_fast_ratio = 10;
  cfg->alarm_fast_ms = 10u * 1000u;
  cfg->clear_ratio = 300;
  cfg->clear_ms = 60u * 1000u;
  cfg->open_ms = 5u * 1000u;
  cfg->check_off_ms = 20u * 1000u;
  cfg->check_change_pct = 30;
  cfg->check_retry_ms = 10u * 60u * 1000u;
  cfg->check_recover_ms = 30u * 1000u;
  cfg->cold_c10 = -300;
}

void co_init(co_alarm *c, const co_config *cfg) {
  memset(c, 0, sizeof(*c));
  c->cfg = *cfg;
  c->state = cfg->fitted ? CO_WARMING_UP : CO_NOT_FITTED;
  c->heater_on = cfg->fitted ? 1 : 0;
  c->ratio = 0xFFFFu;
  c->ppm = CO_UNKNOWN_PPM;
  c->check_recover = 0xFFFFu;
}

void co_set_fitted(co_alarm *c, uint8_t fitted) {
  fitted = fitted ? 1u : 0u;
  if (c->cfg.fitted == fitted)
    return;
  co_config cfg = c->cfg;
  uint32_t r0 = c->r0, learned_ms = c->learned_ms;
  cfg.fitted = fitted;
  co_init(c, &cfg);
  c->r0 = r0;
  c->learned_ms = learned_ms;
}

void co_load_r0(co_alarm *c, uint32_t r0_ohm) {
  c->r0 = r0_ohm;
  if (r0_ohm != 0)
    c->learned_ms = c->cfg.learn_ms;
}

uint8_t co_heater_on(const co_alarm *c) { return c->heater_on; }

uint32_t co_rs_ohm(uint16_t adc) {
  if (adc == 0)
    return UINT32_MAX;
  if (adc >= CO_ADC_FULL)
    return 0;
  /* ADC / FULL = RL / (RL + Rs)  =>  Rs = RL (FULL - ADC) / ADC */
  return (uint32_t) (((uint64_t) CO_LOAD_OHM * (CO_ADC_FULL - adc)) / adc);
}

/* Rs / R0 against ppm, on the extended line through 0.03 at 300 ppm and 0.01 at 1000 ppm. The
 * curve is log-log. Linear interpolation between close points is accurate enough for a display. */
static const uint16_t CURVE_RATIO[] = {5, 10, 20, 30, 50, 100, 200, 300};
static const uint16_t CURVE_PPM[] = {2140, 1000, 468, 300, 171, 80, 38, 24};

uint16_t co_ppm_from_ratio(uint16_t ratio) {
  const unsigned n = (unsigned) (sizeof(CURVE_RATIO) / sizeof(CURVE_RATIO[0]));
  unsigned i;
  if (ratio > CURVE_RATIO[n - 1])
    return CO_UNKNOWN_PPM; /* cleaner than the clean end of the curve */
  if (ratio <= CURVE_RATIO[0])
    return CURVE_PPM[0];
  for (i = 1; i < n; i++) {
    if (ratio <= CURVE_RATIO[i]) {
      uint32_t span = (uint32_t) (CURVE_RATIO[i] - CURVE_RATIO[i - 1]);
      uint32_t into = (uint32_t) (ratio - CURVE_RATIO[i - 1]);
      uint32_t hi = CURVE_PPM[i - 1], lo = CURVE_PPM[i];
      return (uint16_t) (hi - (hi - lo) * into / span);
    }
  }
  return CO_UNKNOWN_PPM;
}

/* Records when `cond` became true. Returns 1 when `cond` is true for `ms` or longer. */
static int held(uint8_t *flag, uint32_t *since, int cond, uint32_t now, uint32_t ms) {
  if (!cond) {
    *flag = 0;
    return 0;
  }
  if (!*flag) {
    *flag = 1;
    *since = now;
  }
  return (uint32_t) (now - *since) >= ms;
}

/* CO-6: the credit rises by dt while `cond` is true and falls by dt while it is false, never below 0
 * or above `ms`. Returns 1 at `ms` of credit. A reading that crosses back for a moment takes back
 * only its own time, so noise around a level does not restart the count. */
static int credit(uint32_t *ms_held, int cond, uint32_t dt, uint32_t ms) {
  if (cond)
    *ms_held = *ms_held + dt < ms ? *ms_held + dt : ms;
  else
    *ms_held = *ms_held > dt ? *ms_held - dt : 0;
  return *ms_held >= ms;
}

void co_step(co_alarm *c, uint32_t now, uint16_t adc, int16_t board_c10) {
  const co_config *k = &c->cfg;
  uint32_t rs, dt;
  if (!k->fitted) {
    c->state = CO_NOT_FITTED;
    c->heater_on = 0;
    return;
  }
  if (!c->started) {
    c->started = 1;
    c->start_ms = now;
    c->last_ms = now;
    c->r0_aged_ms = now;
  }
  dt = (uint32_t) (now - c->last_ms);
  c->last_ms = now;
  if (adc > CO_ADC_FULL)
    adc = CO_ADC_FULL;

  /* Warm-up: the sensor heater is on and the code ignores the readings. The flags keep the end of
   * the warm-up and of the learning time, so the 49-day wrap of the clock does not start them again. */
  if (!c->warmed && (uint32_t) (now - c->start_ms) < k->warmup_ms) {
    c->heater_on = 1;
    c->state = c->fault ? CO_SENSOR_FAULT : (c->alarm ? CO_ALARM : CO_WARMING_UP);
    return;
  }
  c->warmed = 1;

  /* The sensor checks are judged only from check_after_ms on. Before that the alarm acts on the
   * readings, and a reading that looks open shows "warming up". */
  if ((uint32_t) (now - c->start_ms) >= k->check_after_ms)
    c->judged = 1;
  int judged = c->judged;

  /* The heater check: the heater goes off for a few seconds, and the reading must change, either
   * way (the layer's resistance can rise or fall as it cools). A failed
   * first try runs once more check_retry_ms later (a margin case passes then); a second failure
   * latches. The alarm count stops while the heater is off. Thus a try starts only with no count. */
  int due = !c->check_failed || (uint32_t) (now - c->check_start_ms) >= k->check_retry_ms;
  if (judged && !c->checked && !c->fault &&
      (c->checking || (due && c->low_credit_ms == 0 && c->fast_credit_ms == 0))) {
    if (!c->checking) {
      c->checking = 1;
      c->check_start_ms = now;
      c->check_adc_before = adc;
      c->check_start_c10 = board_c10;
      c->heater_on = 0;
      return;
    }
    if ((uint32_t) (now - c->check_start_ms) < k->check_off_ms)
      return;
    c->checking = 0;
    c->heater_on = 1;
    c->recovering = 1;
    c->check_end_ms = now;
    c->check_recover = 0xFFFFu;
    c->check_try = (uint8_t) (c->check_failed + 1u);
    c->check_shown_before = c->check_adc_before;
    c->check_adc_after = adc;
    c->check_c10 = c->check_start_c10;
    uint32_t change = adc > c->check_adc_before ? adc - c->check_adc_before : c->check_adc_before - adc;
    c->check_passed = change * 100u >= (uint32_t) c->check_adc_before * k->check_change_pct;
    if (!c->check_passed) {
      if (c->check_failed) {
        c->fault = 1; /* no change twice: a broken heater or a stuck input. A reset checks again. */
        c->state = CO_SENSOR_FAULT;
      } else {
        c->check_failed = 1;
        c->check_start_ms = now; /* the second try counts from here */
      }
    } else {
      c->checked = 1;
    }
    return; /* the sensor cooled for this reading: skip it */
  }
  c->heater_on = 1;
  if (c->recovering && (uint32_t) (now - c->check_end_ms) >= k->check_recover_ms) {
    c->recovering = 0;
    c->check_recover = adc;
  }

  /* Plausibility: an open reading for open_ms is a sensor fault. The fault latches. A sensor that
   * warms again after a check is not judged. */
  if (held(&c->open, &c->open_since_ms, judged && !c->recovering && adc < CO_OPEN_ADC, now, k->open_ms))
    c->fault = 1;
  if (adc < CO_OPEN_ADC) {
    c->ratio = 0xFFFFu;
    c->ppm = CO_UNKNOWN_PPM;
    c->state = c->fault ? CO_SENSOR_FAULT : c->alarm ? CO_ALARM : judged ? c->state : CO_WARMING_UP;
    return;
  }

  rs = co_rs_ohm(adc);
  /* R0 is the clean-air (highest) resistance. It decays slowly towards the reading. A sensor that
   * warms again after a check does not teach R0. */
  if (!c->recovering) {
    if (rs > c->r0) {
      c->r0 = rs;
      c->r0_aged_ms = now;
    } else if ((uint32_t) (now - c->r0_aged_ms) >= CO_R0_AGE_MS) {
      c->r0 -= (c->r0 - rs) / 64u;
      c->r0_aged_ms = now;
    }
  }
  if (c->learned_ms < k->learn_ms)
    c->learned_ms += dt;

  if (c->r0 == 0) {
    c->ratio = 0; /* Rs 0 with no R0 learned: a reading at the rail, very high CO (CO-3) */
  } else {
    uint64_t q = (uint64_t) rs * 1000u / c->r0;
    c->ratio = (uint16_t) (q > 0xFFFEu ? 0xFFFEu : q);
  }
  c->ppm = co_ppm_from_ratio(c->ratio);

  /* The alarm latches. A reading at the rail gives Rs of about 0, which causes the alarm (safe
   * side). */
  int low = credit(&c->low_credit_ms, c->ratio <= k->alarm_ratio, dt, k->alarm_ms);
  int fast = credit(&c->fast_credit_ms, c->ratio <= k->alarm_fast_ratio, dt, k->alarm_fast_ms);
  if (low || fast)
    c->alarm = 1;
  (void) held(&c->clean, &c->clean_since_ms, c->ratio >= k->clear_ratio, now, k->clear_ms);

  if (c->fault)
    c->state = CO_SENSOR_FAULT;
  else if (c->alarm)
    c->state = CO_ALARM;
  else if (board_c10 != CO_UNKNOWN_TEMP && board_c10 < k->cold_c10)
    c->state = CO_TOO_COLD; /* CO-8: the state shows, but the alarm still acts */
  else if (c->learned_ms < k->learn_ms)
    c->state = CO_LEARNING;
  else
    c->state = CO_OK;
}

int co_reset(co_alarm *c, uint32_t now) {
  if (c->alarm && c->clean && (uint32_t) (now - c->clean_since_ms) >= c->cfg.clear_ms) {
    c->alarm = 0;
    c->low_credit_ms = c->fast_credit_ms = 0;
  }
  if (c->fault && !c->open) {
    c->fault = 0; /* a failed heater check runs again at the next reading, with its second try */
    c->checking = 0;
    c->check_failed = 0;
  }
  if (!c->alarm && !c->fault && c->state != CO_NOT_FITTED && c->state != CO_WARMING_UP)
    c->state = CO_OK;
  return !c->alarm && !c->fault;
}
