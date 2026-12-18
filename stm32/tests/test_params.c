/* The heater parameter table: the table itself (ids, names, ranges, defaults), staging and
 * applying, the rules between parameters, and the flash image. */
#include <stdio.h>
#include <string.h>

#include "../core/glow.h"
#include "../core/params.h"
#include "../../common/link/link.h"
#include "../../common/test/check.h"

static void test_table(void) {
  params ps;
  params_init(&ps);
  CHECK(PARAM_COUNT > 0 && PARAM_COUNT <= 32);
  for (size_t i = 0; i < PARAM_COUNT; i++) {
    const param_def *d = &PARAM_TABLE[i];
    CHECK(d->id != 0 && d->id < 0x100); /* the ESP32's own settings start at 0x100 */
    for (size_t j = 0; j < i; j++)
      CHECK(PARAM_TABLE[j].id != d->id);
    CHECK(strlen(d->name) <= LINK_PARAM_NAME_MAX);
    CHECK(strlen(d->help) > 0 && strlen(d->help) <= LINK_PARAM_HELP_MAX);
    CHECK(d->min <= d->max && d->step >= 1);
    int32_t v = params_value(&ps, i);
    CHECK(v >= d->min && v <= d->max && (v - d->min) % d->step == 0); /* defaults in range */
    if (!(v >= d->min && v <= d->max && (v - d->min) % d->step == 0))
      printf("  %s: default %d outside %d..%d step %d\n", d->name, v, d->min, d->max, d->step);
  }
  /* The hardware ceilings of the board are not settings. */
  CHECK(params_find(0x02)->max == 600);  /* pump at most 6 Hz */
  CHECK(params_find(0x04)->max == 1000); /* priming at most 10 Hz */
  CHECK(params_find(0x30)->max == 100 && GLOW_P_MAX_W == 90); /* glow at most 100 % of 90 W */
  CHECK(params_find(0x32) == NULL);       /* no glow plug type setting: the board finds the type */
  CHECK(params_find(0x51)->max <= 2550); /* below the hardware latch */
  /* CO-1: this setting tells if the CO sensor is present. It is on (fitted) by default, so an
   * unset or damaged table never loses the alarm. It applies only with the heater off. It is a
   * factory value: read-only over the link. */
  const param_def *co = params_find(0x52);
  CHECK(co != NULL && co->min == 0 && co->max == 1 && (co->flags & PARAM_FLAG_HEATER_OFF) &&
        (co->flags & PARAM_FLAG_READ_ONLY));
  CHECK(ps.live.co_fitted == 1);
}

static void test_stage_apply(void) {
  params ps;
  params_init(&ps);
  CHECK(params_set(&ps, 0x02, 450) == LINK_STORED);
  CHECK(ps.live.pump_max_cHz == 300); /* staged, not applied */
  CHECK(params_staged(&ps, (size_t) (params_find(0x02) - PARAM_TABLE)) == 450);
  /* Every value in range fits the staged 16 bits, signed or not. */
  for (size_t i = 0; i < PARAM_COUNT; i++) {
    params t;
    params_init(&t);
    const param_def *d = &PARAM_TABLE[i];
    CHECK(d->size <= 2 && params_set(&t, d->id, d->max) == LINK_STORED && params_staged(&t, i) == d->max);
    CHECK(params_set(&t, d->id, d->min) == LINK_STORED && params_staged(&t, i) == d->min);
  }
  CHECK(params_set(&ps, 0x02, 650) == LINK_OUT_OF_RANGE); /* above 6 Hz */
  CHECK(params_set(&ps, 0x02, 452) == LINK_OUT_OF_RANGE); /* not on a step */
  CHECK(params_set(&ps, 0x7777, 1) == LINK_OUT_OF_RANGE); /* no such parameter */
  CHECK(params_apply(&ps, PARAM_NOW_NONE, 0) == LINK_NOT_OFF); /* the heater starts or stops */
  CHECK(params_set(&ps, 0x20, 30) == LINK_STORED);          /* with an off-only row: */
  CHECK(params_apply(&ps, PARAM_NOW_LIVE, 0) == LINK_NOT_OFF); /* refused while it runs */
  CHECK(ps.live.pump_max_cHz == 300);
  params_discard(&ps);
  CHECK(params_set(&ps, 0x02, 450) == LINK_STORED);
  CHECK(params_apply(&ps, PARAM_NOW_LIVE, 0) == LINK_OK);   /* FAN-13: pump max alone, while it runs */
  CHECK(ps.live.pump_max_cHz == 450);
  CHECK(params_set(&ps, 0x02, 550) == LINK_STORED && params_apply(&ps, PARAM_NOW_LIVE, 0) == LINK_OK);
  CHECK(params_set(&ps, 0x02, 450) == LINK_STORED);
  CHECK(ps.live.pump_max_cHz == 550 && ps.staged_mask != 0);
  CHECK(params_apply(&ps, 1, 0) == LINK_OK);
  CHECK(ps.live.pump_max_cHz == 450 && ps.staged_mask == 0 && !ps.save_pending);

  /* Rules between parameters: a minimum above its maximum fails; the change stays staged. */
  CHECK(params_set(&ps, 0x01, 400) == LINK_STORED); /* pump min 4 Hz, below max 4.5 Hz: allowed */
  CHECK(params_set(&ps, 0x02, 300) == LINK_STORED); /* max 3 Hz: then min > max */
  CHECK(params_apply(&ps, 1, 1) == LINK_OUT_OF_RANGE);
  CHECK(ps.live.pump_min_cHz == 100 && ps.live.pump_max_cHz == 450);
  CHECK(params_set(&ps, 0x01, 200) == LINK_STORED);
  CHECK(params_apply(&ps, 1, 1) == LINK_OK);
  CHECK(ps.live.pump_min_cHz == 200 && ps.live.pump_max_cHz == 300 && ps.save_pending);

  CHECK(params_set(&ps, 0x50, 2500) == LINK_STORED); /* derate at the stop's level */
  CHECK(params_set(&ps, 0x51, 2500) == LINK_STORED);
  CHECK(params_apply(&ps, 1, 0) == LINK_OUT_OF_RANGE);
  params_discard(&ps);
  CHECK(ps.staged_mask == 0);
  CHECK(ps.live.overheat_stop_c10 == 2500);
  /* The glow after the flame ends with the warm-up: not longer than it. */
  CHECK(params_set(&ps, 0x31, 70) == LINK_STORED && params_apply(&ps, 1, 0) == LINK_OUT_OF_RANGE);
  CHECK(params_set(&ps, 0x24, 70) == LINK_STORED && params_apply(&ps, 1, 0) == LINK_OK);
  /* PMP-19: the ramp reaches the ignition power 15 s before the ignition time ends (3 s each %). */
  CHECK(params_set(&ps, 0x26, 50) == LINK_STORED && params_apply(&ps, 1, 0) == LINK_OUT_OF_RANGE);
  CHECK(params_set(&ps, 0x21, 165) == LINK_STORED && params_apply(&ps, 1, 0) == LINK_OK);
  CHECK(ps.live.ignition_pct == 50 && ps.live.ignition_s == 165);

  /* Signed values (temperatures) round-trip. */
  CHECK(params_set(&ps, 0x41, 400) == LINK_STORED);
  CHECK(params_apply(&ps, 1, 0) == LINK_OK);
  CHECK(ps.live.cool_c10 == 400);
  CHECK(params_value(&ps, (size_t) (params_find(0x41) - PARAM_TABLE)) == 400);

  CHECK(params_set(&ps, 0x52, 0) == LINK_STORED);
  CHECK(params_apply(&ps, 1, 0) == LINK_OK);
  CHECK(ps.live.co_fitted == 0);

  params_defaults(&ps);
  CHECK(ps.live.pump_max_cHz == 300 && ps.live.cool_c10 == 500 && ps.save_pending);
  CHECK(ps.live.co_fitted == 0);  /* the factory's value stays through a reset to defaults */
}

static void test_image(void) {
  params a, b;
  params_init(&a);
  params_set(&a, 0x11, 5000);
  params_set(&a, 0x41, 600);
  params_set(&a, 0x22, 1);
  CHECK(params_apply(&a, 1, 1) == LINK_OK);
  uint8_t img[PARAMS_IMAGE_MAX];
  size_t n = params_pack(&a, img, sizeof(img));
  CHECK(n == 4 + PARAM_COUNT * 6 + 2);
  params_init(&b);
  CHECK(params_unpack(&b, img, n) == 1);
  CHECK(memcmp(&a.live, &b.live, sizeof(a.live)) == 0);

  /* A damaged image changes nothing. */
  img[10] ^= 0x40;
  params_init(&b);
  CHECK(params_unpack(&b, img, n) == 0);
  CHECK(b.live.fan_max_rpm == 4500);
  img[10] ^= 0x40;

  uint8_t bad[PARAMS_IMAGE_MAX];
  uint16_t crc;
  /* A stored setting that this build does not have (0x12, the removed fan start speed) is dropped;
   * the rest loads. It takes the place of Pump min, which keeps its default with the flag. */
  memcpy(bad, img, n);
  bad[4] = 0x12, bad[5] = 0x00;
  crc = link_crc16(bad, n - 2);
  bad[n - 2] = (uint8_t) crc, bad[n - 1] = (uint8_t) (crc >> 8);
  params_init(&b);
  CHECK(params_unpack(&b, bad, n) == PARAMS_LOADED_SOME_DEFAULT);
  CHECK(b.live.fan_max_rpm == 5000 && b.live.pump_min_cHz == 100);

  /* An image saved before Fan ramp-up (0x16) was added: every saved value loads, 0x16 keeps its
   * default, and the board stays set up (no flag). */
  size_t at16 = 4 + (size_t) (params_find(0x16) - PARAM_TABLE) * 6;
  memcpy(bad, img, at16);
  memcpy(bad + at16, img + at16 + 6, n - at16 - 6);
  bad[3] = (uint8_t) (PARAM_COUNT - 1u);
  size_t short_n = n - 6;
  crc = link_crc16(bad, short_n - 2);
  bad[short_n - 2] = (uint8_t) crc, bad[short_n - 1] = (uint8_t) (crc >> 8);
  params_init(&b);
  CHECK(params_unpack(&b, bad, short_n) == PARAMS_LOADED);
  CHECK(b.live.fan_max_rpm == 5000 && b.live.cool_c10 == 600 && b.live.pump_min_cHz == a.live.pump_min_cHz);
  CHECK(b.live.fan_ramp_pct == 100);

  /* A value out of its range (a range of a newer build): that value takes its default, and the
   * others load. */
  memcpy(bad, img, n);
  bad[4 + 2] = 0xFF, bad[4 + 3] = 0xFF; /* the first value, Pump min: 655.35 Hz */
  crc = link_crc16(bad, n - 2);
  bad[n - 2] = (uint8_t) crc, bad[n - 1] = (uint8_t) (crc >> 8);
  params_init(&b);
  b.live.pump_min_cHz = 200;
  CHECK(params_unpack(&b, bad, n) == PARAMS_LOADED_SOME_DEFAULT);
  CHECK(b.live.pump_min_cHz == 100 && b.live.fan_max_rpm == 5000 && b.live.cool_c10 == 600);

  /* Values in range that break a rule between parameters: nothing loads. */
  memcpy(bad, img, n);
  size_t at = 4 + (size_t) (params_find(0x21) - PARAM_TABLE) * 6; /* Ignition time: 20 s */
  bad[at + 2] = 20, bad[at + 3] = 0;
  crc = link_crc16(bad, n - 2);
  bad[n - 2] = (uint8_t) crc, bad[n - 1] = (uint8_t) (crc >> 8);
  params_init(&b);
  CHECK(params_unpack(&b, bad, n) == PARAMS_REJECTED);
  CHECK(b.live.fan_max_rpm == 4500 && b.live.ignition_s == 120);

  /* Blank flash. */
  memset(bad, 0xFF, sizeof(bad));
  CHECK(params_unpack(&b, bad, sizeof(bad)) == 0);
  CHECK(params_pack(&a, img, 10) == 0); /* too small a buffer */
}

int main(void) {
  test_table();
  test_stage_apply();
  test_image();
  return check_report("params");
}
