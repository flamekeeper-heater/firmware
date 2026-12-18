/* The glow plug type: every verdict, the cold definition, the remembered type, and the flash
 * record. Resistances are what the probe measures (supply / probe current). */
#include <stdio.h>
#include <string.h>

#include "../core/plug.h"
#include "../../common/test/check.h"

#define MIN (60u * 1000u)
static const int16_t UNKNOWN = (int16_t) 0x8000;

/* The probe current for a plug of r_ohm on vin volts (0.02 Ohm of wiring in series). */
static uint16_t probe_ca(double vin, double r_ohm) { return (uint16_t) (vin / (r_ohm + 0.02) * 100 + 0.5); }

static uint8_t judge(plug *pl, uint32_t now, double vin, double r_ohm, int16_t hx, int16_t board) {
  plug_begin(pl, now, hx, board);
  return plug_judge(pl, (uint16_t) (vin * 100), probe_ca(vin, r_ohm));
}

static void setup(plug *pl) {
  plug_params p;
  plug_params_default(&p);
  plug_init(pl, &p, 0);
}

static void test_cold_checks(void) {
  plug pl;
  setup(&pl);
  /* A cold 12 V plug: go, and the board remembers its type. */
  CHECK(judge(&pl, 11 * MIN, 12.6, 0.2, 100, 100) == PLUG_GO);
  CHECK(pl.last_cold);
  CHECK(pl.rec.verified_v == 12 && pl.save_pending);
  /* The same plug on a 24 V supply: go too, the duty sets its power (GLW-13). */
  setup(&pl);
  CHECK(judge(&pl, 11 * MIN, 26.0, 0.2, 100, 100) == PLUG_GO);
  CHECK(pl.rec.verified_v == 12);
  /* A cold 24 V plug: go on 24 V; on 12 V a warning, it heats less. Remembered either way. */
  setup(&pl);
  CHECK(judge(&pl, 11 * MIN, 26.0, 1.6, 100, 100) == PLUG_GO);
  CHECK(pl.rec.verified_v == 24);
  setup(&pl);
  CHECK(judge(&pl, 11 * MIN, 12.6, 1.6, 100, 100) == PLUG_WARN);
  CHECK(pl.rec.verified_v == 24);
  /* Not recognised: open, shorted, or between the two types. Nothing remembered. */
  setup(&pl);
  plug_begin(&pl, 11 * MIN, 100, 100);
  CHECK(plug_judge(&pl, 1260, 0) == PLUG_REFUSE_RANGE);
  CHECK(judge(&pl, 11 * MIN, 12.6, 0.95, 100, 100) == PLUG_REFUSE_RANGE);
  CHECK(judge(&pl, 11 * MIN, 26.0, 3.5, 100, 100) == PLUG_REFUSE_RANGE);
  CHECK(judge(&pl, 11 * MIN, 12.6, 0.0, 100, 100) == PLUG_REFUSE_RANGE); /* a shorted lead: not a 12 V plug */
  CHECK(pl.rec.verified_v == 0 && !pl.save_pending);
}

static void test_cold_definition(void) {
  plug pl;
  setup(&pl);
  /* Right after a reset nothing is cold, whatever the temperatures (the count starts at 0). */
  judge(&pl, 9 * MIN, 12.6, 0.2, 100, 100);
  CHECK(!pl.last_cold);
  /* 10 minutes on, and the heat exchanger below 40 C: cold. */
  judge(&pl, 10 * MIN, 12.6, 0.2, 390, UNKNOWN);
  CHECK(pl.last_cold);
  /* Warm heat exchanger, but within 10 K of a warm board (a hot day): cold. */
  judge(&pl, 10 * MIN, 12.6, 0.2, 600, 520);
  CHECK(pl.last_cold);
  /* Warm heat exchanger well above the board: not cold. */
  judge(&pl, 10 * MIN, 12.6, 0.2, 600, 300);
  CHECK(!pl.last_cold);
  /* Glow 9 minutes ago: not cold, however cool it reads. */
  plug_glow_seen(&pl, 20 * MIN);
  judge(&pl, 29 * MIN, 12.6, 0.2, 100, 100);
  CHECK(!pl.last_cold);
  judge(&pl, 30 * MIN, 12.6, 0.2, 100, 100);
  CHECK(pl.last_cold);
  /* An open heat-exchanger sensor never counts as cold. */
  judge(&pl, 60 * MIN, 12.6, 0.2, UNKNOWN, 100);
  CHECK(!pl.last_cold);
}

static void test_warm_starts(void) {
  plug pl;
  setup(&pl);
  /* No remembered type (GLW-11). A reading that can be a 24 V plug: refused on 24 V, a warning on
   * 12 V, and nothing recorded. */
  CHECK(judge(&pl, 1 * MIN, 26.0, 3.0, 1500, 300) == PLUG_REFUSE_UNVERIFIED);
  CHECK(judge(&pl, 1 * MIN, 26.0, 1.2, 1500, 300) == PLUG_REFUSE_UNVERIFIED);
  CHECK(judge(&pl, 1 * MIN, 12.6, 1.2, 1500, 300) == PLUG_WARN);
  CHECK(judge(&pl, 1 * MIN, 12.6, 3.0, 1500, 300) == PLUG_WARN);
  CHECK(pl.rec.verified_v == 0 && !pl.save_pending);
  /* Below 1.1 Ohm, which no 24 V plug reads: a 12 V plug, warm, on a 24 V supply too. It starts
   * at once and is recorded. */
  CHECK(judge(&pl, 1 * MIN, 26.0, 0.9, 1500, 300) == PLUG_GO);
  CHECK(pl.rec.verified_v == 12 && pl.save_pending);
  CHECK(judge(&pl, 1 * MIN, 12.6, 0.9, 1500, 300) == PLUG_GO);

  /* A 24 V plug found cold: warm (3 Ohm) it goes on 24 V, and on 12 V with the warning. */
  CHECK(judge(&pl, 11 * MIN, 26.0, 1.6, 100, 100) == PLUG_GO);
  plug_glow_seen(&pl, 11 * MIN);
  CHECK(judge(&pl, 12 * MIN, 26.0, 3.0, 1500, 300) == PLUG_GO);
  CHECK(judge(&pl, 12 * MIN, 12.6, 3.0, 1500, 300) == PLUG_WARN);
  /* ... but a reading below 1.3 Ohm does not fit a 24 V plug: someone fitted a 12 V one (GLW-12). */
  CHECK(judge(&pl, 12 * MIN, 26.0, 1.0, 1500, 300) == PLUG_REFUSE_SANITY);

  /* A remembered 12 V plug that reads above 1.4 Ohm (a 24 V plug in it): refused on 24 V. */
  setup(&pl);
  judge(&pl, 11 * MIN, 12.6, 0.2, 100, 100);
  plug_glow_seen(&pl, 11 * MIN);
  CHECK(judge(&pl, 12 * MIN, 26.0, 1.6, 1500, 300) == PLUG_REFUSE_SANITY);
  CHECK(judge(&pl, 12 * MIN, 12.6, 1.6, 1500, 300) == PLUG_WARN); /* 12 V: a warning */
  CHECK(judge(&pl, 12 * MIN, 26.0, 1.0, 1500, 300) == PLUG_GO);   /* hot 12 V plug: fits */
  /* An open plug never starts, warm or cold. */
  plug_begin(&pl, 12 * MIN, 1500, 300);
  CHECK(plug_judge(&pl, 1260, 0) == PLUG_REFUSE_RANGE);

  /* A new plug: the board forgets the remembered type. */
  plug_new_plug(&pl);
  CHECK(pl.rec.verified_v == 0 && pl.save_pending);
  CHECK(judge(&pl, 12 * MIN, 26.0, 1.2, 1500, 300) == PLUG_REFUSE_UNVERIFIED);
  /* The next cold start finds the new plug. */
  CHECK(judge(&pl, 30 * MIN, 26.0, 1.6, 100, 100) == PLUG_GO);
  CHECK(pl.rec.verified_v == 24);
}

static void test_record(void) {
  plug a, b;
  setup(&a);
  judge(&a, 11 * MIN, 26.0, 1.6, 100, 100);
  uint8_t img[PLUG_IMAGE_SIZE];
  CHECK(plug_pack(&a, img, sizeof(img)) == PLUG_IMAGE_SIZE);
  setup(&b);
  CHECK(plug_unpack(&b, img, sizeof(img)) == 1);
  CHECK(b.rec.verified_v == 24);
  img[3] ^= 1;
  setup(&b);
  CHECK(plug_unpack(&b, img, sizeof(img)) == 0);
  CHECK(b.rec.verified_v == 0);
  uint8_t blank[PLUG_IMAGE_SIZE];
  memset(blank, 0xFF, sizeof(blank));
  CHECK(plug_unpack(&b, blank, sizeof(blank)) == 0);
}

static void test_resistance(void) {
  plug_params p;
  plug_params_default(&p);
  CHECK(plug_r_mohm(1260, 6300) == 200);
  CHECK(plug_r_mohm(1260, 0) == 0xFFFFu);
  CHECK(plug_r_mohm(3000, 1) == 0xFFFFu); /* above the range: as open */
  CHECK(plug_type_of(&p, 200) == 12 && plug_type_of(&p, 1600) == 24);
  CHECK(plug_type_of(&p, 950) == 0 && plug_type_of(&p, 3500) == 0 && plug_type_of(&p, 0xFFFFu) == 0);
}

int main(void) {
  test_cold_checks();
  test_cold_definition();
  test_warm_starts();
  test_record();
  test_resistance();
  return check_report("plug");
}
