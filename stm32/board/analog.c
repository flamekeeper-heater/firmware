/* ADC counts to units: see analog.h. */
#include "analog.h"

typedef struct {
  uint16_t raw;
  int16_t c10;
} ntc_point;

#include "ntc_tables.h"

uint16_t analog_vdda_mv(uint16_t vref_raw, uint16_t vrefint_cal) {
  if (vref_raw == 0)
    return 3300; /* no reading yet: the nominal supply */
  uint32_t mv = 3000u * vrefint_cal / vref_raw;
  return (uint16_t) (mv > 3600u ? 3600u : mv);
}

uint16_t analog_vdda_check_mv(uint16_t vref_raw, uint16_t vrefint_cal) {
  if (vref_raw == 0)
    return 0xFFFFu;
  uint32_t mv = 3000u * vrefint_cal / vref_raw;
  return (uint16_t) (mv > 0xFFFFu ? 0xFFFFu : mv);
}

uint32_t analog_mv(uint16_t raw, uint16_t vdda_mv) { return (uint32_t) raw * vdda_mv / 4095u; }

static uint16_t clamp16(uint32_t v) { return (uint16_t) (v > 0xFFFFu ? 0xFFFFu : v); }

/* PWR-9: counts read = 0.9906 x the divider's counts + 18 (the ADC's sampling current and offset). */
#define VIN_SCAN_OFFSET 18u
#define VIN_SCAN_GAIN_PERMYRIAD 9906u

uint16_t analog_vin_cv(uint16_t raw, uint16_t vdda_mv) {
  uint32_t c = raw > VIN_SCAN_OFFSET ? (raw - VIN_SCAN_OFFSET) * 10000u / VIN_SCAN_GAIN_PERMYRIAD : 0u;
  return clamp16(analog_mv(clamp16(c), vdda_mv) * 1068u / 680u); /* mV x 106.8 / 6.8 / 10 */
}

uint16_t analog_div19_cv(uint16_t raw, uint16_t vdda_mv) { return clamp16(analog_mv(raw, vdda_mv) * 19u / 10u); }

uint16_t analog_glow_ca(uint16_t raw, uint16_t vdda_mv) { return clamp16(analog_mv(raw, vdda_mv) * 100u / 9u); }

uint16_t analog_glow_pulse_cv(uint16_t pulse_raw, uint16_t gap_raw, uint16_t vdda_mv) {
  if (pulse_raw == 0)
    return 0;
  /* e^(-115 us / 142 us) = 0.445: 1 / 0.555 = 1.802, 0.445 / 0.555 = 0.802. */
  int32_t v = (int32_t) analog_div19_cv(pulse_raw, vdda_mv) * 1802 - (int32_t) analog_div19_cv(gap_raw, vdda_mv) * 802;
  return v <= 0 ? 0u : clamp16((uint32_t) (v + 500) / 1000u);
}

uint16_t analog_pump_ma(uint16_t raw, uint16_t vdda_mv) { return clamp16(analog_mv(raw, vdda_mv) * 1000u / 450u); }

uint16_t analog_pump_oc_raw(uint16_t ma, uint16_t vdda_mv) {
  uint32_t mv = (uint32_t) ma * 450u / 1000u; /* PMP-17: 0.45 V per A */
  uint32_t raw = mv * 4095u / (vdda_mv ? vdda_mv : 3300u);
  return (uint16_t) (raw > 4094u ? 4094u : raw);
}

uint16_t analog_fan_ma(uint16_t raw, uint16_t vdda_mv) { return clamp16(analog_mv(raw, vdda_mv) * 1000u / 15u); }

/* Counts fall as the temperature rises: interpolate between the table's points. */
/* RAW in counts << SHIFT. */
static int16_t lookup(const ntc_point *t, unsigned n, uint32_t raw, unsigned shift) {
  if (raw > ((uint32_t) t[0].raw << shift) || raw < ((uint32_t) t[n - 1].raw << shift))
    return ANALOG_UNKNOWN_TEMP;
  for (unsigned i = 1; i < n; i++) {
    if (raw >= ((uint32_t) t[i].raw << shift)) {
      int32_t r0 = (int32_t) t[i - 1].raw << shift, r1 = (int32_t) t[i].raw << shift, c0 = t[i - 1].c10,
              c1 = t[i].c10;
      if (r0 == r1)
        return (int16_t) c1;
      return (int16_t) (c0 + (c1 - c0) * (r0 - (int32_t) raw) / (r0 - r1));
    }
  }
  return ANALOG_UNKNOWN_TEMP;
}

/* A sensor of ntc_k at 25 C (B 3950 K) reads as a 50 k one would at the same temperature: undo the
 * scan correction (OVH-9), scale the resistance by 50 / ntc_k, and correct again. In 1/32 count. */
static uint32_t as_50k(uint32_t raw_x32, uint8_t ntc_k) {
  const uint64_t full = 4095u * 32u, offset = 4256000u; /* 13.3 counts x 32, x 10000 */
  uint64_t d = (uint64_t) raw_x32 * 10000u;
  d = d > offset ? (d - offset) / 9907u : 0;
  uint64_t d50 = full * d * 50u / (d * 50u + (uint64_t) ntc_k * (full - d));
  return (uint32_t) ((d50 * 9907u + offset) / 10000u);
}

int16_t analog_hx_c10_x32(uint32_t raw_x32, uint8_t ntc_k) {
  /* OVH-6: open on the input's own counts, whatever the sensor (a 100 k sensor reads open below
   * about -17 C). */
  if (raw_x32 > (uint32_t) HX_NTC[0].raw * 32u)
    return ANALOG_UNKNOWN_TEMP;
  if (ntc_k != 50)
    raw_x32 = as_50k(raw_x32, ntc_k);
  const unsigned n = sizeof(HX_NTC) / sizeof(HX_NTC[0]);
  if (raw_x32 < (uint32_t) HX_NTC[n - 1].raw * 32u)
    return HX_NTC[n - 1].c10; /* hotter than the table, or shorted: reads as hot, never unknown */
  return lookup(HX_NTC, n, raw_x32, 5); /* colder than the table's -30 C: open (OVH-6) */
}

int16_t analog_hx_c10(uint16_t raw) { return analog_hx_c10_x32((uint32_t) raw * 32u, 50); }

int16_t analog_board_c10(uint16_t raw) {
  int16_t c = lookup(BOARD_NTC, sizeof(BOARD_NTC) / sizeof(BOARD_NTC[0]), raw, 0);
  if (c == ANALOG_UNKNOWN_TEMP || c < -400 || c > 1250)
    return ANALOG_UNKNOWN_TEMP; /* TS-1 */
  return c;
}
