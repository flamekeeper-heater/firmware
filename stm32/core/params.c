/* The heater parameter table: see params.h. */
#include "params.h"

#include <string.h>

#include "../../common/link/link.h"
#include "pump.h"

#define F(field) (uint16_t) offsetof(burn_params, field), (uint8_t) sizeof(((burn_params *) 0)->field)
#define OFF PARAM_FLAG_HEATER_OFF

/* id, name, unit, decimals, group, level, flags, min, max, step, field (offset, size), signed, help */
/* Pump min and max take any rate up to the PMP-4 limit. Fan min and max take any speed from the glow
 * airflow minimum (GLW-14) up; the 10 V cap (FAN-1) sets the speed that the fan really gets to. These
 * four also apply while the heater runs (FAN-13). */
const param_def PARAM_TABLE[] = {
    {0x01, "Pump min", PARAM_UNIT_HZ, 2, PARAM_GROUP_PUMP, PARAM_LEVEL_BASIC, 0, 5, PUMP_MAX_CHZ, 5, F(pump_min_cHz), 0,
     "Fuel pump rate at the lowest power"},
    {0x02, "Pump max", PARAM_UNIT_HZ, 2, PARAM_GROUP_PUMP, PARAM_LEVEL_BASIC, 0, 5, PUMP_MAX_CHZ, 5, F(pump_max_cHz), 0,
     "Fuel pump rate at the highest power"},
    {0x04, "Prime rate", PARAM_UNIT_HZ, 2, PARAM_GROUP_PUMP, PARAM_LEVEL_ADVANCED, OFF, 100, PUMP_PRIME_MAX_CHZ, 10,
     F(pump_prime_cHz), 0, "Fuel pump rate when priming an empty fuel line, at most 10 Hz."},
    {0x05, "Prime time", PARAM_UNIT_S, 0, PARAM_GROUP_PUMP, PARAM_LEVEL_ADVANCED, OFF, 10, 180, 5, F(prime_s), 0,
     "How long one priming runs."},
    {0x10, "Fan min", PARAM_UNIT_RPM, 0, PARAM_GROUP_FAN, PARAM_LEVEL_BASIC, 0, 1200, 6000, 50, F(fan_min_rpm), 0,
     "Fan speed at the lowest power"},
    {0x11, "Fan max", PARAM_UNIT_RPM, 0, PARAM_GROUP_FAN, PARAM_LEVEL_BASIC, 0, 1200, 6000, 50, F(fan_max_rpm), 0,
     "Fan speed at the highest power"},
    {0x15, "Fan cooldown", PARAM_UNIT_PERCENT, 0, PARAM_GROUP_FAN, PARAM_LEVEL_ADVANCED, OFF, 15, 100, 5,
     F(fan_cool_pct), 0, "Fan speed while it cools down after a run, as a power. Near the overheat limit the fan runs at max."},
    {0x16, "Fan ramp-up", PARAM_UNIT_PERCENT, 0, PARAM_GROUP_FAN, PARAM_LEVEL_EXPERT, OFF, 50, 200, 5, F(fan_ramp_pct), 0,
     "How hard the fan drives to reach a new speed. Higher gets there sooner and can overshoot; lower creeps up."},
    {0x20, "Preheat time", PARAM_UNIT_S, 0, PARAM_GROUP_START, PARAM_LEVEL_ADVANCED, OFF, 10, 270, 5, F(preheat_s), 0,
     "Glow plug heating before fuel goes in. Longer helps in the cold."},
    {0x21, "Ignition time", PARAM_UNIT_S, 0, PARAM_GROUP_START, PARAM_LEVEL_ADVANCED, OFF, 20, 240, 5,
     F(ignition_s), 0, "How long fuel and glow plug wait for the flame before it tries again."},
    {0x22, "Start attempts", PARAM_UNIT_NONE, 0, PARAM_GROUP_START, PARAM_LEVEL_ADVANCED, OFF, 1, 2, 1,
     F(attempts), 0, "Ignition attempts per start, with a purge between them."},
    {0x23, "Purge time", PARAM_UNIT_S, 0, PARAM_GROUP_START, PARAM_LEVEL_EXPERT, OFF, 20, 180, 5, F(purge_s), 0,
     "Fan only between two ignition attempts, to clear unburnt fuel."},
    {0x24, "Warm-up time", PARAM_UNIT_S, 0, PARAM_GROUP_START, PARAM_LEVEL_EXPERT, OFF, 10, 300, 5, F(warm_up_s), 0,
     "How long the flame takes to reach the asked power after it lights."},
    {0x25, "Flame rise", PARAM_UNIT_C_DIFF, 1, PARAM_GROUP_START, PARAM_LEVEL_EXPERT, OFF, 150, 500, 5,
     F(flame_rise_c10), 1, "Heat exchanger rise that counts as the flame lit."},
    {0x26, "Ignition power", PARAM_UNIT_PERCENT, 0, PARAM_GROUP_START, PARAM_LEVEL_ADVANCED, OFF, 1, 50, 1,
     F(ignition_pct), 0, "Fan and fuel rise to this power while it lights. More lights sooner but leaves more fuel if it fails."},
    {0x30, "Glow plug power", PARAM_UNIT_PERCENT_90W, 0, PARAM_GROUP_GLOW, PARAM_LEVEL_ADVANCED, OFF, 45, 100, 5,
     F(glow_pct), 0, "Power into the glow plug, as a share of 90 W. More lights sooner and wears the plug faster."},
    {0x31, "Glow after flame", PARAM_UNIT_S, 0, PARAM_GROUP_GLOW, PARAM_LEVEL_EXPERT, OFF, 0, 120, 5,
     F(glow_after_flame_s), 0, "How long the glow plug stays on once the flame is seen."},
    {0x33, "Glow at stop", PARAM_UNIT_S, 0, PARAM_GROUP_GLOW, PARAM_LEVEL_EXPERT, OFF, 0, 120, 5,
     F(glow_at_stop_s), 0, "After a stop with a flame, the glow plug heats up over this time and burns the fuel left on it."},
    {0x40, "Burn-off time", PARAM_UNIT_S, 0, PARAM_GROUP_STOP, PARAM_LEVEL_ADVANCED, OFF, 10, 120, 5, F(burn_off_s),
     0, "Fan held at the running speed with no fuel, so the flame burns out cleanly."},
    {0x41, "Cooldown to", PARAM_UNIT_C, 1, PARAM_GROUP_STOP, PARAM_LEVEL_ADVANCED, OFF, 300, 800, 50, F(cool_c10), 1,
     "The heat exchanger temperature the cooldown runs down to."},
    {0x42, "Cooldown min", PARAM_UNIT_S, 0, PARAM_GROUP_STOP, PARAM_LEVEL_EXPERT, OFF, 30, 600, 10,
     F(cooldown_min_s), 0, "The shortest cooldown, however cool the heat exchanger reads."},
    {0x50, "Overheat derate", PARAM_UNIT_C, 1, PARAM_GROUP_OTHER, PARAM_LEVEL_EXPERT, OFF, 1500, 2500, 50,
     F(overheat_derate_c10), 1, "Above this the fuel is cut back, up to Overheat fuel trim at Overheat stop."},
    {0x51, "Overheat stop", PARAM_UNIT_C, 1, PARAM_GROUP_OTHER, PARAM_LEVEL_EXPERT, OFF, 1600, 2550, 50,
     F(overheat_stop_c10), 1, "Above this it stops. The board's own overheat cut-out trips at about 270 C, whatever is set."},
    {0x53, "Overheat fuel trim", PARAM_UNIT_PERCENT, 0, PARAM_GROUP_OTHER, PARAM_LEVEL_EXPERT, OFF, 5, 50, 5,
     F(overheat_trim_pct), 0, "Above Overheat derate the fuel is cut back, up to this much at Overheat stop."},
    {0x54, "Exchanger NTC resistance", PARAM_UNIT_KOHM, 0, PARAM_GROUP_OTHER, PARAM_LEVEL_EXPERT, OFF, 20, 100, 1,
     F(hx_ntc_k), 0,
     "At 25 C. The board's own overheat cut-out is fixed for 50 k: with another sensor it trips elsewhere, not as designed."},
    {0x52, "CO sensor installed", PARAM_UNIT_NONE, 0, PARAM_GROUP_OTHER, PARAM_LEVEL_EXPERT, OFF | PARAM_FLAG_READ_ONLY, 0, 1,
     1, F(co_fitted), 0, "Whether this board was built with the CO sensor, set at the factory. An unplugged sensor is a fault."},
};
const size_t PARAM_COUNT = sizeof(PARAM_TABLE) / sizeof(PARAM_TABLE[0]);
typedef char params_unpack_has_a_bit_for_each[(sizeof(PARAM_TABLE) / sizeof(PARAM_TABLE[0]) <= 32) ? 1 : -1];
typedef char table_fits_staged_mask[sizeof(PARAM_TABLE) / sizeof(PARAM_TABLE[0]) <= 32u ? 1 : -1];

static size_t index_of(uint16_t id) {
  for (size_t i = 0; i < PARAM_COUNT; i++)
    if (PARAM_TABLE[i].id == id)
      return i;
  return PARAM_COUNT;
}

const param_def *params_find(uint16_t id) {
  size_t i = index_of(id);
  return i < PARAM_COUNT ? &PARAM_TABLE[i] : NULL;
}

int32_t params_read_field(const burn_params *bp, const param_def *d) {
  const uint8_t *p = (const uint8_t *) bp + d->offset;
  if (d->size == 1)
    return d->is_signed ? (int32_t) * (const int8_t *) p : (int32_t) *p;
  int16_t s;
  uint16_t u;
  memcpy(&s, p, 2);
  memcpy(&u, p, 2);
  return d->is_signed ? (int32_t) s : (int32_t) u;
}

void params_write_field(burn_params *bp, const param_def *d, int32_t v) {
  uint8_t *p = (uint8_t *) bp + d->offset;
  if (d->size == 1) {
    *p = (uint8_t) v;
  } else {
    uint16_t u = (uint16_t) v;
    memcpy(p, &u, 2);
  }
}

static int in_range(const param_def *d, int32_t v) {
  return v >= d->min && v <= d->max && (d->step <= 1 || (v - d->min) % d->step == 0);
}

/* Rules between parameters; 1 when they hold. The glow after the flame ends with the warm-up, so
 * it is not longer than the warm-up. The ignition ramp (PMP-19: 20 % each minute, 3 s for each %)
 * reaches the ignition power at least 15 s before the ignition time ends. */
static int consistent(const burn_params *p) {
  return p->pump_min_cHz <= p->pump_max_cHz &&
         p->fan_min_rpm <= p->fan_max_rpm && p->overheat_derate_c10 < p->overheat_stop_c10 &&
         p->preheat_s < p->glow_attempt_max_s && p->fan_min_rpm > p->glow_min_fan_rpm &&
         p->glow_after_flame_s <= p->warm_up_s && p->ignition_s >= 3u * p->ignition_pct + 15u;
}

void params_init(params *ps) {
  memset(ps, 0, sizeof(*ps));
  burn_params_default(&ps->live);
}

int32_t params_value(const params *ps, size_t index) { return params_read_field(&ps->live, &PARAM_TABLE[index]); }

/* Every field is at most 16 bits: a value in range keeps all of it in a uint16_t. */
int32_t params_staged(const params *ps, size_t index) {
  uint16_t raw = ps->staged[index];
  return PARAM_TABLE[index].is_signed && raw >= 0x8000u ? (int32_t) raw - 0x10000 : (int32_t) raw;
}

int params_set(params *ps, uint16_t id, int32_t value) {
  size_t i = index_of(id);
  if (i == PARAM_COUNT || !in_range(&PARAM_TABLE[i], value))
    return LINK_OUT_OF_RANGE;
  ps->staged[i] = (uint16_t) value;
  ps->staged_mask |= 1u << i;
  return LINK_STORED;
}

int params_apply(params *ps, int now, int save) {
  if (ps->staged_mask == 0) {
    if (save)
      ps->save_pending = 1;
    return LINK_OK;
  }
  if (now == PARAM_NOW_NONE)
    return LINK_NOT_OFF;
  if (now == PARAM_NOW_LIVE)
    for (size_t i = 0; i < PARAM_COUNT; i++)
      if ((ps->staged_mask & (1u << i)) && (PARAM_TABLE[i].flags & PARAM_FLAG_HEATER_OFF))
        return LINK_NOT_OFF;
  burn_params next = ps->live;
  for (size_t i = 0; i < PARAM_COUNT; i++)
    if (ps->staged_mask & (1u << i))
      params_write_field(&next, &PARAM_TABLE[i], params_staged(ps, i));
  if (!consistent(&next))
    return LINK_OUT_OF_RANGE; /* kept staged: the app can correct one and apply again */
  ps->live = next;
  ps->staged_mask = 0;
  if (save)
    ps->save_pending = 1;
  return LINK_OK;
}

void params_discard(params *ps) { ps->staged_mask = 0; }

/* The table's values only: a figure outside it (the bring-up build's tune) stays as it is, and so does a
 * factory value (read-only over the link). */
void params_defaults(params *ps) {
  burn_params d;
  burn_params_default(&d);
  for (size_t i = 0; i < PARAM_COUNT; i++)
    if (!(PARAM_TABLE[i].flags & PARAM_FLAG_READ_ONLY))  /* a factory value stays (CO-1) */
      params_write_field(&ps->live, &PARAM_TABLE[i], params_read_field(&d, &PARAM_TABLE[i]));
  ps->staged_mask = 0;
  ps->save_pending = 1;
}

/* ---------------------------------------------------------------- the flash image */

#define MAGIC0 'F'
#define MAGIC1 'P'
#define VERSION 1u

size_t params_pack(const params *ps, uint8_t *out, size_t cap) {
  size_t n = 4 + PARAM_COUNT * 6 + 2;
  if (cap < n)
    return 0;
  out[0] = MAGIC0, out[1] = MAGIC1, out[2] = VERSION, out[3] = (uint8_t) PARAM_COUNT;
  uint8_t *p = out + 4;
  for (size_t i = 0; i < PARAM_COUNT; i++) {
    uint32_t v = (uint32_t) params_value(ps, i);
    p[0] = (uint8_t) PARAM_TABLE[i].id, p[1] = (uint8_t) (PARAM_TABLE[i].id >> 8);
    p[2] = (uint8_t) v, p[3] = (uint8_t) (v >> 8), p[4] = (uint8_t) (v >> 16), p[5] = (uint8_t) (v >> 24);
    p += 6;
  }
  uint16_t crc = link_crc16(out, n - 2);
  p[0] = (uint8_t) crc, p[1] = (uint8_t) (crc >> 8);
  return n;
}

/* Pump min and max, Fan min and max: the fuel rate and fan speed that SETUP writes. */
static int setup_param(uint16_t id) { return id == 0x01 || id == 0x02 || id == 0x10 || id == 0x11; }

int params_unpack(params *ps, const uint8_t *in, size_t len) {
  if (len < 6 || in[0] != MAGIC0 || in[1] != MAGIC1 || in[2] != VERSION)
    return PARAMS_REJECTED;
  size_t count = in[3], n = 4 + count * 6 + 2;
  if (len < n || link_crc16(in, n - 2) != (uint16_t) (in[n - 2] | (in[n - 1] << 8)))
    return PARAMS_REJECTED;
  burn_params next = ps->live, defaults;
  burn_params_default(&defaults);
  int some_default = 0;
  uint32_t seen = 0; /* a parameter that the image does not have keeps its default: flagged too */
  const uint8_t *p = in + 4;
  for (size_t i = 0; i < count; i++, p += 6) {
    uint16_t id = (uint16_t) (p[0] | (p[1] << 8));
    int32_t v = (int32_t) ((uint32_t) p[2] | ((uint32_t) p[3] << 8) | ((uint32_t) p[4] << 16) | ((uint32_t) p[5] << 24));
    const param_def *d = params_find(id);
    if (d == NULL)
      continue; /* a parameter that this build does not have */
    if (!in_range(d, v)) { /* a range of this build that the value does not fit */
      v = params_read_field(&defaults, d);
      some_default = 1;
    }
    params_write_field(&next, d, v);
    seen |= 1u << (d - PARAM_TABLE);
  }
  /* A parameter missing from the image (one this build added) keeps its default. Only a missing fuel
   * rate or fan speed, the setup's figures, flags the defaults: the user must see those. */
  for (size_t i = 0; i < PARAM_COUNT; i++)
    if (!(seen & (1u << i)) && setup_param(PARAM_TABLE[i].id))
      some_default = 1;
  if (!consistent(&next))
    return PARAMS_REJECTED;
  ps->live = next;
  return some_default ? PARAMS_LOADED_SOME_DEFAULT : PARAMS_LOADED;
}
