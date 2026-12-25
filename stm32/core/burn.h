/* The burn sequencer of the Flamekeeper safety MCU (DESIGN.md): start, run and stop the heater
 * from measured inputs, and tell what the power stages must do. Plain C99, no hardware access:
 * the caller reads the sensors, calls burn_step() every pass of the safety loop, and drives the
 * outputs from burn_outputs. Host-tested in ../tests/.
 *
 * Time is a wrapping uint32_t millisecond count; elapsed time is always (uint32_t)(now - then).
 *
 * Every timing and limit is in burn_params. The defaults are PROVISIONAL: they keep the board's
 * rules (glow time caps, airflow before glow), but the ignition and warm-up figures still need
 * tuning on a real heater. */
#ifndef FLAMEKEEPER_BURN_H
#define FLAMEKEEPER_BURN_H

#include <stdint.h>

#include "util.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BURN_UNKNOWN_TEMP UNKNOWN_TEMP /* a sensor open or not read */

/* The heater states the app protocol reports (link_status.state). */
enum {
  BURN_STATE_OFF = 1,
  BURN_STATE_STARTING = 2,
  BURN_STATE_HEATING = 3,
  BURN_STATE_FAN_ONLY = 4,
  BURN_STATE_STOPPING = 5,
  BURN_STATE_COOLING = 6,
  BURN_STATE_PRIMING = 7,
};

/* The sequencer's own step (link_status.detail). */
enum {
  BURN_STEP_OFF = 0,
  BURN_STEP_SELF_TEST = 1, /* the fan spins up: it must turn before anything else happens */
  BURN_STEP_PREHEAT = 2,   /* the glow plug heats, the fan at Fan min, no fuel */
  BURN_STEP_IGNITION = 3,  /* glow plug on, fuel and fan ramp up, the flame not seen yet */
  BURN_STEP_PURGE = 4,     /* no flame: fuel off, fan clears the chamber before the retry */
  BURN_STEP_WARM_UP = 5,   /* flame seen: ramp fuel and fan to the asked power */
  BURN_STEP_RUNNING = 6,
  BURN_STEP_BURN_OFF = 7,  /* fuel off, the fan of the run: the flame burns out */
  BURN_STEP_COOLDOWN = 8,
  BURN_STEP_FAN_ONLY = 9,
  BURN_STEP_PRIMING = 10,
  BURN_STEP_PRE_CHECK = 11, /* the interlock self-test before a start that can stroke or glow */
  BURN_STEP_FAN_RETRY = 12, /* the fan stalled: everything off, then the fan tries again (FAN-5) */
  /* The check up (CHK-1), after the pre-start self-test: no fuel burns. */
  BURN_STEP_CHECK_FAN = 13,   /* the fan spins up to the glow's minimum speed (GLW-14) */
  BURN_STEP_CHECK_GLOW = 14,  /* the plug glows CHECKUP_GLOW_MS with its soft start, the fan at Fan min */
  BURN_STEP_CHECK_SWEEP = 15, /* Fan min held, the ramp to Fan max, Fan max held */
  BURN_STEP_CHECK_PUMP = 16,  /* one pump stroke, the fan at Fan max */
  BURN_STEP_CHECK_PURGE = 17, /* the fan at Fan max, then off */
  BURN_STEPS = 18,
};

/* Faults: the app protocol's codes (link_status.fault). */
enum {
  BURN_FAULT_NONE = 0,
  BURN_FAULT_SUPPLY_LOW = 2,
  BURN_FAULT_SUPPLY_HIGH = 3,
  BURN_FAULT_GLOW = 4,
  BURN_FAULT_PUMP = 5,
  BURN_FAULT_OVERHEAT = 6,
  BURN_FAULT_FAN = 7,
  BURN_FAULT_FLAME_OUT = 8,
  BURN_FAULT_SENSOR = 9,
  BURN_FAULT_START = 10,
  BURN_FAULT_CO = 11,
  BURN_FAULT_INTAKE_SENSOR = 12, /* TS-1: BOARD_NTC (the board temperature) reads outside -40..125 C */
  /* 14: not used. A CO sensor fault is an alert only (CO-2) */
  BURN_FAULT_MCU = 15,       /* the safety MCU's own supply or clock (PWR-5, GLW-1): the board needs a check */
};

/* Why a run stopped, beyond the fault code (link_status.fault_detail). */
enum {
  BURN_WHY_NONE = 0,
  BURN_WHY_ASKED = 1,           /* a normal stop */
  BURN_WHY_DEADMAN = 2,         /* the ESP32 went silent during a burn */
  BURN_WHY_NO_FLAME = 3,        /* every ignition attempt failed */
  BURN_WHY_FLAME_LOST = 4,
  BURN_WHY_OVERHEAT_LIMIT = 5,  /* the firmware's limit */
  BURN_WHY_OVERHEAT_LATCH = 6,  /* the hardware latch tripped */
  BURN_WHY_FAN_STALL = 7,       /* the sequencer asked the fan to turn and it did not turn */
  BURN_WHY_FAN_SPIN_UP = 8,     /* the fan did not reach the glow's minimum speed in time */
  BURN_WHY_SENSOR_OPEN = 9,     /* heat-exchanger sensor open */
  BURN_WHY_NO_TEMP_RISE = 10,   /* fuel and glow, but the sensor never moved (OVH-7) */
  BURN_WHY_SUPPLY = 11,
  BURN_WHY_COOLDOWN_LIMIT = 12, /* the heat exchanger never cooled within the cooldown limit */
  BURN_WHY_CO = 13,
  BURN_WHY_GLOW_STAGE = 14,     /* the glow planner stopped: stuck low side or repeated trips */
  BURN_WHY_FAN_STAGE = 15,      /* the fan's switch stuck on, or the fan turns against its command */
  BURN_WHY_SELF_TEST = 16,      /* the pre-start self-test failed: the board needs a check */
  BURN_WHY_PUMP_STAGE = 17,     /* overcurrent, current between strokes, open coil, high side */
  BURN_WHY_BOARD_HOT = 18,      /* the board stayed too hot even at the lowest power */
  BURN_WHY_PLUG_TYPE = 19,      /* the plug-type check refused the start (GLW-10 to GLW-12) */
  /* 20: not used (CO-2) */
  BURN_WHY_VDDA_HIGH = 21,      /* PWR-5: the MCU's 3.3 V supply above 3.6 V */
  BURN_WHY_VDDA_LOW = 22,       /* PWR-5: ... below 3.0 V, or never up after a reset */
  BURN_WHY_TICK = 23,           /* GLW-1: the safety loop's tick and the second clock disagree */
  /* A start refused with no fault (the result: busy, not off, refused). The heater stays off. */
  BURN_WHY_GLOW_COOLING = 24,   /* GLW-21: more than half of the glow heat budget is used */
  BURN_WHY_STILL_HOT = 25,      /* OVH-16: the heat exchanger at or above "Cooldown to" */
  BURN_WHY_GLOW_WINDOW = 26,    /* GLW-1, 24 V: the 10-minute glow allowance holds no full preheat */
  BURN_WHY_NO_STARTS = 27,      /* the MCU takes no starts: its power-up test runs or failed, a board
                                   check failed, or an update is prepared (LINK_STATUS_NO_STARTS) */
};

/* Why the running power is, or is not, the asked power (link_status.power_reason; the app
 * protocol's codes, Telemetry byte 46). The ESP32 adds 13, the thermostat's pause. */
enum {
  BURN_POWER_AT_ASKED = 0,
  BURN_POWER_NOT_HEATING = 1, /* off or priming */
  BURN_POWER_STARTING = 2,    /* self-test, checks and preheat: no fuel yet */
  BURN_POWER_IGNITION = 3,
  BURN_POWER_PURGE = 4,
  BURN_POWER_WARM_UP = 5,
  BURN_POWER_RAMPING = 6,     /* FAN-11 */
  BURN_POWER_FAN_BEHIND = 7,  /* FAN-11: fuel held to what the measured fan carries */
  BURN_POWER_OVERHEAT_TRIM = 8, /* OVH-15 */
  BURN_POWER_BOARD_HOT = 9,   /* FAN-4 */
  BURN_POWER_BUDGET = 10,     /* PWR-2 */
  BURN_POWER_STOPPING = 11,   /* burn-off and cooldown */
  BURN_POWER_FAULT = 12,
};

/* The safety loop's period: the board runs one pass of burn_step every BURN_LOOP_MS. */
#define BURN_LOOP_MS 10u
/* A pre-start self-test longer than this fails (checks.c). */
#define CHECKS_TIMEOUT_MS 2000u


/* The check up (CHK-1 to CHK-3): the glow time, the fan holds, the pump step and the purge. */
#define CHECKUP_GLOW_MS 5000u
#define CHECKUP_HOLD_MS 5000u /* CHK-2: each hold of the sweep */
#define CHECKUP_MEAN_MS 3000u /* CHK-2: the mean of each hold's end */
#define CHECKUP_SWEEP_MS 20000u /* CHK-2: Fan min to Fan max */
#define CHECKUP_PUMP_MS 500u   /* at CHECKUP_PUMP_CHZ: exactly one stroke */
#define CHECKUP_PUMP_CHZ 100u
#define CHECKUP_PURGE_MS 10000u

/* The ignition ramp up and the cooldown ramp down, % of the power line each minute. */
#define BURN_RAMP_PERCENT_MIN 20u

/* OVH-11: the warm-up's flame check samples the heat exchanger each FALL_SAMPLE_MS and keeps the
 * last 2 minutes. */
#define FALL_SAMPLE_MS 10000u
#define FALL_SAMPLES 12u

typedef struct {
  /* Fan, rpm. Power 0..100 % maps linearly onto min..max (heat), fan_only_min..max (fan only). */
  uint16_t fan_min_rpm, fan_max_rpm; /* the fan check and preheat run at fan_min_rpm */
  uint16_t fan_cool_pct;      /* cooldown speed, % on the min..max line */
  uint8_t fan_ramp_pct;       /* "Fan ramp-up": the fan loop's feed-forward, % of the duty a speed needs (fan.h) */
  uint16_t glow_min_fan_rpm;  /* no glow below this MEASURED speed (GLW-14) */
  uint16_t fan_stall_rpm;     /* measured below this while the fan must turn: stalled */
  uint16_t fan_spin_up_ms;    /* time the fan gets to reach glow_min_fan_rpm */
  uint16_t fan_stall_ms;      /* stalled this long: fault (FAN-3: 1 s) */
  /* Stall retries (FAN-5: 2 at most). A stall stops fuel, glow and fan at once. After the wait,
   * the fan tries again. Then a run that had fuel cools down; a start before fuel, or a fan-only
   * run, continues. One more stall than this locks the fan out until a fault reset. The count goes
   * back to zero after the fan turns normally for fan_retry_forget_s. */
  uint8_t fan_retries;
  uint16_t fan_retry_wait_s;
  uint16_t fan_retry_forget_s;

  /* Fuel pump, 0.01 Hz. */
  uint16_t pump_min_cHz, pump_max_cHz;
  /* Ignition: fan and pump follow the power line from 0 % up at BURN_RAMP_PERCENT_MIN to this. */
  uint16_t ignition_pct;
  uint16_t pump_prime_cHz;
  uint16_t prime_s;

  /* Glow plug. */
  uint16_t glow_pct;          /* power asked of the glow stage, % of GLOW_P_MAX_W (GLW-2) */
  uint16_t preheat_s;
  uint16_t ignition_s;        /* fuel and glow: the time to wait for the flame */
  uint16_t glow_after_flame_s; /* the glow stays on this long after the sequencer sees the flame */
  uint16_t glow_at_stop_s;     /* an asked stop after the flame: the glow ramps up over this time */
  uint16_t glow_attempt_max_s; /* glow on-time cap per attempt, 24 V supply (GLW-1) */
  uint16_t glow_window_max_s;  /* glow on-time cap in any 10 minutes, 24 V supply (GLW-1) */
  uint8_t attempts;            /* ignition attempts per start */
  uint16_t purge_s;

  /* Flame, from the heat exchanger, 0.1 C. */
  int16_t flame_rise_c10;     /* rise over the start temperature that means flame */
  int16_t flame_lost_c10;     /* in the run: fall below the run's peak that means the flame went out (OVH-11) */
  int16_t flame_fall_c10;     /* in the warm-up: fall below the top of the last 2 minutes (OVH-11) */
  uint16_t flame_settle_s;    /* after a fuel cut, the peak can follow the fall in temperature this long */
  uint16_t flame_follow_c10_min; /* ...at most this fast (a flame that goes out cools much faster) */
  uint16_t warm_up_s;         /* fuel and fan ramp to the asked power */

  /* Limits. */
  int16_t overheat_derate_c10; /* above: the fuel trim starts (OVH-15) */
  int16_t overheat_stop_c10;   /* above: fault, burn-off and cooldown */
  uint16_t overheat_trim_pct;  /* the fuel trim at the overheat stop, % of the pump rate (OVH-15) */
  int16_t cool_c10;            /* cooldown ends below this; at or above it the heater counts as hot */
  uint16_t cooldown_min_s, cooldown_max_s;
  uint16_t burn_off_s;
  uint16_t supply_low_cv, supply_high_cv; /* 0.01 V */
  uint16_t supply_fault_ms;    /* outside the range this long: fault */
  uint16_t precheck_max_ms;    /* the pre-start self-test must end within this */

  /* Board too hot (FAN-4): the sequencer holds the fan at a lower level, and the fuel follows it.
   * The board thermistor sets the permitted fan current: the top level's current at derate_start,
   * down to the lowest level's at derate_full. The sequencer caps the run at the highest level
   * whose recorded fan current fits (levels 1..10 = power 0..100 %). PROVISIONAL. */
  int16_t derate_start_c10, derate_full_c10;
  uint16_t level1_fan_ma, level6_fan_ma, level10_fan_ma; /* the recorded fan currents */
  int16_t board_stop_c10;      /* even at the lowest power, this hot this long: stop */
  uint16_t board_stop_ms;
  /* A power change while heating: fan and fuel move together at this rate, 0.001 % of the power line
   * each second (FAN-11). */
  uint16_t change_mp_s;

  uint8_t co_fitted;           /* CO-1: the CO sensor is fitted; the only authority on its presence */
  uint8_t hx_ntc_k;            /* OVH-9: the exchanger sensor's resistance at 25 C, kOhm (B 3950 K) */
} burn_params;

void burn_params_default(burn_params *p);

/* One pass's measurements. */
typedef struct {
  int16_t hx_c10;          /* heat exchanger, 0.1 C, or BURN_UNKNOWN_TEMP */
  uint16_t fan_rpm;        /* measured (Hall) */
  uint16_t supply_cv;      /* 0.01 V */
  uint8_t overheat_latch;  /* 1: the hardware overheat latch has tripped (OVERHEAT_N low) */
  uint8_t co_alarm;        /* 1: the CO alarm is on */
  uint8_t glow_fault;      /* 1: the glow stage failed (low side stuck on, repeated trips) */
  uint8_t fan_fault;       /* the fan stage's fault (fan.h FAN_FAULT_*), 0 none */
  uint8_t precheck;        /* the pre-start self-test: BURN_PRECHECK_* */
  uint8_t pump_fault;      /* the pump stage's fault (pump.h PUMP_FAULT_*), 0 none */
  uint8_t plug_refused;    /* the plug-type check refused this start (plug.h PLUG_REFUSE_*), 0 none */
  int16_t board_c10;       /* BOARD_NTC near the power stage, 0.1 C, or BURN_UNKNOWN_TEMP */
  uint8_t mcu_fault;       /* the MCU's own check failed: BURN_WHY_VDDA_HIGH, _VDDA_LOW or _TICK; 0 none */
} burn_inputs;

enum {
  BURN_PRECHECK_RUNNING = 0,
  BURN_PRECHECK_PASSED = 1,
  BURN_PRECHECK_FAILED_PUMP = 2,
  BURN_PRECHECK_FAILED_GLOW = 3,
  BURN_PRECHECK_FAILED = 4, /* other (a timeout) */
};

/* What the power stages must do now. */
typedef struct {
  uint16_t fan_rpm;  /* target speed; 0 = fan off */
  uint16_t pump_cHz; /* 0 = no fuel */
  uint16_t glow_w;   /* 0 = glow plug off */
} burn_outputs;

typedef struct {
  burn_params p;
  uint8_t step, mode;      /* mode: the requested mode (LINK_MODE_* values) */
  uint8_t power;           /* asked power, 0..100 % */
  uint8_t running_power;   /* power the heater runs at now, %, before the overheat trim */
  uint8_t power_reason;    /* BURN_POWER_* */
  uint8_t overheat_trim;   /* OVH-15: the share of the pump rate taken off, %, as applied */
  int8_t fuel_trim;        /* PMP-20: the board's fuel trim (setting plus altitude), %, -30..30 */
  int8_t fuel_trim_applied; /* the fuel trim the pump gets after the 6 Hz limit, % */
  int8_t fan_trim;         /* FAN-12: the board's fan trim, %, -30..30 */
  uint8_t fault, why;
  uint8_t attempt;
  uint8_t rise_seen;       /* OVH-7: an ignition attempt of this start raised the heat exchanger reading */
  held rise_held, flame_held; /* OVH-7: the attempt's rise and flame rise, each held RISE_HOLD_MS */
  uint8_t fault_latched;   /* needs burn_fault_reset() (hardware latch, CO alarm, a stage or MCU fault) */
  uint32_t step_ms;        /* when this step began */
  held fan_low;            /* the fan below the stall speed while it must turn */
  held supply_bad;         /* the supply outside its range */
  int16_t start_c10, peak_c10;
  uint32_t fuel_cut_ms;    /* the last cut of the running fuel (0 = not in this run) */
  uint32_t follow_acc;     /* the peak's fall after a cut, below one step (0.1 C x ms / min) */
  uint32_t flame_ms;       /* when the sequencer saw the flame */
  int16_t fall_ring[FALL_SAMPLES]; /* OVH-11: the warm-up's samples, one each FALL_SAMPLE_MS */
  uint8_t fall_n, fall_i, fall_low;
  uint32_t fall_ms;        /* when the last sample was taken */
  uint8_t floor_low;       /* OVH-11: samples in a row under the flame rise */
  uint32_t floor_ms;       /* when the last floor sample was taken */
  uint8_t stop_glow;       /* an asked stop after the flame: glow_at_stop_s from stop_ms */
  uint32_t stop_ms;
  uint32_t ignition_mp;    /* the fan's power at the flame (0.001 %): the warm-up starts there */
  uint16_t fan_prev;       /* the fan output of the last pass */
  uint16_t stop_fan_rpm;   /* the fan when the burn-off or cooldown began */
  uint8_t cool_boost;      /* the heat exchanger at the derate limit after a stop: fan at max */
  /* Glow on-time: this attempt's, and the last 10 minutes' in one-minute buckets (ms): the
   * current minute and the ten before it. */
  uint32_t glow_attempt_ms;
  uint32_t glow_bucket[11];
  uint32_t glow_bucket_start; /* when the current bucket began */
  uint8_t glow_bucket_i;
  uint8_t supply_24v;      /* the supply has been above 18 V since the reset: the 24 V glow caps */
  uint32_t fan_on_ms;      /* the last request for the fan to turn from standstill */
  uint8_t fan_stalls;      /* stalls since the count last went back to zero (FAN-5) */
  uint32_t fan_ok_ms;      /* the fan's normal turning since the last stall */
  uint8_t retry_step;      /* the step where a fan retry continues */
  uint32_t last_ms;
  uint8_t glow_on;
  uint32_t fuel_mp, air_mp; /* from the ignition on: the pump's and the fan's power, milli-percent */
  held fuel_ahead;           /* FAN-11: the fuel is more than the measured fan carries */
  held fan_slow;             /* FAN-14: fuel, with the fan too slow for the lowest fuel */
  uint32_t fuel_sent_mp;     /* the pump rate sent, on the power line, after the trim (OVH-15) */
  uint32_t ramp_rest;        /* FAN-11: the part of a step below 0.001 %, kept for the next step */
  uint16_t fan_cmd, pump_cmd; /* running: the fan speed and pump rate asked, before the trims */
  uint8_t reshape;           /* FAN-13: running toward a changed fan or pump curve */
  uint32_t level_ma[10];   /* the fan current recorded at each power level 1..10 (from p) */
  held board_hot;          /* the board too hot even at the lowest power */
  uint16_t fan_budget_ma;  /* PWR-2: the fan current the input budget leaves, as for a hot board
                            * (0xFFFF: no limit; the caller sets it every pass) */
  burn_outputs out;
} burn;

/* After a reset: the heat exchanger's first reading decides whether it cools down first. */
void burn_init(burn *b, const burn_params *p, uint32_t now, const burn_inputs *in);
/* New parameters take effect (the heater off, or at boot). */
void burn_set_params(burn *b, const burn_params *p);

/* Requests. They return the app protocol's result codes: 0 OK, 0x20 not off, 0x13 not supported,
 * 0x2F refused (fault and why give the cause). */
int burn_start(burn *b, uint8_t mode, uint8_t power, uint32_t now, const burn_inputs *in);
void burn_stop(burn *b, uint8_t why, uint32_t now);
void burn_set_power(burn *b, uint8_t power);
void burn_set_fuel_trim(burn *b, int8_t pct);
void burn_set_fan_trim(burn *b, int16_t pct);
int burn_fault_reset(burn *b, const burn_inputs *in);
/* Gives the causes in `in` that latch a fault, in the order that the sequencer checks them. Each
 * cause is the fault and reason that it latches alone. Returns the number of causes. While latched,
 * the first cause stays the fault shown, and a later cause does not replace it. The fault log uses
 * this list to name the other causes. */
typedef struct {
  uint8_t fault, why;
} burn_cause;
#define BURN_CAUSES_MAX 6
int burn_latch_causes(const burn_inputs *in, burn_cause out[BURN_CAUSES_MAX]);

/* One pass of the safety loop. Updates b->out. */
void burn_step(burn *b, uint32_t now, const burn_inputs *in);

uint8_t burn_state(const burn *b);
/* The running power as the app shows it: 1..100 % while ignition, warm-up, running or fan only puts
 * it on the power line (level 0 is 1 %), else 0. */
uint8_t burn_power_pct(const burn *b);
/* The power cap the board's temperature and the input budget (fan_budget_ma) allow now, % (100:
 * no derate). */
uint8_t burn_power_cap(const burn *b, int16_t board_c10);
/* Seconds of priming left (0 when not priming). */
uint16_t burn_prime_left_s(const burn *b, uint32_t now);
/* 1 from a start until a stop request: the dead-man stops an active run. */
int burn_active(const burn *b);
/* 1 from ignition until the stop: fuel has gone in (the run time counts). */
int burn_burning(const burn *b);
/* 1 while the high sides' heartbeat must run: from the fan check before preheat (so the glow
 * enable comes at least 20 ms after it, GLW-7) through burn-off, and while priming. */
int burn_heartbeat_wanted(const burn *b);
/* Off: no run, no cooldown (parameters apply, the board writes flash, an update can start). */
static inline int burn_is_off(const burn *b) { return b->step == BURN_STEP_OFF; }

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_BURN_H */
