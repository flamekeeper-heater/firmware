/* The glow plug's pulse planner (DESIGN.md): the plug switches directly from the supply, and the
 * planner sets its power pulse by pulse. The board calls it once per PWM period with that period's
 * readings. It returns whether the high side can be on, and the length of the next pulse. Plain
 * C99, integer maths, no hardware access. Host-tested in ../tests/test_glow.c against a plug model.
 *
 * The planner sets each width before the pulse starts: from the current and the plug's voltage read
 * in the last pulse, scaled by the supply change since then, plus a margin. Nothing cuts a pulse
 * short. Limits per pulse: the current caps (short pulses at high current), 15 A rms, at most 99 %
 * duty. Limits per run: the requested power, a gentle start, and a heat budget for the switching
 * transistors. A reading needs a pulse of at least 150 us, so a duty below that becomes 150 us
 * pulses at a lower rate.
 *
 * Figures marked provisional in the defaults wait for measurements on the first boards. */
#ifndef FLAMEKEEPER_GLOW_H
#define FLAMEKEEPER_GLOW_H

#include <stdint.h>

#include "util.h"

#define GLOW_PERIOD_US 5000u        /* the glow PWM period */
#define GLOW_MIN_PULSE_US 150u      /* the shortest pulse: the current reading needs it */
#define GLOW_DUTY_MAX_PERMILLE 990u /* GLW-4: at most 99 % duty */
#define GLOW_W_HIGH_US 1500u        /* GLW-4: the on-time limit of a high-current pulse */
#define GLOW_HW_CUT_MIN_US 2000u    /* GLW-17: the hardware's timed cut, its shortest time */
#define GLOW_P_MAX_W 90u            /* GLW-2: the most power the glow stage is asked for */
#define GLOW_NO_CURRENT_CA 200u     /* 2 A: plug current above this with no pulse: the low side is stuck */
typedef char glow_high_pulse_ends_before_the_hardware_cut[(GLOW_W_HIGH_US < GLOW_HW_CUT_MIN_US) ? 1 : -1];

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t period_us;        /* the PWM period (200 Hz) */
  uint16_t min_pulse_us;     /* shortest pulse with a current reading, and the probe */
  uint16_t stale_ms;         /* no pulse for longer: the next one is a probe again */
  uint16_t duty_max_permille;
  uint16_t i_rms_max_ca;     /* 0.01 A */
  uint16_t i_high_ca, w_high_us;           /* above i_high: at most w_high per pulse */
  uint16_t i_very_high_ca, w_very_high_us; /* above i_very_high: at most w_very_high */
  uint8_t margin_percent;    /* added to the predicted current */
  uint16_t min_reading_ca;   /* a pulse reading below this is no reading: only probes follow */
  uint16_t p_max_w, p_low_supply_w;
  uint16_t low_supply_cv;    /* below it, p_low_supply_w */
  uint16_t start_v_cv;       /* gentle start: the plug's rms voltage at the beginning, 0.01 V */
  uint16_t ramp_ms;          /* ... rises to the requested power over this time */
  /* Heat budget (GLW-21). On a 12 V supply it drains all the time; once the supply has been above
   * 18 V, it has the 24 V cap and drains only while the plug is off. Drain in milli-A2s per s. */
  uint32_t bucket_cap_a2s, bucket_drain_ma2s_per_s;
  uint32_t bucket_cap_24v_a2s, bucket_drain_24v_ma2s_per_s;
  uint16_t gap_fault_ca;     /* current between pulses above this: the low side is stuck on */
  uint16_t trip_hold_ms;     /* after a high-side trip: enable low this long to clear it */
  uint8_t trips_max;         /* this many trips in a row: fault */
  uint16_t trips_forget_ms;  /* this long without a trip resets the count */
  int16_t board_max_c10;     /* board thermistor above it: no glow */
} glow_params;

void glow_params_default(glow_params *p);

/* One period's readings from the hardware layer. */
typedef struct {
  uint16_t vin_cv;      /* VIN_SENSE in the gap before this pulse, 0.01 V */
  uint16_t pulse_ca;    /* GLOW_ISENSE read inside the last pulse, 0.01 A (ignored if there was none) */
  uint16_t pulse_cv;    /* GLOW_VSENSE from the same scan: the plug's voltage in that pulse, 0.01 V */
  uint16_t gap_ca;      /* GLOW_ISENSE in the gap before this pulse */
  uint8_t airflow_ok;   /* a fresh Hall speed at or above the glow's minimum (GLW-14) */
  int16_t board_c10;    /* board thermistor */
  uint8_t high_side_trip; /* PWR_FLT_N low: the high side latched an over-current */
} glow_meas;

typedef struct {
  uint8_t enable;    /* GLOW_EN */
  uint16_t width_us; /* the next pulse, 0 = none */
} glow_cmd;

enum { GLOW_FAULT_NONE = 0, GLOW_FAULT_STUCK_LOW_SIDE = 1, GLOW_FAULT_HIGH_SIDE_TRIPS = 2 };

typedef struct {
  glow_params p;
  uint32_t last_ms;
  uint8_t on;               /* the burn requested power in the last period */
  uint32_t on_since_ms;     /* the gentle start counts from here */
  uint16_t last_width_us;   /* the pulse planned in the last period */
  uint32_t last_pulse_ms;   /* when the last pulse with a reading went out */
  uint8_t have_reading;
  uint16_t i_ca;            /* current read in the last pulse */
  uint16_t v_cv;            /* the plug's voltage read in the last pulse */
  uint16_t vin_then_cv;     /* supply when that pulse went out */
  uint32_t credit_us;       /* on-time owed (low duties become fewer pulses) */
  uint64_t bucket_a2us;     /* heat budget used, A2 x us */
  uint8_t supply_24v;       /* the supply has been above 18 V since the reset: the 24 V budget */
  uint8_t fault;
  uint8_t trips;
  uint32_t trip_ms;         /* when the last trip began its hold */
  uint8_t holding;
  uint64_t energy;          /* delivered to the plug, 0.01 V x 0.01 A x us: the caller reads and clears it */
} glow;

/* At boot only. After a reset the heat budget starts empty; the burn runs the fan longer before the
 * first glow (GLW-21). */
void glow_init(glow *g, const glow_params *p, uint32_t now_ms);
/* A user's fault reset: clears the fault and its trip count. The parameters and the heat budget
 * stay (GLW-21: the budget starts empty only after an MCU reset). */
void glow_clear_fault(glow *g);

/* One PWM period. power_w: what the burn asks of the plug (0 = off). */
glow_cmd glow_period(glow *g, uint32_t now_ms, uint16_t power_w, const glow_meas *m);

/* Heat budget used, A2s (for logs and tests). */
uint32_t glow_bucket_a2s(const glow *g);
uint32_t glow_bucket_cap_a2s(const glow *g);

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_GLOW_H */
