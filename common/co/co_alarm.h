/* The CO alarm of the Flamekeeper safety MCU (DESIGN.md). The sensor is a MiCS-5524 heated
 * metal-oxide sensor, read as a divider on CO_ADC. The alarm uses Rs / R0, with R0 learnt in clean
 * air. Plain C99, integer maths only (the STM32G0 has no FPU), no hardware access. The main loop of
 * the MCU sends one ADC reading each second. It sets CO_HEAT_EN as this code tells, latches the
 * faults that this code reports, and keeps R0 in flash. The tests in tests/ run on the host.
 *
 * This is not a certified CO alarm. It alarms only at very high CO. A nuisance shutdown is
 * acceptable: the sensor layer also reacts to solvents, alcohol and humidity.
 *
 * Time is a wrapping uint32_t millisecond count. Elapsed time is always (uint32_t)(now - then). */
#ifndef FLAMEKEEPER_CO_ALARM_H
#define FLAMEKEEPER_CO_ALARM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The app protocol's CO sensor states (PROTOCOL.md). */
enum {
  CO_NOT_FITTED = 0,
  CO_WARMING_UP = 1,
  CO_LEARNING = 2,
  CO_OK = 3,
  CO_ALARM = 4,
  CO_SENSOR_FAULT = 5,
  CO_TOO_COLD = 6
};

#define CO_ADC_FULL 4095u          /* 12-bit, ratiometric to V3V3 */
#define CO_LOAD_OHM 47000u         /* R_CO_LOAD */
#define CO_OPEN_ADC 21u            /* CO_OPEN_FRAC_MAX 0.5 % of full scale */
#define CO_UNKNOWN_PPM 0xFFFFu
#define CO_UNKNOWN_TEMP ((int16_t) -32768)
/* CO-7: the clean-air learning time. CO-3, CO-4: the sensor checks are judged first this long after
 * power-up, so a sensor that warms up slowly (a cold board) is no fault. */
#define CO_LEARN_MS (10u * 60u * 1000u)

typedef struct {
  uint8_t fitted;             /* CO_FITTED: the only authority on presence */
  uint32_t warmup_ms;         /* readings ignored after power-up (ASSUMED 3 min) */
  uint32_t learn_ms;          /* clean-air learning time before "ok" (CO_LEARN_MS; 24 h: hand-fitted part) */
  uint32_t check_after_ms;    /* the heater check and the open check from this long after power-up (CO_LEARN_MS) */
  uint16_t alarm_ratio;       /* Rs / R0 in 1/1000 at or below which... (30: about 300 ppm) */
  uint32_t alarm_ms;          /* ...for this long raises the alarm (ASSUMED 60 s) */
  uint16_t alarm_fast_ratio;  /* (10: about 1000 ppm) */
  uint32_t alarm_fast_ms;     /* (ASSUMED 10 s) */
  uint16_t clear_ratio;       /* a reset clears the alarm only at or above this (300: clean-ish air) */
  uint32_t clear_ms;          /* ...held this long (ASSUMED 60 s) */
  uint32_t open_ms;           /* an implausible (open) reading this long is a sensor fault (5 s) */
  uint32_t check_off_ms;      /* heater check: the heater is off this long, once after power-up (ASSUMED 20 s) */
  uint16_t check_change_pct;  /* ...and the ADC reading must change at least this much, either way (ASSUMED 30 %) */
  uint32_t check_retry_ms;    /* a failed check runs once more this long after (10 min); a second failure latches */
  uint32_t check_recover_ms;  /* after a check the sensor warms again this long: no R0 learning and no
                                 open check. The alarm count runs. The reading at its end is kept (30 s) */
  int16_t cold_c10;           /* CO-8: below this board temperature the state is "too cold". The
                                 code still uses the readings and the alarm still acts (-30 C) */
} co_config;

/* The defaults above, CO fitted. */
void co_default_config(co_config *cfg);

typedef struct {
  co_config cfg;
  uint32_t start_ms;
  uint8_t started;
  uint8_t warmed;       /* the warm-up is over */
  uint8_t judged;       /* check_after_ms is over: the sensor checks apply */
  uint8_t state;        /* CO_* */
  uint8_t heater_on;    /* what CO_HEAT_EN should be now */
  uint8_t alarm;        /* latched: needs co_reset() */
  uint8_t fault;        /* latched sensor fault: needs co_reset(). An alert only: it stops nothing (CO-2) */
  uint8_t checked;      /* the heater check passed since power-up */
  uint8_t checking;     /* the heater is off for the check */
  uint8_t check_failed; /* the first try failed: the second runs check_retry_ms after it */
  uint32_t check_start_ms;
  uint16_t check_adc_before;
  int16_t check_start_c10;
  uint32_t check_end_ms;  /* when the heater came back on after the last try */
  uint8_t recovering;     /* the sensor warms again after a try (check_recover_ms) */
  /* The last try that ended (CO-4), for the bench figures. Its number: 0 none since power-up,
   * 1 first, 2 second. Then passed or not, and the ADC reading before it and at its end. The board
   * temperature is the one at its start (0.1 C). The recover reading is the ADC reading
   * check_recover_ms after the heater came back on (0xFFFF until then). A try that runs does not
   * change them. */
  uint8_t check_try, check_passed;
  uint16_t check_shown_before, check_adc_after, check_recover;
  int16_t check_c10;
  uint32_t r0;          /* ohm, the clean-air resistance (0: not learnt) */
  uint32_t r0_aged_ms;  /* the last slow decay of R0 */
  uint32_t learned_ms;  /* the learning time after warm-up */
  uint32_t low_credit_ms, fast_credit_ms; /* CO-6: time at or over a level, less the time under it */
  uint32_t open_since_ms, clean_since_ms;
  uint8_t open, clean;
  uint32_t last_ms;
  uint16_t ratio;       /* Rs / R0 in 1/1000 (0xFFFF unknown) */
  uint16_t ppm;         /* a rough estimate from the datasheet curve (CO_UNKNOWN_PPM) */
} co_alarm;

void co_init(co_alarm *c, const co_config *cfg);
/* CO-1: sets the fitted setting (no action when it is the same). The alarm starts again with
 * warm-up and the heater check. It keeps its configuration and its R0. "Not fitted" clears its
 * latches (the caller refuses that while the alarm is on). */
void co_set_fitted(co_alarm *c, uint8_t fitted);
/* Loads a stored R0 from a previous run (0: none). With a stored R0, the alarm needs no learning
 * time. */
void co_load_r0(co_alarm *c, uint32_t r0_ohm);
/* One reading (about once each second): the ADC count (0..CO_ADC_FULL), read with the heater as
 * co_heater_on() tells, and the board temperature in 0.1 C (CO_UNKNOWN_TEMP if not known). */
void co_step(co_alarm *c, uint32_t now, uint16_t adc, int16_t board_c10);
/* What CO_HEAT_EN should be. */
uint8_t co_heater_on(const co_alarm *c);
/* The fault reset of the user (FAULT_RESET). It clears the alarm when the air is clean for
 * clear_ms. It clears the sensor fault when the reading is plausible. Returns 1 when no latch
 * stays set. */
int co_reset(co_alarm *c, uint32_t now);

/* Rs in ohm from an ADC count (UINT32_MAX for an open reading). */
uint32_t co_rs_ohm(uint16_t adc);
/* The rough ppm estimate for Rs / R0 in 1/1000 (CO_UNKNOWN_PPM above the curve's clean end). */
uint16_t co_ppm_from_ratio(uint16_t ratio);

#ifdef __cplusplus
}
#endif

#endif
