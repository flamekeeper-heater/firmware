/* ADC counts to the units the core works in, from the board's dividers and sense scales
 * (DESIGN.md). Integer maths only. Host-tested in ../tests/test_board.c. */
#ifndef FLAMEKEEPER_ANALOG_H
#define FLAMEKEEPER_ANALOG_H

#include <stdint.h>

#include "../core/util.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ANALOG_UNKNOWN_TEMP UNKNOWN_TEMP

/* VDDA from VREFINT (PWR-6: its calibration was taken at 3.0 V), mV. */
uint16_t analog_vdda_mv(uint16_t vref_raw, uint16_t vrefint_cal);
/* The same value without the clamp, for the VDDA window check (PWR-5). The result is at most 0xFFFF.
 * A reading of 0 gives 0xFFFF: without a VREFINT conversion, the VDDA is not known. */
uint16_t analog_vdda_check_mv(uint16_t vref_raw, uint16_t vrefint_cal);
/* A 12-bit count as mV at this VDDA. */
uint32_t analog_mv(uint16_t raw, uint16_t vdda_mv);

uint16_t analog_vin_cv(uint16_t raw, uint16_t vdda_mv);     /* PWR-8, PWR-9: x 106.8 / 6.8, corrected */
uint16_t analog_div19_cv(uint16_t raw, uint16_t vdda_mv);   /* GLOW_VSENSE, PUMP_VSENSE: x 19 */
uint16_t analog_glow_ca(uint16_t raw, uint16_t vdda_mv);    /* GLW-18: 9 mV per A */
/* GLW-18: the plug's voltage in a pulse, from GLOW_VSENSE picked 105-125 us into it (pulse_raw) and
 * in the gap before it (gap_raw). The 142 us filter has then gone only 55 % of the way, thus
 * V = (V_pulse - 0.445 x V_gap) / 0.555. 0 when pulse_raw is 0 (no pulse). */
uint16_t analog_glow_pulse_cv(uint16_t pulse_raw, uint16_t gap_raw, uint16_t vdda_mv);
uint16_t analog_pump_ma(uint16_t raw, uint16_t vdda_mv);    /* PMP-17: 0.45 V per A */
uint16_t analog_fan_ma(uint16_t raw, uint16_t vdda_mv);     /* FAN-8: 15 mV per A */
/* The threshold of the pump overcurrent watchdog (PMP-7). PUMP_ISENSE counts above it mean more
 * than ma. The value is at most 4094, so a saturated reading always trips. */
uint16_t analog_pump_oc_raw(uint16_t ma, uint16_t vdda_mv);

/* The thermistors (ratiometric: VDDA cancels). Open or out of range: ANALOG_UNKNOWN_TEMP. */
int16_t analog_hx_c10(uint16_t raw);     /* OVH-6: colder than -30 C = open (OVH-9: scan-corrected) */
int16_t analog_hx_c10_x32(uint32_t raw_x32, uint8_t ntc_k); /* the same, from 1/32 count (OVH-14), for a sensor of ntc_k at 25 C */
int16_t analog_board_c10(uint16_t raw);  /* TS-1: outside -40..125 C = a sensor fault */

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_ANALOG_H */
