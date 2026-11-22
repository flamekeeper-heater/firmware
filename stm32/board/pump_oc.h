/* The overcurrent cut of the pump (PMP-7), as the interrupt of the ADC watchdog runs it. The ADC
 * converts PUMP_ISENSE once per scan. One watchdog flags a conversion above the threshold. A second
 * watchdog flags a conversion at or below the threshold; the interrupt uses it only while a run of
 * high conversions is counted. PUMP_ISENSE above the threshold on `need` conversions in a row causes
 * the cut. analog_pump_oc_raw() gives the threshold. Plain C99, no hardware access: the interrupt in
 * hal_stm32g0.c only reads the flags and acts on the result. Host-tested in ../tests/test_board.c. */
#ifndef FLAMEKEEPER_PUMP_OC_H
#define FLAMEKEEPER_PUMP_OC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t need;  /* conversions above the threshold in a row that cut the stroke */
  uint8_t above; /* in a row so far */
  uint8_t cut;   /* latched until the next arm */
} pump_oc;

/* The number of conversions in a row for a hold time, with one conversion of the channel every
 * scan_us. An excess that lasts longer than hold_us always gives this many in a row. Thus the cut
 * always occurs, within need x scan_us of the start of the excess. An excess shorter than scan_us
 * gives at most one. The result is at least 1. */
uint8_t pump_oc_need(uint16_t hold_us, uint16_t scan_us);

/* A new stroke: nothing counted, no cut. */
void pump_oc_arm(pump_oc *f, uint8_t need);

/* One watchdog interrupt. high: a conversion above the threshold since the last call. low: a
 * conversion at or below it (give it only while pump_oc_listening). If both are set (a late
 * interrupt, order unknown), the high one counts and the run continues: this is the safe reading.
 * Returns 1 once, when the cut is necessary. */
int pump_oc_event(pump_oc *f, int high, int low);

/* A run is counted: the interrupt listens for the next conversion at or below the threshold. */
static inline int pump_oc_listening(const pump_oc *f) { return f->above > 0 && !f->cut; }

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_PUMP_OC_H */
