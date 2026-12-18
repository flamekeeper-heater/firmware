/* The board layer (DESIGN.md): it runs the safety core on the chip, through hal.h. The main loop
 * calls it once a millisecond. It schedules the core's passes:
 *
 *   every 1 ms   a fresh ADC scan, the link's received bytes, the self-tests and the pump strokes
 *                (and the pump's overcurrent watchdog, armed for each stroke)
 *   every 5 ms   the glow planner's next pulse, once per glow period on that period's readings
 *   every 10 ms  the safety loop pass: the sequencer, the fan, the slow readings, the flash; then,
 *                only if that pass completed, the heartbeat's next burst and the watchdog (PMP-1,
 *                WDG-16)
 *   every 1 s    (in a loop pass) the CO alarm's reading; CO_HEAT_EN follows it every pass
 *
 * The CO sensor's clean-air R0 (CO-7) is a log of 8-byte slots in the plug page, after the plug
 * record. A new R0 costs one double-word write. The board erases the page only when the log is full
 * or the plug record changes. The flash of the STM32G0 is rated for 1000 erases.
 *
 * The fault log (../core/faultlog.h) is the same type of log in the parameter page: 16-byte slots
 * after the parameter image, written with the heater off. A parameter save erases the page and
 * writes the log's 32 entries back after the image. A full log erases the page in the same way and
 * keeps the image that is in flash. This occurs at most once an hour of uptime, so a reset loop
 * never erases the page.
 *
 * Plain C99 over hal.h. Host-tested in ../tests/test_board.c with a fake chip. */
#ifndef FLAMEKEEPER_BOARD_H
#define FLAMEKEEPER_BOARD_H

#include <stdint.h>

#include "../core/safety.h"
#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* OVH-14, PWR-9: NTC_ADC and VIN_SENSE as the mean of the last BOARD_MEAN_N scans. */
#define BOARD_MEAN_N 32u

typedef struct {
  uint16_t last[BOARD_MEAN_N];
  uint32_t sum;
} board_mean;

/* OVH-14: the heat exchanger's reading is the mean of the last BOARD_SLOW_N sums of BOARD_MEAN_N
 * scans (about 1 s), kept in 1/32 count. */
#define BOARD_SLOW_N 32u
typedef struct {
  uint32_t block[BOARD_SLOW_N]; /* each the sum of BOARD_MEAN_N scans */
  uint32_t total;
  uint8_t at;
} board_slow;

typedef struct {
  safety s;
  uint32_t now;
  uint16_t raw[HAL_ADC_COUNT];
  board_mean ntc, vin;
  uint8_t mean_at;           /* the slot that the next scan replaces */
  uint32_t co_sum;           /* CO-10: the CO scans since the last CO reading, for their mean */
  uint16_t co_n;
  uint16_t ntc_raw, vin_raw; /* the means, in counts */
  board_slow ntc_slow;
  uint32_t ntc_x32;          /* the heat exchanger's 1 s mean, in 1/32 count */
  uint16_t vdda_mv, vrefint_cal;
  uint8_t want_burst;        /* the core wants the heartbeat running */
  uint8_t glow_en_test, glow_en_planner;
  /* The last in-pulse readings and the GLOW_VSENSE of the gap before them, in counts (Detail). */
  uint16_t glow_pulse_i, glow_pulse_v, glow_gap_v;
  uint32_t glow_pulse_ms; /* when they were taken */
  uint32_t last_glow_ms, last_loop_ms, last_co_ms;
  uint16_t oc_raw;           /* the pump's overcurrent threshold, as last armed */
  uint16_t fan_zero;         /* FAN_ISENSE at rest (no duty, not turning), in counts */
  uint8_t fan_zero_set;
  uint16_t co_log_next;      /* the R0 log's next free slot */
  uint16_t log_next;         /* the fault log's next free slot */
  uint32_t log_erased_s;     /* the last erase for the fault log, in uptime seconds (0: the reset) */
  uint8_t plug_turn;         /* both pages wait to be saved: the plug page goes first this pass */
  uint32_t loops, bursts;    /* loop passes (each refreshes the watchdog) and heartbeat bursts */
  uint8_t out_lines;         /* LNK-13: the outputs driven in the last millisecond (LINK_SNAP_* bits) */
} board;

/* Call after the start-up code (option bytes, clocks, peripherals). Reads the analog inputs once,
 * starts the core, and loads the saved parameters and plug record.
 * option_faults: LINK_CHECK_* bits. */
void board_init(board *b, uint32_t now_ms, uint8_t reset_reason, uint8_t option_faults);
/* Once a millisecond. */
void board_ms(board *b, uint32_t now_ms);

/* The largest FAN_ISENSE reading at rest taken as its zero: 31 counts, about 25 mV or 1.7 A. A
 * larger reading at rest is current: the switch is stuck on (FAN-6). */
#define BOARD_FAN_ZERO_MAX_RAW 31u

/* The R0 log (exposed for the tests). */
#define BOARD_CO_LOG_START 256u
#define BOARD_CO_LOG_SLOT 8u
#define BOARD_CO_LOG_SLOTS ((HAL_FLASH_PAGE_SIZE - BOARD_CO_LOG_START) / BOARD_CO_LOG_SLOT)

/* The fault log in the parameter page (exposed for the tests). */
#define BOARD_FAULT_LOG_START 256u
#define BOARD_FAULT_LOG_SLOTS ((HAL_FLASH_PAGE_SIZE - BOARD_FAULT_LOG_START) / FAULTLOG_SLOT)
#define BOARD_FAULT_LOG_ERASE_S 3600u /* a full log erases its page at most this often */

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_BOARD_H */
