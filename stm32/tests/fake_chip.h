/* The fake STM32 for the board-layer tests (test_board.c, test_bringup.c). It gives the HAL
 * (board/hal.h) over a few pins, ADC channels and the flash, which both tests use the same way.
 * Each test adds its own plant. It defines fake_chip_adc() for the channels its models drive,
 * hal_glow_period() for the glow timer and hal_uart_write() for the data that the board sends.
 *
 * test_bringup builds this file with the bring-up renames of build.sh (hal_uart_getc becomes
 * bringup_chip_uart_getc, and so on). Thus these functions sit under the console taps, as the
 * driver functions do on the chip. */
#ifndef FLAMEKEEPER_FAKE_CHIP_H
#define FLAMEKEEPER_FAKE_CHIP_H

#include <stddef.h>
#include <stdint.h>

#include "../board/hal.h"

extern const double VDDA, VREFINT; /* the 3.3 V rail; VREFINT's voltage */

/* The ADC count for a voltage on a pin, clamped to the converter's range. */
uint16_t counts(double volts);
/* VIN_SENSE as the scan reads it on the first board: 0.9906 x the divider's counts + 18 (PWR-9). */
uint16_t vin_counts(double vin);

typedef struct {
  uint32_t now;
  double vin;
  uint16_t ntc_raw, board_raw;
  double rpm; /* the fan, as the Hall input sees it (below 50 rpm: no edges) */
  /* Outputs: the last state of the pins. */
  uint8_t hb_mode, glow_en, latch_level, co_heater;
  uint32_t burst_ms;    /* the time of the last burst arm: the burst runs 25 ms by itself */
  uint32_t hb_start_ms; /* when the heartbeat last started from stopped */
  uint16_t fan_duty, pump_duty, glow_us, test_pulse_us;
  uint32_t glow_cmds; /* pulses the planner set (hal_glow_next_pulse_us) */
  /* Hardware state. */
  uint8_t latch_armed;
  uint8_t pump_open; /* the pump's coil is open: no current in a test pulse */
  uint8_t pump_hs_short; /* the pump's high side conducts with no heartbeat */
  uint32_t glow_next_ms; /* the glow timer's next period */
  uint32_t iwdg_refreshes;
  uint8_t rx[512]; /* what the UART will receive */
  size_t rx_len, rx_pos;
  /* The overcurrent watchdog of the pump (PMP-7). The board arms it with a threshold. Its cut holds
   * PUMP_CMD low (pump_forced) until the next stroke arms it again. The chip reports a cut once. */
  uint8_t oc_armed, oc_report, pump_forced;
  uint16_t oc_threshold, oc_hold_us;
  /* The two saved pages. NOR: erased bytes are 0xFF; a program writes only erased bytes. */
  uint8_t flash[2][HAL_FLASH_PAGE_SIZE];
  uint32_t flash_writes, flash_programs, flash_bad_programs;
  uint8_t ecc_bad[2]; /* a double ECC error somewhere in the page: reading it raises the NMI */
  uint8_t unreadable; /* what the NMI handler recorded, a bit per page */
  uint8_t write_fails[2]; /* the erase or the write of the page fails */
  double vdda;        /* the 3.3 V rail as VREFINT reads it: 0 is the nominal VDDA */
  uint32_t clock_permille; /* the second clock against the tick (GLW-1): 0 is 1000, equal */
} fake_chip;

extern fake_chip chip;

/* Sets the power-on state: the supply at vin, both thermistors at 25 C, the flash erased. */
void fake_chip_reset(double vin);
/* 1 when a heartbeat burst runs now. */
int hb_ok(void);
/* 1 when the + side of the pump has power: a running heartbeat and an armed overheat latch. */
int pump_powered(void);

/* The part of hal_adc_scan that the test supplies. It sets HAL_ADC_FAN_I, HAL_ADC_PUMP_I and
 * HAL_ADC_CO (they are zero before the call). The other channels follow the pins and the supply. */
void fake_chip_adc(uint16_t raw[HAL_ADC_COUNT]);

#endif
