/* The text console of the bring-up build, on the link UART (USART2, 115200 8N1; J_DEBUG pins
 * 6 / 7).
 *
 * Why text on the link UART, beside the link: a person at the bench with a meter and a scope types
 * a command and reads plain numbers. Any serial terminal works, with no tool and no ESP32. The
 * same image also answers the link, so the link client of the ESP32 works with it too. The two
 * share the byte stream safely:
 *   - the console takes a line only if every byte is printable ASCII (0x20-0x7E), the line ends in
 *     CR or LF and fits 63 bytes; the console ignores all other bytes (a binary link frame);
 *   - the link takes a frame only with a valid CRC, so typed text never gets to it;
 *   - the console never sends '{' (0x7B, the reply header of the link). It sends only answers to
 *     commands and its own events, so an ESP32 on the link only resynchronises.
 * The commands that operate a stage are the bench actions of bench.h (single, time-limited,
 * through the stage drivers of the core). The run commands operate the real burn sequencer
 * through the POLL handler of the link. The console also monitors the timed readings of the glow
 * period, the arming of the pump overcurrent watchdog and the CO heater pin. It does not change
 * them, but it can hold the CO heater pin off for a limited time.
 *
 * The console echoes each command line as "> line" and answers with lines that end in "ok" or
 * "err ...". Unrequested lines start with "* ". The output is at most CONSOLE_TX_PER_MS bytes a
 * millisecond (the replies of the link share the UART buffer).
 *
 *   help                         this list
 *   info                         firmware, reset reason, option bytes, self-tests, state, faults
 *   adc                          every ADC channel: raw count, mV, value; the Hall speed
 *   io                           the interlock lines, the heartbeat and the stage outputs
 *   watch <ms>                   a status line every <ms> (100-60000); watch 0 stops
 *   opt                          FLASH_OPTR decoded, against WDG-1
 *   uid                          the chip's 96-bit unique id (three words from CONSOLE_UID_ADDR),
 *                                which names the factory test's report
 *   flash <page> [<off> <len>]   hex dump of a flash page (0-31), read only
 *   par                          the parameter table
 *   par <id> <value> | par apply | par save | par discard
 *   tune [<name> <value>]        provisional figures outside the table, in RAM until a reset
 *   fan duty <permille> <s>      fixed fan duty (capped at 10 V on the motor), 1-600 s
 *   fan rpm <rpm> <s>            the fan's speed loop at <rpm>, 1-600 s
 *   hb <s>                       the heartbeat alone, 1-60 s
 *   pump <n> [<cHz>]             n pump strokes (1-20) at cHz (10-600, default 100)
 *   glow                         one glow probe pulse (a fan action must be turning)
 *   glow read                    the glow period's timed readings: in the pulse, in the gap
 *   pump oc <mA>                 one stroke with the overcurrent cut lowered to <mA> (100 up to
 *                                its setting): with a dummy load, the cut must stop the stroke
 *   co                           the CO alarm: state, reading, Rs, R0 (live and saved), ratio
 *   co heater off <s>            CO_HEAT_EN held low, 1-60 s (the safe side; the alarm may then
 *                                see a sensor fault: clear)
 *   precheck                     the pre-start self-test alone
 *   run fan|heat <power> <s>     the burn sequencer, as the ESP32 asks it, 1-3600 s
 *   run prime <s>                priming
 *   stop                         ends every action at once; a run stops normally (burn-off,
 *                                cooldown)
 *   clear                        fault reset
 *   wdg stop | wdg hang          stop refreshing the watchdog / hang the main loop: a reset follows
 *   reset                        software reset
 *
 * Plain C99 over board.h and bench.h. The host tests are in ../tests/test_bringup.c. */
#ifndef FLAMEKEEPER_CONSOLE_H
#define FLAMEKEEPER_CONSOLE_H

#include <stddef.h>
#include <stdint.h>

#include "../board/board.h"
#include "bench.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CONSOLE_VERSION SAFETY_VERSION_TEXT /* the bring-up image has the safety firmware version */
#define CONSOLE_LINE_MAX 64
#define CONSOLE_OUT_SIZE 768
#define CONSOLE_TX_PER_MS 8
#define CONSOLE_RUN_MAX_S 3600u
#define CONSOLE_POLL_MS 100u
#define CONSOLE_CO_OFF_MAX_S 60u
#define CONSOLE_UID_ADDR 0x1FFF7590u /* the G0's UID (ST's UID_BASE), 12 bytes */

/* The values that the start-up code read before any change. */
typedef struct {
  uint32_t csr;      /* RCC_CSR, before the reset flags were cleared */
  uint32_t optr;     /* FLASH_OPTR */
  uint32_t flash_sr; /* FLASH_SR (OPTVERR) */
} console_boot;

enum { CONSOLE_RUN_NONE = 0, CONSOLE_RUN_ON = 1, CONSOLE_RUN_STOPPING = 2 };

typedef struct {
  board *b;
  bench bench;
  console_boot boot;
  uint32_t now;
  char line[CONSOLE_LINE_MAX];
  uint8_t len, bad;
  char cmd[CONSOLE_LINE_MAX];
  uint8_t has_cmd;
  char out[CONSOLE_OUT_SIZE];
  uint16_t head, tail;
  uint32_t dropped;     /* output bytes lost to a full buffer (never expected) */
  uint8_t job;          /* a multi-line answer in progress */
  uint16_t job_i, job_n;
  uint32_t job_addr;
  uint16_t watch_ms;
  uint32_t watch_last;
  uint8_t run, run_mode, run_power, run_start, run_step;
  uint32_t run_begin_ms, run_end_ms, run_poll_ms;
  uint8_t powerup_told;
  uint8_t wdg_stopped;  /* hal_iwdg_refresh does nothing: the watchdog resets the chip */
  uint8_t hang_asked, reset_asked;
  uint8_t hang;         /* the main loop stops here (all timers continue to run) */
  /* The values that the taps saw. */
  hal_glow_sample glow_last;   /* the last glow period's readings (raw) */
  hal_glow_sample glow_pulse;  /* the last period that had an in-pulse reading */
  uint32_t glow_periods, glow_pulse_ms;
  uint8_t oc_on;               /* the pump overcurrent watchdog is armed */
  uint16_t oc_threshold_raw, oc_hold_us;
  uint32_t oc_arms;            /* strokes it guarded (arming edges) */
  uint8_t co_pin, co_wanted;   /* CO_HEAT_EN as driven, and as the board asked */
  uint32_t co_off_end_ms;
  uint8_t co_off;              /* "co heater off" holds the pin low until co_off_end_ms */
} console;

/* Call after board_init. Prints the boot line. */
void console_init(console *c, board *b, const console_boot *boot, uint32_t now);
/* Call once a millisecond, after board_ms: the pending command, the bench, a run, the output. */
void console_ms(console *c, uint32_t now);
/* One received byte (the UART tap below calls it for every byte the board reads). */
void console_feed(console *c, uint8_t byte);

/* The console defines five HAL functions (board/hal.h) over the functions of the chip driver.
 * `build.sh bringup` renames the driver functions to these names when it compiles the driver.
 * run.sh does the same when it compiles the fake chip of the tests:
 *   hal_uart_getc      every byte goes to console_feed, then to the link
 *   hal_iwdg_refresh   does nothing after "wdg stop"
 *   hal_glow_period    records its readings, passes them on unchanged
 *   hal_pump_oc_arm    records its arming, passes it on unchanged
 *   hal_co_heater      passes the value on, or holds the pin low ("co heater off") */
int bringup_chip_uart_getc(void);
void bringup_chip_iwdg_refresh(void);
uint8_t bringup_chip_glow_period(hal_glow_sample *g);
void bringup_chip_pump_oc_arm(uint8_t on, uint16_t threshold_raw, uint16_t hold_us);
void bringup_chip_co_heater(uint8_t on);
void bringup_sys_reset(void);
void bringup_sys_read(uint32_t addr, uint8_t *out, size_t n); /* flash or the UID, read only */

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_CONSOLE_H */
