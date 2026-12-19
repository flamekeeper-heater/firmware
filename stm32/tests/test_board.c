/* The board layer against a fake chip. The tests check the conversions, the schedule
 * (1 / 5 / 10 ms), the watchdog and heartbeat (from a completed loop pass only), the power-up
 * self-test through the real interlock lines, the link over the UART, and flash writes with the
 * heater off only. They also check the CO alarm: its heater pin, one reading a second, its faults
 * into the sequencer and the link, and R0 in flash. */
#include <stdio.h>
#include <string.h>

#include "../board/analog.h"
#include "../board/board.h"
#include "../board/pump_oc.h"
#include "../hal/hal_stm32g0.h"
#include "co_sensor.h"
#include "fake_chip.h"
#include "../../common/test/check.h"

/* ---------------------------------------------------------------- the fake chip's plant */

/* What this test adds to the fake chip (fake_chip.h). */
static struct {
  uint8_t tx[256]; /* what the board sent */
  size_t tx_len;
  uint32_t stroke_ms, stroke_ms_unguarded; /* PUMP_CMD on, and on without the watchdog armed */
  /* The glow timer (TIM3): a period every 5 ms with its readings, while it runs. */
  uint8_t tim3_stopped;
  double glow_pulse_a, glow_pulse_v, glow_gap_a;
  /* The CO sensor (co_sensor.h): the air as Rs / R0 (x 1000); co_adc >= 0 holds the pin there
   * (open, or no sensor). */
  uint32_t co_ratio;
  int co_adc;
  uint16_t fan_i; /* FAN_ISENSE in counts */
} sim;

void fake_chip_adc(uint16_t raw[HAL_ADC_COUNT]) {
  raw[HAL_ADC_PUMP_I] = counts(pump_powered() && chip.pump_duty ? 1.0 * 0.45 : 0); /* a 1 A stroke */
  raw[HAL_ADC_FAN_I] = sim.fan_i;
  raw[HAL_ADC_CO] = sim.co_adc >= 0 ? (uint16_t) sim.co_adc : co_sensor_adc(sim.co_ratio, chip.co_heater);
}
uint8_t hal_glow_period(hal_glow_sample *g) {
  if (sim.tim3_stopped || (int32_t) (chip.now - chip.glow_next_ms) < 0)
    return 0;
  chip.glow_next_ms += 5;
  g->pulse_i = counts(sim.glow_pulse_a * 0.009);
  /* GLOW_VSENSE's 142 us filter starts at the supply and has gone 55 % of the way to the plug's
   * voltage when the pulse reading is picked. */
  g->pulse_v = sim.glow_pulse_v > 0 ? counts((sim.glow_pulse_v + 0.445 * (chip.vin - sim.glow_pulse_v)) / 19.0) : 0;
  g->gap_i = counts(sim.glow_gap_a * 0.009);
  g->gap_vin = vin_counts(chip.vin);
  g->gap_v = counts(chip.vin / 19.0);
  return 1;
}
void hal_uart_write(const uint8_t *d, size_t n) {
  if (sim.tx_len + n <= sizeof(sim.tx)) {
    memcpy(sim.tx + sim.tx_len, d, n);
    sim.tx_len += n;
  }
}

static void chip_reset(void) {
  fake_chip_reset(12.6);
  memset(&sim, 0, sizeof(sim));
  sim.co_ratio = 1000;
  sim.co_adc = -1;
}

static void run(board *b, uint32_t ms) {
  for (uint32_t i = 0; i < ms; i++) {
    chip.now++;
    board_ms(b, chip.now);
    if (chip.pump_duty > 0) {
      sim.stroke_ms++;
      sim.stroke_ms_unguarded += !chip.oc_armed;
    }
  }
}

/* ---------------------------------------------------------------- tests */

static void test_conversions(void) {
  uint16_t cal = hal_vrefint_cal();
  uint16_t v = analog_vdda_mv(counts(VREFINT), cal);
  CHECK(v >= 3290 && v <= 3310);
  /* PWR-5 uses an unclamped reading: 3.8 V reads as 3.8 V, and no conversion reads as the highest. */
  uint16_t over = analog_vdda_check_mv(counts(VREFINT * 3.3 / 3.8), cal);
  CHECK(over >= 3790 && over <= 3810 && analog_vdda_mv(counts(VREFINT * 3.3 / 3.8), cal) == 3600);
  CHECK(analog_vdda_check_mv(0, cal) == 0xFFFFu);
  /* PWR-9: the first board read 8.97 V as raw 716.5 and 30.01 V as raw 2355 (VDDA 3.316 V). */
  uint16_t v1 = analog_vdda_mv(counts(VREFINT * 3.3 / 3.316), cal);
  uint16_t vin = analog_vin_cv(717, v1);
  CHECK(vin >= 888 && vin <= 906);
  vin = analog_vin_cv(2355, v1);
  CHECK(vin >= 2971 && vin <= 3031);
  uint16_t gv = analog_div19_cv(counts(12.6 / 19.0), v);
  CHECK(gv >= 1250 && gv <= 1270);
  uint16_t ga = analog_glow_ca(counts(10.0 * 0.009), v); /* 10 A */
  CHECK(ga >= 990 && ga <= 1010);
  uint16_t pa = analog_pump_ma(counts(2.0 * 0.45), v); /* 2 A */
  CHECK(pa >= 1990 && pa <= 2010);
  uint16_t fa = analog_fan_ma(counts(1.5 * 0.015), v); /* 1.5 A x duty */
  CHECK(fa >= 1450 && fa <= 1550);
  /* The heat-exchanger thermistor. */
  /* OVH-9: the first board read 47 kOhm (26.4 C) as raw 4035 and 200 Ohm (238 C) as raw 1224. */
  int16_t t25 = analog_hx_c10(4035), t238 = analog_hx_c10(1224);
  CHECK(t25 >= 210 && t25 <= 310);
  CHECK(t238 >= 2330 && t238 <= 2430);
  /* OVH-6: the first board's open input averaged raw 4069; colder than -30 C is open. */
  CHECK(analog_hx_c10(4069) == ANALOG_UNKNOWN_TEMP);
  CHECK(analog_hx_c10(4062) != ANALOG_UNKNOWN_TEMP);
  CHECK(analog_hx_c10(50) == 3500);                  /* shorted or very hot: reads hot */
  /* "Exchanger sensor resistance": a 100 k or a 20 k sensor reads its own temperature. Counts from
   * the B-equation with the scan correction: 100 k at 200 C reads 2500, 20 k at 250 C reads 520. */
  int16_t k100 = analog_hx_c10_x32(2500u * 32u, 100), k20 = analog_hx_c10_x32(520u * 32u, 20);
  CHECK(k100 >= 1980 && k100 <= 2020 && k20 >= 2480 && k20 <= 2520);
  CHECK(analog_hx_c10_x32(4069u * 32u, 100) == ANALOG_UNKNOWN_TEMP); /* open stays open */
  /* The board thermistor. */
  int16_t b25 = analog_board_c10(2048);
  CHECK(b25 >= 245 && b25 <= 255);
  CHECK(analog_board_c10(4090) == ANALOG_UNKNOWN_TEMP); /* below -40 C: a sensor fault */
  CHECK(analog_board_c10(100) == ANALOG_UNKNOWN_TEMP);  /* above 125 C */
}

/* PMP-7's threshold in ADC counts: 3.3 A at 0.45 V/A, against the measured VDDA. */
static void test_pump_oc_threshold(void) {
  uint16_t t = analog_pump_oc_raw(3300, 3300);
  CHECK(t == 1842); /* 1.485 V of 3.3 V */
  uint16_t back = analog_pump_ma(t, 3300);
  CHECK(back >= 3290 && back <= 3300);
  CHECK(analog_pump_oc_raw(3300, 3170) == 1918); /* a low rail: more counts for the same current */
  CHECK(analog_pump_oc_raw(3300, 3460) == 1757);
  CHECK(analog_pump_oc_raw(3300, 0) == 1842);    /* no VDDA yet: the nominal rail */
  CHECK(analog_pump_oc_raw(9000, 3300) == 4094); /* never above full scale: saturation trips */
}

/* Runs the overcurrent filter on a train of PUMP_ISENSE conversions, one every scan_us, with an
 * excess of dur_us at a phase. Returns the time from the start of the excess to the cut, or -1 if
 * there is no cut. */
static int oc_train(uint16_t dur_us, uint16_t phase_us, uint16_t scan_us, uint8_t need) {
  pump_oc f;
  pump_oc_arm(&f, need);
  int cut_at = -1;
  const uint32_t start = 500u + phase_us;
  for (uint32_t t = 0; t < 3000; t += scan_us) {
    int above = t >= start && t < start + dur_us;
    int high = above, low = !above && pump_oc_listening(&f);
    if ((high || low) && pump_oc_event(&f, high, low)) {
      CHECK(cut_at < 0); /* once */
      cut_at = (int) (t - start);
    }
  }
  return cut_at;
}

static void test_pump_oc_filter(void) {
  CHECK(pump_oc_need(50, 20) == 2);
  CHECK(pump_oc_need(60, 20) == 3);
  CHECK(pump_oc_need(50, 10) == 5);
  CHECK(pump_oc_need(10, 20) == 1);
  CHECK(pump_oc_need(0, 20) == 1);
  CHECK(pump_oc_need(50, 0) == 1);
  /* Every phase of the scan against the excess. The filter always cuts an excess longer than 50 us,
   * within two scans of its start. It never cuts one shorter than one scan. */
  const uint16_t scan = 20;
  uint8_t need = pump_oc_need(50, scan);
  for (uint16_t ph = 0; ph < scan; ph++) {
    int c51 = oc_train(51, ph, scan, need), c1000 = oc_train(1000, ph, scan, need);
    CHECK(c51 >= 0 && c51 <= 2 * scan);
    CHECK(c1000 >= 0 && c1000 <= 2 * scan);
    CHECK(oc_train(19, ph, scan, need) < 0);
    CHECK(oc_train(0, ph, scan, need) < 0);
  }
  /* Single conversions above it, never two in a row: glitches, no cut. */
  pump_oc f;
  pump_oc_arm(&f, need);
  int cuts = 0;
  for (int k = 0; k < 100; k++) {
    int high = k % 2 == 0, low = !high && pump_oc_listening(&f);
    if (high || low)
      cuts += pump_oc_event(&f, high, low);
  }
  CHECK(cuts == 0);
  /* A late interrupt that sees both flags: the high one counts. */
  pump_oc_arm(&f, need);
  CHECK(pump_oc_event(&f, 1, 0) == 0);
  CHECK(pump_oc_listening(&f));
  CHECK(pump_oc_event(&f, 1, 1) == 1);
  CHECK(f.cut && !pump_oc_listening(&f));
  CHECK(pump_oc_event(&f, 1, 0) == 0); /* latched: reported once */
  pump_oc_arm(&f, need);               /* the next stroke starts clean */
  CHECK(!f.cut && f.above == 0);
  /* A low reading changes nothing while the filter does not count. */
  CHECK(pump_oc_event(&f, 0, 1) == 0 && f.above == 0);
}

static void test_schedule_and_watchdog(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE); /* the tripped power-up latch is not an overheat */
  run(&b, 1000);
  CHECK(b.loops == 100);
  CHECK(chip.iwdg_refreshes == 100); /* WDG-16: from the loop pass only */
  CHECK(b.s.chk.power_up_done);
  CHECK(b.s.power_up_failed == 0);   /* through the real interlock lines of the fake chip */
  CHECK(chip.latch_armed && b.s.latch_was_armed);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE);
  CHECK(chip.hb_mode == HAL_HB_STOPPED); /* off: no heartbeat */
  /* OVH-1: a fall of the re-armed latch is a hardware overheat trip, latched. */
  chip.latch_armed = 0;
  run(&b, 20);
  CHECK(b.s.in.overheat_latch && b.s.burn.fault == BURN_FAULT_OVERHEAT && b.s.burn.fault_latched);
  CHECK(b.s.burn.why == BURN_WHY_OVERHEAT_LATCH);
}

static void test_link(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  const uint8_t hello[1] = {LINK_MAJOR};
  chip.rx_len = link_build_request(5, LINK_OP_HELLO, hello, 1, chip.rx);
  run(&b, 2);
  CHECK(sim.tx_len > 7);
  CHECK(sim.tx[0] == LINK_REPLY && link_frame_seq(sim.tx) == 5 && link_frame_op(sim.tx) == LINK_OP_HELLO);
  link_info info;
  CHECK(link_decode_info(link_reply_payload(sim.tx), link_reply_payload_len(sim.tx), &info));
  CHECK(info.kind == LINK_KIND_STM32 && info.reset_reason == LINK_RESET_POWER_ON);
}

/* An ESP32 on the UART: HELLO once, then a POLL every 50 ms (the dead-man needs it). */
static void esp32_polls(board *bd, uint32_t ms) {
  static uint8_t seq = 1;
  for (uint32_t t = 0; t < ms; t += 50) {
    chip.rx_len = chip.rx_pos = 0;
    if (bd->s.client_major == 0) {
      const uint8_t hello[1] = {LINK_MAJOR};
      chip.rx_len = link_build_request(seq++, LINK_OP_HELLO, hello, 1, chip.rx);
    }
    link_desired w = {1, LINK_MODE_HEAT, 50, 0, 0, 0}; /* one start number, never a new one */
    uint8_t p[LINK_DESIRED_SIZE];
    link_encode_desired(&w, p);
    chip.rx_len += link_build_request(seq++, LINK_OP_POLL, p, LINK_DESIRED_SIZE, chip.rx + chip.rx_len);
    run(bd, 50);
  }
}

static void test_heartbeat_needs_the_loop(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  esp32_polls(&b, 1000);
  /* Ask the core for the heartbeat (a burn step that needs it), then hang the loop. */
  b.s.burn.step = BURN_STEP_SELF_TEST; /* the fan check before preheat: heartbeat on, no strokes */
  esp32_polls(&b, 100);
  CHECK(hb_ok());
  uint32_t bursts = b.bursts;
  esp32_polls(&b, 50);
  CHECK(b.bursts >= bursts + 5); /* each completed pass re-arms it */
  CHECK(b.s.burn.step == BURN_STEP_SELF_TEST);
  /* The program hangs: nothing calls board_ms after this. The burst runs out by itself. */
  chip.now += 30;
  CHECK(!hb_ok());
}

/* SNAPSHOT over the link: its result, and the record in *r when there is one. */
static uint8_t read_snapshot(board *b, uint8_t which, link_snapshot *r) {
  chip.rx_len = link_build_request(12, LINK_OP_SNAPSHOT, &which, 1, chip.rx);
  chip.rx_pos = 0;
  sim.tx_len = 0;
  run(b, 2);
  CHECK(sim.tx_len >= 7);
  if (link_reply_result(sim.tx) == LINK_OK)
    CHECK(link_decode_snapshot(link_reply_payload(sim.tx), link_reply_payload_len(sim.tx), r));
  return link_reply_result(sim.tx);
}

/* PMP-7 through the board: the board arms the watchdog for every stroke, with the threshold in
 * counts. A cut that the chip reports latches the pump fault and stops the heartbeat. */
static void test_pump_overcurrent(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  esp32_polls(&b, 1000);
  CHECK(!chip.oc_armed && sim.stroke_ms == 0);
  b.s.burn.step = BURN_STEP_PRIMING; /* strokes at once, no start sequence */
  b.s.burn.step_ms = chip.now;
  esp32_polls(&b, 500);
  CHECK(sim.stroke_ms >= 38);
  CHECK(sim.stroke_ms_unguarded == 0);
  CHECK(chip.oc_threshold >= 1835 && chip.oc_threshold <= 1850); /* 3.3 A at 0.45 V/A, 3.3 V */
  CHECK(chip.oc_hold_us == 50);
  CHECK(b.s.pump.fault == PUMP_FAULT_NONE);
  /* Wait for a stroke, then the watchdog's interrupt cuts it. */
  for (int k = 0; k < 200 && chip.pump_duty == 0; k++)
    run(&b, 1);
  CHECK(chip.pump_duty > 0 && chip.oc_armed);
  chip.oc_report = 1;
  run(&b, 1);
  CHECK(b.s.pump.fault == PUMP_FAULT_OVERCURRENT);
  CHECK(chip.pump_duty == 0 && !chip.oc_armed);
  CHECK(chip.hb_mode == HAL_HB_STOPPED);
  esp32_polls(&b, 100);
  CHECK(chip.hb_mode == HAL_HB_STOPPED && chip.pump_duty == 0); /* latched */
  CHECK(b.s.pump.fault == PUMP_FAULT_OVERCURRENT);
  /* LNK-13: the latch left its snapshot; no self-test failed. */
  link_snapshot r;
  CHECK_EQ(read_snapshot(&b, LINK_SNAPSHOT_RUN, &r), LINK_OK);
  CHECK(r.kind == LINK_SNAP_RUN_FAULT && r.code == BURN_FAULT_PUMP && r.why == BURN_WHY_PUMP_STAGE);
  CHECK(r.failed == PUMP_FAULT_OVERCURRENT && r.log_seq == faultlog_newest_seq(&b.s.log) && r.log_seq != 0);
  CHECK(r.vdda_mv >= 3250 && r.vdda_mv <= 3350 && r.adc[LINK_SNAP_ADC - 2] > 1400); /* VREFINT */
  CHECK(r.vin > 700 && r.uptime_ms > 1500);
  CHECK_EQ(read_snapshot(&b, LINK_SNAPSHOT_TEST, &r), LINK_OUT_OF_RANGE);
  CHECK_EQ(read_snapshot(&b, 2, &r), LINK_OUT_OF_RANGE);

  /* A cut that the chip reports during a self-test (no stroke steps then) also latches at once. */
  chip_reset();
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 5);
  CHECK(checks_busy(&b.s.chk) && b.s.pump.fault == PUMP_FAULT_NONE);
  chip.oc_report = 1;
  run(&b, 1);
  CHECK(checks_busy(&b.s.chk) && b.s.pump.fault == PUMP_FAULT_OVERCURRENT);
}

/* LNK-13: an open pump coil fails the power-up test in its last stage. The snapshot shows the
 * pump's + wire at the supply (the high side up) with the heartbeat running and the pulse sent. */
static void test_self_test_snapshot(void) {
  chip_reset();
  chip.pump_open = 1;
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  link_snapshot r;
  CHECK_EQ(read_snapshot(&b, LINK_SNAPSHOT_TEST, &r), LINK_OUT_OF_RANGE); /* the test still runs */
  run(&b, 3000);
  CHECK(b.s.power_up_failed & CHECK_FAIL_PUMP_NO_CURRENT);
  CHECK_EQ(read_snapshot(&b, LINK_SNAPSHOT_TEST, &r), LINK_OK);
  CHECK(r.kind == LINK_SNAP_POWER_UP && r.step == 7 && r.failed == b.s.power_up_failed && r.code == 0);
  CHECK(r.lines & LINK_SNAP_OVERHEAT_N);
  CHECK(r.lines & LINK_SNAP_PUMP_HS_FLT_N);
  CHECK_EQ((r.lines >> LINK_SNAP_HB_SHIFT) & 3u, CHECKS_HB_RUNNING);
  CHECK(r.lines & LINK_SNAP_PUMP_CMD);
  CHECK(r.hb_ms >= PUMP_HS_ARM_MS && r.pump_peak_ma < 100);
  CHECK(r.adc[HAL_ADC_PUMP_V] > 700); /* 12.6 V / 19 */
  CHECK(r.uptime_ms > 500 && r.uptime_ms < 3000);
  CHECK_EQ(read_snapshot(&b, LINK_SNAPSHOT_RUN, &r), LINK_OUT_OF_RANGE);
}

/* U6: the pump's + side reads high while the heartbeat is stopped (a shorted high side). The
 * pre-start test of a heat start finds it: the start ends in a pump fault, and the glow never
 * switches on. */
static void test_pre_start_fails(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 125000); /* the power-up test, and the glow budget after power-on */
  CHECK(b.s.power_up_failed == 0);
  esp32_polls(&b, 100); /* the MCU sees start number 1 */
  chip.pump_hs_short = 1;
  int glow_on = 0;
  for (int i = 0; i < 40; i++) {
    link_desired w = {2, LINK_MODE_HEAT, 50, 0, 0, 0}; /* a new start number: the start */
    uint8_t p[LINK_DESIRED_SIZE];
    link_encode_desired(&w, p);
    chip.rx_len = link_build_request((uint8_t) (40 + i), LINK_OP_POLL, p, LINK_DESIRED_SIZE, chip.rx);
    chip.rx_pos = 0;
    for (int k = 0; k < 50; k++) {
      run(&b, 1);
      glow_on |= chip.glow_en || chip.glow_us > 0;
    }
  }
  CHECK(b.s.start_result == LINK_OK);
  CHECK(!glow_on && sim.stroke_ms == 0);
  CHECK(b.s.burn.fault == BURN_FAULT_PUMP && b.s.burn.fault_latched && b.s.burn.step == BURN_STEP_OFF);
  CHECK(b.s.chk.failed & CHECK_FAIL_PUMP_HS_SHORT);
}

/* GLW-6 through the board: the planner steps once per glow period, on the readings of the timer.
 * If the periods of the timer stop, the planner still steps every 10 ms, so GLOW_EN still follows
 * the burn. */
static void test_glow_periods(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 1000);
  uint32_t n = chip.glow_cmds;
  run(&b, 1000);
  CHECK(chip.glow_cmds - n == 200);
  sim.tim3_stopped = 1;
  n = chip.glow_cmds;
  run(&b, 1000);
  CHECK(chip.glow_cmds - n >= 99 && chip.glow_cmds - n <= 101);
  sim.tim3_stopped = 0;
  chip.glow_next_ms = chip.now + 1;
  run(&b, 10);
  /* The in-pulse reading reaches the planner for the pulse it planned. */
  sim.glow_pulse_a = 40.0;
  sim.glow_pulse_v = 10.5;
  b.s.glow.last_width_us = 150; /* as if a probe went out this period */
  run(&b, 5);
  CHECK(b.s.glow.i_ca >= 3950 && b.s.glow.i_ca <= 4050);
  /* Detail shows the in-pulse readings, whatever the phase of the 10 ms pass. */
  run(&b, 10);
  CHECK(b.s.detail.glow_a >= 3950 && b.s.detail.glow_a <= 4050);
  CHECK(b.s.detail.glow_v >= 1030 && b.s.detail.glow_v <= 1070);
  /* Current in the gap with the high side on: the low side is stuck on (GLW-6). */
  sim.glow_gap_a = 10.0;
  b.s.glow.on = 1;
  run(&b, 5);
  CHECK(b.s.glow.fault == GLOW_FAULT_STUCK_LOW_SIDE);
}

static void test_flash_only_when_off(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 1000);
  b.s.burn.step = BURN_STEP_RUNNING; /* the heater runs */
  b.s.params.save_pending = 1;
  run(&b, 100);
  CHECK(chip.flash_writes == 0);
  b.s.burn.step = BURN_STEP_OFF;
  run(&b, 20);
  CHECK(chip.flash_writes == 1 && !b.s.params.save_pending);
  /* The next reset loads it. */
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(memcmp(&b2.s.burn.p, &b.s.params.live, sizeof(burn_params)) == 0);
}

/* ---------------------------------------------------------------- the CO alarm */

/* The DETAIL record over the UART, as the ESP32 would read it. */
static link_detail read_detail(board *b) {
  link_detail d;
  memset(&d, 0, sizeof(d));
  chip.rx_len = link_build_request(9, LINK_OP_DETAIL, NULL, 0, chip.rx);
  chip.rx_pos = 0;
  sim.tx_len = 0;
  run(b, 2);
  CHECK(link_decode_detail(link_reply_payload(sim.tx), link_reply_payload_len(sim.tx), &d));
  return d;
}

/* The status over the link (a POLL that asks for nothing new: the heater off). */
static link_status read_status(board *b) {
  link_status st;
  memset(&st, 0, sizeof(st));
  link_desired w = {1, LINK_MODE_OFF, 0, 0, 0, 0};
  uint8_t p[LINK_DESIRED_SIZE];
  link_encode_desired(&w, p);
  chip.rx_len = link_build_request(10, LINK_OP_POLL, p, LINK_DESIRED_SIZE, chip.rx);
  chip.rx_pos = 0;
  sim.tx_len = 0;
  run(b, 2);
  CHECK(link_decode_status(link_reply_payload(sim.tx), link_reply_payload_len(sim.tx), &st));
  return st;
}

/* FAULT_RESET over the link: its result. */
static uint8_t fault_reset(board *b) {
  chip.rx_len = link_build_request(11, LINK_OP_FAULT_RESET, NULL, 0, chip.rx);
  chip.rx_pos = 0;
  sim.tx_len = 0;
  run(b, 2);
  CHECK(sim.tx_len >= 7);
  return link_reply_result(sim.tx);
}

/* PWR-5 through the board: the board reads VDDA from VREFINT every millisecond. While the rail
 * still rises after the reset, the board holds everything off and latches nothing. After that,
 * VDDA out of 3.0-3.6 V for 10 ms drops every enable and the heartbeat at once. It also latches a
 * fault that the link reports. A fault reset clears it only when VDDA is back. A short dip does
 * nothing. */
static void test_vdda(void) {
  chip_reset();
  chip.vdda = 2.4; /* the 3.3 V converter is still on its way up */
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 200);
  CHECK(!b.s.power_up_started && chip.hb_mode == HAL_HB_STOPPED && !chip.latch_level);
  CHECK(b.s.mon.fault == MONITOR_OK && b.s.burn.fault == BURN_FAULT_NONE);
  chip.vdda = 3.3;
  run(&b, 1000);
  CHECK(b.s.chk.power_up_done && b.s.power_up_failed == 0 && b.s.burn.fault == BURN_FAULT_NONE);

  /* Priming: strokes and the heartbeat. A 6 ms excursion either way changes nothing. */
  esp32_polls(&b, 200);
  b.s.burn.step = BURN_STEP_PRIMING;
  b.s.burn.step_ms = chip.now;
  esp32_polls(&b, 200);
  CHECK(hb_ok());
  chip.vdda = 3.7;
  run(&b, 6);
  chip.vdda = 3.3;
  run(&b, 1);
  chip.vdda = 2.9;
  run(&b, 6);
  chip.vdda = 3.3;
  esp32_polls(&b, 100);
  CHECK(b.s.mon.fault == MONITOR_OK && b.s.burn.step == BURN_STEP_PRIMING && hb_ok());
  /* 3.7 V for 11 ms: every enable off at once, then the latched fault. */
  for (int k = 0; k < 200 && chip.pump_duty == 0; k++)
    run(&b, 1); /* in a stroke */
  CHECK(chip.pump_duty > 0);
  chip.vdda = 3.7;
  run(&b, 11);
  CHECK(b.s.mon.fault == MONITOR_VDDA_HIGH);
  CHECK(chip.hb_mode == HAL_HB_STOPPED && chip.pump_duty == 0 && !chip.glow_en && !chip.latch_level);
  run(&b, 10);
  CHECK(b.s.burn.fault == BURN_FAULT_MCU && b.s.burn.why == BURN_WHY_VDDA_HIGH && b.s.burn.fault_latched);
  CHECK(b.s.burn.step == BURN_STEP_OFF);
  link_status st = read_status(&b);
  CHECK(st.fault == BURN_FAULT_MCU && st.fault_detail == BURN_WHY_VDDA_HIGH);
  CHECK(st.flags & LINK_STATUS_FAULT_LATCHED);
  link_detail d = read_detail(&b);
  CHECK(d.vdda_mv >= 3590); /* the clamped value that the conversions use */
  /* VDDA still over: the board refuses a fault reset. Back in the window, a reset clears it. */
  CHECK(fault_reset(&b) == LINK_REFUSED);
  chip.vdda = 3.3;
  run(&b, 20);
  CHECK(b.s.mon.fault == MONITOR_VDDA_HIGH && chip.hb_mode == HAL_HB_STOPPED); /* latched */
  CHECK(fault_reset(&b) == LINK_OK);
  run(&b, 20);
  CHECK(b.s.mon.fault == MONITOR_OK && b.s.burn.fault == BURN_FAULT_NONE && !b.s.burn.fault_latched);

  /* GLOW_EN drops in the millisecond VDDA latches, not at the next glow period. */
  sim.tim3_stopped = 1; /* the planner steps every 10 ms only */
  chip.vdda = 3.65;
  for (int k = 0; k < 20 && b.s.mon.fault == MONITOR_OK; k++) {
    if (b.s.mon.vdda_bad.on && chip.now - b.s.mon.vdda_bad.since_ms == 9) {
      b.glow_en_planner = 1; /* the planner's last step had the plug on, ... */
      b.last_glow_ms = chip.now; /* ... and its next is 10 ms away */
    }
    run(&b, 1);
  }
  CHECK(b.s.mon.fault == MONITOR_VDDA_HIGH && !chip.glow_en && chip.glow_us == 0);
  sim.tim3_stopped = 0;
  chip.vdda = 3.3;
  run(&b, 10);
  CHECK(fault_reset(&b) == LINK_OK);

  /* Below 3.0 V with the heater off: the fault latches as well. */
  chip.vdda = 2.95;
  run(&b, 30);
  CHECK(b.s.burn.fault == BURN_FAULT_MCU && b.s.burn.why == BURN_WHY_VDDA_LOW && b.s.burn.fault_latched);

  /* A rail that never comes up: a fault half a second after the reset. */
  chip_reset();
  chip.vdda = 2.6;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 600);
  CHECK(b.s.burn.fault == BURN_FAULT_MCU && b.s.burn.why == BURN_WHY_VDDA_LOW && !b.s.power_up_started);
  CHECK(chip.hb_mode == HAL_HB_STOPPED);
}

/* GLW-1 through the board: once a second, the board compares the tick with the second clock of the
 * driver. A clock 30 % apart latches a fault that ends the run, and the link reports it. A 10 %
 * difference is inside the spread of the LSI and does nothing. */
static void test_tick_check(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  chip.clock_permille = 900;
  esp32_polls(&b, 5000);
  CHECK(b.s.mon.tick_checks >= 4 && b.s.mon.fault == MONITOR_OK && b.s.burn.fault == BURN_FAULT_NONE);
  CHECK(b.s.mon.tick_permille >= 890 && b.s.mon.tick_permille <= 910);
  chip.clock_permille = 700;
  esp32_polls(&b, 2100);
  CHECK(b.s.burn.fault == BURN_FAULT_MCU && b.s.burn.why == BURN_WHY_TICK && b.s.burn.fault_latched);
  link_status st = read_status(&b);
  CHECK(st.fault == BURN_FAULT_MCU && st.fault_detail == BURN_WHY_TICK);
  CHECK(fault_reset(&b) == LINK_REFUSED);
  chip.clock_permille = 1000;
  run(&b, 2100);
  CHECK(fault_reset(&b) == LINK_OK);
  CHECK(!b.s.burn.fault_latched && b.s.mon.fault == MONITOR_OK);
}

/* FAN-6 with the sense line's offset: the first board read 19 counts (15 mV, 1.0 A) with no fan. */
/* OVH-14: the first board's open input, single samples from 4053 (about 6 C) to 4085, mean 4069. Once the
 * 1 s mean holds only open scans, it reads open at every pass. */
static void test_ntc_mean(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 100);
  CHECK(b.s.in.hx_c10 > 200);
  int warm = 0;
  const unsigned full = BOARD_MEAN_N * (BOARD_SLOW_N + 1u);
  for (unsigned i = 0; i < full + 500u; i++) {
    chip.ntc_raw = i % 2 ? 4053 : 4085;
    run(&b, 1);
    warm += i >= full && b.s.in.hx_c10 != ANALOG_UNKNOWN_TEMP;
  }
  CHECK(warm == 0);
}

/* OVH-14: the first board read the exchanger at about 8 C with a spread of 5 counts on the 32-scan mean.
 * Scans spread +/-8 counts (5 counts sd, as the first board's spread gives) read within half a count (0.6 K)
 * of their centre. */
static void test_ntc_noise(void) {
  chip_reset();
  chip.ntc_raw = 4053;
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  const int16_t want = analog_hx_c10(4053);
  uint32_t r = 12345;
  int16_t lo = 32767, hi = -32768;
  for (unsigned i = 0; i < 6000; i++) {
    r = r * 1103515245u + 12345u;
    chip.ntc_raw = (uint16_t) (4053 - 8 + (int) ((r >> 16) % 17u));
    run(&b, 1);
    if (i >= 2000) {
      lo = b.s.in.hx_c10 < lo ? b.s.in.hx_c10 : lo;
      hi = b.s.in.hx_c10 > hi ? b.s.in.hx_c10 : hi;
    }
  }
  CHECK(lo >= want - 6 && hi <= want + 6);
}

/* OVH-6, OVH-14: a sensor that opens while hot reads open within 1.1 s (the first board's open mean). */
static void test_ntc_open_delay(void) {
  chip_reset();
  chip.ntc_raw = 2000; /* about 190 C */
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 100);
  CHECK(b.s.in.hx_c10 > 1800);
  chip.ntc_raw = 4069;
  unsigned ms = 0;
  while (b.s.in.hx_c10 != ANALOG_UNKNOWN_TEMP && ms < 2000)
    run(&b, 1), ms++;
  CHECK(ms > 1000 && ms <= 1100);
}

static void test_fan_zero(void) {
  chip_reset();
  sim.fan_i = 19;
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 2000);
  CHECK(b.s.fan.fault == FAN_FAULT_NONE && b.fan_zero == 19);
  sim.fan_i = 120; /* the switch stuck on, the rotor held: about 6 A */
  run(&b, 300);
  CHECK(b.s.fan.fault == FAN_FAULT_STUCK_ON);
  /* Stuck on from power-up: the zero stops at its limit, and the rest is current. */
  chip_reset();
  sim.fan_i = 120;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 300);
  CHECK(b.s.fan.fault == FAN_FAULT_STUCK_ON && b.fan_zero == BOARD_FAN_ZERO_MAX_RAW);
}

/* The Detail record over the link: the plug's current and voltage in its pulse, and the fan current
 * above its zero (0.01 A). */
static void test_detail_currents(void) {
  chip_reset();
  sim.fan_i = 19;
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 2000);
  CHECK(b.fan_zero == 19);
  sim.fan_i = 19 + 60; /* 48 mV: about 3.2 A */
  sim.glow_pulse_a = 40.0;
  sim.glow_pulse_v = 10.5;
  chip.glow_next_ms = chip.now + 1;
  run(&b, 10);
  b.s.glow.last_width_us = 150; /* as if a probe went out this period */
  run(&b, 15);
  link_detail d = read_detail(&b);
  CHECK(d.glow_a >= 3950 && d.glow_a <= 4050);
  CHECK(d.glow_v >= 1030 && d.glow_v <= 1070);
  uint16_t fan_a = (uint16_t) (analog_fan_ma((uint16_t) (sim.fan_i - b.fan_zero), b.vdda_mv) / 10u);
  CHECK(d.fan_a + 6 >= fan_a && d.fan_a <= fan_a + 6 && d.fan_a > 280 && d.fan_a < 340);
  /* No pulse for a second: the plug's readings go back to 0. */
  sim.glow_pulse_a = 0;
  sim.glow_pulse_v = 0;
  run(&b, 1100);
  d = read_detail(&b);
  CHECK(d.glow_a == 0 && d.glow_v == 0);
}

static void test_co_heater_and_alarm(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(chip.co_heater == 1); /* CO-5: heated from power-up */
  /* Warm-up (CO-5): the board ignores a high reading in the first 3 minutes. */
  sim.co_ratio = 8;
  run(&b, 170000);
  CHECK(b.s.co.state == CO_WARMING_UP && !b.s.co.alarm);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE);
  sim.co_ratio = 1000;
  run(&b, 420000);
  CHECK(b.s.co.state == CO_LEARNING && chip.co_heater == 1);
  /* The heater check (CO-4): CO_HEAT_EN off for about 20 s from CO_LEARN_MS on, then on. */
  uint32_t off_ms = 0, first_off = 0;
  for (int i = 0; i < 40000; i++) {
    run(&b, 1);
    if (!chip.co_heater) {
      off_ms++;
      if (first_off == 0)
        first_off = chip.now;
    }
  }
  CHECK(first_off >= 600000 && first_off <= 601100);
  CHECK(off_ms >= 19900 && off_ms <= 21100);
  CHECK(chip.co_heater == 1 && b.s.co.checked && !b.s.co.fault);
  link_detail d = read_detail(&b);
  CHECK(d.co_state == CO_LEARNING);
  CHECK(d.co_check_try == 1 && d.co_check_passed && d.co_check_after < d.co_check_before);
  CHECK(d.co_check_recover == LINK_UNKNOWN_U16); /* 30 s after the heater came back on */
  run(&b, 10 * 60000);
  d = read_detail(&b);
  CHECK(d.co_state == CO_OK && d.co_ppm == 0);
  CHECK(d.co_check_recover * 50u >= d.co_check_before * 49u && d.co_check_recover * 50u <= d.co_check_before * 51u);
  /* About 1200 ppm for 11 s: the alarm, into the sequencer's latched CO fault and the link. */
  sim.co_ratio = 8;
  run(&b, 11000);
  CHECK(b.s.burn.fault == BURN_FAULT_CO && b.s.burn.fault_latched);
  /* CO-10: the shown ppm is the 30 s mean, so it lags the alarm. */
  d = read_detail(&b);
  CHECK(d.co_state == CO_ALARM && d.co_ppm < 1000);
  run(&b, 30000);
  d = read_detail(&b);
  CHECK(d.co_state == CO_ALARM && d.co_ppm >= 1000 && d.co_ppm != LINK_UNKNOWN_U16);
}

static void test_co_sensor_fault(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 655000); /* the sensor checks from CO_LEARN_MS on: the heater check for 20 s, 30 s to recover */
  CHECK(b.s.co.checked && b.s.burn.fault == BURN_FAULT_NONE);
  sim.co_adc = 10; /* open (CO-3): an alert only (CO-2) */
  run(&b, 7000);
  CHECK(b.s.co.fault && b.s.burn.fault == BURN_FAULT_NONE);
  link_detail d = read_detail(&b);
  CHECK(d.co_state == CO_SENSOR_FAULT && d.co_ppm == LINK_UNKNOWN_U16);
}

static void test_co_not_fitted(void) {
  /* CO-1: a saved table with "CO sensor installed" 0. No sensor on the board: no fault, no heater. */
  chip_reset();
  params ps;
  params_init(&ps);
  params_set(&ps, 0x52, 0);
  CHECK(params_apply(&ps, 1, 1) == LINK_OK);
  uint8_t img[PARAMS_IMAGE_MAX];
  size_t n = params_pack(&ps, img, sizeof(img));
  CHECK(hal_flash_write(HAL_PAGE_PARAMS, img, n) == 0);
  sim.co_adc = 0;
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(chip.co_heater == 0);
  run(&b, 200000);
  CHECK(chip.co_heater == 0 && b.s.co.state == CO_NOT_FITTED);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE);
  CHECK(read_detail(&b).co_state == CO_NOT_FITTED);

  /* The same board with the default table: fitted, so it is a sensor fault, never "absent". */
  chip_reset();
  sim.co_adc = 0;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(chip.co_heater == 1);
  run(&b, 200000);
  CHECK(!b.s.co.fault && b.s.co.state == CO_WARMING_UP);
  run(&b, 460000); /* the open check after the 20 s heater check and its 30 s recovery */
  CHECK(b.s.co.fault && b.s.burn.fault == BURN_FAULT_NONE);
}

/* The R0 log's slots in use. */
static unsigned log_slots_used(void) {
  unsigned used = 0;
  for (unsigned i = 0; i < BOARD_CO_LOG_SLOTS; i++)
    if (chip.flash[HAL_PAGE_PLUG][BOARD_CO_LOG_START + i * BOARD_CO_LOG_SLOT] != 0xFF)
      used++;
  return used;
}

static void test_co_r0_in_flash(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  /* The board learns R0 in clean air (CO-7) and writes it at once: one double word, no erase. */
  run(&b, 13 * 60000);
  CHECK(b.s.co.state == CO_LEARNING && chip.flash_programs == 0);
  run(&b, 60000);
  CHECK(b.s.co.state == CO_OK);
  CHECK(chip.flash_programs == 1 && chip.flash_writes == 0 && log_slots_used() == 1);
  uint32_t r0 = b.s.co_r0_saved;
  CHECK(r0 > 290000 && r0 < 310000 && r0 == b.s.co.r0);
  /* A changed R0 an hour on waits while the heater runs. */
  b.s.co_r0_saved = r0 / 2;
  b.s.co_r0_saved_ms = chip.now - 2u * 3600000u;
  link_deadman_feed(&b.s.deadman, chip.now); /* the ESP32 is there: no dead-man stop to log */
  b.s.burn.step = BURN_STEP_RUNNING;
  run(&b, 100);
  CHECK(chip.flash_programs == 1);
  b.s.burn.step = BURN_STEP_OFF;
  run(&b, 20);
  CHECK(chip.flash_programs == 2 && log_slots_used() == 2 && b.s.co_r0_saved == r0);

  /* A reset: R0 comes back, so the alarm is OK directly after the warm-up and the check. */
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b2.s.co_r0_saved == r0 && b2.s.co.r0 == r0);
  run(&b2, 3 * 60000 + 8000);
  CHECK(b2.s.co.state == CO_OK);

  /* A rewrite of the plug record erases the page, and R0 goes back in. */
  b2.s.plug.rec.verified_v = 12;
  b2.s.plug.save_pending = 1;
  run(&b2, 20);
  CHECK(chip.flash_writes == 1 && log_slots_used() == 1 && chip.flash_bad_programs == 0);
  board b3;
  board_init(&b3, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b3.s.co_r0_saved == r0 && b3.s.plug.rec.verified_v == 12);

  /* A full log: the next R0 erases the page, keeps the plug record and starts the log again. */
  uint8_t e[BOARD_CO_LOG_SLOT];
  memcpy(e, chip.flash[HAL_PAGE_PLUG] + BOARD_CO_LOG_START, sizeof(e));
  for (unsigned i = 1; i < BOARD_CO_LOG_SLOTS; i++)
    CHECK(hal_flash_program(HAL_PAGE_PLUG, (uint16_t) (BOARD_CO_LOG_START + i * BOARD_CO_LOG_SLOT), e,
                            sizeof(e)) == 0);
  board b4;
  board_init(&b4, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b4.co_log_next == BOARD_CO_LOG_SLOTS && b4.s.co_r0_saved == r0);
  uint32_t writes = chip.flash_writes;
  safety_co_r0_saved(&b4.s, 0); /* as if nothing is saved: the board writes the next learnt R0 */
  run(&b4, 3 * 60000 + 8000);
  CHECK(b4.s.co.state == CO_OK);
  run(&b4, 20);
  CHECK(chip.flash_writes == writes + 1 && log_slots_used() == 1 && chip.flash_bad_programs == 0);
  board b5;
  board_init(&b5, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b5.s.co_r0_saved == b4.s.co.r0 && b5.s.plug.rec.verified_v == 12 && b5.co_log_next == 1);

  /* The board skips a torn slot (the power failed during the write). */
  chip.flash[HAL_PAGE_PLUG][BOARD_CO_LOG_START + BOARD_CO_LOG_SLOT] = 0x00;
  board b6;
  board_init(&b6, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b6.s.co_r0_saved == b4.s.co.r0 && b6.co_log_next == 2);
}

/* A double ECC error in a saved page (a power loss tore a write). The NMI handler records the page
 * and does not reset in a loop. The board takes the defaults and rewrites the page. */
static void test_flash_ecc_error(void) {
  /* The NMI's decision from FLASH_ECCR: ECCD set, main flash, double word in page 30 or 31. */
  const uint32_t ECCD = 1u << 31, SYSF = 1u << 20;
  CHECK(hal_ecc_saved_page(ECCD | (30u * 2048u / 8u)) == HAL_PAGE_PARAMS);
  CHECK(hal_ecc_saved_page(ECCD | (31u * 2048u / 8u + 255u)) == HAL_PAGE_PLUG);
  CHECK(hal_ecc_saved_page(ECCD | (30u * 2048u / 8u - 1u)) == -1); /* the program: watchdog */
  CHECK(hal_ecc_saved_page(ECCD | SYSF | (30u * 2048u / 8u)) == -1); /* system memory */
  CHECK(hal_ecc_saved_page(30u * 2048u / 8u) == -1);                /* not a double error */

  /* Saved pages: a table (fan max 5000, CO not fitted), a plug record and an R0. */
  chip_reset();
  params ps;
  params_init(&ps);
  params_set(&ps, 0x11, 5000);
  params_set(&ps, 0x52, 0);
  CHECK(params_apply(&ps, 1, 1) == LINK_OK);
  uint8_t img[PARAMS_IMAGE_MAX];
  size_t n = params_pack(&ps, img, sizeof(img));
  CHECK(hal_flash_write(HAL_PAGE_PARAMS, img, n) == 0);
  plug pl;
  plug_params pp;
  plug_params_default(&pp);
  plug_init(&pl, &pp, 0);
  pl.rec.verified_v = 12;
  n = plug_pack(&pl, img, sizeof(img));
  CHECK(hal_flash_write(HAL_PAGE_PLUG, img, n) == 0);
  const uint8_t slot[8] = {'R', '0', 0xE0, 0x93, 0x04, 0x00, 0, 0}; /* 300000; the CRC goes in below */
  uint8_t e[8];
  memcpy(e, slot, 8);
  uint16_t crc = link_crc16(e, 6);
  e[6] = (uint8_t) crc, e[7] = (uint8_t) (crc >> 8);
  CHECK(hal_flash_program(HAL_PAGE_PLUG, BOARD_CO_LOG_START, e, 8) == 0);
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b.s.burn.p.fan_max_rpm == 5000 && b.s.plug.rec.verified_v == 12 && b.s.co_r0_saved == 300000);

  /* From here, both pages read with an ECC error: the defaults, nothing kept, no reset loop. */
  chip.ecc_bad[HAL_PAGE_PARAMS] = chip.ecc_bad[HAL_PAGE_PLUG] = 1;
  uint32_t writes = chip.flash_writes;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b.s.burn.p.fan_max_rpm == 4800 && b.s.burn.p.co_fitted == 1);
  CHECK(b.s.plug.rec.verified_v == 0 && b.s.co_r0_saved == 0 && b.s.co.r0 == 0);
  /* The next pass with the heater off erases and rewrites both. */
  run(&b, 20);
  CHECK(chip.flash_writes == writes + 2 && chip.unreadable == 0);
  CHECK(!chip.ecc_bad[0] && !chip.ecc_bad[1] && log_slots_used() == 0);
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b2.s.burn.p.fan_max_rpm == 4800 && b2.s.plug.rec.verified_v == 0 && chip.unreadable == 0);
}

/* ---------------------------------------------------------------- the fault log in flash */

/* The fault log's slots in use in page 30. */
static unsigned fault_slots_used(void) {
  unsigned used = 0;
  for (unsigned i = 0; i < BOARD_FAULT_LOG_SLOTS; i++) {
    const uint8_t *e = chip.flash[HAL_PAGE_PARAMS] + BOARD_FAULT_LOG_START + i * FAULTLOG_SLOT;
    for (unsigned k = 0; k < FAULTLOG_SLOT; k++)
      if (e[k] != 0xFF) {
        used++;
        break;
      }
  }
  return used;
}

/* Notes an entry in the core as a pass does (a flame-out in the running step). */
static void note_fault(board *b, uint8_t fault) {
  burn_inputs in = b->s.in;
  faultlog_note(&b->s.log, b->now, 0, 0, BURN_STEP_OFF, &in);
  faultlog_note(&b->s.log, b->now, fault, BURN_WHY_FLAME_LOST, BURN_STEP_RUNNING, &in);
}

static void test_fault_log_flash(void) {
  chip_reset();
  /* A cold power-up: nothing to log, nothing written (DESIGN.md). */
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 50);
  CHECK(b.s.log.count == 0 && chip.flash_programs == 0 && chip.flash_writes == 0);
  /* A watchdog reset: the first pass with the heater off writes its entry in one slot, no erase. */
  board_init(&b, chip.now, LINK_RESET_WATCHDOG, 0);
  CHECK(b.s.log.count == 1 && b.s.log.unsaved == 1);
  run(&b, 20);
  CHECK(chip.flash_programs == 1 && chip.flash_writes == 0 && fault_slots_used() == 1 && b.s.log.unsaved == 0);
  CHECK_EQ(b.log_next, 1);
  /* The same reset again: no second slot (a reset loop costs one). */
  board_init(&b, chip.now, LINK_RESET_WATCHDOG, 0);
  run(&b, 20);
  CHECK(chip.flash_programs == 1 && b.s.log.count == 1 && faultlog_newest_seq(&b.s.log) == 1);

  /* A fault while the heater runs: in RAM (the link reads it) but not in flash until it is off. */
  link_deadman_feed(&b.s.deadman, chip.now); /* the ESP32 is there: no dead-man stop */
  b.s.burn.step = BURN_STEP_RUNNING;
  note_fault(&b, BURN_FAULT_FLAME_OUT);
  run(&b, 100);
  CHECK(chip.flash_programs == 1 && b.s.log.count == 2 && b.s.log.unsaved == 1);
  b.s.burn.step = BURN_STEP_OFF;
  run(&b, 20);
  CHECK(chip.flash_programs == 2 && fault_slots_used() == 2 && b.s.log.unsaved == 0);
  /* A reset loads both, and the numbers go on. */
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b2.s.log.count == 2 && faultlog_newest_seq(&b2.s.log) == 2 && b2.log_next == 2);
  link_fault_entry e[2];
  CHECK_EQ(faultlog_read(&b2.s.log, 0, e, 2), 2);
  CHECK(e[0].kind == LINK_LOG_FAULT && e[0].code == BURN_FAULT_FLAME_OUT && e[0].step == BURN_STEP_RUNNING);
  CHECK(e[1].kind == LINK_LOG_RESET && e[1].code == LINK_RESET_WATCHDOG);

  /* The MCU loses an entry that it did not save before a reset (the heater runs). */
  link_deadman_feed(&b2.s.deadman, chip.now);
  b2.s.burn.step = BURN_STEP_RUNNING;
  note_fault(&b2, BURN_FAULT_SENSOR);
  run(&b2, 20);
  board b3;
  board_init(&b3, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b3.s.log.count == 2 && faultlog_newest_seq(&b3.s.log) == 2);

  /* A torn slot (the power failed between its two double words): the board skips it, and the next
   * slot goes after it. */
  note_fault(&b3, BURN_FAULT_SENSOR);
  run(&b3, 20);
  CHECK(fault_slots_used() == 3);
  memset(chip.flash[HAL_PAGE_PARAMS] + BOARD_FAULT_LOG_START + 2 * FAULTLOG_SLOT + 8, 0xFF, 8);
  board b4;
  board_init(&b4, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b4.s.log.count == 2 && b4.log_next == 3);
  note_fault(&b4, BURN_FAULT_START);
  run(&b4, 20);
  CHECK(b4.log_next == 4 && chip.flash_bad_programs == 0 && b4.s.log.count == 3);

  /* A clear writes one slot (the marker), with no erase. The log is empty after a reset, and the
   * numbers go on. */
  uint32_t writes = chip.flash_writes;
  faultlog_clear(&b4.s.log);
  run(&b4, 20);
  CHECK(chip.flash_writes == writes && b4.log_next == 5 && b4.s.log.count == 0);
  board b5;
  board_init(&b5, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b5.s.log.count == 0 && b5.log_next == 5);
  note_fault(&b5, BURN_FAULT_GLOW);
  CHECK_EQ(faultlog_newest_seq(&b5.s.log), 4);
}

/* Fills the log in page 30 with valid slots, from slot `from` to the end, as earlier boots do. */
static void fill_fault_log(unsigned from) {
  faultlog l;
  faultlog_init(&l, 0);
  burn_inputs in;
  memset(&in, 0, sizeof(in));
  for (unsigned i = from; i < BOARD_FAULT_LOG_SLOTS; i++) {
    faultlog_note(&l, 0, 0, 0, BURN_STEP_OFF, &in);
    faultlog_note(&l, 0, BURN_FAULT_FLAME_OUT, BURN_WHY_FLAME_LOST, BURN_STEP_RUNNING, &in);
    uint8_t slot[FAULTLOG_SLOT];
    faultlog_unsaved_slot(&l, 0, slot);
    faultlog_saved(&l);
    CHECK(hal_flash_program(HAL_PAGE_PARAMS, (uint16_t) (BOARD_FAULT_LOG_START + i * FAULTLOG_SLOT), slot,
                            FAULTLOG_SLOT) == 0);
  }
}

static void test_fault_log_full(void) {
  /* Saved parameters (fan max 5000) and a full log. */
  chip_reset();
  params ps;
  params_init(&ps);
  params_set(&ps, 0x11, 5000);
  CHECK(params_apply(&ps, 1, 1) == LINK_OK);
  uint8_t img[PARAMS_IMAGE_MAX];
  size_t n = params_pack(&ps, img, sizeof(img));
  CHECK(hal_flash_write(HAL_PAGE_PARAMS, img, n) == 0);
  fill_fault_log(0);
  uint8_t before[BOARD_FAULT_LOG_START];
  memcpy(before, chip.flash[HAL_PAGE_PARAMS], sizeof(before));
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b.log_next == BOARD_FAULT_LOG_SLOTS && b.s.log.count == FAULTLOG_SIZE);
  CHECK_EQ(faultlog_newest_seq(&b.s.log), BOARD_FAULT_LOG_SLOTS);
  CHECK_EQ(b.s.burn.p.fan_max_rpm, 5000);
  /* A new entry with the log full and the MCU up less than an hour: no erase; it waits in RAM. */
  uint32_t writes = chip.flash_writes;
  note_fault(&b, BURN_FAULT_FAN);
  run(&b, 20);
  CHECK(chip.flash_writes == writes && b.s.log.unsaved == 1);
  /* After an hour of uptime, the board erases the page once. The parameter image goes back as it
   * was, then the newest 32 entries, the new entry included. */
  b.s.log.uptime_s = BOARD_FAULT_LOG_ERASE_S;
  run(&b, 20);
  CHECK(chip.flash_writes == writes + 1 && b.s.log.unsaved == 0 && chip.flash_bad_programs == 0);
  CHECK(memcmp(before, chip.flash[HAL_PAGE_PARAMS], n) == 0);
  CHECK_EQ(b.log_next, FAULTLOG_SIZE);
  CHECK_EQ(fault_slots_used(), FAULTLOG_SIZE);
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b2.s.burn.p.fan_max_rpm == 5000 && b2.s.log.count == FAULTLOG_SIZE && b2.log_next == FAULTLOG_SIZE);
  link_fault_entry e;
  CHECK_EQ(faultlog_read(&b2.s.log, 0, &e, 1), 1);
  CHECK(e.code == BURN_FAULT_FAN && e.seq == BOARD_FAULT_LOG_SLOTS + 1);
  CHECK_EQ(faultlog_read(&b2.s.log, FAULTLOG_SIZE - 1, &e, 1), 1);
  CHECK_EQ(e.seq, BOARD_FAULT_LOG_SLOTS + 1 - FAULTLOG_SIZE + 1);

  /* Full again soon after: the next erase waits for another hour of uptime. */
  fill_fault_log(FAULTLOG_SIZE);
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  b2.s.log.uptime_s = 2u * BOARD_FAULT_LOG_ERASE_S;
  run(&b2, 20);
  note_fault(&b2, BURN_FAULT_PUMP);
  run(&b2, 20);
  CHECK(chip.flash_writes == writes + 2 && b2.s.log.unsaved == 0);
  fill_fault_log(FAULTLOG_SIZE);
  note_fault(&b2, BURN_FAULT_GLOW);
  b2.log_next = BOARD_FAULT_LOG_SLOTS; /* as if this board wrote the slots */
  b2.s.log.uptime_s += BOARD_FAULT_LOG_ERASE_S - 1u;
  run(&b2, 20);
  CHECK(chip.flash_writes == writes + 2 && b2.s.log.unsaved == 1);
  b2.s.log.uptime_s += 1u;
  run(&b2, 20);
  CHECK(chip.flash_writes == writes + 3 && b2.s.log.unsaved == 0);
}

static void test_fault_log_page_rewrite(void) {
  /* A save of the parameters erases page 30: the log goes back after the new image. */
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_SOFTWARE, 0);
  note_fault(&b, BURN_FAULT_OVERHEAT);
  run(&b, 20);
  CHECK(fault_slots_used() == 2 && chip.flash_writes == 0);
  b.s.params.live.fan_max_rpm = 4800;
  b.s.params.save_pending = 1;
  run(&b, 20);
  CHECK(chip.flash_writes == 1 && fault_slots_used() == 2 && chip.flash_bad_programs == 0 && b.log_next == 2);
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b2.s.burn.p.fan_max_rpm == 4800 && b2.s.log.count == 2 && faultlog_newest_seq(&b2.s.log) == 2);
  /* Unsaved entries go in with the rewrite (the heater is off for both). */
  note_fault(&b2, BURN_FAULT_SENSOR);
  b2.s.params.save_pending = 1;
  run(&b2, 20);
  CHECK(chip.flash_writes == 2 && fault_slots_used() == 3 && b2.s.log.unsaved == 0);

  /* The page reads with an ECC error: the board takes the default parameters and the log entries
   * whose CRCs hold. The next pass rewrites the page with both. */
  chip.ecc_bad[HAL_PAGE_PARAMS] = 1;
  board b3;
  board_init(&b3, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b3.s.burn.p.fan_max_rpm == 4800 && b3.s.params.save_pending && b3.s.log.count == 3);
  run(&b3, 20);
  CHECK(chip.flash_writes == 3 && !chip.ecc_bad[HAL_PAGE_PARAMS] && chip.unreadable == 0);
  CHECK(fault_slots_used() == 3 && b3.log_next == 3);
  board b4;
  board_init(&b4, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b4.s.log.count == 3 && faultlog_newest_seq(&b4.s.log) == 3 && chip.unreadable == 0);
}

/* FW-1, WDG-16: one pass erases one page at most. A parameter save, a plug record and a full fault
 * log that wait together go out in three passes, and all of them reach the flash. */
static void test_one_erase_per_pass(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_SOFTWARE, 0);
  run(&b, 1000);
  fill_fault_log(b.log_next); /* after the entry of the reset */
  b.log_next = BOARD_FAULT_LOG_SLOTS;
  b.s.log.uptime_s = BOARD_FAULT_LOG_ERASE_S;
  note_fault(&b, BURN_FAULT_FAN);
  b.s.params.live.fan_max_rpm = 4800;
  b.s.params.save_pending = 1;
  b.s.plug.rec.verified_v = 12;
  b.s.plug.save_pending = 1;
  uint32_t writes = chip.flash_writes;
  int most = 0;
  for (int i = 0; i < 100; i++) {
    uint32_t w = chip.flash_writes;
    run(&b, 1);
    if ((int) (chip.flash_writes - w) > most)
      most = (int) (chip.flash_writes - w);
  }
  CHECK_EQ(most, 1);
  CHECK(!b.s.params.save_pending && !b.s.plug.save_pending && b.s.log.unsaved == 0);
  CHECK(chip.flash_writes - writes >= 2 && chip.flash_writes - writes <= 3);
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b2.s.burn.p.fan_max_rpm == 4800 && b2.s.plug.rec.verified_v == 12);
  link_fault_entry e;
  CHECK(faultlog_read(&b2.s.log, 0, &e, 1) == 1 && e.code == BURN_FAULT_FAN);
}

/* U14: a page whose write fails. Its save stays pending and tries again, and the other page still
 * saves. The page works again: the save lands. */
static void test_flash_write_fails(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  run(&b, 1000);
  chip.write_fails[HAL_PAGE_PARAMS] = 1;
  b.s.params.live.fan_max_rpm = 4800;
  b.s.params.save_pending = 1;
  b.s.plug.rec.verified_v = 24;
  b.s.plug.save_pending = 1;
  run(&b, 100);
  CHECK(b.s.params.save_pending && !b.s.plug.save_pending);
  CHECK(chip.flash[HAL_PAGE_PLUG][3] == 24);
  chip.write_fails[HAL_PAGE_PARAMS] = 0;
  run(&b, 20);
  CHECK(!b.s.params.save_pending);
  board b2;
  board_init(&b2, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b2.s.burn.p.fan_max_rpm == 4800 && b2.s.plug.rec.verified_v == 24 && !b2.s.params_default);
}

/* FW-44: a parameter page with no image (a new board) or an unreadable one: the defaults run, and
 * HELLO tells the ESP32. */
static void test_params_default_flag(void) {
  chip_reset();
  board b;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b.s.params_default && b.s.checks == 0);
  b.s.params.save_pending = 1;
  run(&b, 20);
  CHECK(!b.s.params.save_pending);
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(!b.s.params_default);
  chip.ecc_bad[HAL_PAGE_PARAMS] = 1;
  board_init(&b, chip.now, LINK_RESET_POWER_ON, 0);
  CHECK(b.s.params_default);
  const uint8_t hello[1] = {LINK_MAJOR};
  chip.rx_len = link_build_request(5, LINK_OP_HELLO, hello, 1, chip.rx);
  chip.rx_pos = 0;
  sim.tx_len = 0;
  run(&b, 2);
  link_info info;
  CHECK(link_decode_info(link_reply_payload(sim.tx), link_reply_payload_len(sim.tx), &info));
  CHECK(info.checks == LINK_CHECK_PARAMS_DEFAULT);
}

int main(void) {
  test_conversions();
  test_pump_oc_threshold();
  test_pump_oc_filter();
  test_schedule_and_watchdog();
  test_link();
  test_heartbeat_needs_the_loop();
  test_pump_overcurrent();
  test_self_test_snapshot();
  test_glow_periods();
  test_pre_start_fails();
  test_flash_only_when_off();
  test_vdda();
  test_tick_check();
  test_ntc_mean();
  test_ntc_noise();
  test_ntc_open_delay();
  test_fan_zero();
  test_detail_currents();
  test_co_heater_and_alarm();
  test_co_sensor_fault();
  test_co_not_fitted();
  test_co_r0_in_flash();
  test_flash_ecc_error();
  test_fault_log_flash();
  test_fault_log_full();
  test_fault_log_page_rewrite();
  test_one_erase_per_pass();
  test_flash_write_fails();
  test_params_default_flag();
  return check_report("board");
}
