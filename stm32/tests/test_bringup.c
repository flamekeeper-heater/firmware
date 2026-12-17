/* Tests the bring-up build against a fake chip with a fan, a pump and a glow plug. The tests cover
 * the console parser and its coexistence with the link, the readings, and the limits of every bench
 * action. Each action goes through the stage drivers of the core and obeys their rules. The tests
 * also cover the watchdog tests, runs of the burn sequencer and the open-loop fan mode
 * (fan_step_open). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../board/analog.h"
#include "../bringup/console.h"
#include "fake_chip.h"

#define TEXT_MAX (1u << 20)
static char text[TEXT_MAX]; /* everything the console sent */
static size_t text_len, text_mark;
/* SHOW=1: a failed check prints the console's answer too. */
static void show_answer(void) {
  if (getenv("SHOW"))
    printf("---\n%s\n---\n", text + text_mark);
}
#define CHECK_ON_FAIL() show_answer()
#include "../../common/test/check.h"

/* ---------------------------------------------------------------- the fake chip's plant */

/* What this test adds to the fake chip (fake_chip.h): a fan, a pump, a glow plug, and their
 * records. */
static struct {
  uint8_t link_tx[512]; /* the last link reply the board sent */
  size_t link_len;
  size_t max_text_write;
  uint32_t resets;
  /* models */
  int fan_blocked;
  double plug_ohm;
  /* what happened */
  uint32_t oc_cuts;
  uint32_t glow_pulses, glow_bad, glow_last_us;
  int pump_was_on;
  uint32_t strokes, stroke_start, stroke_len_min, stroke_len_max, stroke_gap_min, last_stroke_end;
  uint32_t pump_unpowered_ms; /* PUMP_CMD high outside a heartbeat that has run 20 ms */
  uint32_t last_pump_on_ms;
  uint16_t pump_duty_seen;
} sim;

static double motor_v(void) { return chip.fan_duty / 1000.0 * chip.vin; }
static double motor_i(void) { return sim.fan_blocked ? motor_v() / 1.5 : (chip.fan_duty ? 0.2 + 0.4 * motor_v() : 0); }
static uint16_t pump_i_raw(void) {
  return counts(pump_powered() && chip.pump_duty && !chip.pump_forced && !chip.pump_open ? 1.2 * 0.45 : 0);
}

void fake_chip_adc(uint16_t raw[HAL_ADC_COUNT]) {
  raw[HAL_ADC_FAN_I] = counts(motor_i() * chip.fan_duty / 1000.0 * 0.015);
  raw[HAL_ADC_PUMP_I] = pump_i_raw();
  raw[HAL_ADC_CO] = counts(1.0);
}
/* The glow timer: a period every 5 ms. The last pulse that the planner set goes out in the period,
 * with the enable and heartbeat states of that time. Its reading comes with the period. */
uint8_t bringup_chip_glow_period(hal_glow_sample *g) {
  if ((int32_t) (chip.now - chip.glow_next_ms) < 0)
    return 0;
  chip.glow_next_ms = chip.now + 5;
  g->pulse_i = g->pulse_v = 0;
  g->gap_i = 0;
  g->gap_vin = vin_counts(chip.vin);
  g->gap_v = counts(chip.vin / 19.0);
  if (chip.glow_us) {
    sim.glow_pulses++;
    sim.glow_last_us = chip.glow_us;
    int on = chip.glow_en && hb_ok();
    if (!on || (uint32_t) (chip.now - chip.hb_start_ms) < 20u)
      sim.glow_bad++;
    g->pulse_i = on ? counts(chip.vin / sim.plug_ohm * 0.009) : 0;
    chip.glow_us = 0;
  }
  return 1;
}
void hal_uart_write(const uint8_t *d, size_t n) {
  if (n >= 7 && d[0] == LINK_REPLY) { /* a link reply, whole */
    memcpy(sim.link_tx, d, n);
    sim.link_len = n;
    return;
  }
  if (n > sim.max_text_write)
    sim.max_text_write = n;
  if (text_len + n < TEXT_MAX) {
    memcpy(text + text_len, d, n);
    text_len += n;
    text[text_len] = 0;
  }
}
void bringup_sys_reset(void) { sim.resets++; }
void bringup_sys_read(uint32_t addr, uint8_t *out, size_t n) {
  for (size_t i = 0; i < n; i++)
    out[i] = (uint8_t) ((addr + i) * 7u);
}

/* What the stages did in the millisecond that ended: the models and the rule checks. */
static void model_ms(void) {
  /* The fan: towards 500 rpm per motor volt, about 0.3 s to settle. */
  double target = sim.fan_blocked ? 0 : motor_v() * 500.0;
  chip.rpm += (target - chip.rpm) * 0.003;
  if (sim.fan_blocked)
    chip.rpm = 0;
  /* PMP-7: the armed watchdog cuts a stroke whose current is above its threshold. By itself, it
   * sets PUMP_CMD low and stops the heartbeat. Then it reports the cut. */
  uint16_t i_raw = pump_i_raw();
  if (chip.oc_armed && !chip.pump_forced && i_raw > chip.oc_threshold) {
    chip.pump_forced = 1;
    chip.hb_mode = HAL_HB_STOPPED;
    chip.oc_report = 1;
    sim.oc_cuts++;
  }
  /* The pump: strokes and their spacing; PUMP_CMD high only on an armed high side. */
  int on = chip.pump_duty > 0 && !chip.pump_forced;
  if (on) {
    sim.pump_duty_seen = chip.pump_duty;
    sim.last_pump_on_ms = chip.now;
    if (!pump_powered() || (uint32_t) (chip.now - chip.hb_start_ms) < 20u)
      sim.pump_unpowered_ms++;
  }
  if (on && !sim.pump_was_on) {
    if (sim.strokes && chip.now - sim.last_stroke_end < sim.stroke_gap_min)
      sim.stroke_gap_min = chip.now - sim.last_stroke_end;
    sim.strokes++;
    sim.stroke_start = chip.now;
  }
  if (!on && sim.pump_was_on) {
    uint32_t len = chip.now - sim.stroke_start;
    if (len < sim.stroke_len_min)
      sim.stroke_len_min = len;
    if (len > sim.stroke_len_max)
      sim.stroke_len_max = len;
    sim.last_stroke_end = chip.now;
  }
  sim.pump_was_on = on;
}

static void chip_reset(double vin) {
  fake_chip_reset(vin);
  memset(&sim, 0, sizeof(sim));
  sim.plug_ohm = 0.5;
  sim.stroke_len_min = sim.stroke_gap_min = 0xFFFFFFFFu;
  text_len = text_mark = 0;
  text[0] = 0;
}

static board b;
static console con;

static void boot(double vin, uint32_t optr, uint8_t option_faults) {
  chip_reset(vin);
  board_init(&b, chip.now, LINK_RESET_WATCHDOG, option_faults);
  console_boot cb = {0x20000000u, optr, 0};
  console_init(&con, &b, &cb, chip.now);
}

static void run(uint32_t ms) {
  for (uint32_t i = 0; i < ms; i++) {
    chip.now++;
    model_ms();
    board_ms(&b, chip.now);
    console_ms(&con, chip.now);
  }
}

static void type(const char *line) {
  chip.rx_len = chip.rx_pos = 0;
  size_t n = strlen(line);
  memcpy(chip.rx, line, n);
  chip.rx[n] = '\n';
  chip.rx_len = n + 1;
}

/* Type a command and give it time to answer. */
static void cmd(const char *line) {
  text_mark = text_len;
  type(line);
  run(30);
}
static int said(const char *needle) { return strstr(text + text_mark, needle) != NULL; }
static int count(const char *needle) {
  int n = 0;
  for (const char *p = text + text_mark; (p = strstr(p, needle)) != NULL; p++)
    n++;
  return n;
}

static const uint32_t OPTR_OK = 0xDEFEE1AAu, OPTR_FACTORY = 0xDFFFE1AAu;

/* ---------------------------------------------------------------- the parser */

static void test_parser(void) {
  boot(12.6, OPTR_OK, 0);
  run(1000);
  CHECK(strstr(text, "* boot flamekeeper-bringup") && strstr(text, "reset watchdog"));
  CHECK(strstr(text, "* powerup passed"));

  cmd("help");
  run(500);
  CHECK(said("> help") && said("fan duty <permille> <s>") && said("ok"));
  cmd("bogus");
  CHECK(said("err unknown command"));
  type("info\r\n"); /* CRLF: one command, not two */
  text_mark = text_len;
  run(200);
  CHECK(count("> info") == 1 && said("powerup passed") && said("opt 0xdefee1aa ok"));
  cmd("infx\bo"); /* a backspace that a person types */
  run(100);
  CHECK(said("> info"));

  /* Numbers: decimal or 0x, in range, nothing trailing. */
  cmd("fan duty 1001 10");
  CHECK(said("err"));
  cmd("fan duty 300 0");
  CHECK(said("err"));
  cmd("fan duty 300 601");
  CHECK(said("err"));
  cmd("fan duty 30a 10");
  CHECK(said("err"));
  cmd("fan duty -3 10");
  CHECK(said("err"));
  cmd("flash 4294967296");
  CHECK(said("err"));
  cmd("watch 99");
  CHECK(said("err"));
  cmd("pump 21");
  CHECK(said("err"));
  cmd("pump 1 601");
  CHECK(said("err"));
  cmd("hb 61");
  CHECK(said("err"));
  cmd("a b c d e f g");
  CHECK(said("err too many words"));
  cmd("par 0x01 99999");
  CHECK(said("err out of range"));
  CHECK(b.s.fan.duty == 0 && b.s.pump.strokes == 0); /* nothing started */

  /* A binary link frame: the link answers, the console says nothing. */
  text_mark = text_len;
  const uint8_t hello[1] = {LINK_MAJOR};
  chip.rx_len = link_build_request(9, LINK_OP_HELLO, hello, 1, chip.rx);
  chip.rx_pos = 0;
  sim.link_len = 0;
  run(20);
  CHECK(sim.link_len > 7 && link_frame_op(sim.link_tx) == LINK_OP_HELLO && link_frame_seq(sim.link_tx) == 9);
  link_info info;
  CHECK(link_decode_info(link_reply_payload(sim.link_tx), link_reply_payload_len(sim.link_tx), &info) &&
        strstr(info.text, "bring-up")); /* the ESP32 can tell this image from the production one */
  CHECK(info.version[0] == 0 && info.version[1] == 0 && info.version[2] == 0); /* auto-update replaces it */
  CHECK(text_len == text_mark);
  /* A line with a control byte in it, or a line that is too long: the console drops it silently. */
  memcpy(chip.rx, "info\x01x\n", 7);
  chip.rx_len = 7, chip.rx_pos = 0;
  run(20);
  char longline[200];
  memset(longline, 'a', sizeof(longline) - 1);
  longline[sizeof(longline) - 1] = 0;
  type(longline);
  run(50);
  CHECK(text_len == text_mark);
  /* Typed text never reaches the link: no reply to it. */
  sim.link_len = 0;
  cmd("zzz z");
  CHECK(sim.link_len == 0);

  /* Output: never the link's reply header, never more than 8 bytes a millisecond. */
  CHECK(strchr(text, '{') == NULL);
  CHECK(sim.max_text_write <= CONSOLE_TX_PER_MS);
}

/* ---------------------------------------------------------------- readings */

static void test_readings(void) {
  boot(12.6, OPTR_OK, 0);
  run(1000);
  cmd("adc");
  run(300);
  CHECK(said("adc vin raw=") && said("12.5") && said("V supply"));
  CHECK(said("adc ntc raw=4033 mv=") && said("mean=4033") && said("C heat exchanger"));
  CHECK(said("adc vref") && said("mV VDDA"));
  CHECK(said("hall rpm 0"));
  CHECK(count("adc ") == HAL_ADC_COUNT + 0);
  cmd("io");
  CHECK(said("latch_armed=1") && said("pump_hs_ok=1"));
  cmd("opt");
  run(100);
  CHECK(said("iwdg_sw=0") && said("nboot_sel=0") && said(": ok"));
  cmd("uid"); /* the fake's bytes are (address * 7): words in address order, little-endian */
  {
    char want[64] = "uid";
    for (uint32_t w = 0; w < 3; w++) {
      uint32_t v = 0;
      for (uint32_t i = 0; i < 4; i++)
        v |= (uint32_t) (uint8_t) ((CONSOLE_UID_ADDR + 4 * w + i) * 7u) << (8 * i);
      snprintf(want + strlen(want), sizeof(want) - strlen(want), " %08x", (unsigned) v);
    }
    CHECK(said(want) && said("ok"));
  }
  cmd("flash 30 0 20");
  run(100);
  CHECK(said("flash 0800f000 00 07 0e") && said("flash 0800f010 70"));
  cmd("flash 32");
  CHECK(said("err"));
  cmd("par");
  run(500);
  CHECK(said("par 0x01 Pump min = 1.60") && said("par 0x51 Overheat stop = 255.0"));
  cmd("tune");
  run(100);
  CHECK(said("tune fan_retry_wait_s = 5") && said("fan_retry_forget_s = 600"));
  cmd("tune fan_retry_wait_s 45");
  CHECK(said("ok") && b.s.burn.p.fan_retry_wait_s == 45 && b.s.params.live.fan_retry_wait_s == 45);
  cmd("tune fan_retry_wait_s 61");
  CHECK(said("err out of range") && b.s.burn.p.fan_retry_wait_s == 45);
  cmd("par 0x05 30");
  cmd("par apply");
  CHECK(b.s.burn.p.prime_s == 30 && b.s.burn.p.fan_retry_wait_s == 45); /* the tune survives an apply */
  burn_params dflt;
  burn_params_default(&dflt);
  CHECK(b.s.mcu.param_defaults(b.s.mcu.ctx) == LINK_OK); /* the table's defaults (the link's DF) */
  CHECK(b.s.burn.p.prime_s == dflt.prime_s && b.s.burn.p.fan_retry_wait_s == 45); /* and the tune stays */
  CHECK(memcmp(&b.s.burn.p, &b.s.params.live, sizeof(burn_params)) == 0);
  cmd("watch 100");
  run(1000);
  CHECK(count("w t=") >= 8 && said("vin=12.") && said(" off "));
  cmd("watch 0");
  run(500);
  CHECK(count("w t=") == 0);

  /* Wrong option bytes: the console shows them, and their interlocks refuse the pump and the glow. */
  boot(12.6, OPTR_FACTORY, LINK_CHECK_OPTION_BYTES);
  run(1000);
  CHECK(strstr(text, "opt 0xdfffe1aa WRONG"));
  cmd("opt");
  run(100);
  CHECK(said("WRONG"));
  cmd("pump 1");
  CHECK(said("err interlocks"));
  cmd("fan duty 200 1"); /* the fan needs no interlock */
  CHECK(said("ok"));
}

/* ---------------------------------------------------------------- the fan */

static void test_fan_duty(void) {
  boot(24.0, OPTR_OK, 0);
  run(1000);
  cmd("fan duty 1000 2");
  CHECK(said("ok"));
  run(200);
  uint16_t cap = (uint16_t) (1000u * 1000u / 2400u);
  CHECK(chip.fan_duty > 0 && chip.fan_duty <= cap / 4); /* the ramp: 0 to the cap in no less than 1 s */
  uint16_t top = 0;
  for (int i = 0; i < 1500; i++) {
    run(1);
    if (chip.fan_duty > top)
      top = chip.fan_duty;
  }
  CHECK(top <= cap + 1 && top >= cap - 5); /* FAN-1: 10 V at the motor whatever is asked */
  CHECK(chip.rpm > 3000);
  run(600);
  CHECK(said("* fan_duty done"));
  CHECK(chip.fan_duty == 0);
  /* A fan that coasts is not a fault (it has its spin-down time). */
  run(5000);
  CHECK(b.s.fan.fault == FAN_FAULT_NONE && b.s.burn.fault == BURN_FAULT_NONE);

  /* A stall: off within about a second, the event, and the core's stall count. */
  sim.fan_blocked = 1;
  cmd("fan duty 300 10");
  run(1500);
  CHECK(said("* fan_duty fault fault stall"));
  CHECK(chip.fan_duty == 0 && !con.bench.fan);
  CHECK(b.s.burn.fault == BURN_FAULT_FAN && b.s.burn.fan_stalls == 1);
  /* The start limit held the motor current at about 6 A while it tried (FAN-9). */
  sim.fan_blocked = 0;
  run(100);
  /* The stage restarts with its own parameters. With zeroed parameters, every retry ends in a
   * latched "uncommanded" fault. */
  CHECK(b.s.fan.fault == FAN_FAULT_NONE && !b.s.burn.fault_latched && b.s.fan.p.v_max_cv == 1000);

  /* stop ends it at once. */
  cmd("fan duty 300 10");
  run(500);
  CHECK(chip.fan_duty > 0);
  cmd("stop");
  run(20);
  CHECK(said("* fan_duty stopped") && chip.fan_duty == 0);
  cmd("fan rpm 2000 3");
  CHECK(said("ok"));
  run(2800);
  CHECK(chip.rpm > 1800 && chip.rpm < 2200);
  cmd("fan off");
  run(20);
  CHECK(chip.fan_duty == 0 && !con.bench.fan);
}

/* fan_step_open on its own: the cap, the ramp, the start limit and the stall, and the spin-down
 * grace afterwards. */
static void test_fan_open_loop(void) {
  fan_params p;
  fan_params_default(&p);
  fan f;
  fan_init(&f, &p, 0);
  fan_meas m = {0, 2400, 0};
  uint16_t d = 0;
  for (uint32_t t = 10; t <= 100; t += 10)
    d = fan_step_open(&f, t, 1000, &m);
  CHECK(d > 0 && d <= 42 + 1); /* 100 ms of a 1 s ramp to 416 */
  for (uint32_t t = 110; t <= 2000; t += 10)
    d = fan_step_open(&f, t, 1000, &m);
  CHECK(d == 416);
  /* Motor current above 6 A while the fan does not turn: no rise, then the duty decreases. */
  fan_init(&f, &p, 0);
  m.rpm = 0;
  for (uint32_t t = 10; t <= 800; t += 10) {
    m.isense_ma = (uint16_t) (8000u * f.duty / 1000u); /* an 8 A motor */
    d = fan_step_open(&f, t, 1000, &m);
  }
  CHECK(f.fault == FAN_FAULT_STALL || d * 8u <= 6000u * 1000u / 1000u + 200u);
  /* No Hall edges with current for 1 s: a stall. */
  fan_init(&f, &p, 0);
  for (uint32_t t = 10; t <= 3000 && f.fault == FAN_FAULT_NONE; t += 10) {
    m.isense_ma = 500;
    fan_step_open(&f, t, 300, &m);
  }
  CHECK(f.fault == FAN_FAULT_STALL);
  /* After an open run, the speed loop is off and the fan still turns: no fault for 30 s. */
  fan_init(&f, &p, 0);
  m.isense_ma = 0;
  m.rpm = 2000;
  for (uint32_t t = 10; t <= 1000; t += 10)
    fan_step_open(&f, t, 300, &m);
  for (uint32_t t = 1010; t <= 25000; t += 10)
    fan_step(&f, t, 0, &m);
  CHECK(f.fault == FAN_FAULT_NONE);
  CHECK(fan_step_open(&f, 25010, 0, &m) == 0);
}

/* A user fault reset (safety.c) clears the fault of a stage and keeps its parameters. */
static void test_restart_keeps_params(void) {
  fan_params fp;
  fan_params_default(&fp);
  fan f;
  fan_init(&f, &fp, 0);
  f.fault = FAN_FAULT_STUCK_ON;
  fan_clear_fault(&f, 10);
  CHECK(f.fault == FAN_FAULT_NONE && memcmp(&f.p, &fp, sizeof(fp)) == 0);
  glow_params gp;
  glow_params_default(&gp);
  glow g;
  glow_init(&g, &gp, 0);
  g.fault = GLOW_FAULT_HIGH_SIDE_TRIPS;
  glow_clear_fault(&g);
  CHECK(g.fault == GLOW_FAULT_NONE && memcmp(&g.p, &gp, sizeof(gp)) == 0);
  pump_params pp;
  pump_params_default(&pp);
  pump pu;
  pump_init(&pu, &pp);
  pu.fault = PUMP_FAULT_LOW_SIDE;
  pump_clear_fault(&pu);
  CHECK(pu.fault == PUMP_FAULT_NONE && memcmp(&pu.p, &pp, sizeof(pp)) == 0);
}

/* ---------------------------------------------------------------- heartbeat and pump */

static void test_hb(void) {
  boot(12.6, OPTR_OK, 0);
  run(1000);
  uint32_t bursts = b.bursts, loops = b.loops;
  cmd("hb 1");
  run(500);
  CHECK(hb_ok());
  run(600);
  CHECK(said("* hb done"));
  CHECK(!hb_ok() && chip.hb_mode == HAL_HB_STOPPED);
  /* The board arms the burst again once for each completed pass (PMP-1), never more. */
  CHECK(b.bursts - bursts <= b.loops - loops + 1 && b.bursts - bursts >= 95);
  CHECK(sim.pump_duty_seen == 0);
}

static void test_pump(void) {
  boot(12.6, OPTR_OK, 0);
  cmd("pump 1"); /* the power-up self-test still runs */
  CHECK(said("err busy"));
  run(1000);
  cmd("pump 3 200");
  CHECK(said("ok"));
  run(3000);
  CHECK(said("* pump done") && said("strokes=3") && said("peak_min_ma=1"));
  CHECK(sim.strokes == 3);
  CHECK(sim.stroke_len_min >= 37 && sim.stroke_len_max <= 39);   /* PMP-3: 38 ms */
  CHECK(sim.stroke_gap_min >= 500 - 40);                          /* 2 Hz, spaced from the stroke */
  CHECK(sim.pump_duty_seen >= 940 && sim.pump_duty_seen <= 960); /* 12 V / 12.6 V */
  CHECK(sim.pump_unpowered_ms == 0); /* PMP-2: only on a heartbeat that has run 20 ms */
  CHECK(!hb_ok() && chip.hb_mode == HAL_HB_STOPPED);
  CHECK(b.s.pump.fault == PUMP_FAULT_NONE);

  /* At 24 V the duty halves; the rate is the driver's to cap (6 Hz). */
  boot(24.0, OPTR_OK, 0);
  run(1000);
  cmd("pump 4 600");
  run(2500);
  CHECK(sim.strokes == 4 && sim.pump_duty_seen >= 495 && sim.pump_duty_seen <= 505);
  CHECK(sim.stroke_gap_min >= 166 - 40);
  CHECK(sim.pump_unpowered_ms == 0);

  /* An open coil: the driver's fault, the event, and no stroke until a fault reset. */
  chip.pump_open = 1;
  cmd("pump 2");
  run(2000);
  CHECK(said("* pump fault fault open_coil"));
  CHECK(b.s.pump.fault == PUMP_FAULT_OPEN_COIL && b.s.burn.fault_latched);
  CHECK(!hb_ok());
  cmd("pump 1");
  CHECK(said("err a fault needs clearing"));
  chip.pump_open = 0;
  cmd("clear");
  CHECK(said("ok") && b.s.pump.fault == PUMP_FAULT_NONE);
  uint32_t before = sim.strokes;
  cmd("pump 1");
  run(1500);
  CHECK(sim.strokes == before + 1 && said("* pump done"));

  /* stop in the middle: PUMP_CMD low at once, the heartbeat a decay wait later (PMP-10). */
  cmd("pump 20 100");
  run(400);
  for (int i = 0; i < 2000 && !chip.pump_duty; i++)
    run(1);
  CHECK(chip.pump_duty > 0);
  run(5);
  cmd("stop");
  run(b.s.pump.p.decay_ms);
  CHECK(said("* pump stopped"));
  CHECK(chip.pump_duty == 0 && !hb_ok());
  CHECK(chip.burst_ms >= sim.last_pump_on_ms + b.s.pump.p.decay_ms - 1u); /* the last burst came after the decay wait */

  /* The pre-start test runs first, and a failure refuses the strokes: a pump + side stuck on. */
  boot(12.6, OPTR_OK, 0);
  run(1000);
  uint32_t s0 = sim.strokes;
  b.s.chk.p.pump_off_percent = 0; /* acts as a shorted high side: any reading fails */
  cmd("pump 1");
  run(1000);
  CHECK(said("* pump failed precheck") && said("pump_hs_short"));
  CHECK(sim.strokes == s0);
}

/* The overcurrent cut (PMP-7) on the bench. The board arms it for every stroke. A lowered threshold
 * acts for one stroke, then the threshold goes back. */
static void test_pump_oc(void) {
  boot(12.6, OPTR_OK, 0);
  run(1000);
  cmd("pump 2 200");
  run(2000);
  CHECK(said("* pump done") && sim.oc_cuts == 0 && con.oc_arms == 2);
  cmd("io");
  CHECK(said("pump_oc_armed=0") && said("pump_oc_ma=3300") && said("pump_oc_raw=184"));
  cmd("pump oc 3300");
  CHECK(said("err") && b.s.pump.p.oc_ma == 3300);
  cmd("pump oc 99");
  CHECK(said("err"));
  /* Below the coil's 1.2 A: the cut acts, the stroke ends, the pump faults until a fault reset. */
  uint32_t strokes = sim.strokes;
  cmd("pump oc 500");
  CHECK(said("ok") && b.s.pump.p.oc_ma == 500);
  run(2000);
  CHECK(said("* pump_oc fault fault overcurrent (the cut acted)"));
  CHECK(sim.oc_cuts == 1 && sim.strokes <= strokes + 1); /* the cut acts in its first millisecond */
  CHECK(b.s.pump.p.oc_ma == 3300); /* the threshold is back */
  CHECK(!hb_ok() && b.s.pump.fault == PUMP_FAULT_OVERCURRENT);
  cmd("pump 1");
  CHECK(said("err a fault needs clearing"));
  cmd("clear");
  CHECK(said("ok") && b.s.pump.p.oc_ma == 3300);
  /* Above the coil's current: no cut, and the console says so. */
  cmd("pump oc 2000");
  run(2000);
  CHECK(said("* pump_oc done (NO CUT)") && sim.oc_cuts == 1 && b.s.pump.p.oc_ma == 3300);
  /* stop in the middle puts the threshold back too. */
  cmd("pump oc 500");
  run(5);
  cmd("stop");
  run(50);
  CHECK(b.s.pump.p.oc_ma == 3300 && !con.bench.out);
}

/* ---------------------------------------------------------------- the CO sensor */

static void test_co(void) {
  boot(12.6, OPTR_OK, 0);
  run(1000);
  cmd("co");
  CHECK(said("co warming_up") && said("fitted=1") && said("param_0x52=1") && said("raw=1241"));
  CHECK(said("heat_wanted=1") && said("heat_en=1") && chip.co_heater == 1);
  cmd("co heater off 2");
  CHECK(said("ok"));
  run(100);
  CHECK(chip.co_heater == 0 && con.co_wanted == 1);
  cmd("co");
  CHECK(said("heat_en=0") && said("held_off_s="));
  run(2000);
  CHECK(said("* co heater back") && chip.co_heater == 1);
  cmd("co heater off 61");
  CHECK(said("err"));
  cmd("co heater on 5");
  CHECK(said("err"));
}

/* ---------------------------------------------------------------- the glow probe */

static uint16_t board_raw_for(int16_t c10) {
  for (uint16_t r = 4095; r > 0; r--)
    if (analog_board_c10(r) != ANALOG_UNKNOWN_TEMP && analog_board_c10(r) >= c10)
      return r;
  return 0;
}

static void test_glow(void) {
  boot(12.6, OPTR_OK, 0);
  run(1000);
  cmd("glow");
  CHECK(said("err no airflow"));
  cmd("fan rpm 600 20"); /* the fan turns, but below the glow's minimum (1000 rpm) */
  run(3000);
  cmd("glow");
  CHECK(said("err no airflow"));
  cmd("stop");
  cmd("fan rpm 1500 20");
  run(3000);
  cmd("glow");
  CHECK(said("ok"));
  run(600);
  CHECK(said("* glow done") && said("i=25.") && said("r_mohm=50") && said("cold_type=12"));
  CHECK(sim.glow_pulses == 1 && sim.glow_last_us == 150); /* one 150 us probe */
  cmd("glow read");
  CHECK(said("glow last_with_pulse pulse_raw=") && said("pulse_A=25.") && said("gap_A=0.00") && said("gap_vin=12."));
  CHECK(con.glow_periods > 100);
  CHECK(sim.glow_bad == 0);   /* with GLOW_EN, on a heartbeat that had run 20 ms (GLW-7) */
  CHECK(!chip.glow_en && !hb_ok());
  run(1000);
  CHECK(sim.glow_pulses == 1);
  /* A 24 V plug reads as one. */
  sim.plug_ohm = 1.6;
  cmd("glow");
  run(600);
  CHECK(said("cold_type=24") && sim.glow_pulses == 2);

  /* A hot board: the planner gives no pulse (GLW-15). */
  chip.board_raw = board_raw_for(900);
  run(20);
  cmd("glow");
  run(600);
  CHECK(said("* glow no_probe"));
  CHECK(sim.glow_pulses == 2);
  chip.board_raw = 2048;
  cmd("stop");

  /* The core's own rules, whatever the bench asks: a probe request without a heartbeat, or with
   * the burn running, gives no pulse. */
  run(100);
  for (int i = 0; i < 200; i++) { /* the bench controller clears it every millisecond: set it again */
    b.s.bench.glow_probe = 1;
    run(1);
  }
  CHECK(sim.glow_pulses == 2);
}

/* ---------------------------------------------------------------- watchdog, reset */

static void test_watchdog(void) {
  boot(12.6, OPTR_OK, 0);
  run(500);
  uint32_t r = chip.iwdg_refreshes;
  CHECK(r >= 45);
  cmd("wdg stop");
  CHECK(said("expect a reset"));
  uint32_t r2 = chip.iwdg_refreshes;
  run(500);
  CHECK(chip.iwdg_refreshes == r2);
  CHECK(b.loops >= 95); /* the loop itself still runs */

  boot(12.6, OPTR_OK, 0);
  run(1000);
  cmd("fan duty 200 5");
  cmd("wdg hang");
  CHECK(con.hang == 1 && said("hanging"));
  CHECK(chip.fan_duty > 0); /* the timers keep their state */

  boot(12.6, OPTR_OK, 0);
  run(100);
  cmd("reset");
  CHECK(sim.resets >= 1);
}

/* ---------------------------------------------------------------- runs */

static void test_runs(void) {
  boot(12.6, OPTR_OK, 0);
  run(1000);
  cmd("run fan 50 5");
  CHECK(said("ok"));
  run(1000);
  CHECK(b.s.burn.step == BURN_STEP_FAN_ONLY || b.s.burn.step == BURN_STEP_SELF_TEST);
  CHECK(said("* step"));
  /* The console refuses bench actions and a second run while a run is active. */
  cmd("fan duty 300 5");
  CHECK(said("err busy"));
  cmd("run heat 50 5");
  CHECK(said("err busy"));
  /* The run feeds the dead-man: the burn still runs after 3 s with no link at all. */
  run(3000);
  CHECK(b.s.burn.step != BURN_STEP_OFF && b.s.burn.why != BURN_WHY_DEADMAN);
  text_mark = text_len;
  run(2000);
  CHECK(said("* run time up") && said("* run ended"));
  CHECK(b.s.burn.step == BURN_STEP_OFF && b.s.burn.why != BURN_WHY_DEADMAN && b.s.burn.fault == BURN_FAULT_NONE);
  CHECK(!con.run);

  /* A heat run through the pre-check to the fan check, then a normal stop. */
  cmd("run heat 40 600");
  CHECK(said("ok"));
  run(3000);
  CHECK(said("* step pre_check") && said("* step fan_check"));
  cmd("stop");
  run(200);
  CHECK(b.s.burn.step == BURN_STEP_OFF && !con.run && said("* run ended"));
  /* The console refuses the bench while the burn is not off. The core ignores its requests too. */
  cmd("run fan 30 60");
  run(500);
  uint32_t strokes = sim.strokes, glows = sim.glow_pulses;
  for (int i = 0; i < 1000; i++) {
    b.s.bench.pump_cHz = 500, b.s.bench.heartbeat = 1, b.s.bench.glow_probe = 1;
    run(1);
  }
  CHECK(sim.strokes == strokes && sim.glow_pulses == glows);
  cmd("stop");
  run(500);
}

int main(void) {
  setvbuf(stdout, NULL, _IONBF, 0);
  test_parser();
  test_readings();
  test_fan_duty();
  test_fan_open_loop();
  test_restart_keeps_params();
  test_hb();
  test_pump();
  test_glow();
  test_pump_oc();
  test_co();
  test_watchdog();
  test_runs();
  return check_report("bringup");
}
