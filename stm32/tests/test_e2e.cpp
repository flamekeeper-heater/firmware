// End to end: the real ESP32 link client (esp32/components/flamekeeper/link_client.*) talks over a
// byte wire to this safety core. The core runs the heater model on a healthy board (core_rig.h).
// The tests cover a whole heat cycle, the dead-man when the ESP32 stops its polls or loses the
// replies, an MCU reset in the middle of a run or with a start in flight, the board update flag, the
// CO alarm, and the glow derate of the input-current budget.
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../common/test/check.h"
#include "core_rig.h"

using esphome::flamekeeper::Mode;

// The heater bench (core_rig.h), healthy, with the ESP32 link client that polls over the wire.
struct Bench : HeaterBench<Bench> {
  uint32_t stroke_ms_total = 0;
  uint32_t stroke_ms_unguarded = 0;  // PUMP_CMD on while the overcurrent watchdog is not armed
  int max_heartbeat_gap_in_burn = 0;
  uint16_t fan_extra_ma = 0;  // more fan current than the model's (a stiffer fan)

  Bench() { mcu_reset(LINK_RESET_POWER_ON); }
  void ms_out(safety_io io, uint8_t step_before) {
    HeaterBench::ms_out(io, step_before);
    if (io.pump_duty)
      stroke_ms_total++;
    if (io.pump_duty && !io.pump_oc_armed)
      stroke_ms_unguarded++;
    // While fuel may flow the heartbeat must run (the pump's high side needs it).
    if (s.burn.out.pump_cHz > 0 && io.heartbeat != CHECKS_HB_RUNNING)
      max_heartbeat_gap_in_burn++;
  }
  fan_meas fan_meas_now(const burn_inputs &in) {
    fan_meas fm = HeaterBench::fan_meas_now(in);
    if (m.fan_rpm >= 1000)
      fm.isense_ma = uint16_t(fm.isense_ma + fan_extra_ma);
    return fm;
  }
  bool replies_lost = false;  // the wire loses every reply of the MCU (one way down)
  int read() override {
    if (replies_lost) {
      to_esp.clear();
      return -1;
    }
    return Loopback::read();
  }
  bool run_until_state(uint8_t state, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += TICK) {
      if (client.up() && client.raw_status().state == state)
        return true;
      pass();
    }
    return client.up() && client.raw_status().state == state;
  }
};

// PWR-1, PWR-2: on a low supply with a fan that draws 4 A, the glow gets only what the 11 A budget
// leaves (11 A less 0.2 A headroom, the fan, the pump and 7.5 W of logic). The app sees the derated
// power, asked and measured, and the run still lights.
static void test_glow_derated_by_budget() {
  Bench b;
  b.m.supply_cv = 1150;
  b.fan_extra_ma = 4000;
  b.run(2 * SEC);
  b.client.set_power_demand(60);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  uint32_t asked = b.now;
  while (b.now - asked < 60 * SEC && b.s.burn.step != BURN_STEP_PREHEAT)
    b.pass();
  b.run(10 * SEC);
  CHECK(b.s.burn.step == BURN_STEP_PREHEAT && b.s.burn.out.glow_w == 90);
  // 11 - 0.2 - 4.0 (and the model's few mA) - 0.65 = 6.1 A at 11.5 V: about 70 W.
  CHECK(b.s.glow_limit_w >= 66 && b.s.glow_limit_w <= 71);
  CHECK(b.client.raw_status().glow_w == b.s.glow_limit_w);
  // The plug takes what it is asked: the measured power in Detail (GLW-2) is the derated target.
  CHECK(std::abs(int(b.client.raw_detail().glow_w) - int(b.s.glow_limit_w)) <= 3);
  b.run(8 * SEC); /* a whole 10 s of preheat in the estimate's window: it stays at the budget */
  CHECK(budget_avg_ma(&b.s.budget) <= 11000 && budget_avg_ma(&b.s.budget) >= 10600);
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  CHECK(b.client.raw_status().fault == 0);
}

static void test_heat_cycle() {
  Bench b;
  b.run(125 * SEC);
  CHECK(b.client.up());
  CHECK(b.client.info().kind == LINK_KIND_STM32);
  CHECK(b.client.raw_status().state == BURN_STATE_OFF);
  b.client.set_power_demand(60);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_STARTING, 2 * SEC));
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  b.run(2 * MIN);
  CHECK(b.client.raw_status().power == 60);
  CHECK(b.client.raw_status().fault == 0);
  CHECK(b.m.lit);
  CHECK(b.s.mcu.param_defaults(b.s.mcu.ctx) == LINK_NOT_OFF);  // the table's defaults only when off
  CHECK(b.client.set_mode(Mode::OFF).accepted());
  CHECK(b.run_until_state(BURN_STATE_STOPPING, 2 * SEC));
  CHECK(b.run_until_state(BURN_STATE_COOLING, 1 * MIN));
  CHECK(b.run_until_state(BURN_STATE_OFF, 20 * MIN));
  CHECK(b.client.raw_status().run_time_s > 120);
  b.run(1 * MIN);
  CHECK(b.client.raw_status().state == BURN_STATE_OFF);  // and it stays off
  CHECK(b.s.fan.fault == FAN_FAULT_NONE);  // no false fan fault in spin-up, changes, coast-down
  CHECK(b.s.power_up_failed == 0);
  CHECK(b.latch_armed);
  CHECK(b.max_heartbeat_gap_in_burn == 0);
  CHECK(b.s.pump.fault == PUMP_FAULT_NONE);
  // A start two minutes after power-on: not cold, nothing in memory, but a 12 V plug on a 12 V
  // supply reads below any 24 V plug: no warning (GLW-11).
  CHECK(b.s.plug_judged && b.s.plug_refused == 0 && !b.s.plug_warning);
  esphome::flamekeeper::HeaterStatus hs;
  b.client.read_status(hs);
  CHECK(!hs.plug_warning);
  CHECK(b.s.pump.strokes > 100);  // real strokes through the run
  // Every stroke is a full 38 ms, but the stop may cut the last one short (PMP-10).
  CHECK(b.stroke_ms_total > (b.s.pump.strokes - 1) * 38 && b.stroke_ms_total <= b.s.pump.strokes * 38);
  CHECK(b.stroke_ms_unguarded == 0);  // PMP-7: the watchdog is on for every stroke
  CHECK(b.s.glow.fault == GLOW_FAULT_NONE);
}

static void test_dead_man() {
  Bench b;
  b.run(125 * SEC);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  // The ESP32 hangs: no more polls. Within about 2 s the MCU stops the burn by itself.
  b.esp_alive = false;
  b.run(1900);
  CHECK(b.s.burn.step == BURN_STEP_RUNNING);
  b.run(300);
  CHECK(b.s.burn.step == BURN_STEP_BURN_OFF);
  CHECK(safety_outputs(&b.s)->pump_cHz == 0);
  // The ESP32 comes back and still asks for heat with the same start number: no restart.
  b.esp_alive = true;
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  CHECK(b.client.raw_status().flags & LINK_STATUS_DEADMAN_STOP);
  b.run(1 * MIN);
  CHECK(b.client.raw_status().state == BURN_STATE_OFF);
  CHECK(!b.m.lit);
  // The stop is in the MCU's fault log, and the ESP32 has read it.
  esphome::flamekeeper::HeaterLogEntry e[4];
  CHECK_EQ(b.client.fault_log(0, e, 4), 1);
  CHECK(e[0].kind == LINK_LOG_FAULT && e[0].code == 0 && e[0].why == BURN_WHY_DEADMAN);
  CHECK(e[0].step == BURN_STEP_RUNNING && e[0].hx_c10 > 300 && e[0].uptime_s > 125);
}

static void test_dead_man_one_way() {
  Bench b;
  b.run(125 * SEC);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  // The MCU hears the ESP32 but its replies are lost. The client sends only HELLO, which must not
  // keep the run: the MCU stops the burn within about 2 s of the last POLL.
  b.replies_lost = true;
  b.run(500);
  CHECK(!b.client.up());
  // A stop while the heater does not answer is stored, not done.
  CHECK(b.client.set_mode(Mode::OFF).result == esphome::flamekeeper::Result::STORED);
  b.run(2 * SEC);
  CHECK(b.s.burn.step == BURN_STEP_BURN_OFF);
  CHECK(safety_outputs(&b.s)->pump_cHz == 0);
  // The replies come back: the client asks for off and the heater stays off.
  b.replies_lost = false;
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  CHECK(b.client.raw_status().flags & LINK_STATUS_DEADMAN_STOP);
  b.run(1 * MIN);
  CHECK(b.client.raw_status().state == BURN_STATE_OFF && !b.m.lit);
}

// The MCU resets with a start in flight and comes back cold. It takes the start number as acted on
// and starts nothing, so the client must end the run that it asked for.
static void test_mcu_reset_before_start() {
  Bench b;
  b.run(125 * SEC);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  b.mcu_reset(LINK_RESET_WATCHDOG);  // before the POLL with the new start number
  b.run(5 * SEC);
  CHECK(b.client.up());
  CHECK(b.client.raw_status().state == BURN_STATE_OFF);
  esphome::flamekeeper::HeaterStatus hs;
  b.client.read_status(hs);
  CHECK(hs.mode == Mode::OFF);
  CHECK(hs.control == esphome::flamekeeper::ControlStatus::IDLE);
}

// One request straight to the MCU, between two passes (the client's frames are whole by then).
// Returns the result byte of the reply.
static uint8_t request(Bench &b, uint8_t op, const uint8_t *payload, size_t len) {
  uint8_t frame[LINK_FRAME_MAX], reply[LINK_FRAME_MAX];
  size_t n = link_build_request(0x77, op, payload, len, frame), got = 0;
  for (size_t i = 0; i < n; i++)
    got = safety_receive(&b.s, frame[i], b.now, reply);
  CHECK(got > 0);
  return got > 0 ? link_reply_result(reply) : 0xFF;
}

// CO-1: no link writes a factory value (0x52, CO sensor installed). UPDATE_PREPARE only with the
// heater off and cold: refused while it runs, while hot, and with the sensor open.
static void test_refused_requests() {
  Bench b;
  b.run(125 * SEC);
  uint8_t set[6];
  link_put16(set, 0x52);
  link_put32(set + 2, 0);
  CHECK(request(b, LINK_OP_PARAM_SET, set, 6) == LINK_REFUSED);
  CHECK(b.s.params.staged_mask == 0 && b.s.co.cfg.fitted);

  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  CHECK(request(b, LINK_OP_UPDATE_PREPARE, nullptr, 0) == LINK_NOT_OFF);
  CHECK(b.client.set_mode(Mode::OFF).accepted());
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  b.m.hx_c10 = b.s.burn.p.cool_c10 + 10;  // off, and still hot
  b.run(2 * SEC);
  CHECK(request(b, LINK_OP_UPDATE_PREPARE, nullptr, 0) == LINK_NOT_OFF);
  b.s.in.hx_c10 = BURN_UNKNOWN_TEMP;  // the sensor open
  CHECK(request(b, LINK_OP_UPDATE_PREPARE, nullptr, 0) == LINK_NOT_OFF);
  CHECK(!b.s.no_starts);
}

// A fan-stage fault (the fan turns with no command), then the user's fault reset: the fan stage
// clears with the burn fault, and the next start runs.
static void test_fan_stage_fault_reset() {
  Bench b;
  b.run(125 * SEC);
  b.fan_stuck_on = true;
  b.run(10 * SEC);
  CHECK(b.s.fan.fault != FAN_FAULT_NONE);
  CHECK(b.s.burn.fault == BURN_FAULT_FAN && b.s.burn.fault_latched);
  CHECK(b.client.raw_status().fault == BURN_FAULT_FAN);
  b.fan_stuck_on = false;
  b.run(5 * SEC);
  CHECK(b.client.reset_fault().accepted());
  b.run(1 * SEC);
  CHECK(!b.s.burn.fault_latched && b.s.fan.fault == FAN_FAULT_NONE);
  CHECK(b.client.raw_status().fault == 0);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
}

// A board firmware update holds starts on the MCU too.
static void test_board_update_holds_starts() {
  Bench b;
  b.run(125 * SEC);
  CHECK(!(b.client.raw_status().flags & LINK_STATUS_NO_STARTS));
  b.client.set_board_updating(true);
  b.run(1 * SEC);
  CHECK(b.client.raw_status().flags & LINK_STATUS_NO_STARTS);
  b.client.set_board_updating(false);
  b.run(1 * SEC);
  CHECK(!(b.client.raw_status().flags & LINK_STATUS_NO_STARTS));
  // A start that the MCU refuses while it takes no starts names that reason, with no fault.
  b.s.no_starts = 1;  // as after UPDATE_PREPARE
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  b.run(1 * SEC);
  CHECK(b.s.start_result == LINK_BUSY && b.client.raw_status().state == BURN_STATE_OFF);
  CHECK(b.client.raw_status().fault == 0 && b.client.raw_status().fault_detail == BURN_WHY_NO_STARTS);
}

static void test_mcu_reset_mid_run() {
  Bench b;
  b.run(125 * SEC);
  b.client.set_power_demand(100);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  b.run(5 * MIN);
  // The safety MCU resets (watchdog): the heat exchanger is hot, and the ESP32 still asks for heat.
  b.mcu_reset(LINK_RESET_WATCHDOG);
  safety_log_reset(&b.s);  // as board_init does after it loads the saved log (none here)
  CHECK(b.s.burn.step == BURN_STEP_COOLDOWN);
  CHECK(b.run_until_state(BURN_STATE_COOLING, 5 * SEC));
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  b.run(1 * MIN);
  CHECK(b.client.raw_status().state == BURN_STATE_OFF);  // an MCU reset never starts the heater
  // The reset is in the MCU's fault log, with the cooldown it started; the ESP32 has read it.
  esphome::flamekeeper::HeaterLogEntry e[4];
  CHECK_EQ(b.client.fault_log(0, e, 4), 1);
  CHECK(e[0].kind == LINK_LOG_RESET && e[0].code == LINK_RESET_WATCHDOG && e[0].step == BURN_STEP_COOLDOWN);
  CHECK(e[0].hx_c10 > 900);
}

static void test_parameters() {
  Bench b;
  b.run(10 * SEC);  // the client describes the table, then fetches each help text
  // The factory values (read-only: CO sensor installed) are not listed: the rest, each with its default.
  size_t factory = 0;
  for (size_t i = 0; i < PARAM_COUNT; i++)
    factory += (PARAM_TABLE[i].flags & PARAM_FLAG_READ_ONLY) ? 1 : 0;
  CHECK(factory == 1 && b.client.param_count() == PARAM_COUNT - factory);
  esphome::flamekeeper::ParamInfo info;
  CHECK(b.client.param_info(0, info));
  CHECK(std::strcmp(info.name, "Pump min") == 0);
  CHECK(info.id == 0x01 && info.decimals == 2 && info.max == 600);
  burn_params defaults;
  burn_params_default(&defaults);
  for (size_t i = 0; i < b.client.param_count(); i++) {
    CHECK(b.client.param_info(i, info) && info.id != 0x52);
    CHECK((info.flags & esphome::flamekeeper::pflag::DEFAULT_KNOWN) &&
          info.def == params_read_field(&defaults, params_find(info.id)));
  }
  CHECK(std::strlen(b.client.param_help(0x11)) > 10);
  esphome::flamekeeper::ParamValue v;
  CHECK(b.client.param_get(0x11, v) && v.known && v.value == 4800);

  // The app stages the change, then applies it with the heater off: the sequencer runs with it.
  CHECK(b.client.param_set(0x11, 5000).accepted());
  b.run(1 * SEC);
  CHECK(b.s.burn.p.fan_max_rpm == 4800);
  CHECK(b.client.raw_status().flags & LINK_STATUS_PARAMS_STAGED);
  CHECK(b.client.param_apply().accepted());
  b.run(1 * SEC);
  CHECK(b.s.burn.p.fan_max_rpm == 5000);
  CHECK(safety_params_save_pending(&b.s));
  uint8_t img[PARAMS_IMAGE_MAX];
  size_t n = params_pack(&b.s.params, img, sizeof(img));
  safety_params_saved(&b.s);
  CHECK(n > 0);

  // A value out of range from the app: the board refuses it.
  b.client.param_set(0x02, 900);  // 9 Hz
  b.run(1 * SEC);
  CHECK(b.s.params.staged_mask == 0);

  // While the heater runs, the board refuses an apply and the change stays staged.
  b.run(120 * SEC);  // the glow budget after power-on
  b.client.set_power_demand(50);
  b.client.set_mode(Mode::HEAT);
  CHECK(b.run_until_state(BURN_STATE_STARTING, 2 * SEC));
  b.client.param_set(0x10, 2000);
  b.run(500);
  b.client.param_apply();
  b.run(1 * SEC);
  CHECK(b.s.burn.p.fan_min_rpm == 1400);
  CHECK(b.s.params.staged_mask != 0);

  // After a reset the saved image comes back.
  Bench c;
  safety_load_params(&c.s, img, n);
  CHECK(c.s.burn.p.fan_max_rpm == 5000);
  c.run(2 * SEC);
  CHECK(c.client.up() && !(c.client.info().checks & LINK_CHECK_PARAMS_DEFAULT));

  // An image that the board refuses: the defaults run, HELLO says so, and starts stay allowed. The
  // next apply that saves clears it.
  Bench d;
  img[n - 1] ^= 0xFF;  // a bad CRC
  safety_load_params(&d.s, img, n);
  d.run(2 * SEC);
  CHECK(d.client.info().checks & LINK_CHECK_PARAMS_DEFAULT);
  CHECK(d.s.burn.p.fan_max_rpm == 4800 && d.s.checks == 0);
  CHECK(d.client.param_set(0x11, 4600).accepted() && d.client.param_apply().accepted());
  d.run(esphome::flamekeeper::LinkClient::INFO_REFRESH_MS + 2 * SEC);
  CHECK(d.s.burn.p.fan_max_rpm == 4600);
  CHECK(!(d.client.info().checks & LINK_CHECK_PARAMS_DEFAULT));
}

// U2: the plug check through POLL and Status. A cold probe in no plug's range: no start, and the
// fault "glow plug not recognised". A warm start on 12 V with no recorded type and a reading in the
// 24 V range: the run starts with the warning flag (GLW-11, GLW-13).
static void test_plug_refused_and_warned() {
  Bench b;
  b.plug_cold_ohm = 0.95;  // between the 12 V maximum and the 24 V minimum
  b.run(11 * MIN);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_OFF, 30 * SEC));
  b.run(2 * SEC);
  CHECK(b.client.raw_status().fault == BURN_FAULT_GLOW && b.client.raw_status().fault_detail == BURN_WHY_PLUG_TYPE);
  CHECK(b.s.glow.bucket_a2us < 2000000ull);  // the probe pulses only: no preheat
  esphome::flamekeeper::HeaterStatus hs;
  b.client.read_status(hs);
  CHECK(hs.fault_reason == uint8_t(esphome::flamekeeper::Reason::PLUG_TYPE) && !hs.plug_warning);

  Bench w;
  w.plug_cold_ohm = 1.2;
  w.run(125 * SEC);  // warm for GLW-11: less than 10 minutes after the reset
  w.client.set_power_demand(50);
  CHECK(w.client.set_mode(Mode::HEAT).accepted());
  CHECK(w.run_until_state(BURN_STATE_STARTING, 2 * SEC));
  w.run(5 * SEC);
  CHECK(w.s.plug_warning && w.s.plug.rec.verified_v == 0);
  CHECK(w.client.raw_status().flags & LINK_STATUS_PLUG_WARNING);
  w.client.read_status(hs);
  CHECK(hs.plug_warning && hs.fault == esphome::flamekeeper::Fault::NONE);
}

static void test_plug_cold_check() {
  // Eleven minutes after power-on with a cool heater: the first probe verifies the 12 V plug.
  Bench b;
  b.run(11 * MIN);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  CHECK(b.s.plug.last_cold);
  CHECK(b.s.plug.rec.verified_v == 12);  // the model's 0.2 Ohm plug, under 0.8 Ohm
  CHECK(safety_plug_save_pending(&b.s));
  CHECK(!b.s.plug_warning);
  // "New glow plug installed" from the ESP32: the board forgets the stored check.
  CHECK(b.client.glow_plug_fitted().accepted());
  b.run(1 * SEC);
  CHECK(b.s.plug.rec.verified_v == 0);
}

// CHK-1 to CHK-5: a check up from the ESP32 on a cool heater. First the pre-start test, then the fan
// to the glow speed and 5 s of glow: the plug check finds the 12 V plug. Then the sweep, exactly one
// stroke, the purge, and off. No flame, and no glow beyond its 5 s.
static void test_checkup() {
  Bench b;
  b.run(11 * MIN);
  const uint32_t strokes = b.s.pump.strokes;
  CHECK(b.client.set_mode(Mode::CHECKUP).accepted());
  CHECK(b.run_until_state(BURN_STATE_FAN_ONLY, 5 * SEC));
  CHECK(b.client.set_mode(Mode::HEAT).result == esphome::flamekeeper::Result::NOT_OFF);  // off first
  CHECK(b.run_until_state(BURN_STATE_OFF, 2 * MIN));
  b.run(3 * SEC);  // the record's read after the end
  CHECK(!b.m.lit);
  CHECK(b.s.pump.strokes == strokes + 1);
  CHECK(b.s.burn.glow_attempt_ms <= CHECKUP_GLOW_MS && b.s.burn.glow_attempt_ms >= CHECKUP_GLOW_MS - 1000);
  esphome::flamekeeper::CheckupReading r;
  CHECK(b.client.checkup(r));
  CHECK(r.step == LINK_CHECKUP_DONE && r.at == LINK_CHECKUP_PURGE && r.fault == 0);
  CHECK(r.self_test_failed == 0 && r.strokes == 1 && r.stroke_ma >= r.rise_ma && r.stroke_ma != LINK_UNKNOWN_U16);
  CHECK(r.plug_verdict == PLUG_GO && r.plug_type == 12 && r.plug_mohm < 800);
  CHECK(r.fan_min_target == b.s.burn.p.fan_min_rpm && r.fan_max_target == b.s.burn.p.fan_max_rpm);
  CHECK(std::abs(int(r.fan_min_rpm) - int(r.fan_min_target)) * 10 <= int(r.fan_min_target));
  CHECK(std::abs(int(r.fan_max_rpm) - int(r.fan_max_target)) * 10 <= int(r.fan_max_target));
  CHECK(r.hx_c10 != LINK_UNKNOWN_I16 && r.board_c10 == b.board_c10);

  // A stop during the glow: the plug is off at once, the record ends with no fault, no stroke.
  Bench t;
  t.run(11 * MIN);
  CHECK(t.client.set_mode(Mode::CHECKUP).accepted());
  while (t.s.burn.step != BURN_STEP_CHECK_GLOW && t.now < 12 * MIN)
    t.pass();
  t.run(2 * SEC);
  CHECK(t.s.burn.out.glow_w > 0);
  CHECK(t.client.set_mode(Mode::OFF).accepted());
  CHECK(t.run_until_state(BURN_STATE_OFF, 2 * SEC));
  CHECK(t.s.burn.out.glow_w == 0 && t.s.burn.out.fan_rpm == 0);
  t.run(3 * SEC);
  CHECK(t.client.checkup(r));
  CHECK(r.step == LINK_CHECKUP_ENDED && r.at == LINK_CHECKUP_GLOW && r.fault == 0 && r.strokes == 0);
}

// ---------------------------------------------------------------- the CO alarm

static uint8_t co_state(const Bench &b) { return b.client.raw_detail().co_state; }

static void test_co_alarm_stops_and_latches() {
  Bench b;
  b.run(2 * MIN);
  CHECK(co_state(b) == CO_WARMING_UP);
  CHECK(safety_co_heater(&b.s));                   // the heater is on from power-up (CO-5)
  b.run(12 * MIN);                                 // warm-up, heater check, learning
  CHECK(co_state(b) == CO_OK);
  CHECK(b.client.raw_detail().co_ppm == 0);        // clean air
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  // About 1200 ppm: the alarm after 10 s, the run burns off and cools down.
  b.co_ratio = 8;
  b.run(12 * SEC);
  CHECK(b.s.burn.fault == BURN_FAULT_CO && b.s.burn.fault_latched);
  CHECK(b.s.burn.step == BURN_STEP_BURN_OFF);
  CHECK(safety_outputs(&b.s)->pump_cHz == 0);
  b.run(30 * SEC);  // the shown ppm is the 30 s mean (CO-10)
  CHECK(co_state(b) == CO_ALARM);
  CHECK(b.client.raw_detail().co_ppm > 1000 && b.client.raw_detail().co_ppm <= 2140);  // about 1200
  CHECK(b.client.raw_status().fault == BURN_FAULT_CO);
  CHECK(b.client.raw_status().flags & LINK_STATUS_FAULT_LATCHED);
  esphome::flamekeeper::HeaterStatus hs;
  b.client.read_status(hs);
  CHECK(hs.fault == esphome::flamekeeper::Fault::CO);
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  // Clean air again: still latched. The MCU refuses a reset until the air is clean for a minute.
  b.co_ratio = 1000;
  b.run(30 * SEC);
  CHECK(b.client.reset_fault().accepted());  // sent: the MCU decides
  b.run(1 * SEC);
  CHECK(b.s.burn.fault_latched && co_state(b) == CO_ALARM);
  b.run(35 * SEC);
  b.client.reset_fault();
  b.run(2 * SEC);
  CHECK(!b.s.burn.fault_latched && b.s.burn.fault == BURN_FAULT_NONE);
  CHECK(co_state(b) == CO_OK);
  b.client.set_mode(Mode::OFF);
  b.run(1 * SEC);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_STARTING, 2 * SEC));
}

static void test_co_sensor_fault() {
  Bench b;
  // A sensor that reads open from power-up (a cold board): no fault before CO_LEARN_MS (CO-3).
  b.co_adc = 10;
  b.run(9 * MIN);
  CHECK(co_state(b) == CO_WARMING_UP && !b.s.co.fault);
  b.co_adc = -1;
  b.run(11 * MIN);  // the learning time counts plausible readings only
  CHECK(co_state(b) == CO_OK);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  // The sensor goes open: a sensor fault after 5 s, an alert only (CO-2). The run goes on.
  b.co_adc = 10;
  b.run(7 * SEC);
  CHECK(b.s.co.fault && co_state(b) == CO_SENSOR_FAULT);
  CHECK(b.client.raw_detail().co_ppm == LINK_UNKNOWN_U16);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE && !b.s.burn.fault_latched);
  b.run(1 * MIN);
  CHECK(b.s.burn.step == BURN_STEP_RUNNING && safety_outputs(&b.s)->pump_cHz > 0);
  // A stop and a new start: no refusal.
  b.client.set_mode(Mode::OFF);
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_STARTING, 2 * SEC));
  b.client.set_mode(Mode::OFF);
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  // A reset with the sensor still open keeps the fault; plausible again, a reset clears it and
  // runs the heater check again.
  b.client.reset_fault();
  b.run(2 * SEC);
  CHECK(b.s.co.fault);
  b.co_adc = -1;
  b.run(3 * SEC);
  b.client.reset_fault();
  b.run(2 * SEC);
  CHECK(!b.s.co.fault);
  b.run(10 * SEC);
  CHECK(b.s.co.checked && co_state(b) == CO_OK);
}

static void test_glow_fault_reset_keeps_budget() {
  // A glow stage fault in preheat, then the user's fault reset. The fault clears, and the plug's
  // heat budget keeps its used amount (GLW-21: it starts empty only after an MCU reset).
  Bench b;
  b.run(125 * SEC);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  for (uint32_t t = 0; t < 2 * MIN && b.s.burn.step != BURN_STEP_PREHEAT; t += TICK)
    b.pass();
  b.run(10 * SEC);
  CHECK(glow_bucket_a2s(&b.s.glow) > 100);
  b.glow_ls = true;  // the low side sticks on (GLW-6)
  b.run(1 * SEC);
  b.glow_ls = false;
  CHECK(b.s.glow.fault == GLOW_FAULT_STUCK_LOW_SIDE);
  CHECK(b.s.burn.fault == BURN_FAULT_GLOW && b.s.burn.fault_latched);
  CHECK(b.s.burn.step == BURN_STEP_OFF);
  b.client.set_mode(Mode::OFF);
  b.run(1 * SEC);
  uint32_t used = glow_bucket_a2s(&b.s.glow);
  b.client.reset_fault();
  b.run(200);
  CHECK(!b.s.burn.fault_latched && b.s.glow.fault == GLOW_FAULT_NONE);
  CHECK(used > 100 && glow_bucket_a2s(&b.s.glow) + 25 >= used);  // it only drains: 110 A2s each second on 12 V
  glow_params gp;
  glow_params_default(&gp);
  CHECK(std::memcmp(&b.s.glow.p, &gp, sizeof(gp)) == 0);  // and its parameters

  // U3: a heat start while more than half of the budget is used waits (BUSY), and Status names the
  // cause with no fault.
  b.s.glow.bucket_a2us = uint64_t(glow_bucket_cap_a2s(&b.s.glow)) * 600000ull;  // 60 % used
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  b.run(1 * SEC);
  CHECK(b.client.raw_status().state == BURN_STATE_OFF && b.client.raw_status().fault == 0);
  CHECK(b.client.raw_status().fault_detail == BURN_WHY_GLOW_COOLING && b.s.start_result == LINK_BUSY);
  // A check up glows too: it waits the same way, with the same why (event 0A shows it).
  CHECK(b.client.set_mode(Mode::OFF).accepted());
  b.run(1 * SEC);
  CHECK(b.client.set_mode(Mode::CHECKUP).accepted());
  b.run(1 * SEC);
  CHECK(b.s.start_result == LINK_BUSY && b.s.burn.step == BURN_STEP_OFF && !b.s.checkup_on);
  CHECK(b.client.raw_status().fault == 0 && b.client.raw_status().fault_detail == BURN_WHY_GLOW_COOLING);
}

static void test_co_not_fitted() {
  // CO_FITTED is a factory value (CO-1): no app can turn the alarm off over the link.
  Bench b;
  b.co_adc = 0;  // no sensor on the board: R_CO_LOAD pulls CO_ADC to ground
  b.run(10 * SEC);
  CHECK(!b.client.param_set(0x52, 0).accepted());
  b.run(1 * SEC);
  CHECK(b.s.burn.p.co_fitted == 1);
  // The factory sets it (the bring-up console writes the table directly). When it is off, nothing
  // reads the sensor, whatever the pin says.
  CHECK(params_set(&b.s.params, 0x52, 0) == LINK_STORED);
  b.run(1 * SEC);
  CHECK(b.client.param_apply().accepted());
  b.run(1 * SEC);
  CHECK(b.s.burn.p.co_fitted == 0);
  CHECK(!safety_co_heater(&b.s));
  b.run(15 * MIN);
  CHECK(co_state(b) == CO_NOT_FITTED);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE);
  b.client.set_power_demand(50);
  CHECK(b.client.set_mode(Mode::HEAT).accepted());
  CHECK(b.run_until_state(BURN_STATE_HEATING, 5 * MIN));
  // CO_FITTED on again (only with the heater off): a board without the sensor is a sensor fault,
  // never "absent" (CO-2).
  b.client.set_mode(Mode::OFF);
  CHECK(b.run_until_state(BURN_STATE_OFF, 25 * MIN));
  params_set(&b.s.params, 0x52, 1);
  b.run(1 * SEC);
  b.client.param_apply();
  b.run(1 * SEC);
  CHECK(safety_co_heater(&b.s));
  b.run(11 * MIN);
  CHECK(co_state(b) == CO_SENSOR_FAULT);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE);  // an alert only (CO-2)
}

static void test_co_warm_up_and_cold() {
  Bench b;
  b.co_ratio = 8;  // CO from the start: the core ignores readings in the warm-up (CO-5)
  b.run(170 * SEC);
  CHECK(co_state(b) == CO_WARMING_UP);
  CHECK(b.s.burn.fault == BURN_FAULT_NONE);
  b.co_ratio = 1000;
  b.run(11 * MIN);
  CHECK(co_state(b) == CO_OK);
  // CO-8: below -30 C it shows "too cold", and the alarm still acts.
  b.board_c10 = -350;
  b.run(2 * SEC);
  CHECK(co_state(b) == CO_TOO_COLD);
  b.co_ratio = 8;
  b.run(12 * SEC);
  CHECK(b.s.burn.fault == BURN_FAULT_CO && b.s.burn.fault_latched);
}

static void test_co_r0_kept() {
  // CO-7: the core offers R0, learnt in clean air, for flash once, then only after a real change.
  Bench b;
  b.run(13 * MIN);
  CHECK(co_state(b) == CO_LEARNING);
  CHECK(safety_co_r0_to_save(&b.s) == 0);
  b.run(1 * MIN);
  CHECK(co_state(b) == CO_OK);
  uint32_t r0 = safety_co_r0_to_save(&b.s);
  CHECK(r0 > 290000 && r0 < 310000);
  safety_co_r0_saved(&b.s, r0);
  CHECK(safety_co_r0_to_save(&b.s) == 0);
  b.co_ratio = 1200;  // drier air: R0 rises 20 %; the next save comes an hour after the last save
  b.run(5 * MIN);
  CHECK(safety_co_r0_to_save(&b.s) == 0);
  b.run(60 * MIN);
  CHECK(safety_co_r0_to_save(&b.s) > r0);
  // After a reset with R0 from flash: no learning time, OK right after the warm-up and check.
  Bench c;
  safety_load_co_r0(&c.s, r0);
  c.run(3 * MIN + 10 * SEC);
  CHECK(co_state(c) == CO_OK);
  CHECK(c.s.co.r0 >= r0);
}

// OVH-18: the latch test from the ESP32 to the safety core, with the person's two steps. A pass
// raises no fault and allows starts. A latch that does not trip, or a person who stops halfway,
// leaves the heater refusing starts until the next test passes.
struct ResetPulse : esphome::flamekeeper::McuUpdater {
  using Outcome = esphome::flamekeeper::Outcome;
  Bench *b;
  explicit ResetPulse(Bench *bench) : b(bench) {}
  const uint8_t version[3] = {0, 0, 0};
  bool available() const override { return false; }
  const uint8_t *image_version() const override { return version; }
  bool may_take(uint32_t) const override { return false; }
  Outcome begin(esphome::flamekeeper::McuJob, bool, uint32_t) override { return Outcome::ok(); }
  void prepared(uint8_t, const uint8_t *, size_t) override {}
  void on_link(bool, const uint8_t *) override {}
  void loop(uint32_t) override {}
  bool owns_uart() const override { return false; }
  bool running() const override { return false; }
  bool pending() const override { return false; }
  float progress() const override { return 0; }
  const char *text() const override { return ""; }
  void restart(uint32_t) override {  // a pulse on STM_NRST: the latch keeps its state
    const int latch = b->latch_armed;
    b->mcu_reset(LINK_RESET_PIN);
    b->latch_armed = latch;
  }
};

static esphome::flamekeeper::LatchTestReading latch_test(Bench &b, bool closes, bool opens) {
  esphome::flamekeeper::LatchTestReading r;
  CHECK(b.client.start_latch_test().accepted());
  for (uint32_t t = 0; t < 90 * SEC; t += TICK) {
    b.pass();
    b.client.latch_test(r);
    if (r.step == LINK_LATCH_CLOSE && closes && b.pins_closed_ms < 0)
      b.pins_closed_ms = 0;
    if (r.step == LINK_LATCH_OPEN && opens)
      b.pins_closed_ms = -1;
    if (r.step == LINK_LATCH_PASSED || r.step == LINK_LATCH_FAILED)
      return r;
    CHECK(b.client.set_mode(Mode::HEAT).result != esphome::flamekeeper::Result::OK);  // no start while it runs
  }
  CHECK(false);
  return r;
}

static void test_latch_test() {
  Bench b;
  ResetPulse nrst(&b);
  b.client.set_mcu_updater(&nrst);
  b.run(5 * SEC);
  uint32_t asked = b.now;
  esphome::flamekeeper::LatchTestReading r = latch_test(b, true, true);
  CHECK(r.step == LINK_LATCH_PASSED && r.failed == 0 && r.hold == LINK_HOLD_RAN);
  CHECK(r.armed_ma >= 200 && r.tripped_ma < 100 && r.armed_cv > 1000 && r.tripped_cv < 100);
  CHECK(b.now - asked < 10 * SEC);
  b.run(1 * SEC);
  CHECK(b.latch_armed && b.client.raw_status().fault == 0);
  CHECK(!(b.client.raw_status().flags & LINK_STATUS_NO_STARTS));

  // The latch does not trip: no fault shows it, only this test. No starts, by the MCU itself.
  b.latch_no_trip = true;
  r = latch_test(b, true, true);
  CHECK(r.step == LINK_LATCH_FAILED && r.at == LINK_LATCH_CLOSE && r.failed == CHECK_FAIL_LATCH_TRIP);
  b.pins_closed_ms = -1;
  b.run(2 * SEC);
  CHECK(b.client.raw_status().flags & LINK_STATUS_NO_STARTS);
  CHECK(std::strstr(b.client.set_mode(Mode::HEAT).reason, "latch test did not pass") != nullptr);

  // The pins stay closed: the heater refuses starts, and the tripped latch shows as a fault. Opened,
  // the next test passes and allows starts again.
  b.latch_no_trip = false;
  r = latch_test(b, true, false);
  CHECK(r.step == LINK_LATCH_FAILED && r.at == LINK_LATCH_OPEN && r.failed == CHECK_FAIL_TIMEOUT);
  b.run(1 * SEC);
  CHECK(b.client.raw_status().fault == BURN_FAULT_OVERHEAT);
  CHECK(!b.client.start_latch_test().accepted());  // hot: the pins are closed
  b.pins_closed_ms = -1;
  b.run(2 * SEC);
  r = latch_test(b, true, true);
  CHECK(r.step == LINK_LATCH_PASSED);
  b.run(1 * SEC);
  CHECK(!(b.client.raw_status().flags & LINK_STATUS_NO_STARTS) && b.client.raw_status().fault == 0);

  // The ESP32 goes away in the middle: the MCU ends the test alone and refuses starts.
  CHECK(b.client.start_latch_test().accepted());
  b.run(4 * SEC);
  CHECK(b.s.latch_test == LINK_LATCH_ARMED);
  b.esp_alive = false;
  b.run(35 * SEC);
  CHECK(b.s.latch_test == LINK_LATCH_FAILED);
  b.esp_alive = true;
  b.run(3 * SEC);
  CHECK(!b.client.set_mode(Mode::HEAT).accepted());
}

int main() {
  test_latch_test();
  test_checkup();
  test_glow_derated_by_budget();
  test_plug_cold_check();
  test_plug_refused_and_warned();
  test_parameters();
  test_heat_cycle();
  test_dead_man();
  test_dead_man_one_way();
  test_mcu_reset_before_start();
  test_board_update_holds_starts();
  test_refused_requests();
  test_fan_stage_fault_reset();
  test_mcu_reset_mid_run();
  test_co_alarm_stops_and_latches();
  test_co_sensor_fault();
  test_glow_fault_reset_keeps_budget();
  test_co_not_fitted();
  test_co_warm_up_and_cold();
  test_co_r0_kept();
  return check_report("e2e");
}
