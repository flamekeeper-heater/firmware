// Controller: common checks, run source, the Home Assistant failsafe (only for runs started from
// Home Assistant), room temperature with fallback.
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "fake_heater.h"

using fk::Mode;
using fk::Result;
using fk::Source;
using fk::HeaterState;

static const uint32_t MIN = 60 * 1000;

static void test_checks() {
  FakeHeater h;
  h.caps = fk::cap::PRIME;  // no fan-only, no temperature mode, no parameters
  fk::Controller c(&h);
  CHECK(c.set_mode(Mode::FAN, Source::PHONE).result == Result::NOT_SUPPORTED);
  // The controller runs the thermostat itself: temperature mode on any heater.
  CHECK(c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE).result == Result::OK);
  CHECK(c.set_heat_mode(fk::HeatMode(2), Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK(c.set_heat_mode(fk::HeatMode::POWER, Source::PHONE).result == Result::OK);
  CHECK(c.set_power(-1, Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK(c.set_power(101, Source::HOME_ASSISTANT).result == Result::OUT_OF_RANGE);
  CHECK(c.set_target(40.0f, Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK(c.set_target(NAN, Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK(c.set_target(21.0f, Source::PHONE).result == Result::OK);
  CHECK(c.param_set(1, 2, Source::PHONE).result == Result::NOT_SUPPORTED);
  CHECK(c.stop_prime(Source::PHONE).result == Result::NOT_SUPPORTED);
  CHECK(c.set_mode(Mode(7), Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK(c.set_room_source(fk::RoomSource(6), Source::PHONE).result == Result::OUT_OF_RANGE);
  // No request that the controller refuses reaches the backend.
  CHECK(h.calls.empty());
  // The backend's own refusal comes back unchanged.
  h.st.answering = false;
  fk::Outcome o = c.set_mode(Mode::HEAT, Source::PHONE);
  CHECK(o.result == Result::NO_REPLY);
  CHECK(std::strcmp(o.reason, "the heater does not answer") == 0);
  CHECK_EQ(int(c.status().run_source), int(Source::NONE));
  // ROOM_SOURCE is always offered (the controller owns the room temperature).
  CHECK(c.status().capabilities & fk::cap::ROOM_SOURCE);
}

// Every source goes through the same path: same outcome for the same request.
static void test_same_checks_every_source() {
  for (Source src : {Source::HOME_ASSISTANT, Source::PHONE, Source::BOARD}) {
    FakeHeater h;
    fk::Controller c(&h);
    int logged = 0;
    Source seen = Source::NONE;
    c.on_request([&](Source s, const char *, const fk::Outcome &) {
      logged++;
      seen = s;
    });
    h.st.answering = false;
    CHECK(c.set_mode(Mode::HEAT, src).result == Result::NO_REPLY);
    CHECK(c.set_power(30, src).result == Result::OK);
    h.st.answering = true;
    CHECK(c.set_mode(Mode::HEAT, src).result == Result::OK);
    CHECK(c.set_mode(Mode::PRIME, src).result == Result::NOT_OFF);
    CHECK_EQ(logged, 4);
    CHECK_EQ(int(seen), int(src));
    CHECK_EQ(int(c.status().run_source), int(src));
  }
}

static void test_failsafe_ha_run() {
  FakeHeater h;
  fk::Controller c(&h);
  int events = 0;
  c.on_event([&](fk::Event e, Result, uint16_t, const char *) { events += e == fk::Event::FAILSAFE_STOP; });
  uint32_t t = 1000;
  c.tick(t, true);
  CHECK(c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT).result == Result::OK);
  CHECK_EQ(int(c.status().run_source), int(Source::HOME_ASSISTANT));
  CHECK_EQ(c.status().failsafe_left_s, UINT32_MAX);  // HA connected: not counting

  // HA goes away: 15 minutes, then a stop.
  c.tick(t += 1000, false);
  CHECK_EQ(c.status().failsafe_left_s, 900);
  c.tick(t += 14 * MIN, false);
  CHECK(h.st.mode == Mode::HEAT);
  CHECK_EQ(c.status().failsafe_left_s, 60);
  // Back for a moment: the count starts again.
  c.tick(t += 30000, true);
  CHECK_EQ(c.status().failsafe_left_s, UINT32_MAX);
  c.tick(t += 1000, false);
  c.tick(t += 15 * MIN - 1, false);
  CHECK(h.st.mode == Mode::HEAT);
  c.tick(t += 1, false);
  CHECK(h.st.mode == Mode::OFF);
  CHECK_EQ(events, 1);
  CHECK(c.status().failsafe_stopped);
  CHECK_EQ(int(c.status().run_source), int(Source::NONE));
  // A new start clears the flag.
  c.tick(t += 1000, true);
  c.set_mode(Mode::HEAT, Source::PHONE);
  CHECK(!c.status().failsafe_stopped);
}

static void test_failsafe_not_for_other_runs() {
  for (Source src : {Source::PHONE, Source::BOARD}) {
    FakeHeater h;
    fk::Controller c(&h);
    uint32_t t = 5;
    c.set_mode(Mode::HEAT, src);
    for (int i = 0; i < 24 * 60; i++)  // a day without Home Assistant
      c.tick(t += MIN, false);
    CHECK(h.st.mode == Mode::HEAT);
    CHECK_EQ(c.status().failsafe_left_s, UINT32_MAX);
  }
}

static void test_run_source_kept_until_off() {
  FakeHeater h;
  fk::Controller c(&h);
  uint32_t t = 0;
  c.set_mode(Mode::HEAT, Source::PHONE);
  // Home Assistant changes things mid-run: still the phone's run, no failsafe.
  c.set_power(80, Source::HOME_ASSISTANT);
  c.set_mode(Mode::FAN, Source::HOME_ASSISTANT);
  CHECK_EQ(int(c.status().run_source), int(Source::PHONE));
  c.tick(t += 20 * MIN, false);
  CHECK(h.st.mode == Mode::FAN);
  // Off (from any source), then a start from Home Assistant: the failsafe covers this run.
  c.set_mode(Mode::OFF, Source::PHONE);
  c.tick(t += 1000, true);
  CHECK_EQ(int(c.status().run_source), int(Source::NONE));
  c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT);
  CHECK_EQ(int(c.status().run_source), int(Source::HOME_ASSISTANT));
  // The backend ends the run itself (priming done, control off): the run source clears too.
  h.st.mode = Mode::OFF;
  c.tick(t += 1000, false);
  CHECK_EQ(int(c.status().run_source), int(Source::NONE));
  c.tick(t += 20 * MIN, false);
  CHECK_EQ(c.status().failsafe_left_s, UINT32_MAX);
}

// State's run identity: one id per heat run (boot id, run number), and the seconds it has lasted.
// Fan only is not a run: a switch to it ends the run, and heat after it starts a new one.
static void test_run_identity() {
  FakeHeater h;
  fk::Controller c(&h);
  c.set_boot_id(0xBEEF);
  uint32_t t = 5000;
  c.tick(t, false);
  CHECK_EQ(c.status().run_id, 0u);
  CHECK_EQ(c.status().run_s, 0u);
  c.set_mode(Mode::HEAT, Source::PHONE);
  const uint32_t first = c.status().run_id;
  CHECK_EQ(first, 0xBEEF0001u);
  c.tick(t += 90 * 1000, false);
  CHECK_EQ(c.status().run_s, 90u);
  // Changes during the run keep its id and its clock.
  c.set_power(30, Source::HOME_ASSISTANT);
  c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::HOME_ASSISTANT);
  c.tick(t += 30 * 1000, false);
  CHECK_EQ(c.status().run_id, first);
  CHECK_EQ(c.status().run_s, 120u);
  // Fan only: the run ends at once; the session (the controller's own rules) continues.
  c.set_mode(Mode::FAN, Source::HOME_ASSISTANT);
  c.tick(t += 1000, false);
  CHECK(c.status().run_id == 0 && c.status().run_s == 0 && c.status().heat_source == Source::NONE);
  CHECK(c.status().run_source == Source::PHONE && c.status().ending_source == Source::NONE);
  // Heat again: a new run, started by who asked for heat.
  c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT);
  CHECK(c.status().run_id == 0xBEEF0002u && c.status().heat_source == Source::HOME_ASSISTANT);
  // Off: no run. The next run, started the same way, is a new one.
  c.set_mode(Mode::OFF, Source::PHONE);
  c.tick(t += 1000, false);
  CHECK_EQ(c.status().run_id, 0u);
  CHECK_EQ(c.status().run_s, 0u);
  c.set_mode(Mode::HEAT, Source::PHONE);
  c.tick(t += 1000, false);
  CHECK_EQ(c.status().run_id, 0xBEEF0003u);
  CHECK_EQ(c.status().run_s, 1u);
  // The stop and the cooldown are part of this run: the id and the source stay, the clock stops.
  h.st.state = fk::HeaterState::HEATING;
  c.tick(t += 60 * 1000, false);
  const uint32_t second = c.status().run_id;
  c.set_mode(Mode::OFF, Source::HOME_ASSISTANT);
  h.st.state = fk::HeaterState::COOLING;
  c.tick(t += 1000, false);
  CHECK(c.status().run_source == Source::NONE);  // the controller's own rules see no run
  CHECK_EQ(c.status().run_id, second);
  CHECK(c.status().ending_source == Source::PHONE);
  const uint32_t ran = c.status().run_s;
  CHECK(ran >= 61 && ran <= 62);
  c.tick(t += 5 * 60 * 1000, false);
  CHECK_EQ(c.status().run_s, ran);
  // A start during the cooldown is a new run.
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK_EQ(c.status().run_id, second + 1);
  CHECK(c.status().ending_source == Source::NONE);
  c.set_mode(Mode::OFF, Source::PHONE);
  c.tick(t += 1000, false);
  CHECK_EQ(c.status().run_id, second + 1);
  // Off for real: no run.
  h.st.state = fk::HeaterState::OFF;
  c.tick(t += 1000, false);
  CHECK_EQ(c.status().run_id, 0u);
  CHECK_EQ(c.status().run_s, 0u);
  CHECK(c.status().ending_source == Source::NONE);
  // A start the heater refuses is no run.
  c.set_mode(Mode::OFF, Source::PHONE);
  c.tick(t += 1000, false);
  h.st.answering = false;
  CHECK(!c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  c.tick(t += 1000, false);
  CHECK(c.status().run_source == Source::NONE);
  CHECK_EQ(c.status().run_id, 0u);
  h.st.answering = true;
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK_EQ(c.status().run_id, 0xBEEF0005u);  // the refused start used no number
}

static void test_failsafe_wraps_and_disabled() {
  FakeHeater h;
  fk::Controller c(&h);
  uint32_t t = UINT32_MAX - 5 * MIN;  // millis() wraps during the count
  c.tick(t, true);
  c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT);
  c.tick(t += 1000, false);
  c.tick(t += 14 * MIN, false);
  CHECK(h.st.mode == Mode::HEAT);
  c.tick(t += MIN, false);
  CHECK(h.st.mode == Mode::OFF);

  FakeHeater h2;
  fk::Controller c2(&h2);
  c2.set_failsafe_timeout(0);  // 0 = no failsafe
  c2.set_mode(Mode::HEAT, Source::HOME_ASSISTANT);
  for (uint32_t s = 1; s < 100; s++)
    c2.tick(s * MIN, false);
  CHECK(h2.st.mode == Mode::HEAT);
}

static void test_room() {
  FakeHeater h;
  fk::Controller c(&h);
  c.set_bluetooth_room(true);
  uint32_t t = 1000;
  c.tick(t, true);
  // Bluetooth until a source is chosen; no other source stands in for it.
  CHECK(c.status().room_source == fk::RoomSource::BLUETOOTH);
  c.room().home_assistant(21.0f);
  c.room().wired(19.0f, t);
  c.tick(t += 1000, true);
  CHECK(c.status().room_source == fk::RoomSource::BLUETOOTH && std::isnan(c.status().room_c));
  // The status reports the reading of every source, in use or not.
  CHECK(c.status().room_wired_c == 19.0f && c.status().room_ha_c == 21.0f && std::isnan(c.status().room_bt_c));
  // The wired sensor needs the port; 0 is not a source.
  CHECK(c.set_room_source(fk::RoomSource::WIRED, Source::PHONE).result == Result::NOT_SUPPORTED);
  CHECK(c.set_room_source(fk::RoomSource(0), Source::PHONE).result == Result::OUT_OF_RANGE);
  c.set_wired_room(true);
  CHECK(c.set_room_source(fk::RoomSource::WIRED, Source::PHONE).result == Result::OK);
  c.tick(t += 1000, true);
  CHECK(c.status().room_source == fk::RoomSource::WIRED && c.status().room_c == 19.0f);
  // The wired reading goes stale after 10 minutes: no room temperature, Home Assistant's stays unused.
  c.tick(t += 10 * MIN, true);
  CHECK(std::isnan(c.status().room_c));
  // The intake air: on every board, with its own offset; 6 is not a source.
  CHECK(c.param_set(fk::O_INTAKE, -35, Source::PHONE).result == Result::OK);
  c.set_intake_temperature(24.0f);
  CHECK(c.set_room_source(fk::RoomSource::INTAKE, Source::PHONE).result == Result::OK);
  CHECK(c.set_room_source(fk::RoomSource(6), Source::PHONE).result == Result::OUT_OF_RANGE);
  c.tick(t += 1000, true);
  CHECK(c.status().room_source == fk::RoomSource::INTAKE && c.status().room_c == 20.5f &&
        c.status().intake_c == 24.0f);

  // The HTTP API: chosen only while it is on; a reading is valid for 10 minutes; off forgets it, and
  // the choice stays. The board puts the kept choice back at its start, before the API is on.
  CHECK(c.set_room_source(fk::RoomSource::WEB_API, Source::PHONE).result == Result::NOT_SUPPORTED);
  c.set_web_room(true);
  CHECK(c.set_room_source(fk::RoomSource::WEB_API, Source::PHONE).result == Result::REFUSED);
  c.set_web_api_on(true);
  CHECK(c.set_room_source(fk::RoomSource::WEB_API, Source::PHONE).result == Result::OK);
  CHECK(std::isnan(c.status().room_c));
  c.room().web_api(18.5f, t);
  c.tick(t += 9 * MIN, true);
  CHECK(c.status().room_c == 18.5f && c.room().age_s(t) == 540);
  c.tick(t += 1 * MIN, true);
  CHECK(std::isnan(c.status().room_c));
  c.room().web_api(18.5f, t);
  c.set_web_api_on(false);
  c.tick(t += 1000, true);
  CHECK(c.status().room_source == fk::RoomSource::WEB_API && std::isnan(c.status().room_c));
  c.set_room_source(fk::RoomSource::INTAKE, Source::PHONE);
  CHECK(c.set_room_source(fk::RoomSource::WEB_API, Source::BOARD).accepted());
}

static void test_altitude_and_events() {
  FakeHeater h;
  fk::Controller c(&h);
  c.set_altitude(812.0f);
  c.tick(1, true);
  CHECK(c.status().altitude_m == 812.0f);  // the heater reports none: the board's
  h.st.altitude_m = 400.0f;
  c.tick(2, true);
  CHECK(c.status().altitude_m == 400.0f);  // the heater's own value has priority

  h.params.push_back({{1, 0, fk::Unit::SECONDS, 0, 0, 100, 1, "Preheat time"}, {true, false, 60, 0}});
  int applied = 0;
  c.on_event([&](fk::Event e, Result, uint16_t, const char *) { applied += e == fk::Event::PARAMS_APPLIED; });
  CHECK(c.param_set(1, 70, Source::HOME_ASSISTANT).result == Result::OK);
  CHECK(c.param_set(1, 170, Source::HOME_ASSISTANT).result == Result::OUT_OF_RANGE);
  CHECK(c.param_apply(Source::PHONE).result == Result::OK);
  CHECK_EQ(applied, 1);
  fk::ParamValue v;
  CHECK(h.param_get(1, v) && v.value == 70 && !v.staged);
}

// A person turns the target below the stop point in a long run: the heater goes on for 60 s from the
// last change. The board's own change of the target (a timer's settings put back) does not hold it.
static void test_target_hold() {
  FakeHeater h;
  fk::Controller c(&h);
  uint32_t t = 1000;
  auto wait = [&](uint32_t s) {
    for (uint32_t i = 0; i < s; i++)
      c.tick(t += 1000, true);
  };
  c.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
  c.param_set(fk::T_CYCLE, 1, Source::PHONE);
  c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE);
  c.set_target(21.0f, Source::PHONE);
  c.room().home_assistant(20.0f);
  wait(1);
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  h.st.state = HeaterState::HEATING;
  wait(11 * 60);  // past the minimum run time
  const int power = h.st.power;
  CHECK(c.set_target(10.0f, Source::HOME_ASSISTANT).accepted());
  wait(59);
  CHECK(h.st.mode == Mode::HEAT && h.st.power < power);  // no pause; the power goes down
  CHECK(c.set_target(12.0f, Source::PHONE).accepted());  // the time starts again
  wait(59);
  CHECK(h.st.mode == Mode::HEAT);
  CHECK(c.set_target(12.0f, Source::PHONE).accepted());  // the same target: it does not
  wait(2);
  CHECK(h.st.mode == Mode::OFF && c.status().thermo_paused);

  c.set_target(21.0f, Source::PHONE);
  h.st.state = HeaterState::OFF;
  wait(6 * 60);
  CHECK(h.st.mode == Mode::HEAT);
  h.st.state = HeaterState::HEATING;
  wait(11 * 60);
  c.set_target(10.0f, Source::BOARD);
  wait(2);
  CHECK(h.st.mode == Mode::OFF);
}

// THM-2: a start in temperature mode holds Ignition power until the run, then the ramp takes the
// demand to the thermostat's power.
static void test_start_power() {
  FakeHeater h;
  fk::Controller c(&h);
  uint32_t t = 1000;
  auto wait = [&](int seconds) {
    for (int i = 0; i < seconds; i++)
      c.tick(t += 1000, true);
  };
  auto phase = [&](HeaterState state, fk::PowerReason reason) {
    h.st.state = state;
    h.st.power_reason = uint8_t(reason);
    h.st.target_pct = 25;  // the heater reports some target: the controller shows the thermostat's
  };
  auto start_to_warm_up = [&]() {
    CHECK_EQ(h.st.power, h.ignition);
    phase(HeaterState::STARTING, fk::PowerReason::IGNITION);
    wait(60);
    CHECK_EQ(h.st.power, h.ignition);
    phase(HeaterState::STARTING, fk::PowerReason::WARM_UP);
    wait(30);
    CHECK_EQ(h.st.power, h.ignition);
  };
  auto off = [&]() {
    c.set_mode(Mode::OFF, Source::PHONE);
    phase(HeaterState::OFF, fk::PowerReason::NOT_HEATING);
    wait(1);
  };
  c.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
  c.param_set(fk::T_INTEGRAL, 0, Source::PHONE);
  c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE);
  c.set_target(20.0f, Source::PHONE);
  c.set_power(40, Source::PHONE);
  wait(1);

  // Near the target (11 % wanted): not the Power level of 40 %. The parts tell what comes after.
  c.room().home_assistant(19.8f);
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  start_to_warm_up();
  CHECK_EQ(c.status().target_pct, 11);
  CHECK_EQ(c.status().power_parts.asked, 25);
  phase(HeaterState::HEATING, fk::PowerReason::AT_TARGET);
  wait(30);
  CHECK_EQ(h.st.power, 20);  // 10 % a minute
  wait(120);
  CHECK_EQ(h.st.power, 11);
  off();

  // A cold room, with a new Ignition power. The target, the limits and the room do not move it.
  h.ignition = 30;
  c.room().home_assistant(5.0f);
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  start_to_warm_up();
  c.set_target(5.0f, Source::PHONE);
  c.param_set(fk::T_MAX_POWER, 10, Source::PHONE);
  wait(5);
  CHECK_EQ(h.st.power, 30);
  c.set_target(20.0f, Source::PHONE);
  wait(5);
  CHECK_EQ(h.st.power, 30);
  phase(HeaterState::HEATING, fk::PowerReason::AT_TARGET);
  wait(60);
  CHECK_EQ(h.st.power, 20);  // the max power applies from the run on, on the ramp
  wait(120);
  CHECK_EQ(h.st.power, 10);
  c.param_set(fk::T_MAX_POWER, 100, Source::PHONE);
  wait(60);
  CHECK_EQ(h.st.power, 20);
  off();

  // No room temperature: the same start, then the fallback power.
  c.room().home_assistant(NAN);
  c.param_set(fk::T_FALLBACK, 15, Source::PHONE);
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  start_to_warm_up();
  phase(HeaterState::HEATING, fk::PowerReason::AT_TARGET);
  wait(120);
  CHECK_EQ(h.st.power, 15);

  // A restart after a pause.
  c.param_set(fk::T_CYCLE, 1, Source::PHONE);
  c.room().home_assistant(23.0f);
  wait(11 * 60);
  CHECK(h.st.mode == Mode::OFF && c.status().thermo_paused);
  phase(HeaterState::OFF, fk::PowerReason::NOT_HEATING);
  wait(6 * 60);
  c.room().home_assistant(18.0f);
  wait(1);
  CHECK(h.st.mode == Mode::HEAT);
  start_to_warm_up();
  off();

  // From power level to temperature mode: before the flame the start's power, in the warm-up what was
  // asked, in the run the running power.
  c.param_set(fk::T_CYCLE, 0, Source::PHONE);
  for (int when = 0; when < 3; when++) {
    c.set_heat_mode(fk::HeatMode::POWER, Source::PHONE);
    CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    CHECK_EQ(h.st.power, 40);
    phase(when == 2 ? HeaterState::HEATING : HeaterState::STARTING,
          when == 0 ? fk::PowerReason::IGNITION : when == 1 ? fk::PowerReason::WARM_UP : fk::PowerReason::AT_TARGET);
    h.st.power_pct = when == 2 ? 40.0f : 12.0f;
    wait(1);
    c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE);
    wait(1);
    CHECK_EQ(h.st.power, when == 0 ? 30 : 40);
    if (when == 1) {  // the fan holds the fuel back in the warm-up: still a start
      h.st.power_reason = 7;
      wait(2);
      CHECK_EQ(h.st.power, 40);
    }
    off();
  }
}

static void test_thermostat_in_controller() {
  FakeHeater h;
  fk::Controller c(&h);
  c.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
  uint32_t t = 1000;
  c.tick(t, true);
  c.set_power(30, Source::PHONE);
  CHECK_EQ(h.st.power, 30);
  // Cycle mode on: stop 1.5 above and start 1.0 below the target (the defaults).
  CHECK(c.param_set(fk::T_CYCLE, 1, Source::PHONE).accepted());
  CHECK(c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE).accepted());
  CHECK(c.set_target(21.0f, Source::PHONE).accepted());
  c.room().home_assistant(18.0f);
  c.tick(t += 1000, true);
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK(h.st.mode == Mode::HEAT);
  CHECK_EQ(int(c.status().run_source), int(Source::PHONE));
  // The user's power stays the setting; the thermostat sets the heater's demand.
  CHECK(c.set_power(10, Source::PHONE).accepted());
  CHECK_EQ(c.status().power, 10);
  h.st.state = HeaterState::HEATING;
  for (int i = 0; i < 5; i++)
    c.tick(t += 1000, true);
  CHECK(h.st.power > 10);  // 3 degrees cold: the demand rises
  // The target shown is the thermostat's (full power, 3 degrees cold), not the ramped demand; the
  // reason is the ramp until the demand gets there. A reason of the heater's own still wins.
  h.st.target_pct = h.st.power;  // what the heater reports: the demand it was sent
  c.tick(t += 1000, true);
  CHECK_EQ(c.status().target_pct, 100);
  CHECK_EQ(c.status().power_reason, uint8_t(fk::PowerReason::RAMPING));
  // The parts of the target power, and the ramped demand that the heater was sent.
  CHECK(c.status().power_parts.code == fk::PowerParts::AT_MAX);
  CHECK_EQ(c.status().power_parts.asked, h.st.power);
  // Home Assistant's words: the ramp, then the limit that holds the power. The heater's reason wins.
  fk::Status words = c.status();
  CHECK(std::strcmp(fk::power_reason_text(words), "Ramping") == 0);
  words.power_reason = 0;
  CHECK(std::strcmp(fk::power_reason_text(words), "At maximum") == 0);
  words.power_reason = 7;
  CHECK(std::strcmp(fk::power_reason_text(words), "Fan behind") == 0);
  h.st.power_reason = 7;  // the fan is behind
  c.tick(t += 1000, true);
  CHECK_EQ(c.status().power_reason, 7);
  h.st.power_reason = 0;
  // Before the flame the heater's target (its Ignition power) stays: not the thermostat's.
  h.st.state = HeaterState::STARTING;
  h.st.power_reason = 3;
  h.st.target_pct = 25;
  c.tick(t += 1000, true);
  CHECK_EQ(c.status().target_pct, 25);
  CHECK(c.status().power_parts.code == fk::PowerParts::NONE);
  h.st.state = HeaterState::HEATING;
  h.st.power_reason = 0;
  CHECK(c.status().heat_mode == fk::HeatMode::TEMPERATURE);
  // Warm: above the stop point, the thermostat switches the heater off after its minimum run time
  // (10 min). The run continues.
  c.room().home_assistant(23.0f);
  for (int i = 0; i < 3; i++)
    c.tick(t += 1000, true);
  CHECK(h.st.mode == Mode::HEAT);
  for (int i = 0; i < 10 * 60; i++)
    c.tick(t += 1000, true);
  CHECK(h.st.mode == Mode::OFF);
  CHECK(c.status().mode == Mode::HEAT);
  CHECK_EQ(int(c.status().run_source), int(Source::PHONE));
  CHECK(c.status().thermo_paused);  // through the pause's cooldown too
  CHECK_EQ(c.status().power_reason, uint8_t(fk::PowerReason::THERMOSTAT_PAUSE));
  CHECK(c.status().power_parts.code == fk::PowerParts::NONE);
  h.st.state = HeaterState::OFF;
  // Cool again, but the minimum off time (5 min) holds it.
  c.room().home_assistant(19.0f);
  c.tick(t += 1000, true);
  CHECK(h.st.mode == Mode::OFF);
  c.tick(t += 5 * MIN, true);
  c.tick(t += 1000, true);
  CHECK(h.st.mode == Mode::HEAT);  // a new start
  CHECK(!c.status().thermo_paused);
  // An off from the user ends the run and the pause.
  CHECK(c.set_mode(Mode::OFF, Source::PHONE).accepted());
  CHECK(c.status().mode == Mode::OFF);
  CHECK(!c.status().thermo_paused);

  // A pause shows as state 9 once the heater is off, with the run's id, through two cycles.
  auto wait = [&](uint32_t ms) {
    for (uint32_t end = t + ms; t < end;)
      c.tick(t += 1000, true);
  };
  c.room().home_assistant(18.0f);
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  h.st.state = HeaterState::HEATING;
  c.tick(t += 1000, true);
  const uint32_t run = c.status().run_id;
  CHECK(run != 0);
  for (int cycle = 0; cycle < 2; cycle++) {
    c.room().home_assistant(23.0f);
    wait(11 * MIN);
    CHECK(h.st.mode == Mode::OFF);
    h.st.state = HeaterState::COOLING;
    c.tick(t += 1000, true);
    CHECK(c.status().state == HeaterState::COOLING && c.status().thermo_paused);
    h.st.state = HeaterState::OFF;
    c.tick(t += 1000, true);
    CHECK(c.status().state == HeaterState::PAUSED);
    CHECK_EQ(c.status().run_id, run);
    c.room().home_assistant(19.0f);
    wait(6 * MIN);
    CHECK(h.st.mode == Mode::HEAT);
    h.st.state = HeaterState::HEATING;
    c.tick(t += 1000, true);
    CHECK(c.status().state == HeaterState::HEATING);
    CHECK_EQ(c.status().run_id, run);
  }
  // Fan only during a pause is a new start: it goes through the start checks, and a refusal keeps
  // the held run.
  c.room().home_assistant(23.0f);
  wait(11 * MIN);
  h.st.state = HeaterState::OFF;
  c.tick(t += 1000, true);
  CHECK(c.status().state == HeaterState::PAUSED);
  h.st.supply_v = 25.0f;  // the 11.5 V cut-off does not fit this supply
  CHECK(c.set_mode(Mode::FAN, Source::HOME_ASSISTANT).result == Result::MISMATCH);
  CHECK(h.st.mode == Mode::OFF && c.status().thermo_paused && c.status().mode == Mode::HEAT);
  h.st.supply_v = 12.8f;
  CHECK(c.set_mode(Mode::FAN, Source::HOME_ASSISTANT).accepted());
  CHECK(h.st.mode == Mode::FAN && !c.status().thermo_paused);
  CHECK_EQ(int(c.status().run_source), int(Source::HOME_ASSISTANT));
  CHECK(c.set_mode(Mode::OFF, Source::PHONE).accepted());

  // Warm enough at the start: armed, not started.
  FakeHeater h2;
  fk::Controller c2(&h2);
  c2.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
  c2.tick(1000, true);
  c2.param_set(fk::T_CYCLE, 1, Source::BOARD);
  c2.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::BOARD);
  c2.set_target(20.0f, Source::BOARD);
  c2.room().home_assistant(25.0f);
  c2.tick(2000, true);
  CHECK(c2.set_mode(Mode::HEAT, Source::HOME_ASSISTANT).accepted());
  CHECK(h2.st.mode == Mode::OFF);
  CHECK(c2.status().mode == Mode::HEAT);
  CHECK_EQ(int(c2.status().run_source), int(Source::HOME_ASSISTANT));
  CHECK(c2.status().thermo_paused);  // a run that begins paused
  // A check up during the held run is refused, and the run stays held.
  const fk::Outcome ck = c2.set_mode(Mode::CHECKUP, Source::PHONE);
  CHECK(ck.result == Result::NOT_OFF && std::string(ck.reason) == "a heat run is on: stop it first");
  CHECK(c2.status().mode == Mode::HEAT && c2.status().thermo_paused && h2.st.mode == Mode::OFF);
  // A change to the power setting during a hold-off starts the heater.
  c2.set_heat_mode(fk::HeatMode::POWER, Source::BOARD);
  c2.tick(3000, true);
  CHECK(h2.st.mode == Mode::HEAT);

  // Heat in temperature mode during fan only, the room warm: the fan stops and the run is held.
  FakeHeater h3;
  fk::Controller c3(&h3);
  c3.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
  c3.tick(1000, true);
  c3.param_set(fk::T_CYCLE, 1, Source::BOARD);
  c3.room().home_assistant(25.0f);
  c3.tick(2000, true);
  CHECK(c3.set_mode(Mode::FAN, Source::PHONE).accepted());
  h3.st.state = HeaterState::FAN_ONLY;
  c3.tick(3000, true);
  c3.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE);
  c3.set_target(20.0f, Source::PHONE);
  CHECK(c3.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK(h3.st.mode == Mode::OFF && c3.status().mode == Mode::HEAT && c3.status().thermo_paused);
}

// A temperature-mode heat run the thermostat holds off, armed while the room is warm.
static void held_run(FakeHeater &h, fk::Controller &c, uint32_t &t) {
  c.tick(t, true);
  c.param_set(fk::T_CYCLE, 1, Source::BOARD);
  c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::BOARD);
  c.set_target(20.0f, Source::BOARD);
  c.room().home_assistant(25.0f);
  c.tick(t += 1000, true);
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK(h.st.mode == Mode::OFF);
  CHECK(c.status().mode == Mode::HEAT);
}

static void test_thermostat_safety() {
  // The controller drops the Home Assistant room temperature while the API is disconnected.
  {
    FakeHeater h;
    fk::Controller c(&h);
    c.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
    c.room().home_assistant(17.0f);
    c.tick(1000, true);
    CHECK(c.status().room_c == 17.0f);
    c.tick(2000, false);
    CHECK(std::isnan(c.status().room_c));
  }
  // The controller accepts a held run only when the heater can start now.
  {
    FakeHeater h;
    fk::Controller c(&h);
    c.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
    c.tick(1000, true);
    c.param_set(fk::T_CYCLE, 1, Source::BOARD);
    c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::BOARD);
    c.set_target(20.0f, Source::BOARD);
    c.room().home_assistant(25.0f);
    c.tick(2000, true);
    h.st.answering = false;
    CHECK(c.set_mode(Mode::HEAT, Source::PHONE).result == Result::NO_REPLY);
    h.st.answering = true;
    h.st.state = HeaterState::COOLING;
    CHECK(c.set_mode(Mode::HEAT, Source::PHONE).result == Result::NOT_OFF);
    h.st.state = HeaterState::OFF;
    h.st.update_running = true;
    CHECK(c.set_mode(Mode::HEAT, Source::PHONE).result == Result::BUSY);
    h.st.update_running = false;
    CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    CHECK(c.status().mode == Mode::HEAT);
  }
  // A fault while the thermostat holds the heater off ends the run.
  {
    FakeHeater h;
    fk::Controller c(&h);
    c.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
    uint32_t t = 1000;
    held_run(h, c, t);
    h.st.fault = fk::Fault::OVERHEAT;
    c.room().home_assistant(10.0f);
    for (int i = 0; i < 20 * 60; i++)
      c.tick(t += 1000, true);
    CHECK(h.st.mode == Mode::OFF);
    CHECK(c.status().mode == Mode::OFF);
  }
  // A restart in a held run passes the start checks (here a battery below the cut-off): refused, the
  // heater stays off and the run stays held (the step that makes the check ends it). The same for the
  // restart at the power setting.
  for (int power = 0; power < 2; power++) {
    FakeHeater h;
    fk::Controller c(&h);
    c.set_room_source(fk::RoomSource::HOME_ASSISTANT, Source::PHONE);
    uint32_t t = 1000;
    held_run(h, c, t);
    c.add_start_check([](Source, Mode) { return fk::Outcome::refuse(Result::REFUSED, "battery low"); });
    if (power)
      c.set_heat_mode(fk::HeatMode::POWER, Source::BOARD);
    c.room().home_assistant(10.0f);
    for (int i = 0; i < 20 * 60; i++)
      c.tick(t += 1000, true);
    CHECK(h.st.mode == Mode::OFF);
    CHECK(c.status().mode == Mode::HEAT && c.restart_refused());
  }
}

static void test_tuning_params() {
  FakeHeater h;
  h.params.push_back({{1, 0, fk::Unit::SECONDS, 0, 0, 100, 1, "Preheat time"}, {true, false, 60, 0}});
  fk::Controller c(&h);
  int saved = 0;
  c.on_tuning_changed([&](const fk::Tuning &) { saved++; });
  // The heater's parameters first, then the board's own.
  CHECK_EQ(c.param_count(), 1 + fk::Tuning::count());
  fk::ParamInfo pi;
  CHECK(c.param_info(0, pi) && pi.id == 1);
  CHECK(c.param_info(1, pi) && pi.id == fk::T_FUEL_TRIM && (pi.flags & fk::pflag::BOARD));
  fk::ParamValue v;
  CHECK(c.param_get(fk::T_BAND, v) && v.value == 20);  // 2.0 C
  CHECK(c.param_set(fk::T_BAND, 15, Source::PHONE).accepted());
  CHECK(c.param_get(fk::T_BAND, v) && v.value == 15);
  CHECK_EQ(saved, 1);
  CHECK(c.param_set(fk::T_BAND, 7, Source::PHONE).result == Result::OUT_OF_RANGE);  // not on a 5 step
  // The controller does not store live trims. They go to the heater with the altitude trim.
  CHECK(c.param_set(fk::T_FUEL_TRIM, -5, Source::PHONE).accepted());
  CHECK_EQ(saved, 1);
  CHECK_EQ(h.fuel_trim, -5);
  c.tick(4000, true);
  CHECK_EQ(c.status().fuel_trim_pct, -5);                 // Telemetry: the trim in effect
  CHECK_EQ(int(c.status().altitude_trim_pct), INT8_MIN);  // altitude trim off
  CHECK(c.param_set(fk::A_ENABLED, 1, Source::PHONE).accepted());
  CHECK(c.param_set(fk::A_OFFSET, 0, Source::PHONE).accepted());
  c.set_altitude(2000.0f);  // 10 % less fuel per 1000 m above 1000 m by default
  c.tick(5000, true);
  CHECK_EQ(h.fuel_trim, -15);
  CHECK_EQ(c.status().altitude_trim_pct, -10);
  CHECK_EQ(c.status().fuel_trim_pct, -15);
  CHECK(c.status().altitude_smoothed_m == 2000.0f);
  // The offset corrects the board's reading: shown and trimmed on.
  CHECK(c.param_set(fk::A_OFFSET, -500, Source::PHONE).accepted());
  c.set_altitude(1000.0f);
  c.tick(6000, true);
  CHECK(c.status().altitude_m == 500.0f);
  // Stored and loaded back.
  fk::Tuning::Store st;
  c.tuning().save(st);
  FakeHeater h2;
  fk::Controller c2(&h2);
  c2.load_tuning(st);
  CHECK(c2.param_get(fk::T_BAND, v) && v.value == 15);
  CHECK(c2.param_get(fk::T_FUEL_TRIM, v) && v.value == 0);  // live: not stored
  st.check = 0;
  FakeHeater h3;
  fk::Controller c3(&h3);
  c3.load_tuning(st);
  CHECK(c3.param_get(fk::T_BAND, v) && v.value == 20);  // damaged record: defaults
  // A record from an older build: the load skips an id that this build does not know. A setting
  // that the record does not have keeps its default. An out-of-range value is held to its range.
  fk::Tuning::Store old{};
  old.check = fk::Tuning::STORE_CHECK;
  old.count = 4;
  old.items[0] = {fk::T_BAND, 30};
  old.items[1] = {0x1FF, 7};             // no such setting
  old.items[2] = {fk::B_CUTOFF, 9999};   // held to 28.0 V
  old.items[3] = {fk::T_INTEGRAL, 0};    // off, not the default
  FakeHeater h5;
  fk::Controller c5(&h5);
  c5.load_tuning(old);
  CHECK(c5.param_get(fk::T_BAND, v) && v.value == 30);
  CHECK(c5.param_get(fk::T_INTEGRAL, v) && v.value == 0);
  CHECK(c5.param_get(fk::B_CUTOFF, v) && v.value == 280);
  CHECK(c5.param_get(fk::F_PUMP_SIZE, v) && v.value == 220);  // not in the record: default
  old.count = fk::Tuning::STORE_MAX + 1;
  FakeHeater h6;
  fk::Controller c6(&h6);
  c6.load_tuning(old);
  CHECK(c6.param_get(fk::T_BAND, v) && v.value == 20);  // a broken count: defaults
  // The save stores everything except the live trims.
  c.tuning().save(st);
  CHECK_EQ(st.count, fk::Tuning::count() - 2);
  // The record of a board before a setting was added: each kept value stays, the new one is at its default.
  FakeHeater h7;
  fk::Controller c7(&h7);
  fk::Tuning::Store before{};
  before.check = fk::Tuning::STORE_CHECK;
  for (size_t i = 0; i < st.count; i++) {
    if (st.items[i].id == fk::O_WEB_API)
      continue;
    fk::ParamInfo p;
    for (size_t k = 0; k < fk::Tuning::count(); k++)
      if (fk::Tuning::info(k, p) && p.id == st.items[i].id)
        break;
    before.items[before.count++] = {p.id, p.def == p.max ? p.min : p.max};  // none at its default
  }
  CHECK_EQ(before.count, 39);
  c7.load_tuning(before);
  for (size_t i = 0; i < before.count; i++)
    CHECK(c7.param_get(before.items[i].id, v) && v.value == before.items[i].value);
  CHECK(c7.param_get(fk::O_WEB_API, v) && v.value == 0);
  // A heater without parameters still has the board's.
  FakeHeater h4;
  h4.caps = 0;
  fk::Controller c4(&h4);
  CHECK_EQ(c4.param_count(), fk::Tuning::count());
  CHECK(c4.param_set(fk::T_CYCLE, 1, Source::PHONE).accepted());
  CHECK(c4.param_set(1, 1, Source::PHONE).result == Result::NOT_SUPPORTED);
  // Fault reset goes to the heater.
  h.st.fault = fk::Fault::GLOW_PLUG;
  CHECK(c.reset_fault(Source::PHONE).accepted());
  CHECK_EQ(h.fault_resets, 1);
  // The self-test runs again only when it failed, with the heater off: it never clears a run's fault.
  h.st.answering = true;
  h.st.state = fk::HeaterState::OFF;
  CHECK(c.rerun_self_test(Source::USB).result == Result::REFUSED);
  h.st.self_test_failed = 1u << 4;
  h.st.state = fk::HeaterState::COOLING;
  CHECK(c.rerun_self_test(Source::USB).result == Result::NOT_OFF);
  CHECK_EQ(h.fault_resets, 1);
  h.st.state = fk::HeaterState::OFF;
  CHECK(c.rerun_self_test(Source::USB).accepted());
  CHECK_EQ(h.fault_resets, 2);
}

// Every board setting has its Home Assistant entity in packages/flamekeeper.yaml, with the
// setting's name (one exception), and for a number its range and step: a switch for an on/off setting.
static void test_home_assistant_names() {
  struct Item {
    std::string section, name;
    double multiply{1}, min{NAN}, max{NAN}, step{1};
  };
  std::map<long, Item> items;
  std::string path = __FILE__;
  path = path.substr(0, path.rfind('/')) + "/../../../packages/flamekeeper.yaml";
  std::ifstream in(path);
  CHECK(in.good());
  std::string line, section;
  Item item;
  long id = -1;
  auto keep = [&]() {
    if (id >= 0)
      items[id] = item;
    item = Item();
    item.section = section;
    id = -1;
  };
  while (std::getline(in, line)) {
    const size_t hash = line.find(" #");
    if (hash != std::string::npos)
      line.erase(hash);
    if (!line.empty() && line[0] != ' ' && line[0] != '#') {
      keep();
      section = line.substr(0, line.find(':'));
      item.section = section;
      continue;
    }
    if (line.rfind("  - ", 0) == 0)
      keep();
    const size_t colon = line.find(": ");
    if ((section != "number" && section != "switch") || colon == std::string::npos)
      continue;
    std::string key = line.substr(0, colon), value = line.substr(colon + 2);
    key.erase(0, key.find_first_not_of(" -"));
    value.erase(value.find_last_not_of(' ') + 1);
    if (key == "name")
      item.name = value;
    else if (key == "parameter")
      id = std::stol(value, nullptr, 0);
    else if (key == "multiply")
      item.multiply = std::stod(value);
    else if (key == "min_value")
      item.min = std::stod(value);
    else if (key == "max_value")
      item.max = std::stod(value);
    else if (key == "step")
      item.step = std::stod(value);
  }
  keep();
  CHECK_EQ(items.size(), fk::Tuning::count());
  for (size_t i = 0; i < fk::Tuning::count(); i++) {
    fk::ParamInfo pi;
    CHECK(fk::Tuning::info(i, pi));
    auto it = items.find(pi.id);
    if (it == items.end()) {
      std::printf("FAIL no Home Assistant entity for 0x%X \"%s\"\n", pi.id, pi.name);
      g_failures++;
      continue;
    }
    const Item &e = it->second;
    // The one entity with a name of its own: a rename makes a new entity.
    const char *name = pi.id == fk::T_INTEGRAL ? "Thermostat catch-up time" : pi.name;
    if (e.name != name) {
      std::printf("FAIL 0x%X: Home Assistant \"%s\", expected \"%s\"\n", pi.id, e.name.c_str(), name);
      g_failures++;
    }
    if (pi.unit == fk::Unit::ON_OFF) {
      CHECK(e.section == "switch");
      continue;
    }
    const double scale = std::pow(10.0, pi.decimals);
    CHECK(e.section == "number");
    CHECK(e.multiply == scale);
    CHECK(std::lround(e.min * scale) == pi.min && std::lround(e.max * scale) == pi.max);
    CHECK(std::lround(e.step * scale) == pi.step);
  }
}

// The fault and reason table (controller.cpp): every reason the safety MCU sends has a text and an
// alert; the fan stall is the one it retries; Home Assistant's texts.
static void test_fault_table() {
  using fk::Fault;
  using fk::FaultAlert;
  using fk::Reason;
  for (unsigned r = 0; r <= uint8_t(Reason::NO_STARTS); r++) {
    if (r == 20)
      continue;  // not used (CO-2)
    const char *t = fk::reason_text(uint8_t(r));
    CHECK(t != nullptr);
    if (t != nullptr) {
      CHECK((r == 0) == (t[0] == '\0'));
      CHECK(std::strlen(t) <= 70);  // fits "heater fault: <fault> (<reason> again: ...)"
    }
  }
  CHECK(fk::reason_text(uint8_t(Reason::NO_STARTS) + 1) == nullptr);  // a code not in the table yet
  CHECK(fk::reason_text(0xFF) == nullptr);
  for (unsigned r = 0; r < 256; r++)
    CHECK(fk::reason_retried(uint8_t(r)) == (r == uint8_t(Reason::FAN_STALL) || r == uint8_t(Reason::FAN_SPIN_UP)));
  // Alerts: by the reason when known, else by the fault.
  CHECK(fk::fault_alert(Fault::NONE, uint8_t(Reason::CO)) == FaultAlert::NONE);
  CHECK(fk::fault_alert(Fault::FAN, uint8_t(Reason::FAN_STALL)) == FaultAlert::BURN);
  CHECK(fk::fault_alert(Fault::CO, uint8_t(Reason::CO)) == FaultAlert::CO_ALARM);
  CHECK(fk::fault_alert(Fault::CO, 0) == FaultAlert::CO_ALARM);
  CHECK(fk::fault_alert(Fault::CONTROLLER, uint8_t(Reason::TICK)) == FaultAlert::BURN);
  CHECK(fk::fault_alert(Fault::CONTROLLER, 0) == FaultAlert::BURN);
  CHECK(fk::fault_alert(Fault::CO, 0xEE) == FaultAlert::CO_ALARM);  // an unknown reason: by fault
  CHECK(fk::fault_alert(Fault::GLOW_PLUG, uint8_t(Reason::PLUG_TYPE)) == FaultAlert::BURN);
  CHECK(fk::fault_alert(Fault(99), 0) == FaultAlert::BURN);  // a fault code not in the table
  CHECK(std::strcmp(fk::fault_name(Fault::CO), "Carbon monoxide too high") == 0);
  CHECK(std::strcmp(fk::fault_name(Fault(99)), "Other fault") == 0);

  // The fan stall retry: only while it starts or runs fan only.
  fk::HeaterStatus s;
  s.answering = true;
  s.fault = Fault::FAN;
  s.fault_reason = uint8_t(Reason::FAN_STALL);
  const HeaterState states[] = {HeaterState::OFF,      HeaterState::STARTING, HeaterState::HEATING,
                                HeaterState::FAN_ONLY, HeaterState::STOPPING, HeaterState::COOLING};
  for (HeaterState st : states) {
    s.state = st;
    CHECK(fk::fault_retrying(s) == (st == HeaterState::STARTING || st == HeaterState::FAN_ONLY));
  }
  char text[128];
  s.state = HeaterState::STARTING;
  fk::fault_reason_text(s, text, sizeof(text));
  CHECK(std::strcmp(text, "The fan stalled: trying again") == 0);
  s.fault_reason = uint8_t(Reason::FAN_SPIN_UP);
  s.state = HeaterState::FAN_ONLY;
  CHECK(fk::fault_retrying(s));
  s.state = HeaterState::OFF;  // the lockout, or a stop during the wait
  fk::fault_reason_text(s, text, sizeof(text));
  CHECK(std::strcmp(text, "The fan did not reach its speed") == 0);
  s.fault = Fault::GLOW_PLUG;
  s.fault_reason = uint8_t(Reason::GLOW_STAGE);
  s.state = HeaterState::STARTING;
  CHECK(!fk::fault_retrying(s));
  s.fault = Fault::CO;
  s.fault_reason = uint8_t(Reason::CO);
  fk::fault_reason_text(s, text, sizeof(text));
  CHECK(std::strcmp(text, "Carbon monoxide alarm") == 0);
  s.fault_reason = 0;
  fk::fault_reason_text(s, text, sizeof(text));
  CHECK(std::strcmp(text, "None") == 0);
  s.fault_reason = 42;
  fk::fault_reason_text(s, text, sizeof(text));
  CHECK(std::strcmp(text, "Reason 42") == 0);
  s.answering = false;
  fk::fault_reason_text(s, text, sizeof(text));
  CHECK(std::strcmp(text, "None") == 0);
  s.fault = Fault::FAN;
  s.fault_reason = uint8_t(Reason::FAN_STALL);
  s.state = HeaterState::STARTING;
  CHECK(!fk::fault_retrying(s));  // not answering: nothing is known
  // The text shows the reason for a normal stop. There is no alert, because there is no fault.
  s.answering = true;
  s.fault = Fault::NONE;
  s.fault_reason = uint8_t(Reason::DEADMAN);
  s.state = HeaterState::OFF;
  fk::fault_reason_text(s, text, sizeof(text));
  CHECK(std::strcmp(text, "The board lost contact with the heater") == 0);
  CHECK(!fk::fault_retrying(s));

  // The CO sensor's state.
  const char *const co[] = {"Not installed", "Warming up", "Learning clean air", "OK", "Alarm", "Sensor fault", "Too cold",
                            "Unknown"};
  for (unsigned i = 0; i < 8; i++) {
    s.co_state = uint8_t(i);
    CHECK(std::strcmp(fk::co_state_name(s), co[i]) == 0);
  }
  s.co_state = 0;
  s.answering = false;
  CHECK(std::strcmp(fk::co_state_name(s), "Unknown") == 0);  // not "not fitted"

  // The heater firmware texts.
  FakeHeater h;
  fk::Controller c(&h);
  CHECK(std::strcmp(fk::heater_firmware_text(h), "Unknown") == 0);
  CHECK(std::strcmp(fk::firmware_update_status(c.status(), h), "Not available") == 0);
}

// A board that is not set up refuses every kind of run from every source. Its specifications read
// "not known". It always accepts off.
static void test_not_set_up_refuses_runs() {
  FakeHeater h;
  fk::Controller c{&h};
  c.load_configured(false);
  const Source sources[] = {Source::PHONE, Source::HOME_ASSISTANT, Source::BOARD, Source::TIMER, Source::FROST,
                            Source::HTTP_API, Source::RELAY_APP};
  for (Source src : sources)
    for (Mode m : {Mode::HEAT, Mode::FAN, Mode::PRIME}) {
      fk::Outcome o = c.set_mode(m, src);
      CHECK(o.result == Result::NOT_SET_UP);
      CHECK(std::strcmp(o.reason, "set up needed: finish the heater's setup in the app") == 0);
      CHECK(h.st.mode == Mode::OFF);
    }
  CHECK(c.set_mode(Mode::OFF, Source::PHONE).accepted());
  fk::ParamValue v;
  CHECK(c.param_get(fk::F_PUMP_SIZE, v) && !v.known);
  CHECK(c.param_get(fk::T_BAND, v) && v.known);  // not a specification
  CHECK(!c.status().configured);
}

// SETUP is all or nothing: one value out of range writes nothing. When all values are good, the
// controller writes the board's settings and the heater's. The board is set up when the heater
// confirms.
static void test_setup_all_or_nothing() {
  FakeHeater h;
  auto add = [&h](uint16_t id, fk::Unit unit, uint8_t dec, int32_t lo, int32_t hi, int32_t v) {
    h.params.push_back({{id, fk::pflag::NEEDS_OFF, unit, dec, lo, hi, 1, "x"}, {true, false, v, 0}});
  };
  add(0x80, fk::Unit::HERTZ, 1, 5, 30, 10);
  add(0x81, fk::Unit::HERTZ, 1, 20, 60, 40);
  add(0x82, fk::Unit::RPM, 0, 1000, 3000, 1500);
  add(0x83, fk::Unit::RPM, 0, 3000, 5000, 4000);
  fk::Controller c{&h};
  c.load_configured(false);
  c.set_gauge_params({0x80, 0x81, 9, 0x82, 0x83, 0, 0, 0});
  std::vector<std::pair<int, int>> events;  // event, result
  c.on_event([&](fk::Event e, Result r, uint16_t, const char *) { events.push_back({int(e), int(r)}); });
  fk::Controller::SetupValues v{120, 430, 1450, 4800, 220, 115, 1};
  // Fan high out of the heater's range: refused, nothing written.
  fk::Controller::SetupValues bad = v;
  bad.fan_high_rpm = 5200;
  fk::Outcome o = c.setup(bad, Source::PHONE);
  CHECK(o.result == Result::OUT_OF_RANGE);
  CHECK(std::strstr(o.reason, "fan speed high") != nullptr);
  CHECK(!c.configured());
  CHECK_EQ(h.params[3].value.value, 4000);
  CHECK(!h.params[0].value.staged);
  CHECK_EQ(c.tuning().extra(fk::B_CUTOFF), 115);  // its default, untouched (only the copy changed)
  // A board value out of range: refused, nothing written.
  bad = v;
  bad.pump_size = 5000;
  CHECK(c.setup(bad, Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK_EQ(h.params[0].value.value, 10);
  // The heater runs, or the user has staged changes: refused, nothing staged.
  h.st.state = HeaterState::HEATING;
  CHECK(c.setup(v, Source::PHONE).result == Result::NOT_OFF);
  h.st.state = HeaterState::OFF;
  h.st.params_pending = 1;
  CHECK(c.setup(v, Source::PHONE).result == Result::BUSY);
  h.st.params_pending = 0;
  CHECK(!h.params[0].value.staged);
  // The heater refuses its third value: the two staged before it are discarded.
  h.refuse_id = 0x82;
  CHECK(c.setup(v, Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK(!h.params[0].value.staged && !h.params[1].value.staged && h.params[0].value.value == 10);
  CHECK(!c.configured());
  h.refuse_id = 0;
  // The heater never confirms: after SETUP_WAIT_MS, event 09 with NO_REPLY, and not set up.
  h.silent_apply = true;
  c.tick(1000, true);
  CHECK(c.setup(v, Source::PHONE).result == Result::STORED);
  const size_t seen = events.size();
  c.tick(1000 + fk::Controller::SETUP_WAIT_MS - 1, true);
  CHECK_EQ(events.size(), seen);
  c.tick(1000 + fk::Controller::SETUP_WAIT_MS, true);
  CHECK(events.size() == seen + 1 && events.back().first == int(fk::Event::SETUP) &&
        events.back().second == int(Result::NO_REPLY));
  CHECK(!c.configured());
  h.silent_apply = false;
  h.param_discard();
  // All good: written, applied, set up.
  v.cutoff = 230;
  CHECK(c.setup(v, Source::PHONE).accepted());
  CHECK(c.configured());
  CHECK_EQ(h.params[0].value.value, 12);
  CHECK_EQ(h.params[1].value.value, 43);
  CHECK_EQ(h.params[2].value.value, 1450);
  CHECK_EQ(h.params[3].value.value, 4800);
  CHECK_EQ(c.tuning().extra(fk::B_CUTOFF), 230);
  CHECK(!events.empty() && events.back().first == int(fk::Event::SETUP) && events.back().second == 0);
  fk::ParamValue pv;
  CHECK(c.param_get(fk::F_PUMP_SIZE, pv) && pv.known && pv.value == 220);
  h.st.supply_v = 25.0f;  // a 24 V supply, as the 23.0 V cut-off says
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK(c.set_mode(Mode::OFF, Source::PHONE).accepted());

  // The safety MCU says in HELLO that it runs default settings (its saved ones were missing or
  // refused): the board is not set up, and starts are refused until SETUP runs again. The same
  // HELLO, still read after that SETUP, does not undo it; the next HELLO without the bit leaves it.
  std::vector<int> configured_cb;
  c.on_configured_changed([&](bool on) { configured_cb.push_back(on); });
  h.st.mcu_hellos = 1;
  h.st.mcu_checks = LINK_CHECK_PARAMS_DEFAULT;
  c.tick(1000, false);
  CHECK(!c.configured() && configured_cb.size() == 1 && configured_cb[0] == 0);
  fk::Outcome refused = c.set_mode(Mode::HEAT, Source::PHONE);
  CHECK(refused.result == Result::NOT_SET_UP);
  CHECK(std::strcmp(refused.reason, "set up needed: finish the heater's setup in the app") == 0);
  CHECK(c.setup(v, Source::PHONE).accepted() && c.configured());
  c.tick(2000, false);
  CHECK(c.configured());
  h.st.mcu_hellos = 2;
  h.st.mcu_checks = 0;
  c.tick(3000, false);
  CHECK(c.configured() && c.set_mode(Mode::HEAT, Source::PHONE).accepted());
}

// At every start from off, the controller compares the low battery cut-off with the measured supply.
// It refuses a cut-off for the other system (18 V or more is for 24 V), and names both values. There
// is no check when the cut-off is off or when there is no supply reading.
static void test_cutoff_check() {
  FakeHeater h;
  fk::Controller c{&h};
  h.st.supply_v = 25.1f;  // a 24 V supply; the cut-off is 11.5 V (its default)
  fk::Outcome o = c.set_mode(Mode::HEAT, Source::PHONE);
  CHECK(o.result == Result::MISMATCH);
  CHECK(std::strcmp(o.reason, "Low battery cut-off is 11.5 V but the supply reads 25.1 V: correct it in Settings") == 0);
  CHECK(h.st.mode == Mode::OFF);
  h.st.supply_v = 13.2f;  // a 12 V system that charges
  CHECK(c.set_mode(Mode::FAN, Source::HOME_ASSISTANT).accepted());
  CHECK(c.set_mode(Mode::OFF, Source::HOME_ASSISTANT).accepted());
  h.st.supply_v = NAN;  // no reading: no check
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK(c.set_mode(Mode::OFF, Source::PHONE).accepted());
  CHECK(c.param_set(fk::B_CUTOFF, 230, Source::PHONE).accepted());  // 23.0 V on a 12 V supply
  h.st.supply_v = 12.8f;
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).result == Result::MISMATCH);
  h.st.supply_v = 26.4f;
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK(c.set_mode(Mode::OFF, Source::PHONE).accepted());
  CHECK(c.param_set(fk::B_CUTOFF, 0, Source::PHONE).accepted());  // off: no check
  h.st.supply_v = 12.8f;
  CHECK(c.set_mode(Mode::HEAT, Source::PHONE).accepted());
}

// PUMP_SIZE_SET. A different pump: Pump min, Pump max and the prime rate follow (the same fuel per
// hour, at their step; the prime rate held to its range), applied in the heater first; the size is set only when the heater confirms. A refused apply
// sets nothing. how = 0 only sets the size.
static void test_pump_size() {
  FakeHeater h;
  auto add = [&h](uint16_t id, int32_t lo, int32_t hi, int32_t step, int32_t v) {
    h.params.push_back({{id, fk::pflag::NEEDS_OFF, fk::Unit::HERTZ, 2, lo, hi, step, "x"}, {true, false, v, 0}});
  };
  add(0x01, 50, 400, 5, 120);   // Pump min 1.20 Hz
  add(0x02, 100, 600, 5, 430);  // Pump max 4.30 Hz
  add(0x04, 100, 1000, 10, 800);  // Prime rate 8.00 Hz
  fk::Controller c{&h};
  c.set_gauge_params({0x01, 0x02, 0, 0, 0, 0, 0, 0, 0x04});
  fk::ParamValue v;
  CHECK(c.param_get(fk::F_PUMP_SIZE, v) && v.value == 220);  // 0.0220 mL per stroke
  // 0.022 mL -> 0.016 mL: 1.20 x 22 / 16 = 1.65 Hz, 4.30 x 22 / 16 = 5.9125 -> 5.90 Hz; the prime
  // rate 8.00 x 22 / 16 = 11 Hz is held to its 10 Hz.
  CHECK(c.set_pump_size(160, true, Source::PHONE).accepted());
  CHECK_EQ(h.params[0].value.value, 165);
  CHECK_EQ(h.params[1].value.value, 590);
  CHECK_EQ(h.params[2].value.value, 1000);
  CHECK(c.param_get(fk::F_PUMP_SIZE, v) && v.value == 160);
  // A pump of 0.010 mL puts Pump max above the pump's 6 Hz limit: refused, nothing written.
  fk::Outcome o = c.set_pump_size(100, true, Source::PHONE);
  CHECK(o.result == Result::OUT_OF_RANGE);
  CHECK(std::strcmp(o.reason, "this pump is too small: pump max would be 9.45 Hz, above the 6 Hz pump limit") == 0);
  CHECK_EQ(h.params[1].value.value, 590);
  CHECK(!h.params[0].value.staged && !h.params[1].value.staged);
  CHECK(c.set_pump_size(5000, true, Source::PHONE).result == Result::OUT_OF_RANGE);
  // The heater refuses the apply: neither the rates nor the size change.
  h.refuse_apply = true;
  CHECK(c.set_pump_size(220, true, Source::PHONE).result == Result::REFUSED);
  CHECK_EQ(h.params[0].value.value, 165);
  CHECK_EQ(h.params[1].value.value, 590);
  CHECK(c.param_get(fk::F_PUMP_SIZE, v) && v.value == 160);
  h.refuse_apply = false;
  // Not off: refused before anything is staged.
  h.st.state = HeaterState::HEATING;
  CHECK(c.set_pump_size(220, true, Source::PHONE).result == Result::NOT_OFF);
  CHECK(!h.params[0].value.staged);
  h.st.state = HeaterState::OFF;
  // how = 0: the size only.
  CHECK(c.set_pump_size(220, false, Source::PHONE).accepted());
  CHECK(c.param_get(fk::F_PUMP_SIZE, v) && v.value == 220);
  CHECK_EQ(h.params[0].value.value, 165);
  // No pump rate settings: not supported.
  FakeHeater bare;
  fk::Controller c2{&bare};
  CHECK(c2.set_pump_size(160, true, Source::PHONE).result == Result::NOT_SUPPORTED);
}

int main() {
  test_checks();
  test_same_checks_every_source();
  test_failsafe_ha_run();
  test_failsafe_not_for_other_runs();
  test_run_source_kept_until_off();
  test_run_identity();
  test_failsafe_wraps_and_disabled();
  test_room();
  test_target_hold();
  test_altitude_and_events();
  test_start_power();
  test_thermostat_in_controller();
  test_thermostat_safety();
  test_tuning_params();
  test_home_assistant_names();
  test_fault_table();
  test_not_set_up_refuses_runs();
  test_setup_all_or_nothing();
  test_cutoff_check();
  test_pump_size();
  return report("controller");
}
