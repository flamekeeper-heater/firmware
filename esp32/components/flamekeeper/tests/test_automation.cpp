// Tests of the board's automation (automation.h): fuel meters and tank, frost protection, timers,
// alerts and the clock. Also automatic starts disarmed on doubt, Bluetooth thermometers as a room
// source, and the 1.3 protocol commands that reach them.
#include <cmath>
#include "fake_heater.h"

#include "../automation.h"
#include "../ble_protocol.h"

using fk::Mode;
using fk::Result;
using fk::Source;
using fk::HeaterState;
namespace al = fk::alert;
namespace ble = fk::ble;

// Sets the zone and the time in one call: first the zone as the board's setting, then the time.
static fk::Outcome set_clock_tz(fk::Automation &a, uint32_t utc, const char *tz, fk::ClockSource src, uint32_t now) {
  if (tz != nullptr && tz[0] != 0) {
    fk::Outcome o = a.set_time_zone(tz, "");
    if (!o.accepted())
      return o;
  }
  return a.set_clock(utc, src, now);
}

static const uint32_t SEC = 1000;
static const uint32_t MIN = 60 * SEC;
// 2026-01-12 (a Monday) 05:00:00 UTC = 06:00 in Berlin (CET, UTC+1).
static const uint32_t MON_0600_CET = 1768194000u;
static const char *const BERLIN = "CET-1CEST,M3.5.0,M10.5.0/3";

struct Rig {
  FakeHeater h;
  fk::Controller c{&h};
  fk::Automation a{c};
  uint32_t now = 1000;
  float probe = NAN;
  std::vector<std::pair<int, std::string>> alerts;  // event 08: bit, text
  int saves = 0, meter_saves = 0;
  fk::Automation::Saved last_saved{};

  Rig() {
    c.on_event([this](fk::Event e, Result, uint16_t id, const char *text) {
      if (e == fk::Event::ALERT)
        alerts.push_back({int(id), text});
    });
    a.on_save([this](const fk::Automation::Saved &s) {
      saves++;
      last_saved = s;
    });
    a.on_meter_save([this](const fk::FuelMeter::Saved &) { meter_saves++; });
    c.set_bluetooth_room(true);
    step(0);
  }
  void step(uint32_t ms) {
    uint32_t end = now + ms;
    do {
      if (!std::isnan(probe)) {  // a probe reading makes the wired sensor the room source
        c.room().set_source(fk::RoomSource::WIRED);
        c.room().wired(probe, now);
      }
      c.tick(now, false);
      a.tick(now);
      now += 500;
    } while (int32_t(end - now) > 0);
  }
  void set(uint16_t id, int32_t v) { CHECK(c.param_set(id, v, Source::PHONE).accepted()); }
  // Alerts with this bit raised since the index mark (into alerts).
  int count(int bit, size_t mark = 0) const {
    int n = 0;
    for (size_t i = mark; i < alerts.size(); i++)
      n += alerts[i].first == bit ? 1 : 0;
    return n;
  }
  // Event log records of this kind since the sequence number mark.
  int logged(fk::LogKind kind, uint32_t mark) {
    fk::LogRecord recs[fk::EventLog::SIZE];
    size_t n = a.log().read(mark + 1, recs, fk::EventLog::SIZE);
    int c = 0;
    for (size_t i = 0; i < n; i++)
      c += recs[i].kind == uint8_t(kind) ? 1 : 0;
    return c;
  }
  void fault(fk::Fault f, fk::Reason why) {
    h.st.fault = f;
    h.st.fault_reason = uint8_t(why);
  }
  bool alerted(int bit) const {
    for (auto &x : alerts)
      if (x.first == bit)
        return true;
    return false;
  }
  // The heater does what the board asks. The fake heater only records the mode.
  void heater_follows() {
    if (h.st.mode == Mode::HEAT && h.st.state == HeaterState::OFF)
      h.st.state = HeaterState::HEATING;
    if (h.st.mode == Mode::FAN && h.st.state == HeaterState::OFF)
      h.st.state = HeaterState::FAN_ONLY;
    if (h.st.mode == Mode::OFF && h.st.state != HeaterState::OFF)
      h.st.state = HeaterState::OFF;
  }
};

static void test_fuel_meter() {
  fk::FuelMeter m;
  // No clock: the run, lifetime and tank count; the periods are unknown.
  m.add(1.0f, 2.0f, 0.022f, true, true, 0, 0);
  fk::FuelMeter::Totals t = m.totals(0, 0);
  CHECK_EQ(t.day_fuel[0], fk::FuelMeter::UNKNOWN);
  CHECK_EQ(t.day_burn[6], fk::FuelMeter::UNKNOWN);
  CHECK_EQ(t.month_fuel, fk::FuelMeter::UNKNOWN);
  CHECK_EQ(t.run_burn, 1);
  CHECK_EQ(t.run_glow, 1);
  // An hour at 2 Hz with a 22 mL / 1000 pump: 158.4 mL.
  m.new_run();
  const uint32_t utc = 1768194000u;
  const int32_t day = int32_t(utc / 86400);
  for (int i = 0; i < 3600; i++)
    m.add(1.0f, 2.0f, 0.022f, true, false, utc + i, day);
  t = m.totals(utc + 3600, day);
  CHECK_EQ(t.run_fuel, 158);
  CHECK_EQ(t.run_burn, 3600);
  CHECK_EQ(t.run_glow, 0);
  CHECK_EQ(t.day_fuel[0], 158);
  CHECK_EQ(t.day_burn[0], 3600);
  CHECK_EQ(t.day_fuel[1], 0);
  CHECK_EQ(t.month_fuel, 158);
  CHECK_EQ(t.life_fuel, 158);  // 158.4 + 0.044
  CHECK_EQ(t.life_burn, 3601);
  // The next day the fuel is yesterday's; 6 days later it is the oldest of the 7 days; 7 days later
  // only the month keeps it. A second day's fuel goes to its own day.
  for (int i = 0; i < 1800; i++)
    m.add(1.0f, 2.0f, 0.022f, true, false, utc + 86400 + i, day + 1);
  t = m.totals(utc + 86400 + 3600, day + 1);
  CHECK_EQ(t.day_fuel[0], 79);
  CHECK_EQ(t.day_burn[0], 1800);
  CHECK_EQ(t.day_fuel[1], 158);
  CHECK_EQ(t.month_fuel, 238);  // 158.4 + 79.2
  t = m.totals(utc + 6 * 86400, day + 6);
  CHECK_EQ(t.day_fuel[6], 158);
  CHECK_EQ(t.day_fuel[5], 79);
  t = m.totals(utc + 7 * 86400, day + 7);
  CHECK_EQ(t.day_fuel[6], 79);
  CHECK_EQ(t.day_fuel[0], 0);
  CHECK_EQ(t.month_fuel, 238);
  t = m.totals(utc + 30 * 86400, day + 30);
  CHECK_EQ(t.month_fuel, 79);
  t = m.totals(utc + 32 * 86400, day + 32);
  CHECK_EQ(t.month_fuel, 0);
  CHECK_EQ(t.life_fuel, 238);
  // A stall (60 s or more between calls) adds no fuel. An impossible pump rate adds no fuel.
  m.add(120.0f, 2.0f, 0.022f, true, false, 0, 0);
  m.add(1.0f, 500.0f, 0.022f, true, false, 0, 0);
  CHECK_EQ(m.totals(0, 0).life_fuel, 238);
  // Kept over a restart.
  fk::FuelMeter m2;
  CHECK(m2.load(m.saved()));
  CHECK_EQ(m2.totals(utc + 3600, day).day_fuel[0], 158);
  fk::FuelMeter::Saved bad = m.saved();
  bad.check = 0;
  CHECK(!m2.load(bad));
}

// Tank tracking turned on after the heater burned fuel: the tank counts as full, not as the size
// less that fuel. A later size change keeps the fuel used.
static void test_tank_tracking_starts_full() {
  Rig r;
  r.step(2 * SEC);
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.h.st.pump_hz = 5.0f;
  r.step(3600 * SEC);  // about 400 mL, no tank set
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.heater_follows();
  r.h.st.pump_hz = 0.0f;
  r.step(2 * SEC);
  const uint32_t mark = r.a.log().newest();
  r.set(fk::F_TANK, 10);  // 1.0 L
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().fuel_left, 100);
  CHECK_EQ(r.logged(fk::LogKind::TANK_SET, mark), 1);  // the apps' fill time
  CHECK(r.a.tank_set(50, Source::PHONE).accepted());
  r.set(fk::F_TANK, 20);  // 2.0 L: 500 mL used stays used
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().fuel_left, 75);
}

static void test_tank_and_low_fuel() {
  Rig r;
  // No tank size: no estimate, TANK_SET refused.
  CHECK_EQ(r.c.status().fuel_left, 0xFF);
  CHECK(r.a.tank_set(100, Source::PHONE).result == Result::REFUSED);
  // Defaults: alert at 20 %, stop at 10 %.
  CHECK_EQ(r.c.tuning().extra(fk::F_LOW_ALERT), 20);
  CHECK_EQ(r.c.tuning().extra(fk::F_STOP_AT), 10);
  r.set(fk::F_TANK, 10);       // 1.0 L
  r.set(fk::F_LOW_ALERT, 15);
  r.set(fk::F_STOP_AT, 5);
  CHECK(r.a.tank_set(100, Source::PHONE).accepted());
  CHECK(r.a.tank_set(101, Source::PHONE).result == Result::OUT_OF_RANGE);
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().fuel_left, 100);
  // Burn at 5 Hz (0.11 mL/s): 85 % is used after about 2.1 h. Run the tank down to the alert.
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.h.st.pump_hz = 5.0f;
  r.step(7800 * SEC);  // 858 mL
  CHECK(r.c.status().fuel_left <= 15);
  CHECK(r.c.status().alerts & al::FUEL_LOW);
  CHECK(r.alerted(0));
  CHECK(!(r.c.status().alerts & al::FUEL_STOP));
  CHECK(r.c.status().mode == Mode::HEAT);
  // Down to 5 %: stopped, and starts refused for every source.
  r.step(1000 * SEC);
  CHECK(r.c.status().fuel_left <= 5);
  CHECK(r.c.status().alerts & al::FUEL_STOP);
  CHECK(r.c.status().mode == Mode::OFF);
  r.heater_follows();
  r.h.st.pump_hz = 0.0f;
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & al::BURN));  // asked to stop: not "stopped by itself"
  CHECK(r.c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT).result == Result::REFUSED);
  CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).result == Result::REFUSED);
  // Filled up: the alerts clear, starts work.
  CHECK(r.a.tank_set(100, Source::PHONE).accepted());
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().alerts & (al::FUEL_LOW | al::FUEL_STOP), 0);
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  // Half full.
  CHECK(r.a.tank_set(50, Source::PHONE).accepted());
  r.step(2 * SEC);
  CHECK(r.c.status().fuel_left >= 49 && r.c.status().fuel_left <= 50);
}

// Priming is not a burn. A stop of the priming, or the end of its time, raises no "burn problem".
static void test_priming_no_burn_alert() {
  {
    Rig r;
    r.h.st.answering = true;
    CHECK(r.c.set_mode(Mode::PRIME, Source::PHONE).accepted());
    r.h.st.state = HeaterState::PRIMING;
    r.step(5 * SEC);
    CHECK(r.c.stop_prime(Source::PHONE).accepted());
    r.h.st.state = HeaterState::OFF;
    r.step(3 * SEC);
    CHECK(r.c.status().run_source == Source::NONE);
    CHECK(!(r.c.status().alerts & al::BURN));
  }
  {
    Rig r;
    r.h.st.answering = true;
    CHECK(r.c.set_mode(Mode::PRIME, Source::PHONE).accepted());
    r.h.st.state = HeaterState::PRIMING;
    r.step(5 * SEC);
    r.h.st.mode = Mode::OFF;  // done: the backend ends it
    r.h.st.state = HeaterState::OFF;
    r.step(3 * SEC);
    CHECK(r.c.status().run_source == Source::NONE);
    CHECK(!(r.c.status().alerts & al::BURN));
  }
  {
    Rig r;  // ...but a fault during priming raises "fan-only or priming fault", because nothing burns
    r.h.st.answering = true;
    CHECK(r.c.set_mode(Mode::PRIME, Source::PHONE).accepted());
    r.step(5 * SEC);
    r.h.st.fault = fk::Fault::PUMP;
    r.h.st.mode = Mode::OFF;
    r.h.st.state = HeaterState::OFF;
    r.step(3 * SEC);
    CHECK(r.c.status().alerts & al::HEATER_STOPPED);
    CHECK(!(r.c.status().alerts & al::BURN));
  }
}

static void test_frost() {
  Rig r;
  r.probe = 12.0f;
  r.c.set_heat_mode(fk::HeatMode::POWER, Source::PHONE);
  r.c.set_target(21.0f, Source::PHONE);
  r.c.set_power(60, Source::PHONE);
  r.set(fk::FR_ENABLED, 1);
  r.set(fk::FR_TEMP, 50);        // 5 C
  r.set(fk::FR_STOP_ABOVE, 30);  // stop at 8 C
  r.step(5 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  CHECK(r.c.status().automatic & fk::automatic::FROST_ON);
  // Cold during a person's heat run: that run stays, frost protection starts none.
  {
    Rig p;
    p.set(fk::FR_ENABLED, 1);
    p.set(fk::FR_TEMP, 50);
    CHECK(p.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    p.heater_follows();
    p.probe = 4.0f;
    p.step(5 * SEC);
    CHECK(p.c.status().run_source == Source::PHONE && p.c.status().power != 50);
  }
  // Cold: frost protection starts a run at its fixed power (50 % by default), not the thermostat.
  r.probe = 4.8f;
  r.step(3 * SEC);
  CHECK(r.c.status().mode == Mode::HEAT);
  CHECK(r.c.status().run_source == Source::FROST);
  CHECK(r.c.status().heat_mode == fk::HeatMode::POWER);
  CHECK_EQ(r.c.status().power, 50);
  r.heater_follows();
  r.step(60 * SEC);
  // Not warm enough yet: still on. Warm: off, and the user's settings are back.
  r.probe = 7.9f;
  r.step(5 * SEC);
  CHECK(r.c.status().mode == Mode::HEAT);
  r.probe = 8.0f;
  r.step(3 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  r.heater_follows();
  r.step(3 * SEC);
  CHECK(r.c.status().heat_mode == fk::HeatMode::POWER);
  CHECK(r.c.status().target_c == 21.0f);
  CHECK_EQ(r.c.status().power, 60);
  CHECK(!(r.c.status().alerts & al::BURN));
  CHECK(!r.a.disarmed());
  // Cold again: a fresh start. A person's off turns frost protection off.
  r.probe = 3.0f;
  r.step(3 * SEC);
  CHECK(r.c.status().run_source == Source::FROST);
  r.heater_follows();
  r.step(3 * SEC);
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.heater_follows();
  r.step(3 * SEC);
  CHECK_EQ(r.c.tuning().extra(fk::FR_ENABLED), 0);
  CHECK(r.c.status().mode == Mode::OFF);
  r.step(60 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  // No room temperature: no start, an alert.
  r.probe = NAN;
  r.step(11 * MIN);  // the last wired reading goes stale
  r.set(fk::FR_ENABLED, 1);
  r.step(3 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  CHECK(r.c.status().alerts & al::FROST_NO_TEMP);

  // A frost run that loses its room temperature: it stops 10 minutes after the last reading goes
  // stale (10 minutes after the reading).
  Rig n;
  n.set(fk::FR_ENABLED, 1);
  n.probe = 2.0f;
  n.step(3 * SEC);
  CHECK(n.c.status().run_source == Source::FROST);
  n.heater_follows();
  n.probe = NAN;
  n.step(19 * MIN);
  CHECK(n.c.status().mode == Mode::HEAT && (n.c.status().alerts & al::FROST_NO_TEMP));
  n.step(2 * MIN);
  CHECK(n.c.status().mode == Mode::OFF);
  n.heater_follows();
  n.step(3 * SEC);
  CHECK(!n.a.disarmed() && !(n.c.status().alerts & al::BURN));

  // Frost protection turned off during its run: the run stops, and frost protection stays off.
  Rig o;
  o.set(fk::FR_ENABLED, 1);
  o.probe = 2.0f;
  o.step(3 * SEC);
  o.heater_follows();
  o.step(3 * SEC);
  o.set(fk::FR_ENABLED, 0);
  o.step(2 * SEC);
  CHECK(o.c.status().mode == Mode::OFF);
  o.heater_follows();
  o.step(60 * SEC);
  CHECK(o.c.status().mode == Mode::OFF && !(o.c.status().alerts & al::BURN));
}

// An automatic start the heater does not answer waits a few steps (a missed link reply), then
// disarms.
static void test_no_reply_start() {
  Rig r;
  r.h.st.answering = false;
  r.probe = 2.0f;
  r.set(fk::FR_ENABLED, 1);
  r.step(1500);
  CHECK(!r.a.disarmed() && r.c.status().mode == Mode::OFF);
  r.h.st.answering = true;
  r.step(2 * SEC);
  CHECK(r.c.status().run_source == Source::FROST && !r.a.disarmed());
  Rig q;
  q.h.st.answering = false;
  q.probe = 2.0f;
  q.set(fk::FR_ENABLED, 1);
  q.step(5 * SEC);
  CHECK(q.a.disarmed());
}

// The safety MCU refuses a start (event 0A): log kind 20 with its reason, no "stopped by itself". An
// automatic start disarms with the reason, or, for a reason that clears by itself, comes again each
// minute while it is due. A Start-at refused by the board is dropped.
static void test_start_refused() {
  Rig r;
  uint32_t mark = r.a.log().newest();
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.step(SEC);
  r.h.refuse_start(uint8_t(fk::Reason::GLOW_BUDGET));
  r.step(2 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  fk::LogRecord recs[8];
  const size_t n = r.a.log().read(mark + 1, recs, 8);
  bool logged = false;
  for (size_t i = 0; i < n; i++)
    logged = logged || (recs[i].kind == uint8_t(fk::LogKind::START_REFUSED) && recs[i].a == 24 &&
                        recs[i].source == uint8_t(Source::PHONE) && recs[i].b == 0);
  CHECK(logged);
  CHECK_EQ(r.logged(fk::LogKind::STOPPED_BY_ITSELF, mark), 0);
  CHECK(!(r.c.status().alerts & al::BURN));

  // FW-64: a frost start refused for the glow budget stays armed and comes again a minute later.
  Rig f;
  f.probe = 2.0f;
  f.set(fk::FR_ENABLED, 1);
  f.step(2 * SEC);
  CHECK(f.c.status().run_source == Source::FROST);
  f.h.refuse_start(uint8_t(fk::Reason::GLOW_BUDGET));
  f.step(30 * SEC);
  CHECK(f.c.status().mode == Mode::OFF && !f.a.disarmed());
  f.step(31 * SEC);
  CHECK(f.c.status().run_source == Source::FROST && f.c.status().mode == Mode::HEAT);
  f.heater_follows();
  f.step(10 * SEC);
  CHECK(!f.a.disarmed() && !f.alerted(3) && !(f.c.status().alerts & (al::AUTO_OFF | al::BURN)));

  // A refusal that does not clear by itself disarms at once, with its reason.
  Rig g;
  g.probe = 2.0f;
  g.set(fk::FR_ENABLED, 1);
  g.step(2 * SEC);
  g.h.refuse_start(uint8_t(fk::Reason::PLUG_TYPE));
  g.step(2 * SEC);
  CHECK(g.a.disarmed());
  std::string text;
  for (const auto &a : g.alerts)
    if (a.first == 3)
      text = a.second;
  CHECK(text.find("Frost protection could not start the heater: ") != std::string::npos);

  // A timer refused (still hot) at each try: armed through its 5 minutes, disarmed when they end.
  Rig w;
  fk::TimerSpec t;
  t.flags = fk::TimerSpec::ENABLED;
  t.days = 0x01;              // Mondays
  t.start_min = 6 * 60 + 1;   // 06:01 local
  t.duration_min = 5;
  t.mode = 2;
  t.power = 30;
  CHECK(w.a.timer_set(0, t).accepted());
  CHECK(set_clock_tz(w.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, w.now).accepted());
  int tries = 0;
  for (int i = 0; i < 8 * 60; i++) {
    w.step(SEC);
    if (w.c.status().run_source == Source::TIMER) {
      tries++;
      w.h.refuse_start(uint8_t(fk::Reason::STILL_HOT));
    }
    if (i == 5 * 60)
      CHECK(!w.a.disarmed());
  }
  CHECK(tries >= 4 && tries <= 6);
  CHECK(w.a.disarmed() && w.c.status().mode == Mode::OFF);

  // A Start-at refused by the board (low battery, not a wait): dropped, and disarmed.
  Rig s;
  s.set(fk::B_CUTOFF, 115);
  CHECK(set_clock_tz(s.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, s.now).accepted());
  s.step(2 * SEC);
  const uint32_t utc = s.a.utc(s.c.now());
  CHECK(s.a.start_at(utc + 60, {30, 1, 0, 40, 0}).accepted());
  s.h.st.supply_v = 11.6f;
  s.step(70 * SEC);
  CHECK(s.c.status().mode == Mode::OFF && s.a.start_at_get().utc == 0 && s.a.disarmed());
}

// A heat run that the thermostat holds off and starts again, twice: one run, with no RUN_STARTED,
// STOP_ASKED or "stopped by itself" in the board's log.
static void test_pause_cycles_log() {
  Rig r;
  r.set(fk::T_CYCLE, 1);
  r.probe = 18.0f;
  CHECK(r.c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE).accepted());
  CHECK(r.c.set_target(21.0f, Source::PHONE).accepted());
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.step(5 * SEC);
  const uint32_t mark = r.a.log().newest();
  const uint32_t run = r.c.status().run_id;
  for (int cycle = 0; cycle < 2; cycle++) {
    r.probe = 23.0f;
    r.step(11 * MIN);
    CHECK(r.h.st.mode == Mode::OFF);
    r.heater_follows();
    r.step(5 * SEC);
    CHECK(r.c.status().state == HeaterState::PAUSED && r.c.status().run_source == Source::PHONE);
    r.probe = 19.0f;
    r.step(6 * MIN);
    CHECK(r.h.st.mode == Mode::HEAT);
    r.heater_follows();
    r.step(5 * SEC);
  }
  CHECK_EQ(r.c.status().run_id, run);
  CHECK_EQ(r.logged(fk::LogKind::RUN_STARTED, mark), 0);
  CHECK_EQ(r.logged(fk::LogKind::STOP_ASKED, mark), 0);
  CHECK_EQ(r.logged(fk::LogKind::STOPPED_BY_ITSELF, mark), 0);
  CHECK(!(r.c.status().alerts & al::BURN));
}

// A board firmware update refuses every start: frost protection waits for it, armed.
static void test_frost_waits_for_board_update() {
  Rig r;
  r.probe = 2.0f;
  r.c.set_board_updating(true);
  r.set(fk::FR_ENABLED, 1);
  r.step(30 * SEC);
  CHECK(!r.a.disarmed());
  CHECK(r.c.status().mode == Mode::OFF);
  r.c.set_board_updating(false);
  r.step(3 * SEC);
  CHECK(r.c.status().mode == Mode::HEAT);
  CHECK(r.c.status().run_source == Source::FROST);
}

// OVH-13: a run a person starts that heats steadily for 5 minutes turns the automatic starts on
// again, logged as re-armed (a = 1) with the run's source. A run that stops sooner does not.
static void test_rearm_by_steady_run() {
  Rig r;
  r.probe = 2.0f;
  r.h.st.answering = false;
  r.set(fk::FR_ENABLED, 1);
  r.step(3 * SEC);
  CHECK(r.a.disarmed());
  r.set(fk::FR_ENABLED, 0);
  r.h.st.answering = true;
  r.step(2 * SEC);
  const uint32_t mark = r.a.log().newest();
  r.h.st.heat_exchanger_c = 150.0f;
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.step(4 * MIN);
  CHECK(r.a.disarmed());
  r.step(2 * MIN);
  CHECK(!r.a.disarmed());
  CHECK_EQ(r.c.status().alerts & al::AUTO_OFF, 0);
  fk::LogRecord recs[fk::EventLog::SIZE];
  const size_t n = r.a.log().read(mark + 1, recs, fk::EventLog::SIZE);
  int rearmed = 0;
  for (size_t i = 0; i < n; i++)
    if (recs[i].kind == uint8_t(fk::LogKind::REARMED)) {
      rearmed++;
      CHECK(recs[i].source == uint8_t(Source::PHONE) && recs[i].a == 1);
    }
  CHECK_EQ(rearmed, 1);
}

static void test_disarm_on_doubt() {
  Rig r;
  r.probe = 2.0f;
  r.h.st.answering = false;  // the heater does not answer: the automatic start is refused (3 tries)
  r.set(fk::FR_ENABLED, 1);
  r.step(5 * SEC);
  CHECK(r.a.disarmed());
  CHECK(r.c.status().alerts & al::AUTO_OFF);
  CHECK(r.c.status().automatic & fk::automatic::DISARMED);
  CHECK(r.alerted(3));
  for (const auto &a : r.alerts)  // the reason whole, brackets closed
    if (a.first == 3)
      CHECK(a.second.size() <= 124 && a.second.back() == ')' &&
            a.second.rfind("automatic starts are off (", 0) == 0);
  CHECK(r.last_saved.disarmed == 1);  // kept over a restart
  {  // START_AT is refused while disarmed (not taken and dropped); a cancel passes
    Rig q;
    q.probe = 2.0f;
    q.h.st.answering = false;
    q.set(fk::FR_ENABLED, 1);
    q.step(3 * SEC);
    CHECK(q.a.disarmed());
    q.set(fk::FR_ENABLED, 0);
    q.h.st.answering = true;
    CHECK(set_clock_tz(q.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, q.now).accepted());
    q.step(2 * SEC);
    const uint32_t at = q.a.utc(q.c.now()) + 300;
    CHECK(q.a.start_at(at, {0, 1, 0, 30, 0}).result == Result::REFUSED);
    CHECK(q.a.start_at(0, {}).accepted());
    CHECK(q.a.rearm(Source::PHONE).accepted());
    CHECK(q.a.start_at(at, {0, 1, 0, 30, 0}).accepted());
    q.step(2 * SEC);
    CHECK_EQ(q.c.status().start_at_utc, at);
  }
  r.h.st.answering = true;
  r.step(30 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);  // the board does not try again by itself
  CHECK(r.a.rearm(Source::PHONE).accepted());
  CHECK(!(r.c.status().alerts & al::AUTO_OFF));
  r.step(3 * SEC);
  CHECK(r.c.status().run_source == Source::FROST);
  // The heater stops by itself during the frost run (a flame-out): disarmed, a burn alert.
  r.heater_follows();
  r.step(3 * SEC);
  r.h.st.fault = fk::Fault::FLAME_OUT;
  r.h.st.mode = Mode::OFF;  // the backend's own: the run is over
  r.h.st.state = HeaterState::OFF;
  r.step(3 * SEC);
  CHECK(r.a.disarmed());
  CHECK(r.c.status().alerts & al::BURN);
  CHECK(r.c.status().mode == Mode::OFF);
  r.h.st.fault = fk::Fault::NONE;
  r.step(30 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  // A cooldown is not a failure: the start waits.
  CHECK(r.a.rearm(Source::PHONE).accepted());
  CHECK(r.a.clear_alerts(al::BURN | al::AUTO_OFF).accepted());
  CHECK(!(r.c.status().alerts & al::BURN));
  r.h.st.state = HeaterState::COOLING;
  r.step(10 * SEC);
  CHECK(!r.a.disarmed());
  CHECK(r.c.status().mode == Mode::OFF);
  r.h.st.state = HeaterState::OFF;
  r.step(3 * SEC);
  CHECK(r.c.status().run_source == Source::FROST);
}

static void test_restored_after_restart() {
  Rig r;
  r.set(fk::FR_ENABLED, 1);
  r.h.st.answering = false;
  r.probe = 2.0f;
  r.step(3 * SEC);
  CHECK(r.a.disarmed());
  fk::Automation::Saved saved = r.last_saved;
  Rig q;
  q.a.load(saved);
  CHECK(q.a.disarmed());
  q.step(2 * SEC);
  CHECK(q.c.status().alerts & al::AUTO_OFF);
}

static void test_clock() {
  Rig r;
  CHECK_EQ(r.a.utc(r.now), 0);
  CHECK(set_clock_tz(r.a, 1700000000u, BERLIN, fk::ClockSource::APP, r.now).result == Result::OUT_OF_RANGE);
  CHECK(set_clock_tz(r.a, MON_0600_CET, "1nvalid", fk::ClockSource::APP, r.now).result == Result::OUT_OF_RANGE);
  CHECK(set_clock_tz(r.a, MON_0600_CET, "CET-1;rm", fk::ClockSource::APP, r.now).result == Result::OUT_OF_RANGE);
  CHECK(set_clock_tz(r.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, r.now).accepted());
  r.step(10 * SEC);
  CHECK_EQ(r.a.utc(r.now), MON_0600_CET + 10);
  CHECK(r.a.time_zone() == BERLIN);
  CHECK(r.c.status().automatic & fk::automatic::CLOCK_KNOWN);
  CHECK(std::string(r.last_saved.tz) == BERLIN);
}

// Apps set the clock at each connection, and Home Assistant every 10 minutes. The log and the saved
// settings change only when the clock is unknown or wrong, or when the zone changes.
static void test_clock_log_quiet() {
  Rig r;
  auto clock_logs = [&]() {
    fk::LogRecord recs[fk::EventLog::SIZE];
    size_t n = r.a.log().read(0, recs, fk::EventLog::SIZE);
    int k = 0;
    for (size_t i = 0; i < n; i++)
      k += recs[i].kind == uint8_t(fk::LogKind::CLOCK_SET);
    return k;
  };
  CHECK(set_clock_tz(r.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, r.now).accepted());
  CHECK_EQ(clock_logs(), 1);  // unknown before
  int saves = r.saves;
  r.step(10 * SEC);
  // Reconnects: the same time give or take a minute, the same zone.
  CHECK(set_clock_tz(r.a, MON_0600_CET + 10, BERLIN, fk::ClockSource::APP, r.now).accepted());
  CHECK(set_clock_tz(r.a, MON_0600_CET + 10 + 60, BERLIN, fk::ClockSource::APP, r.now).accepted());
  CHECK(set_clock_tz(r.a, MON_0600_CET + 10, "", fk::ClockSource::APP, r.now).accepted());  // 60 s back
  CHECK_EQ(clock_logs(), 1);
  CHECK_EQ(r.saves, saves);
  CHECK(set_clock_tz(r.a, MON_0600_CET + 40, "", fk::ClockSource::APP, r.now).accepted());
  CHECK_EQ(r.a.utc(r.now), MON_0600_CET + 40);  // the board still takes the time
  // Home Assistant sets it: CLOCK_GET shows the source and the board saves it, but logs nothing.
  CHECK(set_clock_tz(r.a, MON_0600_CET + 5, "", fk::ClockSource::HOME_ASSISTANT, r.now).accepted());
  CHECK(r.a.clock_source() == fk::ClockSource::HOME_ASSISTANT);
  CHECK_EQ(r.saves, saves + 1);
  CHECK_EQ(clock_logs(), 1);
  // Off by more than a minute: logged.
  CHECK(set_clock_tz(r.a, MON_0600_CET + 5 + 61, "", fk::ClockSource::HOME_ASSISTANT, r.now).accepted());
  CHECK_EQ(clock_logs(), 2);
  // A phone within 24 h of Home Assistant does not move it (ranked lower); NTP does.
  CHECK(r.a.set_clock(MON_0600_CET + 3600, fk::ClockSource::APP, r.now).accepted());
  CHECK_EQ(r.a.utc(r.now), MON_0600_CET + 66);
  CHECK(r.a.set_clock(MON_0600_CET + 70, fk::ClockSource::NTP, r.now).accepted());
  CHECK(r.a.utc(r.now) == MON_0600_CET + 70 && r.a.clock_source() == fk::ClockSource::NTP);
  // A new zone is a board setting: the board saves it and does not log it. A phone connection alone
  // never changes the zone.
  saves = r.saves;
  CHECK(r.a.set_time_zone("CST6CDT,M3.2.0,M11.1.0", "America/Chicago").accepted());
  CHECK_EQ(clock_logs(), 2);
  CHECK_EQ(r.saves, saves + 1);
  CHECK(std::string(r.last_saved.tz) == "CST6CDT,M3.2.0,M11.1.0" && r.a.zone_name() == "America/Chicago");
  CHECK(r.a.set_time_zone("CST6CDT,M3.2.0,M11.1.0", "America/Chicago").accepted());
  CHECK_EQ(r.saves, saves + 1);  // the same again: nothing written
  CHECK(r.a.set_time_zone("1nvalid", "").result == Result::OUT_OF_RANGE);

  // After a restart the board restores the system clock with no log record. The next app changes nothing.
  Rig q;
  q.a.restore_clock(MON_0600_CET, q.now, true, fk::ClockSource::APP);
  CHECK_EQ(q.a.utc(q.now), MON_0600_CET);
  CHECK_EQ(q.saves, 0);
  fk::LogRecord recs[4];
  CHECK_EQ(q.a.log().read(0, recs, 4), 0);
  CHECK(set_clock_tz(q.a, MON_0600_CET + 30, "", fk::ClockSource::APP, q.now).accepted());
  CHECK_EQ(q.a.log().read(0, recs, 4), 0);
}

// The apps send a zone whose abbreviations are not letters as a quoted POSIX name (<+0530>). The
// board's newlib also reads these names (tested in QEMU with the ESP32's own C library).
static void test_quoted_time_zones() {
  // A weekday timer at 06:30 local starts at 01:00 UTC in Kolkata and at 21:30 UTC the day before in
  // Tokyo.
  fk::TimerSpec t;
  t.flags = fk::TimerSpec::ENABLED;
  t.days = 0x7F;
  t.start_min = 6 * 60 + 30;
  t.duration_min = 30;
  t.mode = 2;
  t.power = 30;
  const uint32_t day = 1768176000u;  // 2026-01-12 00:00 UTC
  struct Z {
    const char *tz;
    uint32_t start_utc;
  };
  const Z zones[] = {{"<+0530>-5:30", day + 3600}, {"<+09>-9", day - 2 * 3600 - 30 * 60}};
  for (const Z &z : zones) {
    Rig r;
    CHECK(r.a.timer_set(0, t).accepted());
    CHECK(set_clock_tz(r.a, z.start_utc - 60, z.tz, fk::ClockSource::APP, r.now).accepted());
    CHECK(r.a.time_zone() == z.tz);
    r.step(30 * SEC);
    CHECK(r.c.status().mode == Mode::OFF);
    r.step(60 * SEC);
    CHECK(r.c.status().run_source == Source::TIMER);
  }
}

// A timer that comes due during a check up starts when the check up ends, inside its window.
static void test_timer_after_checkup() {
  Rig r;
  fk::TimerSpec t;
  t.flags = fk::TimerSpec::ENABLED;
  t.days = 0x01;             // Mondays
  t.start_min = 6 * 60 + 1;  // 06:01 local, 5 minutes of fan only
  t.duration_min = 5;
  t.mode = 2;
  t.power = 30;
  CHECK(r.a.timer_set(0, t).accepted());
  CHECK(set_clock_tz(r.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, r.now).accepted());
  r.step(50 * SEC);
  CHECK(r.a.checkup().start(Source::PHONE).accepted());
  r.step(30 * SEC);
  CHECK(r.c.status().mode == Mode::CHECKUP);
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.step(2 * SEC);
  CHECK(r.c.status().mode == Mode::FAN && r.c.status().run_source == Source::TIMER);
}

static void test_timers() {
  Rig r;
  fk::TimerSpec t;
  t.flags = fk::TimerSpec::ENABLED;
  t.days = 0x01;          // Mondays
  t.start_min = 6 * 60 + 30;  // 06:30 local
  t.duration_min = 60;
  t.mode = 1;
  t.heat_mode = 1;
  t.target_x10 = 215;
  CHECK(r.a.timer_set(0, t).accepted());
  // Out of range fields.
  fk::TimerSpec bad = t;
  bad.duration_min = 1441;
  CHECK(r.a.timer_set(1, bad).result == Result::OUT_OF_RANGE);
  bad = t;
  bad.days = 0;
  CHECK(r.a.timer_set(1, bad).result == Result::OUT_OF_RANGE);
  bad = t;
  bad.target_x10 = 400;
  CHECK(r.a.timer_set(1, bad).result == Result::OUT_OF_RANGE);
  CHECK(r.a.timer_set(8, t).result == Result::OUT_OF_RANGE);
  // Timers but no clock: an alert.
  r.step(2 * SEC);
  CHECK(r.c.status().alerts & al::NO_CLOCK);
  CHECK(r.c.status().automatic & fk::automatic::TIMER_ENABLED);
  // 06:00 Berlin: the clock is set; at 06:30 the timer starts, at 07:30 it stops.
  CHECK(set_clock_tz(r.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, r.now).accepted());
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & al::NO_CLOCK));
  r.step(29 * MIN);
  CHECK(r.c.status().mode == Mode::OFF);
  r.step(1 * MIN);
  CHECK(r.c.status().mode == Mode::HEAT);
  CHECK(r.c.status().run_source == Source::TIMER);
  CHECK(r.c.status().target_c == 21.5f);
  CHECK_EQ(r.c.status().timer_slot, 0);  // the chip "Timer until 07:30"
  CHECK_EQ(r.c.status().run_end_utc, MON_0600_CET + 90 * 60);
  r.heater_follows();
  r.step(58 * MIN);
  CHECK(r.c.status().mode == Mode::HEAT);
  r.step(2 * MIN);
  CHECK(r.c.status().mode == Mode::OFF);
  r.heater_follows();
  r.step(5 * SEC);
  CHECK(!(r.c.status().alerts & al::BURN));
  CHECK(r.c.status().target_c == 20.0f);  // the user's own again
  // Not again the same day.
  r.step(30 * MIN);
  CHECK(r.c.status().mode == Mode::OFF);

  // A duration of 0 runs until someone stops it. The run starts at 06:30 and continues hours later.
  {
    Rig o;
    fk::TimerSpec u = t;
    u.duration_min = 0;
    CHECK(o.a.timer_set(0, u).accepted());
    CHECK(set_clock_tz(o.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, o.now).accepted());
    o.step(31 * MIN);
    CHECK(o.c.status().mode == Mode::HEAT && o.c.status().run_source == Source::TIMER);
    CHECK_EQ(o.c.status().run_end_utc, 0);
    o.heater_follows();
    o.step(5 * 3600 * SEC);
    CHECK(o.c.status().mode == Mode::HEAT);
    CHECK(o.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  }

  // The board is up 50 minutes without a trusted time, and the app sets the time at 06:45. The 06:30
  // start came while the clock was not trusted. The board skips it, logs it, and does not start late.
  Rig q;
  CHECK(q.a.timer_set(0, t).accepted());
  q.now = 50 * MIN;
  CHECK(set_clock_tz(q.a, MON_0600_CET + 45 * 60, BERLIN, fk::ClockSource::APP, q.now).accepted());
  q.step(5 * SEC);
  CHECK(q.c.status().mode == Mode::OFF);
  {
    fk::LogRecord recs[fk::EventLog::SIZE];
    size_t n = q.a.log().read(0, recs, fk::EventLog::SIZE);
    bool skipped = false;
    for (size_t i = 0; i < n; i++)
      skipped = skipped || (recs[i].kind == uint8_t(fk::LogKind::TIMER_SKIPPED) && recs[i].a == 0 &&
                            recs[i].b == MON_0600_CET + 30 * 60);
    CHECK(skipped);
  }
  Rig w;
  CHECK(w.a.timer_set(0, t).accepted());
  w.now = 5 * MIN;  // up only 5 minutes at 06:45: the board restarted inside the window
  CHECK(set_clock_tz(w.a, MON_0600_CET + 45 * 60, BERLIN, fk::ClockSource::APP, w.now).accepted());
  w.step(5 * SEC);
  CHECK(w.c.status().mode == Mode::OFF);

  // A heat run is already on: the timer starts nothing and stops nothing.
  Rig p;
  CHECK(p.a.timer_set(0, t).accepted());
  CHECK(set_clock_tz(p.a, MON_0600_CET + 29 * 60, BERLIN, fk::ClockSource::APP, p.now).accepted());
  CHECK(p.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  p.heater_follows();
  p.step(2 * MIN);
  CHECK(p.c.status().run_source == Source::PHONE);
  p.step(61 * MIN);
  CHECK(p.c.status().mode == Mode::HEAT && p.c.status().run_source == Source::PHONE);
  // Fan only from a person: the heat timer takes it over, and ends its run.
  Rig f;
  CHECK(f.a.timer_set(0, t).accepted());
  CHECK(set_clock_tz(f.a, MON_0600_CET + 29 * 60, BERLIN, fk::ClockSource::APP, f.now).accepted());
  CHECK(f.c.set_power(30, Source::PHONE).accepted());
  CHECK(f.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  f.heater_follows();
  f.step(2 * MIN);
  CHECK(f.c.status().mode == Mode::HEAT && f.c.status().run_source == Source::TIMER);
  CHECK(f.c.status().target_c == 21.5f);
  f.heater_follows();
  f.step(60 * MIN);
  CHECK(f.c.status().mode == Mode::OFF);
  f.heater_follows();
  f.step(5 * SEC);
  CHECK(f.c.status().target_c == 20.0f && f.c.status().power == 30);  // the user's own again

  // A person's off ends the occurrence, not the timer.
  Rig o;
  CHECK(o.a.timer_set(0, t).accepted());
  CHECK(set_clock_tz(o.a, MON_0600_CET + 29 * 60, BERLIN, fk::ClockSource::APP, o.now).accepted());
  o.step(2 * MIN);
  CHECK(o.c.status().run_source == Source::TIMER);
  o.heater_follows();
  CHECK(o.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  o.heater_follows();
  o.step(5 * MIN);
  CHECK(o.c.status().mode == Mode::OFF);
  CHECK(!o.a.disarmed());
  fk::TimerSpec still;
  CHECK(o.a.timer_get(0, still) && still.enabled());

  // A one-off timer runs once, then the board disables it. Fan only at 40 %.
  Rig n;
  fk::TimerSpec once;
  once.flags = fk::TimerSpec::ENABLED | fk::TimerSpec::ONE_OFF;
  once.once_utc = MON_0600_CET + 10 * 60;
  once.duration_min = 5;
  once.mode = 2;
  once.power = 40;
  CHECK(n.a.timer_set(3, once).accepted());
  CHECK(set_clock_tz(n.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, n.now).accepted());
  n.step(11 * MIN);
  CHECK(n.c.status().mode == Mode::FAN);
  CHECK_EQ(n.h.st.power, 40);
  n.heater_follows();
  n.step(5 * MIN);
  CHECK(n.c.status().mode == Mode::OFF);
  n.heater_follows();
  n.step(5 * SEC);
  fk::TimerSpec after;
  CHECK(n.a.timer_get(3, after) && !after.enabled());
  // A deleted timer leaves its slot empty.
  CHECK(n.a.timer_delete(3).accepted());
  CHECK(n.a.timer_get(3, after) && after.empty());
}

static void test_burn_alerts() {
  Rig r;
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.h.st.pump_hz = 1.6f;
  r.h.st.heat_exchanger_c = 150.0f;
  r.step(16 * MIN);
  CHECK(!(r.c.status().alerts & al::BURN));
  // The heat exchanger cools while the fuel stays steady: the fading flame's warning.
  for (int i = 0; i < 6; i++) {
    r.h.st.heat_exchanger_c -= 4.0f;
    r.step(10 * SEC);
  }
  CHECK(r.c.status().alerts & al::BURN);
  CHECK(r.alerted(2));
  CHECK(r.a.clear_alerts(al::BURN).accepted());
  CHECK(!(r.c.status().alerts & al::BURN));
  // A fault the heater reports.
  size_t before = r.alerts.size();
  r.h.st.fault = fk::Fault::OVERHEAT;
  r.step(2 * SEC);
  CHECK(r.alerts.size() > before);
  CHECK(r.alerts.back().second.find("Overheat") != std::string::npos ||
        r.alerts.back().second.find("overheat") != std::string::npos);
}

// A steady burn at 1.6 Hz and 2075 rpm, the heat exchanger at `hx` for `ms`.
static void burn_steady(Rig &r, float hx, uint32_t ms) {
  r.h.st.pump_hz = 1.6f;
  r.h.st.fan_rpm = 2075.0f;
  r.h.st.heat_exchanger_c = hx;
  r.step(ms);
}

static void test_fading_flame() {
  // A blocked exhaust: the fuel and the air stay steady. The heat exchanger passes its peak and
  // falls 2-8 C a minute, and the flame smokes. One reading every 30 s:
  static const float FALL[] = {187.6f, 187.4f, 187.0f, 186.3f, 185.0f, 184.0f, 183.0f, 182.0f, 179.5f, 177.0f,
                               175.0f, 172.0f, 169.0f, 166.0f, 163.0f, 159.5f, 155.5f, 152.0f, 148.5f, 144.5f,
                               140.2f, 137.0f, 133.5f, 130.0f, 126.5f, 123.0f};
  {
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    burn_steady(r, 187.0f, 30 * MIN);
    CHECK(!(r.c.status().alerts & al::BURN));
    size_t warned = 0, stopped = 0;
    for (size_t i = 0; i < sizeof(FALL) / sizeof(FALL[0]); i++) {
      r.h.st.heat_exchanger_c = FALL[i];
      r.step(30 * SEC);
      if (warned == 0 && (r.c.status().alerts & al::BURN))
        warned = i;
      if (stopped == 0 && r.c.status().mode == Mode::OFF)
        stopped = i;
    }
    CHECK(warned >= 11 && warned <= 12);  // 5-6 minutes after the peak, 15 C down
    CHECK(stopped > warned && stopped <= 15);  // 25 C down from where it was steady
    CHECK(r.count(2) == 2);                // the warning, then the stop
    CHECK(r.alerts[r.alerts.size() - 2].second.find("stopped") != std::string::npos ||
          r.alerts.back().second.find("stopped") != std::string::npos);
    CHECK(r.c.status().alerts & al::AUTO_OFF);  // frost protection and timers do not start it again
  }
  {
    // The pump steps down (1.9 to 1.6 Hz) and the heat exchanger follows, 17 C in 5 minutes: no
    // warning. The jitter of a steady pump (1.6 / 1.7 Hz) with +-3 C of noise gives no warning.
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    r.h.st.pump_hz = 1.9f;
    r.h.st.fan_rpm = 2075.0f;
    r.h.st.heat_exchanger_c = 199.0f;
    r.step(30 * MIN);
    r.h.st.pump_hz = 1.6f;
    for (int i = 0; i < 10; i++) {
      r.h.st.heat_exchanger_c -= 1.7f;
      r.step(30 * SEC);
    }
    for (int i = 0; i < 120; i++) {
      r.h.st.pump_hz = (i % 7 == 0) ? 1.7f : 1.6f;
      r.h.st.heat_exchanger_c = 182.0f + float((i * 5) % 7) - 3.0f;
      r.step(30 * SEC);
    }
    CHECK(!(r.c.status().alerts & al::BURN));
    CHECK(r.c.status().mode == Mode::HEAT);
  }
  {
    // More air cools it too: the fan rises 15 % and the heat exchanger falls 12 C. No warning.
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    burn_steady(r, 187.0f, 30 * MIN);
    r.h.st.fan_rpm = 2400.0f;
    for (int i = 0; i < 12; i++) {
      r.h.st.heat_exchanger_c -= 1.0f;
      r.step(30 * SEC);
    }
    r.step(10 * MIN);
    CHECK(!(r.c.status().alerts & al::BURN));
  }
  {
    // A fall that recovers gives a warning, not a stop.
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    burn_steady(r, 187.0f, 30 * MIN);
    for (int i = 0; i < 6; i++) {
      r.h.st.heat_exchanger_c -= 2.5f;
      r.step(30 * SEC);
    }
    CHECK(r.c.status().alerts & al::BURN);
    burn_steady(r, 186.0f, 5 * MIN);
    for (int i = 0; i < 6; i++) {
      r.h.st.heat_exchanger_c -= 3.0f;  // 18 C below: under the stop
      r.step(30 * SEC);
    }
    burn_steady(r, 186.0f, 5 * MIN);
    CHECK(r.c.status().mode == Mode::HEAT);
    CHECK(!(r.c.status().alerts & al::AUTO_OFF));
    CHECK(r.count(2) == 1);
  }
}

// A power drop with a healthy flame: the pump falls from 4.0 to 1.5 Hz and the heat exchanger
// settles 70 C lower over minutes (about 40 C in the first 2). No alert.
static void test_power_drop() {
  Rig r;
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.h.st.pump_hz = 4.0f;
  r.h.st.fan_rpm = 3800.0f;
  r.h.st.heat_exchanger_c = 200.0f;
  r.step(30 * MIN);
  r.h.st.pump_hz = 1.5f;
  r.h.st.fan_rpm = 2000.0f;
  for (int i = 1; i <= 60; i++) {
    r.h.st.heat_exchanger_c = 130.0f + 70.0f * std::exp(-float(i) * 10.0f / 150.0f);
    r.step(10 * SEC);
  }
  CHECK(!(r.c.status().alerts & al::BURN));
}

static void test_fade_two_readings() {
  // One reading 17 C low with the fuel steady: no warning (one reading past the 15 C line).
  {
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    burn_steady(r, 187.0f, 30 * MIN);
    r.h.st.heat_exchanger_c = 170.0f;
    r.step(10 * SEC);
    burn_steady(r, 187.0f, 10 * MIN);
    CHECK(!(r.c.status().alerts & al::BURN));
  }
  // A real fade, 1 C every 10 s. The warning comes on the reading after the first one 15 C down. The
  // stop comes on the reading after the first one 25 C under the start of the fade. One reading past
  // the stop line on the way does not stop the heater.
  {
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    burn_steady(r, 187.0f, 30 * MIN);
    int warned = -1, stopped = -1, odd_at = -1;
    for (int i = 1; i <= 120 && stopped < 0; i++) {
      float hx = 187.0f - 1.0f * float(i);
      if (warned > 0 && odd_at < 0 && hx < 187.0f - 20.0f) {
        odd_at = i;
        hx = 187.0f - 40.0f;  // one odd reading past the stop line
      }
      r.h.st.heat_exchanger_c = hx;
      r.step(10 * SEC);
      if (warned < 0 && (r.c.status().alerts & al::BURN))
        warned = i;
      if (stopped < 0 && r.c.status().mode == Mode::OFF)
        stopped = i;
    }
    CHECK(warned == 16);              // 15 C down at reading 15, confirmed by reading 16
    CHECK(odd_at > 0 && stopped > odd_at + 1);
    CHECK(stopped == 26);             // 25 C under 187 at reading 25, confirmed by reading 26
    CHECK(r.count(2) == 2);           // the warning, then the stop
  }
}

// Dips recorded on a real heater at a steady 15 %: the heat exchanger falls 10 C under its top for
// 46 s, then comes back. These dips raise nothing. A 15 C dip on two readings gives a warning.
static void test_fade_dips() {
  {
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    r.h.st.pump_hz = 1.6f;
    r.h.st.fan_rpm = 1880.0f;
    for (int i = 0; i < 180; i++) {  // 30 minutes at 197-198, with short 0.1 Hz pump steps
      r.h.st.heat_exchanger_c = (i % 3) ? 198.0f : 197.0f;
      r.h.st.pump_hz = (i % 11 == 0) ? 1.7f : 1.6f;
      r.step(10 * SEC);
    }
    r.h.st.pump_hz = 1.6f;
    static const struct { uint32_t at_s; float c; } TRACE[] = {
        {0, 198}, {14, 196}, {24, 195}, {53, 194}, {95, 193}, {106, 190}, {111, 189}, {122, 188},
        {168, 189}, {241, 190}, {361, 193}, {721, 197}, {900, 198}};
    uint32_t t = 0;
    for (const auto &p : TRACE) {
      if (p.at_s > t)
        r.step((p.at_s - t) * SEC);
      t = p.at_s;
      r.h.st.heat_exchanger_c = p.c;
    }
    r.step(10 * MIN);
    CHECK(!(r.c.status().alerts & al::BURN));
  }
  {
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    burn_steady(r, 187.0f, 30 * MIN);
    r.h.st.heat_exchanger_c = 172.0f;  // 15 C under the top
    r.step(10 * SEC);
    CHECK(!(r.c.status().alerts & al::BURN));  // one reading
    r.step(10 * SEC);
    CHECK(r.c.status().alerts & al::BURN);     // the second
    CHECK(r.c.status().mode == Mode::HEAT);
  }
}

// After a power cut the saved time comes back as an estimate. The log and the history stay in
// order, but nothing starts the heater on this time until a real source sets the clock.
static void test_estimated_clock() {
  Rig r;
  fk::TimerSpec t;
  t.flags = fk::TimerSpec::ENABLED;
  t.days = 0x01;              // Mondays
  t.start_min = 6 * 60 + 30;  // 06:30 local
  t.duration_min = 60;
  t.mode = 1;
  t.heat_mode = 1;
  t.target_x10 = 215;
  CHECK(r.a.set_time_zone(BERLIN, "Europe/Berlin").accepted());
  CHECK(r.a.timer_set(0, t).accepted());
  r.a.restore_estimated(MON_0600_CET, r.now);
  CHECK(!r.a.clock_trusted() && r.a.utc(r.now) == MON_0600_CET && r.a.clock_source() == fk::ClockSource::SAVED);
  r.step(2 * SEC);
  CHECK(r.c.status().alerts & al::NO_CLOCK);
  CHECK(!(r.c.status().automatic & fk::automatic::CLOCK_KNOWN));
  r.step(40 * MIN);  // 06:40 by the estimate: the 06:30 start does not run
  CHECK(r.c.status().mode == Mode::OFF);
  CHECK(r.a.start_at(MON_0600_CET + 3 * 3600, {60, 1, 0, 40, 0}).result == Result::REFUSED);
  // The real time arrives: the clock is trusted and the alert goes. The board logs the missed start
  // and does not run it late.
  CHECK(r.a.set_clock(MON_0600_CET + 41 * 60, fk::ClockSource::NTP, r.now).accepted());
  r.step(2 * SEC);
  CHECK(r.a.clock_trusted() && !(r.c.status().alerts & al::NO_CLOCK) && r.c.status().mode == Mode::OFF);
  fk::LogRecord recs[fk::EventLog::SIZE];
  size_t n = r.a.log().read(0, recs, fk::EventLog::SIZE);
  int skipped = 0;
  for (size_t i = 0; i < n; i++)
    skipped += recs[i].kind == uint8_t(fk::LogKind::TIMER_SKIPPED) && recs[i].b == MON_0600_CET + 30 * 60;
  CHECK_EQ(skipped, 1);

  // A correction during a run keeps its minutes left.
  CHECK(r.c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  const uint32_t utc = r.a.utc(r.c.now());
  CHECK(r.a.run_until(utc + 600, Source::PHONE).accepted());
  CHECK(r.a.set_clock(utc + 3600, fk::ClockSource::NTP, r.now).accepted());  // an hour ahead
  r.step(1 * SEC);
  CHECK(r.c.status().run_end_utc + 1 >= utc + 600 + 3600 && r.c.status().run_end_utc <= utc + 600 + 3600 + 1);
  r.step(9 * MIN);
  CHECK(r.c.status().mode == Mode::HEAT);
  r.step(1 * MIN + 2 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
}

static void test_run_until() {
  Rig r;
  // No run: refused.
  CHECK(r.a.run_until(MON_0600_CET + 600, Source::PHONE).result == Result::REFUSED);
  CHECK(r.c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  // No clock: the board refuses an end, but accepts a clear.
  CHECK(r.a.run_until(MON_0600_CET + 600, Source::PHONE).result == Result::REFUSED);
  CHECK(r.a.run_until(0, Source::PHONE).accepted());
  CHECK(set_clock_tz(r.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, r.now).accepted());
  r.step(2 * SEC);
  const uint32_t utc = r.a.utc(r.c.now());
  CHECK(r.a.run_until(utc, Source::PHONE).result == Result::OUT_OF_RANGE);              // passed
  CHECK(r.a.run_until(utc + 24 * 3600 + 1, Source::PHONE).result == Result::OUT_OF_RANGE);  // too far
  CHECK_EQ(r.c.status().run_end_utc, 0);
  // A run started from Home Assistant stops 10 minutes from now; State shows the end, no timer slot.
  CHECK(r.a.run_until(utc + 600, Source::PHONE).accepted());
  r.step(1 * SEC);
  CHECK_EQ(r.c.status().run_end_utc, utc + 600);
  CHECK_EQ(r.c.status().timer_slot, 0xFF);
  CHECK(r.c.status().run_source == Source::HOME_ASSISTANT);
  r.step(9 * MIN);
  CHECK(r.c.status().mode == Mode::HEAT);
  r.step(1 * MIN + 2 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  r.heater_follows();
  r.step(5 * SEC);
  CHECK(!(r.c.status().alerts & al::BURN));  // asked: not "stopped by itself"
  CHECK_EQ(r.c.status().run_end_utc, 0);    // cleared with the run
  // The next run has no end; an end set and then cleared does not stop it.
  CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().run_end_utc, 0);
  const uint32_t utc2 = r.a.utc(r.now);
  CHECK(r.a.run_until(utc2 + 120, Source::PHONE).accepted());
  CHECK(r.a.run_until(0, Source::PHONE).accepted());
  r.step(5 * MIN);
  CHECK(r.c.status().mode == Mode::FAN);
  // A new end replaces the earlier one, also when the new end is sooner.
  CHECK(r.a.run_until(r.a.utc(r.now) + 300, Source::PHONE).accepted());
  CHECK(r.a.run_until(r.a.utc(r.now) + 60, Source::PHONE).accepted());
  r.step(62 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
}

static void test_bluetooth_room() {
  Rig r;
  fk::RoomSensors &rs = r.a.sensors();
  const uint8_t addr[6] = {0xA4, 0xC1, 0x38, 0x01, 0x02, 0x03};
  const uint8_t other[6] = {0xA4, 0xC1, 0x38, 0x09, 0x09, 0x09};
  fk::ThermoReading reading;
  reading.kind = fk::ThermoKind::XIAOMI_CUSTOM;
  reading.temperature_c = 18.5f;
  reading.humidity_pct = 52.0f;
  reading.battery_pct = 88;
  // No scan and no thermometer chosen: the board ignores the advert.
  rs.advert(addr, -60, "ATC_010203", reading, r.now);
  CHECK_EQ(rs.found_count(), 0);
  rs.scan(10, r.now);
  rs.advert(addr, -60, "ATC_010203", reading, r.now);
  rs.advert(addr, -58, nullptr, reading, r.now);
  rs.advert(other, -80, "", reading, r.now);
  CHECK_EQ(rs.found_count(), 2);
  CHECK_EQ(rs.found(0).rssi, -58);
  CHECK(std::string(rs.found(0).name) == "ATC_010203");  // kept from the advert that had it
  r.step(11 * SEC);
  CHECK(!rs.scanning(r.now));
  // Chosen and used as the room source, with its offset.
  r.a.sensor_use(addr, fk::ThermoKind::XIAOMI_CUSTOM);
  CHECK(r.c.set_room_source(fk::RoomSource::BLUETOOTH, Source::PHONE).accepted());
  r.set(fk::O_BLUETOOTH, -5);  // -0.5 C
  rs.advert(addr, -61, nullptr, reading, r.now);
  r.step(2 * SEC);
  CHECK(std::fabs(r.c.status().room_c - 18.0f) < 0.01f);
  // Not heard for 10 minutes: dropped, an alert, and no other source stands in.
  r.step(11 * MIN);
  CHECK(r.c.status().alerts & al::SENSOR_LOST);
  CHECK(std::isnan(r.c.status().room_c));
  rs.advert(addr, -61, nullptr, reading, r.now);
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & al::SENSOR_LOST));
  // The wired sensor's offset too.
  r.set(fk::O_WIRED, 10);
  r.c.set_wired_room(true);
  r.c.set_room_source(fk::RoomSource::WIRED, Source::PHONE);
  r.probe = 15.0f;
  r.step(2 * SEC);
  CHECK(std::fabs(r.c.status().room_c - 16.0f) < 0.01f);
  // The chosen wired sensor silent for 10 minutes, the thermometer still heard: the same alert.
  const size_t mark = r.alerts.size();
  r.probe = NAN;
  for (int i = 0; i < 3; i++) {
    rs.advert(addr, -61, nullptr, reading, r.now);
    r.step(4 * MIN);
  }
  CHECK(r.count(4, mark) == 1 && r.alerts.back().second.find("wired sensor") != std::string::npos);
  // The intake air chosen, with no reading for 10 minutes: the same alert, in its own words.
  r.c.set_intake_temperature(NAN);
  r.c.set_room_source(fk::RoomSource::INTAKE, Source::PHONE);
  for (int i = 0; i < 3; i++) {
    rs.advert(addr, -61, nullptr, reading, r.now);
    r.step(4 * MIN);
  }
  CHECK(std::isnan(r.c.status().room_c) && r.alerts.back().second.find("intake air") != std::string::npos);
  // Kept over a restart.
  CHECK(r.last_saved.sensor_address[3] == 0x01);
  CHECK(r.last_saved.sensor_kind == uint8_t(fk::ThermoKind::XIAOMI_CUSTOM));
}

// The 1.3 commands, byte for byte (PROTOCOL.md).
struct NoLink : fk::Link {
  fk::Transport transport() const override { return fk::Transport::BLUETOOTH; }
  fk::Outcome forget_me(bool) override { return fk::Outcome::ok(); }
};
struct NoBoard : fk::BoardSettings {
  fk::Outcome set_pin(uint32_t) override { return fk::Outcome::ok(); }
  void wifi_status(fk::WifiStatus &) const override {}
  fk::Outcome wifi_set(const uint8_t *, size_t, const uint8_t *, size_t) override { return fk::Outcome::ok(); }
  fk::Outcome wifi_off() override { return fk::Outcome::ok(); }
  fk::HaState ha_state() const override { return fk::HaState::OFF; }
  bool ha_key_set() const override { return false; }
  fk::Outcome ha_set(bool) override { return fk::Outcome::ok(); }
  fk::Outcome ha_key(uint8_t *) override { return fk::Outcome::ok(); }
  fk::Outcome ha_key_new(uint8_t *) override { return fk::Outcome::ok(); }
};
static uint16_t u16(const uint8_t *p) { return uint16_t(p[0] | (p[1] << 8)); }
static uint32_t u32(const uint8_t *p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

static void test_protocol() {
  Rig r;
  NoLink link;
  NoBoard board;
  uint8_t out[ble::RESULT_MAX];
  auto cmd = [&](std::vector<uint8_t> in) { return ble::handle_command(in.data(), in.size(), r.c, link, board, out, sizeof(out)); };

  // CLOCK_SET / CLOCK_GET
  // CLOCK_SET sets only the time. TIME_ZONE_SET sets the zone (a board setting).
  std::vector<uint8_t> set = {1, ble::op::CLOCK_SET};
  for (int i = 0; i < 4; i++)
    set.push_back(uint8_t(MON_0600_CET >> (8 * i)));
  CHECK_EQ(cmd(set), 3);
  CHECK_EQ(out[2], 0);
  set.push_back(0);  // a zone after the time: a bad length
  CHECK(cmd(set) && out[2] == uint8_t(Result::BAD_LENGTH));
  std::vector<uint8_t> zone = {1, ble::op::TIME_ZONE_SET, uint8_t(std::strlen(BERLIN))};
  for (const char *p = BERLIN; *p; p++)
    zone.push_back(uint8_t(*p));
  zone.push_back(13);
  for (const char *p = "Europe/Berlin"; *p; p++)
    zone.push_back(uint8_t(*p));
  CHECK(cmd(zone) == 3 && out[2] == 0);
  zone.back() = '\n';  // not a name
  CHECK(cmd(zone) && out[2] == uint8_t(Result::OUT_OF_RANGE));
  // CLOCK_GET: UTC, source, flags, offset now, next transition, offset after, POSIX, name.
  size_t n = cmd({2, ble::op::CLOCK_GET});
  CHECK_EQ(n, 3 + 18 + 1 + std::strlen(BERLIN) + 1 + 13);
  CHECK(u32(out + 3) >= MON_0600_CET);
  CHECK(out[7] == 1 && out[8] == 0x03);  // a phone; trusted, zone set
  CHECK(int32_t(u32(out + 9)) == 3600 && int32_t(u32(out + 17)) == 7200);  // CET now, CEST after
  CHECK_EQ(u32(out + 13), 1774746000u);  // 2026-03-29 01:00 UTC, the next change
  CHECK(out[21] == std::strlen(BERLIN) && std::string((const char *) out + 22, out[21]) == BERLIN);
  CHECK(std::string((const char *) out + 23 + out[21], 13) == "Europe/Berlin");

  // METERS: 9 u32, then 7 days of 2 u32
  n = cmd({3, ble::op::METERS});
  CHECK_EQ(n, 3 + 92);
  CHECK_EQ(u32(out + 3 + 36), 0);  // today is known (clock set): 0 mL

  // TIMER_SET / GET / DELETE
  std::vector<uint8_t> ts = {4, ble::op::TIMER_SET, 2, 0x01, 0x1F, 0xBE, 0x01, 0, 0, 0, 0, 90, 0, 1, 1, 0, 0xD7, 0x00};
  CHECK_EQ(cmd(ts), 3);
  CHECK_EQ(out[2], 0);
  n = cmd({5, ble::op::TIMER_GET, 2});
  CHECK_EQ(n, 3 + 2 + 15);
  CHECK_EQ(out[3], 2);
  CHECK_EQ(out[4], 8);
  CHECK(std::memcmp(out + 5, ts.data() + 3, 15) == 0);
  CHECK(cmd({6, ble::op::TIMER_GET, 8}) && out[2] == uint8_t(Result::OUT_OF_RANGE));
  ts[3 + 10] = 3;  // mode 3
  CHECK(cmd(ts) && out[2] == uint8_t(Result::OUT_OF_RANGE));
  CHECK(cmd({7, ble::op::TIMER_DELETE, 2}) && out[2] == 0);
  n = cmd({5, ble::op::TIMER_GET, 2});
  for (int i = 0; i < 15; i++)
    CHECK_EQ(out[5 + i], 0);

  // TANK_SET without a tank; ALERTS_CLEAR; AUTO_REARM
  CHECK(cmd({8, ble::op::TANK_SET, 100}) && out[2] == uint8_t(Result::REFUSED));
  CHECK(cmd({9, ble::op::ALERTS_CLEAR, 0x04, 0x00}) && out[2] == 0);
  CHECK(cmd({10, ble::op::AUTO_REARM}) && out[2] == 0);

  // Sensors
  CHECK(cmd({11, ble::op::SENSOR_SCAN, 4}) && out[2] == uint8_t(Result::OUT_OF_RANGE));
  CHECK(cmd({11, ble::op::SENSOR_SCAN, 30}) && out[2] == 0);
  n = cmd({12, ble::op::SENSOR_FOUND, 0});
  CHECK_EQ(n, 6);
  CHECK_EQ(out[4], 0);     // count
  CHECK_EQ(out[5], 0x01);  // scanning
  const uint8_t addr[6] = {0xA4, 0xC1, 0x38, 0x01, 0x02, 0x03};
  fk::ThermoReading rd;
  rd.kind = fk::ThermoKind::GOVEE;
  rd.temperature_c = -3.25f;
  rd.humidity_pct = 61.0f;
  r.a.sensors().advert(addr, -72, "GVH5075_0203", rd, r.c.now());
  n = cmd({13, ble::op::SENSOR_FOUND, 0});
  CHECK_EQ(n, 3 + 3 + 12 + 12);
  CHECK_EQ(out[4], 1);
  CHECK(std::memcmp(out + 6, addr, 6) == 0);
  CHECK_EQ(out[12], 3);
  CHECK_EQ(int8_t(out[13]), -72);
  CHECK_EQ(int16_t(u16(out + 14)), -33);  // -3.25 rounds away from zero
  CHECK_EQ(out[16], 61);
  CHECK_EQ(out[17], 0xFF);
  CHECK(std::string((const char *) out + 18, 12) == "GVH5075_0203");
  CHECK(cmd({14, ble::op::SENSOR_FOUND, 1}) && out[2] == uint8_t(Result::OUT_OF_RANGE));
  std::vector<uint8_t> use = {15, ble::op::SENSOR_USE, 0xA4, 0xC1, 0x38, 0x01, 0x02, 0x03, 3};
  CHECK(cmd(use) && out[2] == 0);
  n = cmd({16, ble::op::SENSOR_STATUS});
  CHECK_EQ(n, 3 + 12 + 2);
  CHECK(std::memcmp(out + 3, addr, 6) == 0);
  CHECK(u16(out + 15) < 5);
  n = cmd({13, ble::op::SENSOR_FOUND, 0});
  CHECK_EQ(out[5] & 0x02, 0x02);  // the chosen one
  use[8] = 9;
  CHECK(cmd(use) && out[2] == uint8_t(Result::OUT_OF_RANGE));

  // State bytes 18-21 and event 08
  r.set(fk::F_TANK, 100);
  CHECK(cmd({17, ble::op::TANK_SET, 40}) && out[2] == 0);
  r.step(2 * SEC);
  uint8_t st[ble::STATE_SIZE];
  CHECK_EQ(ble::encode_state(r.c.status(), st), 40);
  CHECK_EQ(st[21], 40);
  CHECK_EQ(st[20] & fk::automatic::CLOCK_KNOWN, fk::automatic::CLOCK_KNOWN);
  n = ble::encode_event(fk::Event::ALERT, Result::OK, 2, "heater fault: Overheat", out, sizeof(out));
  CHECK_EQ(n, 3 + 1 + 22);
  CHECK_EQ(out[1], 8);
  CHECK_EQ(out[3], 2);
  CHECK(out[4] == 'h');  // the text follows the alert bit
  CHECK_EQ(ble::encode_event(fk::Event::PARAMS_DEFAULTS, Result::OK, 0, nullptr, out, sizeof(out)), 0);
}


// ---------------------------------------------------------------- 1.4

static void test_low_battery() {
  Rig r;
  r.set(fk::B_CUTOFF, 115);  // 11.5 V
  r.h.st.supply_v = 11.6f;   // below cut-off + 0.2: starts refused
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).result == Result::REFUSED);
  {
    // A refused frost start: the disarm alert quotes the whole reason.
    Rig f;
    f.set(fk::B_CUTOFF, 115);
    f.h.st.supply_v = 11.6f;
    f.probe = 2.0f;
    f.set(fk::FR_ENABLED, 1);
    f.step(3 * SEC);
    CHECK(f.a.disarmed());
    std::string text;
    for (const auto &a : f.alerts)
      if (a.first == 3)
        text = a.second;
    std::printf("  disarm alert (%zu bytes): %s\n", text.size(), text.c_str());
    CHECK(text.size() <= 124 && text.size() >= 16 &&
          text.compare(text.size() - 16, 16, "charge it first)") == 0);
  }
  r.h.st.supply_v = 12.6f;
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  // During the start the glow plug pulls the supply to 10.8 V. Only 30 s below 10.5 V stops the heater.
  r.h.st.state = HeaterState::STARTING;
  r.h.st.supply_v = 10.8f;
  r.step(60 * SEC);
  CHECK(r.c.status().mode == Mode::HEAT);
  r.h.st.supply_v = 10.4f;
  r.step(20 * SEC);
  CHECK(r.c.status().mode == Mode::HEAT);
  r.h.st.supply_v = 12.2f;  // recovered before the delay
  r.step(5 * SEC);
  // Heating at 11.3 V for 30 s: stopped (a normal stop), alert 7, logged.
  r.h.st.state = HeaterState::HEATING;
  r.h.st.supply_v = 11.3f;
  r.step(25 * SEC);
  CHECK(r.c.status().mode == Mode::HEAT);
  r.step(10 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  CHECK(r.c.status().alerts & fk::alert::BATTERY_LOW);
  CHECK(r.alerted(7));
  r.h.st.state = HeaterState::COOLING;  // the cooldown goes on
  r.step(5 * SEC);
  r.h.st.state = HeaterState::OFF;
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & al::BURN));  // asked: not "stopped by itself"
  // The alert clears 0.5 V above the cut-off.
  r.h.st.supply_v = 11.9f;
  r.step(2 * SEC);
  CHECK(r.c.status().alerts & fk::alert::BATTERY_LOW);
  r.h.st.supply_v = 12.1f;
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & fk::alert::BATTERY_LOW));
  bool logged = false;
  fk::LogRecord recs[fk::EventLog::SIZE];
  size_t n = r.a.log().read(0, recs, fk::EventLog::SIZE);
  for (size_t i = 0; i < n; i++)
    logged = logged || (recs[i].kind == uint8_t(fk::LogKind::LOW_BATTERY_STOP) && recs[i].b == 11300);
  CHECK(logged);
  // On 24 V (a cut-off of 18 V or more) the start may go 2 V below the cut-off.
  {
    Rig b;
    b.set(fk::B_CUTOFF, 230);
    b.h.st.supply_v = 25.6f;
    CHECK(b.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    b.h.st.state = HeaterState::STARTING;
    b.h.st.supply_v = 21.2f;
    b.step(60 * SEC);
    CHECK(b.c.status().mode == Mode::HEAT);
    b.h.st.supply_v = 20.9f;
    b.step(35 * SEC);
    CHECK(b.c.status().mode == Mode::OFF);
  }
  // Cut-off 0: no protection.
  r.set(fk::B_CUTOFF, 0);
  r.h.st.supply_v = 9.0f;
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());

  // A heat run that the thermostat holds off: the room cools with the battery below the start limit.
  // The restart is refused and the run stays held for 30 s, then it ends as a battery stop: the log
  // entry and alert 7. The heater never starts.
  Rig t;
  t.set(fk::B_CUTOFF, 115);
  t.set(fk::T_CYCLE, 1);
  t.h.st.supply_v = 12.6f;
  t.probe = 25.0f;
  CHECK(t.c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE).accepted());
  CHECK(t.c.set_target(20.0f, Source::PHONE).accepted());
  t.step(2 * SEC);
  CHECK(t.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  CHECK(t.h.st.mode == Mode::OFF && t.c.status().mode == Mode::HEAT);  // held: the room is warm
  const uint32_t mark = t.a.log().newest();
  t.h.st.supply_v = 11.6f;
  t.probe = 10.0f;
  bool started = false, held = false;
  for (int i = 0; i < 20 * 60 && t.c.status().mode == Mode::HEAT; i++) {
    t.step(SEC);
    started = started || t.h.st.mode == Mode::HEAT;
    held = held || t.c.restart_refused();
  }
  CHECK(held && !started);
  CHECK(t.c.status().mode == Mode::OFF);
  CHECK_EQ(t.logged(fk::LogKind::LOW_BATTERY_STOP, mark), 1);
  CHECK(t.alerted(7));
}

// One start with the glow plug at a given hot resistance.
static void glow_start(Rig &r, float ohm) {
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.h.st.state = HeaterState::STARTING;
  r.h.st.glow_a = 8.0f;
  r.h.st.glow_v = 8.0f * ohm;
  r.step(40 * SEC);
  r.h.st.glow_a = 0.0f;
  r.h.st.glow_v = 0.0f;
  r.h.st.state = HeaterState::HEATING;
  r.step(5 * SEC);
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.h.st.state = HeaterState::OFF;
  r.step(5 * SEC);
}

static void test_glow_plug_type_warning() {
  Rig r;
  // The heater started with a plug-type warning: alert 12, with its text.
  r.h.st.plug_warning = true;
  r.step(2 * SEC);
  CHECK(r.c.status().alerts & fk::alert::GLOW_PLUG_TYPE);
  CHECK(r.alerted(12));
  // A new plug is fitted (after a check of the setting): the alert goes.
  r.h.st.plug_warning = false;
  CHECK(r.a.glow_new_plug().accepted());
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & fk::alert::GLOW_PLUG_TYPE));
  CHECK_EQ(r.h.plugs_fitted, 1);
}

static void test_glow_health() {
  Rig r;
  r.set(fk::M_GLOW_DRIFT, 30);
  glow_start(r, 1.0f);
  glow_start(r, 1.05f);
  glow_start(r, 0.95f);
  const fk::Automation::Maintenance &m = r.a.maintenance();
  CHECK_EQ(m.glow_starts, 3);
  CHECK(m.glow_baseline_mohm >= 990 && m.glow_baseline_mohm <= 1010);
  // Two drifted starts: not yet; the third in a row: alert 8.
  glow_start(r, 1.4f);
  glow_start(r, 1.4f);
  CHECK(!(r.c.status().alerts & fk::alert::GLOW_DRIFT));
  glow_start(r, 1.45f);
  CHECK(r.c.status().alerts & fk::alert::GLOW_DRIFT);
  CHECK(r.alerted(8));
  CHECK_EQ(m.glow_n, 6);
  CHECK(m.glow_readings[5] >= 1440 && m.glow_readings[5] <= 1460);
  // A new plug: a new baseline, the alert goes, and the board tells the heater (it forgets the plug's type).
  CHECK(r.a.glow_new_plug().accepted());
  CHECK(!(r.c.status().alerts & fk::alert::GLOW_DRIFT));
  CHECK_EQ(r.h.plugs_fitted, 1);
  CHECK_EQ(r.a.maintenance().glow_n, 0);
  CHECK_EQ(r.a.maintenance().glow_baseline_mohm, 0xFFFF);
  glow_start(r, 1.2f);
  CHECK(r.a.maintenance().glow_baseline_mohm >= 1190 && r.a.maintenance().glow_baseline_mohm <= 1210);
  // A start stopped during the preheat: the plug was still heating, so no reading.
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.h.st.state = HeaterState::STARTING;
  r.h.st.glow_a = 8.0f;
  r.h.st.glow_v = 8.0f * 0.7f;
  r.step(25 * SEC);
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.h.st.glow_a = 0.0f;
  r.h.st.glow_v = 0.0f;
  r.h.st.state = HeaterState::STOPPING;
  r.step(5 * SEC);
  r.h.st.state = HeaterState::OFF;
  r.step(5 * SEC);
  CHECK_EQ(r.a.maintenance().glow_n, 1);
}

// "Track glow plug wear" off: the readings and the baseline continue, with no alert, and a raised
// alert clears. On again: the next drifted start raises the alert. A reading below the baseline
// counts the same as one above it. "Glow plug wear alert at" has no 0.
static void test_glow_tracking() {
  Rig r;
  glow_start(r, 1.0f);
  glow_start(r, 1.0f);
  glow_start(r, 1.0f);
  r.set(fk::M_GLOW_TRACK, 0);
  for (int i = 0; i < 3; i++)
    glow_start(r, 0.6f);  // 40 % low
  CHECK(!(r.c.status().alerts & fk::alert::GLOW_DRIFT));
  CHECK_EQ(r.a.maintenance().glow_n, 6);  // still read
  CHECK_EQ(r.a.maintenance().glow_starts, 6);
  r.set(fk::M_GLOW_TRACK, 1);
  glow_start(r, 0.6f);
  CHECK(r.c.status().alerts & fk::alert::GLOW_DRIFT);
  r.set(fk::M_GLOW_TRACK, 0);
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & fk::alert::GLOW_DRIFT));
  CHECK(r.c.param_set(fk::M_GLOW_DRIFT, 0, Source::PHONE).result == Result::OUT_OF_RANGE);
  CHECK(r.c.param_set(fk::M_GLOW_DRIFT, 5, Source::PHONE).accepted());
}

// Heating at a steady exchanger temperature, from off: the first 5 minutes do not count.
static void heat_at(Rig &r, float hx) {
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.h.st.heat_exchanger_c = hx;
  r.step(5 * MIN + 2 * SEC);
}

static void stop(Rig &r) {
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.heater_follows();
  r.step(2 * SEC);
}

static void test_soot_meter() {
  Rig r;
  r.set(fk::M_REMINDER, 10);  // 10 h under the floor (135 C) for 100 %
  CHECK_EQ(r.c.status().soot_pct, 0);
  // Under the floor the meter fills. The minutes of the start do not count.
  heat_at(r, 125.0f);
  CHECK(r.a.maintenance().soot_s <= 3);
  r.step(3600 * SEC);
  CHECK(r.a.maintenance().soot_s >= 3598 && r.a.maintenance().soot_s <= 3604);
  CHECK_EQ(r.c.status().soot_pct, 10);
  // Between the floor and the burn-off temperature (200 C) it neither fills nor drains.
  r.h.st.heat_exchanger_c = 170.0f;
  r.step(3600 * SEC);
  CHECK_EQ(r.c.status().soot_pct, 10);
  // 100 %: the alert.
  r.h.st.heat_exchanger_c = 125.0f;
  r.step(9 * 3600 * SEC);
  CHECK(r.c.status().alerts & fk::alert::CARBON_HIGH);
  CHECK(r.alerted(9));
  CHECK_EQ(r.c.status().soot_pct, 100);
  // 10 minutes just above 200 C drain half. The length setting (20 min) drains all of it. The alert
  // stays until the meter is empty.
  r.h.st.heat_exchanger_c = 200.5f;
  r.step(10 * MIN);
  CHECK(r.c.status().soot_pct >= 48 && r.c.status().soot_pct <= 50);
  CHECK(r.c.status().soot_draining);
  CHECK(r.c.status().alerts & fk::alert::CARBON_HIGH);
  // 15 C hotter halves the time: 5 more minutes drain the other half.
  r.h.st.heat_exchanger_c = 215.5f;
  r.step(5 * MIN);
  CHECK(r.c.status().soot_pct <= 1);
  r.step(20 * SEC);
  CHECK_EQ(r.c.status().soot_pct, 0);
  CHECK(!r.c.status().soot_draining);
  CHECK(!(r.c.status().alerts & fk::alert::CARBON_HIGH));
  // However hot, a full drain takes 5 minutes at least.
  r.h.st.heat_exchanger_c = 125.0f;
  r.step(5 * 3600 * SEC);
  CHECK(r.c.status().soot_pct >= 49 && r.c.status().soot_pct <= 50);
  r.h.st.heat_exchanger_c = 310.0f;  // 7 steps over: 20 min / 128, held to 5 min
  r.step(75 * SEC);
  CHECK(r.c.status().soot_pct >= 24 && r.c.status().soot_pct <= 25);
  // Fan only and the cooldown do not count.
  stop(r);
  const uint32_t kept = r.a.maintenance().soot_s;
  r.h.st.heat_exchanger_c = 100.0f;
  r.step(3600 * SEC);
  CHECK_EQ(r.a.maintenance().soot_s, kept);
  {  // State byte 39 and flag bit 3
    NoLink link;
    NoBoard board;
    uint8_t out[ble::RESULT_MAX];
    CHECK_EQ(ble::encode_state(r.c.status(), out), 40);
    CHECK_EQ(out[39], r.c.status().soot_pct);
    CHECK_EQ(out[0] & 0x08, 0);
    const uint8_t in[2] = {9, ble::op::METERS};
    CHECK_EQ(ble::handle_command(in, 2, r.c, link, board, out, sizeof(out)), 3 + 92);
    // EXCHANGER_MARKS: the board's own thresholds; none of the heater's named on this board.
    const uint8_t marks[2] = {9, ble::op::EXCHANGER_MARKS};
    CHECK_EQ(ble::handle_command(marks, 2, r.c, link, board, out, sizeof(out)), 3 + ble::EXCHANGER_MARKS_SIZE);
    CHECK_EQ(out[3], 0);
    CHECK_EQ(u16(out + 4), 0x7FFF);   // cooldown end
    CHECK_EQ(u16(out + 8), 1350);     // soot floor
    CHECK_EQ(u16(out + 10), 2000);    // burn-off temperature
    CHECK_EQ(u16(out + 14), 0x7FFF);  // overheat stop
  }
  // A restart keeps it.
  Rig r2;
  r2.set(fk::M_REMINDER, 10);
  r2.a.load_maintenance(r.a.maintenance());
  r2.step(2 * SEC);
  CHECK_EQ(r2.c.status().soot_pct, r.c.status().soot_pct);
}

// Tracking off: nothing counts, no alert, State shows off, and the value stays. On again: the meter
// continues. The reset sets 0, clears the alert and makes a log entry. A hot burn that empties the
// meter also makes a log entry.
static void test_soot_tracking_and_reset() {
  Rig r;
  r.set(fk::M_REMINDER, 5);  // "Carbon buildup full after" 5 h
  heat_at(r, 125.0f);
  r.step(5 * 3600 * SEC);
  CHECK(r.c.status().alerts & fk::alert::CARBON_HIGH);
  CHECK(r.alerts.back().second.find("above 200 °C for about 20 min") != std::string::npos);
  const uint32_t kept = r.a.maintenance().soot_s;
  r.set(fk::M_SOOT_TRACK, 0);
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & fk::alert::CARBON_HIGH));
  CHECK_EQ(r.c.status().soot_pct, 0xFF);
  r.step(3600 * SEC);  // the burn stays cold: nothing counts
  r.h.st.heat_exchanger_c = 250.0f;
  r.step(10 * MIN);    // nor hot
  CHECK(r.a.maintenance().soot_s >= kept && r.a.maintenance().soot_s <= kept + 2);
  CHECK(!r.c.status().soot_draining);
  CHECK(!(r.c.status().alerts & fk::alert::CARBON_HIGH));
  r.h.st.heat_exchanger_c = 125.0f;
  r.set(fk::M_SOOT_TRACK, 1);
  r.step(2 * SEC);
  CHECK(r.c.status().soot_pct >= 100);
  CHECK(r.c.status().alerts & fk::alert::CARBON_HIGH);
  // The reset.
  const uint32_t mark = r.a.log().newest();
  CHECK(r.a.soot_reset().accepted());
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().soot_pct, 0);
  CHECK(!(r.c.status().alerts & fk::alert::CARBON_HIGH));
  CHECK_EQ(r.logged(fk::LogKind::SOOT_CLEARED, mark), 1);
  // Burnt clean: one entry when it reaches 0.
  r.step(1800 * SEC);  // 10 %
  const uint32_t mark2 = r.a.log().newest();
  r.h.st.heat_exchanger_c = 250.0f;
  r.step(5 * MIN);
  CHECK_EQ(r.c.status().soot_pct, 0);
  CHECK_EQ(r.logged(fk::LogKind::SOOT_CLEARED, mark2), 1);
  // "Carbon buildup full after" has no 0.
  CHECK(r.c.param_set(fk::M_REMINDER, 0, Source::PHONE).result == Result::OUT_OF_RANGE);
  // The names that the apps show, from the described table. The table has no step (0x176).
  auto name = [](uint16_t id) {
    fk::ParamInfo info;
    for (size_t i = 0; fk::Tuning::info(i, info); i++)
      if (info.id == id)
        return std::string(info.name);
    return std::string();
  };
  CHECK(name(0x170) == "Carbon buildup full after");
  CHECK(name(0x171) == "Carbon clear time");
  CHECK(name(0x174) == "Carbon builds below");
  CHECK(name(0x175) == "Carbon burns off above");
  CHECK(name(0x178) == "Track carbon buildup");
  CHECK(name(0x176).empty());
  CHECK(std::string(fk::Tuning::help(0x174)) == "Burning with the heat exchanger cooler than this adds to the carbon buildup.");
}

static void test_co() {
  Rig r;
  // The safety MCU reports an alarm and stops the heater. If the heater still runs, the ESP32 asks for a stop.
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  r.h.st.co_state = uint8_t(fk::CoState::ALARM);
  r.h.st.co_ppm = 420.0f;
  r.step(2 * SEC);
  CHECK(r.c.status().alerts & fk::alert::CO_ALARM);
  CHECK(r.alerted(10));
  CHECK(r.c.status().mode == Mode::OFF);
  r.heater_follows();
  r.h.st.fault = fk::Fault::CO;
  r.step(2 * SEC);
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).result == Result::REFUSED);
  CHECK(r.c.set_mode(Mode::FAN, Source::HOME_ASSISTANT).result == Result::REFUSED);
  // The safety MCU clears the alarm (a fault reset when the air is clean): starts work again.
  r.h.st.fault = fk::Fault::NONE;
  r.h.st.co_state = uint8_t(fk::CoState::OK);
  r.step(2 * SEC);
  CHECK(!(r.c.status().alerts & fk::alert::CO_ALARM));
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  // A sensor fault: alert 11, starts work (CO-2).
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.heater_follows();
  r.h.st.co_state = uint8_t(fk::CoState::SENSOR_FAULT);
  r.step(2 * SEC);
  CHECK(r.c.status().alerts & fk::alert::CO_SENSOR);
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  // No sensor fitted: nothing.
  r.h.st.co_state = uint8_t(fk::CoState::NOT_FITTED);
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().alerts & (fk::alert::CO_ALARM | fk::alert::CO_SENSOR), 0);
}

static void test_event_log() {
  fk::EventLog log;
  CHECK_EQ(log.newest(), 0);
  fk::LogRecord recs[8];
  CHECK_EQ(log.read(0, recs, 8), 0);
  for (int i = 0; i < 200; i++)
    log.add(fk::LogKind::ALERT, 0, uint16_t(i), 0, 0);
  CHECK_EQ(log.newest(), 200);
  CHECK_EQ(log.oldest(), 73);  // the last 128
  CHECK_EQ(log.read(1, recs, 8), 8);
  CHECK_EQ(recs[0].seq, 73);
  CHECK_EQ(recs[0].a, 72);
  CHECK_EQ(log.read(198, recs, 8), 3);
  CHECK_EQ(recs[2].seq, 200);
  CHECK_EQ(log.read(201, recs, 8), 0);
  fk::EventLog copy;
  CHECK(copy.load(log.saved()));
  CHECK_EQ(copy.newest(), 200);
  copy.add(fk::LogKind::STOP_ASKED, 2, 0, 0, 1768194000u);
  CHECK_EQ(copy.newest(), 201);

  // What a run leaves in the board's log.
  Rig r;
  r.a.log_board_started(3);
  CHECK(set_clock_tz(r.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, r.now).accepted());
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.step(3 * SEC);
  CHECK(r.c.set_mode(Mode::OFF, Source::WIFI_APP).accepted());
  r.heater_follows();
  r.step(3 * SEC);
  size_t n = r.a.log().read(0, recs, 8);
  CHECK(n >= 4);
  CHECK_EQ(recs[0].kind, uint8_t(fk::LogKind::BOARD_STARTED));
  CHECK_EQ(recs[0].a, 3);
  CHECK_EQ(recs[1].kind, uint8_t(fk::LogKind::CLOCK_SET));
  CHECK_EQ(recs[2].kind, uint8_t(fk::LogKind::RUN_STARTED));
  CHECK_EQ(recs[2].source, uint8_t(Source::PHONE));
  CHECK_EQ(recs[2].a, uint8_t(Mode::HEAT));
  CHECK(recs[2].utc >= MON_0600_CET);
  CHECK_EQ(recs[3].kind, uint8_t(fk::LogKind::STOP_ASKED));
  CHECK_EQ(recs[3].source, uint8_t(Source::WIFI_APP));
  CHECK_EQ(recs[3].a, uint8_t(Mode::HEAT));

  // Each mode change has one entry; heat out of fan only starts a run. Power changes do not count.
  Rig m;
  const uint32_t mark = m.a.log().newest();
  CHECK(m.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  m.heater_follows();
  m.step(2 * SEC);
  CHECK(m.c.set_power(40, Source::PHONE).accepted());
  CHECK(m.c.set_mode(Mode::HEAT, Source::HOME_ASSISTANT).accepted());
  m.step(2 * SEC);
  CHECK(m.c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE).accepted());
  CHECK(m.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  CHECK(m.c.set_mode(Mode::OFF, Source::WIFI_APP).accepted());
  m.heater_follows();
  m.step(2 * SEC);
  fk::LogRecord e[8];
  CHECK_EQ(m.a.log().read(mark + 1, e, 8), 5);
  const struct {
    fk::LogKind kind;
    Source source;
    uint16_t a;
    uint32_t b;
  } want[] = {{fk::LogKind::MODE_CHANGED, Source::PHONE, 2, 0},
              {fk::LogKind::RUN_STARTED, Source::HOME_ASSISTANT, 1, 0},
              {fk::LogKind::MODE_CHANGED, Source::PHONE, 1, 1},
              {fk::LogKind::MODE_CHANGED, Source::PHONE, 2, 0},
              {fk::LogKind::STOP_ASKED, Source::WIFI_APP, 2, 0}};
  for (int i = 0; i < 5; i++)
    CHECK(e[i].kind == uint8_t(want[i].kind) && e[i].source == uint8_t(want[i].source) && e[i].a == want[i].a &&
          e[i].b == want[i].b);
}

// START_AT: one future start. It is a heat run with the settings of that time, and it ends after its minutes.
static void test_start_at() {
  Rig r;
  using Run = fk::Automation::RunSpec;
  const Run heat30{30, 1, 0, 40, 0};  // 30 minutes at 40 % power
  fk::Automation::StartAt saved{};
  r.a.on_start_at_save([&](const fk::Automation::StartAt &s) { saved = s; });
  // No clock: the board refuses a start, but accepts a cancel.
  CHECK(r.a.start_at(MON_0600_CET + 600, heat30).result == Result::REFUSED);
  CHECK(r.a.start_at(0, Run{}).accepted());
  CHECK(set_clock_tz(r.a, MON_0600_CET, BERLIN, fk::ClockSource::APP, r.now).accepted());
  r.step(2 * SEC);
  uint32_t utc = r.a.utc(r.c.now());
  CHECK(r.a.start_at(utc, heat30).result == Result::OUT_OF_RANGE);                   // passed
  CHECK(r.a.start_at(utc + 24 * 3600 + 1, heat30).result == Result::OUT_OF_RANGE);   // too far
  CHECK(r.a.start_at(utc + 60, {1441, 1, 0, 40, 0}).result == Result::OUT_OF_RANGE);
  CHECK(r.a.start_at(utc + 60, {30, 3, 0, 40, 0}).result == Result::OUT_OF_RANGE);   // no such mode
  CHECK(r.a.start_at(utc + 60, {30, 2, 1, 0, 0}).result == Result::OUT_OF_RANGE);    // fan at 0 %
  CHECK(r.a.start_at(utc + 60, {30, 1, 1, 0, 900}).result == Result::OUT_OF_RANGE);  // 90 °C
  // Set, through the command; State bytes 33-38, START_AT_GET and the saved copy show it.
  NoLink link;
  NoBoard board;
  uint8_t out[ble::RESULT_MAX];
  const uint32_t at = utc + 120;
  const std::vector<uint8_t> in = {1, ble::op::START_AT, uint8_t(at), uint8_t(at >> 8), uint8_t(at >> 16),
                                   uint8_t(at >> 24), 0, 0, 1, 1, 0, 0xD7, 0};  // heat to 21.5 °C, no end
  ble::handle_command(in.data(), in.size(), r.c, link, board, out, sizeof(out));
  CHECK_EQ(out[2], 0);
  uint8_t st[ble::STATE_SIZE];
  ble::encode_state(r.c.status(), st);
  CHECK(u32(st + 33) == at && u16(st + 37) == 0);
  const std::vector<uint8_t> get = {2, ble::op::START_AT_GET};
  CHECK_EQ(ble::handle_command(get.data(), get.size(), r.c, link, board, out, sizeof(out)), 3 + ble::START_AT_SIZE);
  CHECK(std::vector<uint8_t>(out + 3, out + 3 + ble::START_AT_SIZE) == std::vector<uint8_t>(in.begin() + 2, in.end()));
  CHECK(saved.check == fk::Automation::START_AT_CHECK && saved.utc == at && saved.run.target_x10 == 215);
  // A restart keeps a future start. The board drops a start whose time passed while the board was off.
  {
    Rig q;
    q.a.load_start_at(saved);
    CHECK(set_clock_tz(q.a, utc + 60, BERLIN, fk::ClockSource::APP, q.now).accepted());
    q.step(2 * SEC);
    CHECK_EQ(q.c.status().start_at_utc, at);
    CHECK_EQ(q.a.start_at_get().run.heat_mode, 1);
    Rig late;
    late.a.load_start_at(saved);
    CHECK(set_clock_tz(late.a, at + 5, BERLIN, fk::ClockSource::APP, late.now).accepted());
    late.step(5 * SEC);
    CHECK(late.c.status().mode == Mode::OFF && late.c.status().start_at_utc == 0);
  }
  // While a run is on: refused.
  CHECK(r.c.set_power(40, Source::PHONE).accepted());
  CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  CHECK(r.a.start_at(utc + 300, heat30).result == Result::NOT_OFF);
  // ...fan only keeps the start set before it, and a heat run that START_AT did not start clears it.
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().start_at_utc, at);
  CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().start_at_utc, at);
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.step(2 * SEC);
  CHECK(r.c.status().start_at_utc == 0 && saved.utc == 0 && r.a.start_at_get().utc == 0);
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  // When due: a run in its own mode (heat at 60 % power), a timer run with no slot, which ends after
  // 30 minutes; the user's power comes back after it.
  utc = r.a.utc(r.now);
  CHECK(r.a.start_at(utc + 60, {30, 1, 0, 60, 0}).accepted());
  r.step(58 * SEC);
  CHECK(r.c.status().mode == Mode::OFF);
  r.step(3 * SEC);
  {
    const fk::Status &s = r.c.status();
    CHECK(s.mode == Mode::HEAT && s.run_source == Source::TIMER && s.power == 60 && s.heat_mode == fk::HeatMode::POWER);
    CHECK(s.timer_slot == 0xFF && s.run_end_utc == utc + 60 + 30 * 60 && s.start_at_utc == 0);
  }
  r.heater_follows();
  r.step(30 * MIN);
  CHECK(r.c.status().mode == Mode::OFF);
  r.heater_follows();
  r.step(2 * SEC);
  CHECK_EQ(r.c.status().power, 40);
  // Fan only with no end: it runs until someone stops it.
  utc = r.a.utc(r.now);
  CHECK(r.a.start_at(utc + 60, {0, 2, 0, 30, 0}).accepted());
  r.step(62 * SEC);
  CHECK(r.c.status().mode == Mode::FAN && r.c.status().power == 30 && r.c.status().run_end_utc == 0);
  r.heater_follows();
  r.step(2 * 3600 * SEC);
  CHECK(r.c.status().mode == Mode::FAN);
  // A heat START_AT that comes due during fan only takes it over.
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.heater_follows();
  r.step(2 * SEC);
  utc = r.a.utc(r.now);
  CHECK(r.a.start_at(utc + 60, heat30).accepted());
  CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  r.heater_follows();
  r.step(62 * SEC);
  CHECK(r.c.status().mode == Mode::HEAT && r.c.status().run_source == Source::TIMER && r.c.status().start_at_utc == 0);
}

// The snapshot store, in memory: what the hub keeps in 16 flash slots.
struct SnapStore {
  fk::Automation::Snapshot slot[fk::Automation::SNAPSHOTS]{};
  int saves = 0;
  void use(fk::Automation &a) {
    a.use_snapshots([this](size_t i, fk::Automation::Snapshot &s) { s = slot[i]; return slot[i].check != 0; },
                    [this](size_t i, const fk::Automation::Snapshot &s) { slot[i] = s; saves++; });
  }
};

static void test_snapshots() {
  NoLink link;
  NoBoard board;
  uint8_t out[ble::RESULT_MAX];
  // A fading flame: one snapshot, tied to the alert's log entry, its reason in the record's b, the
  // readings and the window it judged.
  {
    Rig r;
    SnapStore store;
    store.use(r.a);
    auto cmd = [&](std::vector<uint8_t> in) { return ble::handle_command(in.data(), in.size(), r.c, link, board, out, sizeof(out)); };
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    burn_steady(r, 187.0f, 30 * MIN);
    CHECK_EQ(store.saves, 0);
    while (!(r.c.status().alerts & al::BURN)) {
      r.h.st.heat_exchanger_c -= 4.0f;
      r.step(10 * SEC);
    }
    CHECK_EQ(store.saves, 1);
    const uint32_t seq = r.a.log().newest();
    fk::LogRecord rec;
    CHECK(r.a.log().read(seq, &rec, 1) == 1 && rec.kind == uint8_t(fk::LogKind::ALERT) && rec.a == 2 &&
          rec.b == fk::snap::FADE_WARNING);
    const uint8_t s0 = uint8_t(seq), s1 = uint8_t(seq >> 8);
    size_t n = cmd({1, ble::op::LOG_DETAIL, s0, s1, 0, 0, 0});
    CHECK_EQ(n, 3u + 5 + ble::STATE_SIZE + 52);  // a stored record: it does not grow with Telemetry
    CHECK(out[2] == 0 && out[3] == s0 && out[4] == s1 && out[7] == fk::snap::FADE_WARNING);
    uint8_t st[ble::STATE_SIZE];
    fk::Status now_st = r.c.status();
    ble::encode_state(now_st, st);
    CHECK(out[8] == st[0] && out[8 + 9] == uint8_t(HeaterState::HEATING));  // State: flags, heater state
    CHECK(((out[8 + 18] | (out[8 + 19] << 8)) & al::BURN) != 0);           // the alert it raised
    const int hx_now = int16_t(out[8 + 40] | (out[8 + 41] << 8));          // Telemetry byte 0, 0.1 C
    CHECK(hx_now == int(std::lround(r.h.st.heat_exchanger_c * 10.0f)));
    n = cmd({2, ble::op::LOG_DETAIL, s0, s1, 0, 0, 1});
    CHECK_EQ(n, 3u + 40);
    CHECK(int16_t(out[3] | (out[4] << 8)) == 187 && out[5] == 30);
    CHECK(out[3 + 3 + 29] >= 15 && out[3 + 3 + 28] >= 15 && out[3 + 3 + 27] < 15);  // the two readings it took
    CHECK(out[3 + 34] == 16 && (out[3 + 35] | (out[3 + 36] << 8)) == 2075);          // the pump rate and fan
    // Refused cleanly: no snapshot for this entry, a part that does not exist.
    CHECK(cmd({3, ble::op::LOG_DETAIL, uint8_t(seq - 1), uint8_t((seq - 1) >> 8), 0, 0, 0}) &&
          out[2] == uint8_t(Result::OUT_OF_RANGE));
    CHECK(cmd({4, ble::op::LOG_DETAIL, s0, s1, 0, 0, 2}) && out[2] == uint8_t(Result::OUT_OF_RANGE));
    CHECK(cmd({5, ble::op::LOG_DETAIL, s0, s1, 0, 0}) && out[2] == uint8_t(Result::BAD_LENGTH));
  }
  // A heater fault and its alert, logged in one step: one snapshot covers both; no window.
  {
    Rig r;
    SnapStore store;
    store.use(r.a);
    auto cmd = [&](std::vector<uint8_t> in) { return ble::handle_command(in.data(), in.size(), r.c, link, board, out, sizeof(out)); };
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    r.step(MIN);
    const uint32_t mark = r.a.log().newest();
    r.h.st.fault = fk::Fault::OVERHEAT;
    r.step(2 * SEC);
    CHECK_EQ(store.saves, 2);  // written, then the same slot again for the alert
    CHECK(r.logged(fk::LogKind::FAULT, mark) == 1 && r.logged(fk::LogKind::ALERT, mark) == 1);
    const uint32_t last = r.a.log().newest();
    fk::Automation::Snapshot a{}, b{};
    CHECK(r.a.snapshot(last, a) && r.a.snapshot(last - 1, b) && a.seq == b.seq && a.n == 2);
    CHECK(a.reason == fk::snap::HEATER_FAULT && a.burn == 0);
    CHECK(cmd({1, ble::op::LOG_DETAIL, uint8_t(last), uint8_t(last >> 8), 0, 0, 1}) &&
          out[2] == uint8_t(Result::OUT_OF_RANGE));
    fk::LogRecord rec;
    CHECK(r.a.log().read(last, &rec, 1) == 1 && rec.b == fk::snap::HEATER_FAULT);
    // LNK-14: the safety MCU's record of that fault comes a little later: it joins the snapshot
    // as part 2, once.
    CHECK(cmd({2, ble::op::LOG_DETAIL, uint8_t(last), uint8_t(last >> 8), 0, 0, 2}) &&
          out[2] == uint8_t(Result::OUT_OF_RANGE));
    for (size_t i = 0; i < fk::MCU_SNAPSHOT_SIZE; i++)
      r.h.mcu_snap[0][i] = uint8_t(i + 1);
    r.h.mcu_snap_new[0] = true;
    r.step(2 * SEC);
    CHECK_EQ(cmd({3, ble::op::LOG_DETAIL, uint8_t(last), uint8_t(last >> 8), 0, 0, 2}), 3u + fk::MCU_SNAPSHOT_SIZE);
    CHECK(out[2] == 0 && out[3] == 1 && out[3 + 53] == 54);
    CHECK(cmd({4, ble::op::LOG_DETAIL, uint8_t(last - 1), uint8_t((last - 1) >> 8), 0, 0, 2}) && out[2] == 0);
  }
  // A failed power-up test of the safety MCU: event 19 once, its snapshot (reason 20) with the
  // MCU's test record. A record with no snapshot of its kind joins none.
  {
    Rig r;
    SnapStore store;
    store.use(r.a);
    auto cmd = [&](std::vector<uint8_t> in) { return ble::handle_command(in.data(), in.size(), r.c, link, board, out, sizeof(out)); };
    r.step(MIN);
    r.h.mcu_snap[0][0] = 1;
    r.h.mcu_snap_new[0] = true;  // a run fault's record, and no fault snapshot: dropped
    const uint32_t mark = r.a.log().newest();
    r.h.st.self_test_failed = 0x0010;
    r.h.mcu_snap[1][0] = 2;
    r.h.mcu_snap_new[1] = true;
    r.step(5 * SEC);
    CHECK_EQ(r.logged(fk::LogKind::SELF_TEST_FAILED, mark), 1);
    const uint32_t seq = r.a.log().newest();
    fk::LogRecord rec;
    CHECK(r.a.log().read(seq, &rec, 1) == 1 && rec.a == 0x0010 && rec.b == 0 && rec.source == 0);
    fk::Automation::Snapshot s{};
    CHECK(r.a.snapshot(seq, s) && s.reason == fk::snap::SELF_TEST && s.mcu == 1 && s.mcu_rec[0] == 2);
    CHECK(cmd({1, ble::op::LOG_DETAIL, uint8_t(seq), uint8_t(seq >> 8), 0, 0, 2}) && out[2] == 0 && out[3] == 2);
    r.step(2 * MIN);
    CHECK_EQ(r.logged(fk::LogKind::SELF_TEST_FAILED, mark), 1);
  }
  // The ring keeps the 16 newest, over a restart (a new Automation on the same store).
  {
    Rig r;
    SnapStore store;
    store.use(r.a);
    uint32_t first = 0;
    for (int i = 0; i < 20; i++) {
      r.a.clear_alerts(al::BURN);
      r.h.st.fault = (i % 2) ? fk::Fault::OVERHEAT : fk::Fault::FAN;
      r.step(SEC);
      if (i == 0)
        first = r.a.log().newest();
      r.h.st.fault = fk::Fault::NONE;
      r.step(SEC);
    }
    fk::Automation::Snapshot s;
    CHECK(!r.a.snapshot(first, s));
    CHECK(r.a.snapshot(r.a.log().newest(), s));
    Rig again;
    store.use(again.a);
    int kept = 0;
    for (size_t i = 0; i < fk::Automation::SNAPSHOTS; i++)
      kept += store.slot[i].check == fk::Automation::SNAPSHOT_CHECK ? 1 : 0;
    CHECK_EQ(kept, 16);
    fk::Automation::Snapshot t;
    CHECK(again.a.snapshot(store.slot[3].seq, t) && t.seq == store.slot[3].seq);
  }
  // Other alerts: the reason is the bit's own rule, in the snapshot and the log record.
  {
    Rig r;
    SnapStore store;
    store.use(r.a);
    r.set(0x131, 500);  // a 50 L tank
    r.set(0x132, 20);
    CHECK(r.a.tank_set(10, Source::PHONE).accepted());
    r.step(SEC);
    fk::Automation::Snapshot s;
    CHECK(r.a.snapshot(r.a.log().newest(), s));
    CHECK(s.reason == fk::snap::of_alert(0) || s.reason == fk::snap::of_alert(1));
    CHECK(fk::snap::of_alert(12) == 17 && fk::snap::of_alert(3) == 8 && fk::snap::of_alert(1) == 7);
  }
}

static void test_automation_commands() {
  Rig r;
  NoLink link;
  NoBoard board;
  uint8_t out[ble::RESULT_MAX];
  auto cmd = [&](std::vector<uint8_t> in) { return ble::handle_command(in.data(), in.size(), r.c, link, board, out, sizeof(out)); };
  // LOG_READ: newest, n, records of 16 bytes, at most 7.
  for (int i = 0; i < 10; i++)
    r.a.log().add(fk::LogKind::TANK_SET, 0, uint16_t(i), 0, 0);
  size_t n = cmd({1, ble::op::LOG_READ, 0, 0, 0, 0});
  CHECK_EQ(n, 3 + 5 + 7 * 16);
  CHECK_EQ(u32(out + 3), r.a.log().newest());
  CHECK_EQ(out[7], 7);
  CHECK_EQ(u32(out + 8), r.a.log().oldest());
  const uint32_t last = r.a.log().newest();
  n = cmd({2, ble::op::LOG_READ, uint8_t(last), uint8_t(last >> 8), 0, 0});
  CHECK_EQ(out[7], 1);
  CHECK_EQ(out[8 + 8], uint8_t(fk::LogKind::TANK_SET));
  CHECK_EQ(u16(out + 8 + 10), 9);
  CHECK(cmd({3, ble::op::LOG_READ, 0}) && out[2] == uint8_t(Result::BAD_LENGTH));
  // GLOW_HEALTH with nothing yet; GLOW_NEW_PLUG.
  n = cmd({4, ble::op::GLOW_HEALTH});
  CHECK_EQ(n, 3 + 7);
  CHECK_EQ(u16(out + 3), 0xFFFF);
  CHECK_EQ(u16(out + 5), 0xFFFF);
  CHECK(cmd({5, ble::op::GLOW_NEW_PLUG}) && out[2] == 0);
  glow_start(r, 1.0f);
  n = cmd({6, ble::op::GLOW_HEALTH});
  CHECK_EQ(n, 3 + 7 + 2);
  CHECK_EQ(u16(out + 7), 1);
  CHECK_EQ(out[9], 1);
  // SOOT_RESET over the app protocol.
  CHECK(cmd({8, ble::op::SOOT_RESET}) && out[2] == 0);
  // Telemetry byte 30: the CO state.
  r.h.st.co_state = uint8_t(fk::CoState::LEARNING);
  r.step(2 * SEC);
  uint8_t tel[ble::TELEMETRY_SIZE];
  CHECK_EQ(ble::encode_telemetry(r.c.status(), tel), ble::TELEMETRY_SIZE);
  CHECK_EQ(tel[30], 2);
}

// The safety MCU's fan stall retry (FAN-5). While the safety MCU waits 5 s and tries again, the status
// shows fault FAN with the stall's reason. The heater state stays starting, fan only or stopping.
static void test_fan_stall_retry() {
  using fk::Fault;
  using fk::Reason;
  {
    // Fan only: a stall that the retry cures raises no alert, but the board logs it.
    Rig r;
    CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).accepted());
    r.heater_follows();
    r.step(3 * SEC);
    const size_t mark = r.alerts.size();
    const uint32_t log_mark = r.a.log().newest();
    r.fault(Fault::FAN, Reason::FAN_STALL);
    r.step(5 * SEC);
    CHECK(!(r.c.status().alerts & al::BURN));
    CHECK_EQ(r.alerts.size(), mark);
    CHECK_EQ(r.logged(fk::LogKind::FAULT, log_mark), 1);
    r.fault(Fault::NONE, Reason::NONE);  // the run continues
    r.step(10 * SEC);
    CHECK(r.c.status().mode == Mode::FAN);
    CHECK_EQ(r.alerts.size(), mark);
    // One more fault (the spin-up), which the retry cures. Then a stall after the last retry: the
    // safety MCU locks the fan out and the heater is off. One alert tells this.
    r.fault(Fault::FAN, Reason::FAN_SPIN_UP);
    r.step(5 * SEC);
    r.fault(Fault::NONE, Reason::NONE);
    r.step(5 * SEC);
    CHECK_EQ(r.alerts.size(), mark);
    CHECK_EQ(r.logged(fk::LogKind::FAULT, log_mark), 2);
    r.fault(Fault::FAN, Reason::FAN_STALL);
    r.h.st.state = HeaterState::OFF;
    r.h.st.mode = Mode::OFF;  // the backend's own: the run is over
    r.step(3 * SEC);
    CHECK(r.c.status().alerts & al::HEATER_STOPPED);  // fan only: no burn problem
    CHECK(!(r.c.status().alerts & al::BURN));
    CHECK_EQ(r.count(13, mark), 1);  // not again as "stopped by itself"
    CHECK(r.alerts.back().second.find("locked out") != std::string::npos);
    CHECK_EQ(r.logged(fk::LogKind::STOPPED_BY_ITSELF, log_mark), 1);
    CHECK(r.c.status().run_source == Source::NONE);
  }
  {
    // A stall after fuel went in: the heater cools down whatever the retry does, so the alert comes at once.
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    r.step(3 * SEC);
    const size_t mark = r.alerts.size();
    r.fault(Fault::FAN, Reason::FAN_STALL);
    r.h.st.state = HeaterState::STOPPING;
    r.step(SEC);
    CHECK_EQ(r.count(2, mark), 1);
    CHECK(r.alerts.back().second == "heater fault: fan problem (the fan stalled)");
    r.h.st.state = HeaterState::COOLING;
    r.step(30 * SEC);
    r.h.st.state = HeaterState::OFF;
    r.h.st.mode = Mode::OFF;
    r.step(3 * SEC);
    CHECK_EQ(r.count(2, mark), 1);
  }
  {
    // A retry that stops while the heater still runs (the heater then cools down): the alert comes then.
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.h.st.state = HeaterState::STARTING;
    r.step(3 * SEC);
    const size_t mark = r.alerts.size();
    r.fault(Fault::FAN, Reason::FAN_SPIN_UP);
    r.step(3 * SEC);
    CHECK_EQ(r.count(2, mark), 0);
    r.h.st.state = HeaterState::STOPPING;
    r.step(SEC);
    CHECK_EQ(r.count(2, mark), 1);
  }
  {
    // Someone stops the heater during the wait: it goes off with the stall still shown, with no alert.
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.h.st.state = HeaterState::STARTING;
    r.step(3 * SEC);
    const size_t mark = r.alerts.size();
    r.fault(Fault::FAN, Reason::FAN_STALL);
    r.step(2 * SEC);
    CHECK(r.c.set_mode(Mode::OFF, Source::HOME_ASSISTANT).accepted());
    r.h.st.state = HeaterState::OFF;
    r.step(10 * SEC);
    CHECK_EQ(r.alerts.size(), mark);
    CHECK(!(r.c.status().alerts & al::BURN));
  }
  {
    // A stop with a reason and no fault (the dead-man): "stopped by itself", with the reason.
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    r.step(3 * SEC);
    const size_t mark = r.alerts.size();
    r.fault(Fault::NONE, Reason::DEADMAN);
    r.h.st.state = HeaterState::OFF;
    r.h.st.mode = Mode::OFF;
    r.step(3 * SEC);
    CHECK_EQ(r.count(2, mark), 1);
    CHECK(r.alerts.back().second == "the heater stopped by itself (the board lost contact with the heater)");
  }
  {
    // A latched fault raises one alert, also when the link drops and comes back.
    Rig r;
    const size_t mark = r.alerts.size();
    r.fault(Fault::GLOW_PLUG, Reason::GLOW_STAGE);
    r.step(2 * SEC);
    CHECK_EQ(r.count(2, mark), 1);
    CHECK(r.alerts.back().second == "heater fault: glow plug problem (the glow plug circuit failed)");
    r.h.st.answering = false;
    r.step(5 * SEC);
    r.h.st.answering = true;
    r.step(2 * SEC);
    CHECK_EQ(r.count(2, mark), 1);
  }
}

// Fan only that stops by itself with a reason raises "fan-only or priming fault" (bit 13), never
// "burn problem"; with no fault and no reason it raises nothing. The text gives the reason. The snapshot (reason 18) holds the last readings of the run, not those of
// the stopped heater.
static void test_fan_only_stopped() {
  using fk::Fault;
  using fk::Reason;
  {
    Rig r;
    SnapStore store;
    store.use(r.a);
    CHECK(r.c.set_mode(Mode::FAN, Source::WIFI_APP).accepted());
    r.heater_follows();
    r.h.st.fan_rpm = 2148.0f;
    r.step(MIN);
    const size_t mark = r.alerts.size();
    const uint32_t log_mark = r.a.log().newest();
    r.fault(Fault::NONE, Reason::DEADMAN);  // the backend's reason; no fault code
    r.h.st.state = HeaterState::OFF;
    r.h.st.mode = Mode::OFF;
    r.h.st.fan_rpm = 0.0f;
    r.step(3 * SEC);
    CHECK(r.c.status().run_source == Source::NONE);
    CHECK(r.c.status().alerts & al::HEATER_STOPPED);
    CHECK(!(r.c.status().alerts & al::BURN));
    CHECK_EQ(r.count(13, mark), 1);
    CHECK_EQ(r.count(2, mark), 0);
    CHECK(r.alerts.back().second == "fan only stopped by itself (the board lost contact with the heater)");
    CHECK_EQ(r.logged(fk::LogKind::STOPPED_BY_ITSELF, log_mark), 1);
    const uint32_t seq = r.a.log().newest();
    fk::LogRecord rec;
    CHECK(r.a.log().read(seq, &rec, 1) == 1 && rec.kind == uint8_t(fk::LogKind::ALERT) && rec.a == 13 &&
          rec.b == fk::snap::HEATER_STOPPED);
    fk::Automation::Snapshot s{};
    CHECK(r.a.snapshot(seq, s) && s.n == 2 && s.reason == fk::snap::HEATER_STOPPED);
    CHECK(s.state[9] == uint8_t(HeaterState::FAN_ONLY));                  // as it ran
    CHECK((s.telemetry[6] | (s.telemetry[7] << 8)) == 2148);              // the fan's last speed
    CHECK(((s.state[18] | (s.state[19] << 8)) & al::HEATER_STOPPED) != 0);  // the alert it raised
    // The alert clears as a burn problem does.
    CHECK(r.a.clear_alerts(al::HEATER_STOPPED).accepted());
    CHECK(!(r.c.status().alerts & al::HEATER_STOPPED));
  }
  {
    // No fault and no reason: no alert, only the log entry. A heating run keeps "burn problem".
    Rig r;
    CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).accepted());
    r.heater_follows();
    r.step(MIN);
    const size_t mark = r.alerts.size();
    const uint32_t log_mark = r.a.log().newest();
    r.h.st.state = HeaterState::OFF;
    r.h.st.mode = Mode::OFF;
    r.step(3 * SEC);
    CHECK(r.alerts.size() == mark && !(r.c.status().alerts & al::HEATER_STOPPED));
    CHECK_EQ(r.logged(fk::LogKind::STOPPED_BY_ITSELF, log_mark), 1);
    Rig h;
    CHECK(h.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    h.heater_follows();
    h.step(MIN);
    h.h.st.state = HeaterState::OFF;
    h.h.st.mode = Mode::OFF;
    h.step(3 * SEC);
    CHECK(h.c.status().alerts & al::BURN);
    CHECK(!(h.c.status().alerts & al::HEATER_STOPPED));
    CHECK(h.alerts.back().second == "the heater stopped by itself");
  }
}

// The CO sensor fault (CO state 5) and the CO alarm (fault 11, reason 13) each raise only their own
// alert: no "burn problem" and no "stopped by itself" on top. A sensor fault stops nothing (CO-2).
static void test_co_fault_alerts() {
  using fk::Fault;
  using fk::Reason;
  {
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    r.step(3 * SEC);
    const size_t mark = r.alerts.size();
    r.h.st.co_state = uint8_t(fk::CoState::SENSOR_FAULT);
    r.step(5 * SEC);
    CHECK_EQ(r.count(11, mark), 1);
    CHECK_EQ(r.count(10, mark), 0);
    CHECK_EQ(r.count(2, mark), 0);
    CHECK(r.c.status().alerts & al::CO_SENSOR);
    CHECK(!(r.c.status().alerts & (al::CO_ALARM | al::BURN)));
    CHECK(r.c.status().mode == Mode::HEAT);
    CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
    r.heater_follows();
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  }
  {
    Rig r;
    CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
    r.heater_follows();
    r.step(3 * SEC);
    const size_t mark = r.alerts.size();
    r.fault(Fault::CO, Reason::CO);
    r.h.st.co_state = uint8_t(fk::CoState::ALARM);
    r.h.st.state = HeaterState::STOPPING;
    r.step(2 * SEC);
    r.h.st.state = HeaterState::OFF;
    r.h.st.mode = Mode::OFF;
    r.step(3 * SEC);
    CHECK_EQ(r.count(10, mark), 1);
    CHECK_EQ(r.count(11, mark), 0);
    CHECK_EQ(r.count(2, mark), 0);
  }
  // Home Assistant's "Alerts" names every bit, the glow plug type (12) and heater stopped (13) included.
  CHECK(std::string(fk::alert_name(10)) == "CO alarm");
  CHECK(std::string(fk::alert_name(11)) == "CO sensor fault");
  CHECK(fk::alert_name(12) != nullptr);
  CHECK(std::string(fk::alert_name(13)) == "Fault with the burner off");
  CHECK(std::string(fk::alert_name(14)) == "Safety chip update failed");
  CHECK(fk::alert_name(15) == nullptr);
  {
    // The board's update of the heater's firmware failed: bit 14, raised once, set while the failure lasts.
    Rig r;
    r.step(2 * SEC);
    const size_t mark = r.alerts.size();
    r.h.st.update_failed = true;
    r.step(2 * SEC);
    CHECK_EQ(r.count(14, mark), 1);
    CHECK(r.c.status().alerts & al::HEATER_UPDATE);
    r.h.st.update_failed = false;
    r.step(2 * SEC);
    CHECK(!(r.c.status().alerts & al::HEATER_UPDATE));
    // The first install stopped in a restart: the same bit, until a power-on.
    r.h.st.install_unfinished = true;
    r.step(2 * SEC);
    CHECK(r.c.status().alerts & al::HEATER_UPDATE);
  }
}

// SENSOR_DETAILS gives the chosen thermometer's advertised name, the SwitchBot model byte and the
// model as text. An app uses them to show the make and model. With no thermometer chosen, all bytes
// are zero.
static void test_sensor_details() {
  Rig r;
  NoLink link;
  NoBoard board;
  uint8_t out[ble::RESULT_MAX];
  const uint8_t ask[2] = {1, ble::op::SENSOR_DETAILS};
  CHECK_EQ(ble::handle_command(ask, 2, r.c, link, board, out, sizeof(out)), 3 + 9 + 1);
  CHECK(out[2] == 0 && out[3 + 6] == 0 && out[3 + 8] == 0 && out[3 + 9] == 0);
  // A SwitchBot Outdoor Meter (model 'w'), heard in a scan and chosen.
  const uint8_t service[] = {0x77, 0x00, 0x64};
  const uint8_t maker[] = {0x69, 0x09, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x8b, 0x03, 0x05, 0x99, 0x32, 0x00};
  fk::ThermoReading reading;
  CHECK(fk::parse_switchbot_meter(service, sizeof(service), maker, sizeof(maker), reading));
  const uint8_t addr[6] = {0xC0, 0xFF, 0xEE, 0x12, 0x34, 0x56};
  r.a.sensors().scan(10, r.now);
  r.a.sensors().advert(addr, -60, "WoIOSensor", reading, r.now);
  r.a.sensor_use(addr, fk::ThermoKind::SWITCHBOT);
  const size_t n = ble::handle_command(ask, 2, r.c, link, board, out, sizeof(out));
  CHECK_EQ(n, 3 + 9 + 10 + 1 + 13);
  CHECK(std::memcmp(out + 3, addr, 6) == 0);
  CHECK_EQ(out[3 + 6], uint8_t(fk::ThermoKind::SWITCHBOT));
  CHECK_EQ(out[3 + 7], 0x77);
  CHECK(out[3 + 8] == 10 && std::memcmp(out + 3 + 9, "WoIOSensor", 10) == 0);
  CHECK(out[3 + 19] == 13 && std::memcmp(out + 3 + 20, "Outdoor Meter", 13) == 0);
  // A Govee H5074: the model from its name, and from its advert form when the name is not heard.
  const uint8_t govee[] = {0x88, 0xEC, 0x00, 0xFE, 0x06, 0x40, 0x10, 0x64, 0x02};
  fk::ThermoReading g;
  CHECK(fk::parse_thermo_manufacturer_data(govee, sizeof(govee), g));
  char model[17];
  fk::thermo_model(g, "Govee_H5074_9D56", model, sizeof(model));
  CHECK(std::strcmp(model, "H5074") == 0);
  fk::thermo_model(g, "", model, sizeof(model));
  CHECK(std::strcmp(model, "H5074") == 0);
  fk::ThermoReading ruuvi;
  ruuvi.kind = fk::ThermoKind::RUUVI;
  fk::thermo_model(ruuvi, "Ruuvi 5F9F", model, sizeof(model));
  CHECK(model[0] == '\0');  // the advert does not tell the model
}

// The app searches while its thermometer page is open: SENSOR_SCAN again during a search moves the end
// and keeps the list, SENSOR_SCAN(0) stops it, and choosing a thermometer stops it too.
static void test_sensor_search_page() {
  Rig r;
  NoLink link;
  NoBoard board;
  uint8_t out[ble::RESULT_MAX];
  auto cmd = [&](std::initializer_list<uint8_t> b) {
    std::vector<uint8_t> v(b);
    return ble::handle_command(v.data(), v.size(), r.c, link, board, out, sizeof(out)) >= 3 && out[2] == 0;
  };
  fk::ThermoReading reading;
  reading.kind = fk::ThermoKind::RUUVI;
  reading.temperature_c = 7.6f;
  const uint8_t a1[6] = {0xC1, 0x99, 0x65, 0x7F, 0x5F, 0x9F};
  const uint8_t a2[6] = {0xC1, 0x99, 0x65, 0x7F, 0xE4, 0x51};
  CHECK(cmd({1, ble::op::SENSOR_SCAN, 30}));
  r.a.sensors().advert(a1, -70, "Ruuvi 5F9F", reading, r.now);
  r.step(20 * SEC);
  CHECK(cmd({2, ble::op::SENSOR_SCAN, 30}));  // the page is still open
  r.step(20 * SEC);                           // past the first end
  CHECK(r.a.sensors().scanning(r.now));
  r.a.sensors().advert(a2, -72, "Ruuvi E451", reading, r.now);
  CHECK_EQ(r.a.sensors().found_count(), 2u);  // the list was kept
  CHECK(cmd({3, ble::op::SENSOR_SCAN, 0}));   // the page closes
  CHECK(!r.a.sensors().scanning(r.now));
  CHECK_EQ(r.a.sensors().found_count(), 2u);
  CHECK(cmd({4, ble::op::SENSOR_SCAN, 30}));  // opened again: a new list
  CHECK_EQ(r.a.sensors().found_count(), 0u);
  r.a.sensors().advert(a1, -70, "Ruuvi 5F9F", reading, r.now);
  CHECK(cmd({5, ble::op::SENSOR_USE, 0xC1, 0x99, 0x65, 0x7F, 0x5F, 0x9F, uint8_t(fk::ThermoKind::RUUVI)}));
  CHECK(!r.a.sensors().scanning(r.now));  // chosen: the search stops
  CHECK_EQ(r.a.sensors().found_count(), 1u);
}

// How much the board listens for thermometers, by state. 100 % while an app searches, 0 % with no
// thermometer chosen. With one chosen: 20 %, or 50 % while it steers a heat run. 100 % after 2
// minutes of silence (1 minute while it steers), until the board hears it again or loses it.
static void test_thermo_listening() {
  using A = fk::Automation;
  Rig r;
  const uint8_t addr[6] = {0xC1, 0x99, 0x65, 0x7F, 0xE4, 0x51};
  fk::ThermoReading reading;
  reading.kind = fk::ThermoKind::RUUVI;
  reading.temperature_c = 20.5f;
  CHECK_EQ(r.a.thermo_listen_percent(r.now), 0);  // nothing chosen: no scan at all
  r.a.sensors().scan(30, r.now);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), 100);
  r.a.sensors().advert(addr, -62, "", reading, r.now);
  r.step(31 * SEC);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), 0);
  r.a.sensor_use(addr, fk::ThermoKind::RUUVI);
  r.a.sensors().advert(addr, -62, "", reading, r.now);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), A::THERMO_LISTEN);
  r.step(119 * SEC);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), A::THERMO_LISTEN);
  r.step(2 * SEC);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), 100);  // silent 2 minutes: full listening to find it again
  r.a.sensors().advert(addr, -62, "", reading, r.now);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), A::THERMO_LISTEN);
  r.step(11 * MIN);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), A::THERMO_LISTEN);  // lost: back to the usual share
  // Its reading steers a heat run: a larger share, and 100 % after one minute of silence.
  r.a.sensors().advert(addr, -62, "", reading, r.now);
  CHECK(r.c.set_room_source(fk::RoomSource::BLUETOOTH, Source::PHONE).accepted());
  CHECK(r.c.set_heat_mode(fk::HeatMode::TEMPERATURE, Source::PHONE).accepted());
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.heater_follows();
  r.step(SEC);
  r.a.sensors().advert(addr, -62, "", reading, r.now);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), A::THERMO_LISTEN_STEERING);
  r.step(61 * SEC);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), 100);
  // A search while chosen: all of it.
  r.a.sensors().advert(addr, -62, "", reading, r.now);
  r.a.sensors().scan(30, r.now);
  CHECK_EQ(r.a.thermo_listen_percent(r.now), 100);
}

// A restart that keeps the clock: the "board started" record has the time of the start, not a time
// 49.7 days later. Setup logs it before the controller's first tick. The clock also stays right past
// 49.7 days of uptime with no clock source, when the millisecond counter wraps.
static void test_clock_restart_and_long_run() {
  const uint32_t BASE = MON_0600_CET;
  Rig r;
  r.a.restore_clock(BASE, r.now + 2000, true, fk::ClockSource::NTP);  // set in setup, after the last tick
  r.a.log_board_started(1);
  fk::LogRecord recs[4];
  CHECK_EQ(r.a.log().read(0, recs, 4), 1u);
  CHECK(recs[0].utc <= BASE && recs[0].utc + 5 >= BASE);

  Rig q;
  q.a.restore_clock(BASE, q.now, true, fk::ClockSource::NTP);
  uint32_t t = q.now;
  uint64_t elapsed_ms = 0;
  for (int h = 0; h < 60 * 24; h++) {  // 60 days, one tick an hour
    t += 3600u * 1000u;
    elapsed_ms += 3600u * 1000u;
    q.a.tick(t);
  }
  CHECK_EQ(q.a.utc(t), uint32_t(BASE + elapsed_ms / 1000));

  // A time kept over a restart, last set by NTP, has drifted: a phone's time corrects it at once.
  Rig d;
  d.a.restore_clock(BASE + 6 * 3600, d.now, true, fk::ClockSource::NTP);
  CHECK(d.a.set_clock(BASE, fk::ClockSource::APP, d.now).accepted());
  CHECK_EQ(d.a.utc(d.now), BASE);
  CHECK(d.a.clock_source() == fk::ClockSource::APP);
  // NTP that sets it after that still ranks above the phone for a day.
  CHECK(d.a.set_clock(BASE + 10, fk::ClockSource::NTP, d.now).accepted());
  CHECK(d.a.set_clock(BASE + 500, fk::ClockSource::APP, d.now).accepted());
  CHECK_EQ(d.a.utc(d.now), BASE + 10);
}

// The Home Assistant room sensor is set in Home Assistant ("Room temperature sensor"). The board takes
// only a well-formed entity id, drops the old entity's reading on a change, and HA_ROOM_STATUS tells
// an app the entity, the reading and whether Home Assistant is connected.
static void test_ha_room_status() {
  using C = fk::Controller;
  CHECK(C::ha_entity_valid("", 0));
  CHECK(C::ha_entity_valid("sensor.bedroom_temperature", 26));
  CHECK(!C::ha_entity_valid("sensor.", 7));
  CHECK(!C::ha_entity_valid(".bedroom", 8));
  CHECK(!C::ha_entity_valid("bedroom", 7));
  CHECK(!C::ha_entity_valid("sensor.Bedroom", 14));
  CHECK(!C::ha_entity_valid("sensor.a.b", 10));
  Rig r;
  NoLink link;
  NoBoard board;
  uint8_t out[ble::RESULT_MAX];
  const uint8_t ask[2] = {1, ble::op::HA_ROOM_STATUS};
  CHECK_EQ(ble::handle_command(ask, 2, r.c, link, board, out, sizeof(out)), 3 + 4);
  CHECK(out[2] == 0 && out[3] == 0 && out[4] == 0x00 && out[5] == 0x80 && out[6] == 0);  // not set, no reading
  CHECK(r.c.set_ha_entity("sensor.bedroom_temperature", 26));
  CHECK(!r.c.set_ha_entity("Bedroom", 7));
  r.c.room().home_assistant(18.4f);
  r.c.tick(r.now, true);
  CHECK_EQ(ble::handle_command(ask, 2, r.c, link, board, out, sizeof(out)), 3 + 4 + 26);
  CHECK_EQ(out[3], 0x07);  // connected, set, a reading
  CHECK(out[4] == 184 && out[5] == 0);
  CHECK(out[6] == 26 && std::memcmp(out + 7, "sensor.bedroom_temperature", 26) == 0);
  CHECK(r.c.set_ha_entity("sensor.kitchen", 14));  // another entity: the old reading goes
  CHECK(std::isnan(r.c.room().home_assistant_c()));
  CHECK(r.c.set_ha_entity("", 0));
  CHECK_EQ(r.c.ha_entity()[0], '\0');
}

// CHK-1 to CHK-5: the board follows the MCU's record, judges each part and sends a step event at
// each new step; the end makes one log entry. A refused start and a pump fault end it.
static void test_checkup() {
  using fk::Checkup;
  Rig r;
  std::vector<int> steps;
  r.c.on_event([&steps](fk::Event e, Result, uint16_t id, const char *) {
    if (e == fk::Event::CHECKUP_STEP)
      steps.push_back(int(id));
  });
  const uint32_t mark = r.a.log().newest();
  CHECK(r.a.checkup().start(Source::PHONE).accepted());
  CHECK(r.h.st.mode == Mode::CHECKUP);
  uint8_t b[Checkup::STATUS_SIZE];
  r.a.checkup().encode(b);
  CHECK(b[0] == Checkup::SELF_TEST && b[3] == Checkup::NOT_YET && b[6] == Checkup::NOT_YET);
  // At the pump: the fan at Fan max 15 % slow, a 12 V plug, a cool heater.
  fk::CheckupReading &k = r.h.ck;
  k.step = k.at = Checkup::PUMP;
  k.fan_min_target = 1500, k.fan_min_rpm = 1480, k.fan_max_target = 4500, k.fan_max_rpm = 3800;
  k.plug_verdict = 0, k.plug_type = 12, k.plug_mohm = 310, k.hx_c10 = 120, k.board_c10 = 150, k.rise_ma = 300;
  r.h.has_ck = true;
  r.step(1000);
  r.a.checkup().encode(b);
  CHECK(b[0] == Checkup::PUMP && b[3] == Checkup::FINE && b[4] == Checkup::LOOK && b[5] == Checkup::FINE);
  CHECK(b[6] == Checkup::FINE && b[7] == Checkup::NOT_YET && b[26] == 1 && b[38] == Checkup::FAN_LINE_PCT);
  k.step = Checkup::DONE, k.at = Checkup::PURGE, k.strokes = 1, k.stroke_ma = 820;
  r.step(1000);
  r.a.checkup().encode(b);
  CHECK(b[0] == Checkup::DONE && b[1] == 0 && b[7] == Checkup::FINE && b[32] == (820 & 0xFF));
  CHECK(steps.size() == 2 && steps[0] == Checkup::PUMP && steps[1] == Checkup::DONE);
  CHECK_EQ(r.logged(fk::LogKind::CHECKUP, mark), 1);
  r.step(2000);
  CHECK_EQ(r.logged(fk::LogKind::CHECKUP, mark), 1);  // once

  // A pump fault ends it at the pump; an open heat-exchanger sensor shows too.
  Rig p;
  CHECK(p.a.checkup().start(Source::PHONE).accepted());
  p.h.ck.step = Checkup::ENDED, p.h.ck.at = Checkup::PUMP, p.h.ck.fault = uint8_t(fk::Fault::PUMP);
  p.h.ck.fan_min_target = p.h.ck.fan_min_rpm = 1500, p.h.ck.fan_max_target = p.h.ck.fan_max_rpm = 4500;
  p.h.ck.plug_verdict = 0, p.h.ck.board_c10 = 150;  // hx unknown: open
  p.h.has_ck = true;
  p.step(1000);
  p.a.checkup().encode(b);
  CHECK(b[0] == Checkup::ENDED && b[1] == Checkup::FAULT && b[2] == uint8_t(fk::Fault::PUMP));
  CHECK(b[4] == Checkup::FINE && b[6] == Checkup::LOOK && b[7] == Checkup::LOOK);

  // The safety MCU refuses the start: still hot.
  Rig q;
  CHECK(q.a.checkup().start(Source::PHONE).accepted());
  q.h.refuse_start(25);
  q.step(1000);
  q.a.checkup().encode(b);
  CHECK(b[0] == Checkup::ENDED && b[1] == Checkup::REFUSED && b[2] == 25 && b[3] == Checkup::CANNOT && b[7] == Checkup::CANNOT);
  CHECK_EQ(r.h.plugs_fitted, 0);

  // CHK-1: a board that is not set up refuses the check up from a phone, and runs it from the USB
  // port; at its end the plug type is cleared.
  Rig u;
  u.c.load_configured(false);
  CHECK(u.a.checkup().start(Source::PHONE).result == Result::NOT_SET_UP);
  u.c.set_start_not_set_up(true);
  CHECK(u.a.checkup().start(Source::USB).accepted());
  u.c.set_start_not_set_up(false);
  u.h.ck.step = Checkup::DONE, u.h.ck.at = Checkup::PURGE;
  u.h.has_ck = true;
  u.step(1000);
  CHECK_EQ(u.h.plugs_fitted, 1);
}

int main() {
  test_checkup();
  test_estimated_clock();
  test_fuel_meter();
  test_tank_and_low_fuel();
  test_priming_no_burn_alert();
  test_frost();
  test_no_reply_start();
  test_start_refused();
  test_pause_cycles_log();
  test_frost_waits_for_board_update();
  test_disarm_on_doubt();
  test_restored_after_restart();
  test_clock();
  test_clock_restart_and_long_run();
  test_clock_log_quiet();
  test_quoted_time_zones();
  test_timers();
  test_burn_alerts();
  test_fading_flame();
  test_power_drop();
  test_fade_two_readings();
  test_fade_dips();
  test_run_until();
  test_start_at();
  test_timer_after_checkup();
  test_tank_tracking_starts_full();
  test_rearm_by_steady_run();
  test_bluetooth_room();
  test_protocol();
  test_low_battery();
  test_glow_plug_type_warning();
  test_glow_health();
  test_glow_tracking();
  test_soot_meter();
  test_sensor_details();
  test_ha_room_status();
  test_sensor_search_page();
  test_thermo_listening();
  test_soot_tracking_and_reset();
  test_co();
  test_fan_stall_retry();
  test_fan_only_stopped();
  test_co_fault_alerts();
  test_event_log();
  test_automation_commands();
  test_snapshots();
  return report("automation");
}
