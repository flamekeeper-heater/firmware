// The AUX1/AUX2 wires (aux_io.h): a start from an input passes every check, an input's stop always
// works, the hold time, and the 2 s between a coil's turn-offs.
#include <cmath>
#include "fake_heater.h"

#include "../automation.h"
#include "../aux_io.h"

using fk::Mode;
using fk::Result;
using fk::Source;
using fk::HeaterState;
namespace aux = fk::aux;

struct FakeWires : fk::AuxHardware {
  size_t n = 2;
  float v[2] = {0.0f, 0.0f};
  bool low[2] = {false, false};
  bool on[2] = {false, false};
  std::vector<std::pair<int, bool>> drives;
  size_t wires() const override { return n; }
  float volts(size_t i) const override { return v[i]; }
  bool has_contact(size_t i) const override { return i == 1; }
  bool contact_low(size_t i) const override { return low[i]; }
  void drive(size_t i, bool o) override {
    on[i] = o;
    drives.push_back({int(i), o});
    if (o && i == 1)
      low[1] = true;  // a switch on holds the wire at ground
  }
};

struct Rig {
  FakeHeater h;
  fk::Controller c{&h};
  fk::Automation a{c};
  fk::AuxIo x{c, &a};
  FakeWires hw;
  uint32_t now = 1000;
  Rig() {
    x.set_hardware(&hw);
    step(0);
  }
  void step(uint32_t ms) {
    uint32_t end = now + ms;
    do {
      c.tick(now, false);
      a.tick(now);
      x.tick(now);
      now += 50;
    } while (int32_t(end - now) >= 0);
  }
  void set(size_t wire, uint8_t f, uint8_t flags = 0, uint16_t time = 5, uint16_t threshold = 60) {
    fk::AuxRecord r;
    r.function = f;
    r.flags = flags;
    r.time = time;
    r.threshold = threshold;
    CHECK(x.set(wire, r).accepted());
    step(100);
  }
  // The fake heater follows its mode at once: running while asked, off otherwise.
  void follow() {
    h.st.state = h.st.mode == Mode::OFF ? HeaterState::OFF
                 : h.st.mode == Mode::FAN ? HeaterState::FAN_ONLY
                                          : HeaterState::HEATING;
  }
};

// A start from an input goes through every check: here CO, then a disarmed board for the thermostat.
static void test_input_start_passes_every_check() {
  Rig r;
  r.set(0, aux::THERMOSTAT);
  r.h.st.co_state = uint8_t(fk::CoState::ALARM);
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);  // the CO alarm refuses the start
  r.h.st.co_state = uint8_t(fk::CoState::OK);
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);  // only the closing starts the heater, not a closed contact
  r.hw.v[0] = 0.0f;
  r.step(1000);
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::HEAT);
  CHECK(r.c.status().run_source == Source::WIRED);
  // A disarmed board: the thermostat contact does not start it.
  r.c.set_mode(Mode::OFF, Source::PHONE);
  r.follow();
  r.a.disarm("test");
  r.hw.v[0] = 0.0f;
  r.step(1000);
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);
  // A board that is not set up also refuses it (the controller's own check is first).
  r.a.rearm(Source::PHONE);
  r.c.load_configured(false);
  r.hw.v[0] = 0.0f;
  r.step(1000);
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);
}

// An input's stop works whatever started the run and whatever else is wrong.
static void test_input_stop_always_works() {
  Rig r;
  r.set(1, aux::STOP_WHEN, aux::DRY | aux::ALARM);
  r.set(0, aux::THERMOSTAT);
  r.hw.v[0] = 12.0f;  // contact closed: allows heat
  r.step(1000);
  CHECK(r.c.set_mode(Mode::HEAT, Source::TIMER).accepted());
  r.follow();
  r.h.st.co_state = uint8_t(fk::CoState::SENSOR_FAULT);  // the board refuses a start in this state
  r.c.set_board_updating(true);
  r.hw.low[1] = true;  // the window opens
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);
  CHECK(r.a.disarmed());  // the alarm option
  r.c.set_board_updating(false);
  r.h.st.co_state = uint8_t(fk::CoState::OK);
  r.a.rearm(Source::PHONE);
  r.follow();
  // Refused while the window is open.
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).result == Result::REFUSED);
  r.hw.low[1] = false;
  r.step(1000);
  // An open thermostat contact stops any heat run. It refuses heat but not fan only.
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.follow();
  r.hw.v[0] = 0.0f;
  r.step(400);
  CHECK(r.h.st.mode == Mode::HEAT);  // the hold time: 0.5 s
  r.step(400);
  CHECK(r.h.st.mode == Mode::OFF);
  r.follow();
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).result == Result::REFUSED);
  CHECK(r.c.set_mode(Mode::FAN, Source::PHONE).accepted());
  r.follow();
  r.step(1000);
  CHECK(r.h.st.mode == Mode::FAN);
  // The contact closes during fan only: heat.
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::HEAT);
}

// A coil's switch turns off at most once every 2 s; a buzzer beeps 0.5 s on, 2 s off.
static void test_two_second_rule() {
  Rig r;
  r.set(0, aux::SWITCH);
  CHECK(r.x.switch_output(0, true).accepted());
  r.step(100);
  r.x.switch_output(0, false);
  r.step(100);
  CHECK(!r.hw.on[0]);  // the first turn-off is immediate
  r.x.switch_output(0, true);
  r.step(100);
  CHECK(r.hw.on[0]);
  r.x.switch_output(0, false);
  r.step(1000);
  CHECK(r.hw.on[0]);  // the second waits
  r.step(1000);
  CHECK(!r.hw.on[0]);
  // The buzzer: every turn-off 2.5 s after the last.
  r.set(1, aux::FAULT, aux::BUZZER);
  r.h.st.fault = fk::Fault::OVERHEAT;
  r.hw.drives.clear();
  r.step(10000);
  int offs = 0;
  for (auto &d : r.hw.drives)
    offs += (d.first == 1 && !d.second);
  CHECK_EQ(offs, 4);
  CHECK(!(r.x.status(1).flags & aux::ST_FAULT));
}

// A push button toggles: a press starts heat, the next stops it. A switch (no PUSH) starts at its
// edge and stops when it opens; a start that finds the heater cooling waits while the switch stays on.
static void test_start_stop_input() {
  Rig r;
  r.set(0, aux::START_STOP, aux::PUSH);
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::HEAT && r.c.status().run_source == Source::WIRED);
  r.follow();
  r.hw.v[0] = 0.0f;  // released: nothing
  r.step(1000);
  CHECK(r.h.st.mode == Mode::HEAT);
  r.hw.v[0] = 12.0f;  // pressed again: off
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);
  r.h.st.state = HeaterState::COOLING;
  r.set(0, aux::START_STOP);
  r.hw.v[0] = 0.0f;
  r.step(1000);
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);  // cooling: the start waits
  r.h.st.state = HeaterState::OFF;
  r.step(500);
  CHECK(r.h.st.mode == Mode::HEAT);
  r.follow();
  r.hw.v[0] = 0.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);
}

// The ignition input: off refuses every start and stops a run; inverted, a low wire is on.
static void test_ignition_input() {
  Rig r;
  r.set(0, aux::IGNITION, aux::INVERT);
  r.hw.v[0] = 12.0f;  // inverted: high is off
  r.step(1000);
  fk::Outcome o = r.c.set_mode(Mode::FAN, Source::PHONE);
  CHECK(o.result == Result::REFUSED && std::strcmp(o.reason, "the ignition input on AUX1 is off") == 0);
  CHECK(std::strcmp(r.x.text(0), "Ignition: off") == 0);
  r.hw.v[0] = 0.0f;
  r.step(1000);
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
  r.follow();
  r.hw.v[0] = 12.0f;
  r.step(1000);
  CHECK(r.h.st.mode == Mode::OFF);
}

// A board without wires keeps the records and drives nothing.
static void test_board_without_wires() {
  Rig r;
  r.hw.n = 0;
  fk::AuxRecord rec;
  rec.function = aux::THERMOSTAT;
  rec.flags = aux::DRY;
  rec.time = 5;
  CHECK(r.x.set(1, rec).accepted());
  CHECK(r.x.set(0, rec).result == Result::OUT_OF_RANGE);  // no read-back on AUX1
  r.step(1000);
  CHECK_EQ(r.x.wires(), 0);
  CHECK_EQ(r.x.status(1).function, aux::THERMOSTAT);
  CHECK_EQ(r.x.status(1).centivolts, 0xFFFF);
  CHECK(r.c.set_mode(Mode::HEAT, Source::PHONE).accepted());
}

int main() {
  test_input_start_passes_every_check();
  test_input_stop_always_works();
  test_two_second_rule();
  test_start_stop_input();
  test_ignition_input();
  test_board_without_wires();
  return report("aux_io");
}
