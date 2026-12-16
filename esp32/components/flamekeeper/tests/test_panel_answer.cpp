// The type B answer: levels on the power range, start, level, target and stop from the panel as
// source PANEL, last command wins with the app, the reply's layout, and the stop of a run the panel
// started once it is silent for 30 s.
#include <cmath>
#include <vector>

#include "../panel_answer.h"
#include "../panel_listen.h"
#include "fake_heater.h"

using fk::Mode;
using fk::Source;
using fk::PanelBAnswer;

static std::vector<uint8_t> req(uint8_t cmd, uint8_t level, uint8_t mode, uint8_t temp = 0, uint8_t target = 0,
                                uint8_t room = 0) {
  std::vector<uint8_t> f = {0xAA, 0x66, cmd, 0x0B, 0, 0, 0, 0, level, mode, temp, target, room, 0, 0};
  uint8_t sum = 0;
  for (size_t i = 2; i < f.size(); i++)
    sum = uint8_t(sum + f[i]);
  f.push_back(sum);
  return f;
}

struct Rig {
  FakeHeater h;
  fk::Controller c{&h};
  PanelBAnswer a{c};
  uint32_t t{1000};
  uint8_t out[PanelBAnswer::REPLY_SIZE]{};
  Rig() { c.tick(t, true); }
  size_t send(const std::vector<uint8_t> &f) {
    c.refresh();
    size_t n = a.on_frame(f.data(), f.size(), t, out);
    c.tick(t += 1000, true);
    a.tick(t);
    return n;
  }
};

static void test_levels() {
  CHECK_EQ(fk::panel_b_percent(1), 10);
  CHECK_EQ(fk::panel_b_percent(10), 100);
  CHECK(fk::panel_b_level(1) == 1 && fk::panel_b_level(14) == 1 && fk::panel_b_level(45) == 5 && fk::panel_b_level(44) == 4);
  for (uint8_t l = 1; l <= 10; l++)
    CHECK_EQ(fk::panel_b_level(fk::panel_b_percent(l)), l);
}

static void test_start_level_stop() {
  Rig r;
  // Heat at level 3, repeated (command 06) until the heater takes it: one start.
  CHECK_EQ(r.send(req(0x06, 3, 0x06)), PanelBAnswer::REPLY_SIZE);
  CHECK(r.h.st.mode == Mode::HEAT && r.c.status().power == 30);
  CHECK_EQ(int(r.c.status().heat_source), int(Source::PANEL));
  // The reply: AA 77, the request's command, length 34, the sum.
  CHECK(r.out[0] == 0xAA && r.out[1] == 0x77 && r.out[2] == 0x06 && r.out[3] == 0x34);
  uint8_t sum = 0;
  for (size_t i = 2; i < PanelBAnswer::REPLY_SIZE - 1; i++)
    sum = uint8_t(sum + r.out[i]);
  CHECK_EQ(r.out[PanelBAnswer::REPLY_SIZE - 1], sum);
  CHECK_EQ(r.out[6], 3);  // the level
  r.h.st.state = fk::HeaterState::HEATING;
  r.h.st.supply_v = 12.3f;
  r.h.st.fan_rpm = 3400;
  r.send(req(0x02, 3, 0x06));
  CHECK(r.out[2] == 0x02 && r.out[5] == 3 && r.out[10] == 0 && r.out[11] == 123);  // heating, 12.3 V
  CHECK(r.out[28] == (3400 >> 8) && r.out[29] == (3400 & 0xFF));
  // The app sets 80 %: the panel's polls with its old level do not set it back.
  r.c.set_power(80, Source::PHONE);
  r.send(req(0x02, 3, 0x06));
  CHECK_EQ(r.c.status().power, 80);
  CHECK_EQ(r.out[6], 8);
  // A level change at the panel wins again.
  r.send(req(0x02, 5, 0x06));
  CHECK_EQ(r.c.status().power, 50);
  // The app stops: the panel's polls and level changes (still heat) do not start it again.
  r.c.set_mode(Mode::OFF, Source::PHONE);
  r.h.st.state = fk::HeaterState::OFF;
  r.send(req(0x02, 5, 0x06));
  r.send(req(0x06, 6, 0x06));
  CHECK(r.h.st.mode == Mode::OFF && r.c.status().power == 60);
  // Stop, then heat again from the panel: a start.
  r.send(req(0x06, 0, 0x05));
  r.send(req(0x06, 5, 0x06));
  CHECK(r.h.st.mode == Mode::HEAT);
  r.send(req(0x06, 0, 0x06));  // level 0 in heat comes just before a stop
  r.send(req(0x06, 0, 0x05));
  CHECK(r.h.st.mode == Mode::OFF);
}

// Fan only: the opening frame is mode 14; the level changes after it come as mode 06.
static void test_fan_only() {
  Rig r;
  // The sequence recorded from the panel's buttons (2026-12-16).
  r.send(req(0x06, 1, 0x14));
  CHECK(r.h.st.mode == Mode::FAN && r.c.status().power == 10);
  for (uint8_t level : {1, 2, 6, 10, 9, 4}) {
    r.send(req(0x06, level, 0x06));
    CHECK(r.h.st.mode == Mode::FAN && r.c.status().heat_source == Source::NONE);
  }
  CHECK_EQ(r.c.status().power, 40);
  r.send(req(0x06, 1, 0x06));
  r.send(req(0x06, 0, 0x06));
  CHECK(r.h.st.mode == Mode::FAN && r.c.status().power == 10);
  r.send(req(0x06, 0, 0x05));
  CHECK(r.h.st.mode == Mode::OFF);
  // Prime is not taken, and the level frames after it start nothing until a stop.
  r.send(req(0x06, 1, 0x03));
  r.send(req(0x06, 2, 0x06));
  CHECK(r.h.st.mode == Mode::OFF);
  r.send(req(0x06, 0, 0x05));
  r.send(req(0x06, 2, 0x06));
  CHECK(r.h.st.mode == Mode::HEAT);
  // Fan pressed during a heat run (a first frame after a restart): refused, the power stays.
  PanelBAnswer fresh(r.c);
  auto f = req(0x06, 7, 0x14);
  fresh.on_frame(f.data(), f.size(), r.t, r.out);
  CHECK(r.h.st.mode == Mode::HEAT && r.c.status().power == 20 && fresh.refused()[0] != 0);
  f = req(0x06, 8, 0x06);
  fresh.on_frame(f.data(), f.size(), r.t += 1000, r.out);
  CHECK_EQ(r.c.status().power, 20);
  r.send(req(0x06, 0, 0x05));
  // A fan run from the panel also stops when the panel falls silent.
  r.send(req(0x06, 3, 0x14));
  CHECK(r.h.st.mode == Mode::FAN);
  for (int i = 0; i < 31; i++) {
    r.c.tick(r.t += 1000, true);
    r.a.tick(r.t);
  }
  CHECK(r.h.st.mode == Mode::OFF);
}

static void test_temperature_mode() {
  Rig r;
  // Heat at a level, as recorded (2026-12-16): byte 6 = 02, target 0. Power mode; the levels set it.
  r.send(req(0x06, 1, 0x06, 0x02, 0));
  CHECK(r.c.status().heat_mode == fk::HeatMode::POWER && r.h.st.mode == Mode::HEAT && r.c.status().power == 10);
  CHECK_EQ(r.out[4], 2);  // the reply's run mode
  r.send(req(0x02, 4, 0x06, 0x02, 0));
  CHECK_EQ(r.c.status().power, 40);
  // The panel's own temperature mode, as recorded (heat run 9): byte 6 = 02 with a target. The board's
  // thermostat takes the target; the panel's level steps are ignored. Target 0 again: the level.
  r.send(req(0x02, 10, 0x06, 0x02, 25));
  CHECK(r.c.status().heat_mode == fk::HeatMode::TEMPERATURE && std::fabs(r.c.status().target_c - 25.0f) < 0.01f);
  r.send(req(0x02, 6, 0x06, 0x02, 19));
  CHECK(std::fabs(r.c.status().target_c - 19.0f) < 0.01f && r.c.status().power == 40);
  r.send(req(0x02, 5, 0x06, 0x02, 0));
  CHECK(r.c.status().heat_mode == fk::HeatMode::POWER && r.c.status().power == 50);
  // "Plus": byte 6 = 03 and the target. Its room byte is not read.
  float before = r.c.status().target_c;
  r.send(req(0x06, 3, 0x06, 0x03, 0, 0));  // no target: not taken as 0
  CHECK(r.c.status().heat_mode == fk::HeatMode::TEMPERATURE && r.c.status().target_c == before);
  r.send(req(0x06, 3, 0x06, 0x03, 25, 14));
  CHECK(std::fabs(r.c.status().target_c - 25.0f) < 0.01f && std::isnan(r.c.status().room_panel_c));
  CHECK(r.c.status().room_source == fk::RoomSource::HOME_ASSISTANT);  // the chosen source stays
  CHECK_EQ(r.out[4], 3);
  // Out of the range: refused, the target stays.
  r.send(req(0x02, 3, 0x06, 0x03, 60, 14));
  CHECK(std::fabs(r.c.status().target_c - 25.0f) < 0.01f && r.a.refused()[0] != 0);
  r.send(req(0x06, 0, 0x05));
  // The opening frame has target 0 and the target follows a second later (heat run 9): one start,
  // then temperature mode before the flame.
  r.send(req(0x06, 10, 0x06, 0x02, 0));
  CHECK(r.h.st.mode == Mode::HEAT && r.c.status().heat_mode == fk::HeatMode::POWER);
  r.send(req(0x02, 10, 0x06, 0x02, 25));
  CHECK(r.h.st.mode == Mode::HEAT && r.c.status().heat_mode == fk::HeatMode::TEMPERATURE);
  r.send(req(0x06, 0, 0x05));
  // Temperature mode pressed during a panel fan run: the fan speed stays, no heat.
  r.send(req(0x06, 3, 0x14));
  r.send(req(0x06, 3, 0x06, 0x03, 25, 14));
  CHECK(r.h.st.mode == Mode::FAN && r.c.status().power == 30);
}

// A panel that polls "heat" (command 02) after an ESP32 restart or an app stop starts nothing; only
// a command 06 frame opens a session.
static void test_polls_never_start() {
  Rig r;
  for (int i = 0; i < 10; i++)
    r.send(req(0x02, 6, 0x06, 0x02, 19));
  r.t += 31000;  // a pause, then the polls again
  r.send(req(0x02, 6, 0x06, 0x02, 19));
  r.send(req(0x02, 3, 0x14));
  CHECK(r.h.st.mode == Mode::OFF);
  r.send(req(0x06, 6, 0x06, 0x02, 19));
  CHECK(r.h.st.mode == Mode::HEAT);
  // An app stop: the panel keeps polling heat; nothing starts again.
  r.c.set_mode(Mode::OFF, Source::PHONE);
  r.c.tick(r.t += 1000, true);
  for (int i = 0; i < 10; i++)
    r.send(req(0x02, i % 2 ? 6 : 7, 0x06, 0x02, 19));
  CHECK(r.h.st.mode == Mode::OFF);
  // A stop from a poll-only panel still stops.
  r.c.set_mode(Mode::HEAT, Source::PHONE);
  r.c.tick(r.t += 1000, true);
  r.send(req(0x02, 0, 0x05));
  CHECK(r.h.st.mode == Mode::OFF);
}

static void test_silent_panel_stops_its_run() {
  Rig r;
  r.send(req(0x06, 4, 0x06));
  CHECK(r.h.st.mode == Mode::HEAT);
  for (int i = 0; i < 28; i++) {
    r.c.tick(r.t += 1000, true);
    r.a.tick(r.t);
  }
  CHECK(r.h.st.mode == Mode::HEAT);
  r.c.tick(r.t += 2000, true);
  r.a.tick(r.t);
  CHECK(r.h.st.mode == Mode::OFF);
  // A run the app started does not stop when the panel falls silent.
  Rig q;
  q.send(req(0x06, 0, 0x05));
  q.c.set_mode(Mode::HEAT, Source::PHONE);
  for (int i = 0; i < 40; i++) {
    q.c.tick(q.t += 1000, true);
    q.a.tick(q.t);
  }
  CHECK(q.h.st.mode == Mode::HEAT);
}

// Type A: the controller frame as the stock layout has it, with its CRC.
static std::vector<uint8_t> req_a(uint8_t cmd, uint8_t desired, uint8_t mode = 0xCD, uint8_t room = 0) {
  std::vector<uint8_t> f = {0x76, 0x16, cmd, room, desired, 0x0C, 0x2B, 0x05, 0xDC, 0x13, 0x24, 0x78,
                            0x01, mode, 0x08, 0x23, 0x06, 0x00, 0x01, 0x2C, 0x00, 0x00};
  uint16_t crc = fk::panel_crc16(f.data(), f.size());
  f.push_back(uint8_t(crc >> 8));
  f.push_back(uint8_t(crc & 0xFF));
  return f;
}

struct RigA {
  FakeHeater h;
  fk::Controller c{&h};
  fk::PanelAAnswer a{c};
  uint32_t t{1000};
  uint8_t out[fk::PanelAAnswer::REPLY_SIZE]{};
  RigA() { c.tick(t, true); }
  size_t send(const std::vector<uint8_t> &f) {
    c.refresh();
    size_t n = a.on_frame(f.data(), f.size(), t, out);
    c.tick(t += 1000, true);
    a.tick(t);
    return n;
  }
};

static void test_type_a() {
  RigA r;
  // The stock controller's idle frame, recorded (2026-12-16): no command, fixed rate, 8-35 C. No start.
  const std::vector<uint8_t> idle = {0x76, 0x16, 0x00, 0x00, 0x20, 0x0C, 0x2B, 0x05, 0xDC, 0x13, 0x24, 0x78,
                                     0x01, 0xCD, 0x08, 0x23, 0x06, 0x00, 0x01, 0x2C, 0x00, 0x00, 0x29, 0x77};
  CHECK(idle == req_a(0x00, 0x20));  // the CRC as recorded
  for (int i = 0; i < 5; i++)
    CHECK_EQ(r.send(idle), fk::PanelAAnswer::REPLY_SIZE);
  CHECK(r.h.st.mode == Mode::OFF);
  // The reply: 76 16, off, no error, the constants, the CRC.
  CHECK(r.out[0] == 0x76 && r.out[1] == 0x16 && r.out[2] == 0 && r.out[3] == 0);
  CHECK(r.out[17] == 0 && r.out[20] == 0x64 && r.out[21] == 0);
  uint16_t crc = fk::panel_crc16(r.out, 22);
  CHECK(r.out[22] == uint8_t(crc >> 8) && r.out[23] == uint8_t(crc & 0xFF));
  // Start in fixed rate at 21 C of 8-35: one start, the power on the line.
  r.send(req_a(0xA0, 21));
  CHECK(r.h.st.mode == Mode::HEAT && r.c.status().heat_mode == fk::HeatMode::POWER);
  CHECK_EQ(r.c.status().power, 49);
  CHECK_EQ(int(r.c.status().heat_source), int(Source::PANEL));
  r.send(req_a(0x00, 35));
  CHECK_EQ(r.c.status().power, 100);
  r.send(req_a(0x00, 8));
  CHECK_EQ(r.c.status().power, 1);
  // Thermostat: the board's thermostat with the panel's target.
  r.send(req_a(0x00, 22, 0x32));
  CHECK(r.c.status().heat_mode == fk::HeatMode::TEMPERATURE && std::fabs(r.c.status().target_c - 22.0f) < 0.01f);
  r.h.st.state = fk::HeaterState::HEATING;
  r.send(req_a(0x00, 22, 0x32));
  CHECK(r.out[2] == 5 && r.out[3] == 1);
  // Fan only reports off (0) with its fan speed, and no fault.
  r.h.st.state = fk::HeaterState::FAN_ONLY;
  r.h.st.fan_rpm = 2000;
  r.send(req_a(0x00, 22, 0x32));
  CHECK(r.out[2] == 0 && r.out[6] == 0x07 && r.out[7] == 0xD0);
  // Stop.
  r.send(req_a(0x05, 22, 0x32));
  CHECK(r.h.st.mode == Mode::OFF);
  // After a restart the panel's frames start nothing: no command, or a start stream heard from its
  // middle.
  fk::PanelAAnswer fresh(r.c), restarted(r.c);
  auto none = req_a(0x00, 30), a0 = req_a(0xA0, 30);
  for (int i = 0; i < 5; i++) {
    fresh.on_frame(none.data(), none.size(), r.t += 1000, r.out);
    restarted.on_frame(a0.data(), a0.size(), r.t, r.out);
  }
  CHECK(r.h.st.mode == Mode::OFF);
  // ... and a start heard again after 30 s without frames, even with a new demand.
  r.t += 31000;
  r.send(req_a(0xA0, 25));
  CHECK(r.h.st.mode == Mode::OFF);

  // A start refused during fan only stays refused for the whole stream: once the app stops fan
  // only, the repeated start (here with a new demand) starts nothing.
  r.send(req_a(0x00, 20));
  r.h.st.mode = Mode::FAN;
  r.send(req_a(0xA0, 20));
  CHECK(r.h.st.mode == Mode::FAN && r.a.refused()[0] != 0);
  CHECK_EQ(r.out[3], 11);  // E-10, start failure: the controller ends its start
  r.h.st.mode = Mode::OFF;
  r.h.st.state = fk::HeaterState::OFF;
  r.send(req_a(0xA0, 20));
  r.send(req_a(0xA0, 22));
  CHECK(r.h.st.mode == Mode::OFF && r.out[3] == 11);
  r.send(req_a(0x00, 22));
  CHECK_EQ(r.out[3], 0);

  // An app stop within an accepted start stream: the rest of the stream starts nothing, and a
  // later press starts again.
  r.send(req_a(0x00, 20));
  r.send(req_a(0xA0, 20));
  CHECK(r.h.st.mode == Mode::HEAT && r.out[3] != 11);
  r.send(req_a(0xA0, 20));
  CHECK(r.out[3] != 11);
  r.c.set_mode(Mode::OFF, Source::PHONE);
  r.send(req_a(0xA0, 20));
  r.send(req_a(0xA0, 23));
  CHECK(r.h.st.mode == Mode::OFF && r.out[3] == 11);
  r.send(req_a(0x00, 23));
  r.send(req_a(0xA0, 23));
  CHECK(r.h.st.mode == Mode::HEAT);

  // A run the panel started stops when it falls silent for 30 s.
  for (int i = 0; i < 31; i++) {
    r.c.tick(r.t += 1000, true);
    r.a.tick(r.t);
  }
  CHECK(r.h.st.mode == Mode::OFF);
}

int main() {
  test_type_a();
  test_levels();
  test_start_level_stop();
  test_fan_only();
  test_temperature_mode();
  test_polls_never_start();
  test_silent_panel_stops_its_run();
  return report("panel_answer");
}
