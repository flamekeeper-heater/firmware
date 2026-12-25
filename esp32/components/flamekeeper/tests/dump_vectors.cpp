// Golden vectors for app developers. This program prints, as JSON, the exact bytes that this firmware
// makes: records, results, a Wi-Fi key sign-in and encrypted frames. A client tests its decoders,
// sign-in and frame cipher against them. Build it as the host tests (tests/run.sh), with mbedTLS:
//   dump_vectors <output.json>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../access.h"
#include "../automation.h"
#include "../aux_io.h"
#include "../ble_protocol.h"
#include "../crypto.h"
#include "../push.h"
#include "../relay.h"
#include "../support.h"
#include "../wifi_session.h"
#include "fake_heater.h"
#include "../history.h"
#include "../link.h"

namespace w = fk::wire;
namespace cr = fk::crypto;
namespace ble = fk::ble;
using Bytes = std::vector<uint8_t>;

// Sets the zone and the time in one call: first the zone as the board's setting, then the time.
static fk::Outcome set_clock_tz(fk::Automation &a, uint32_t utc, const char *tz, fk::ClockSource src, uint32_t now) {
  if (tz != nullptr && tz[0] != 0) {
    fk::Outcome o = a.set_time_zone(tz, "");
    if (!o.accepted())
      return o;
  }
  return a.set_clock(utc, src, now);
}

static uint32_t g_x = 0x12345678;
static void test_rng(uint8_t *out, size_t len) {
  for (size_t i = 0; i < len; i++) {
    g_x = g_x * 1664525u + 1013904223u;
    out[i] = uint8_t(g_x >> 24);
  }
}

static std::string hex(const uint8_t *p, size_t n) {
  static const char *d = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < n; i++) {
    s += d[p[i] >> 4];
    s += d[p[i] & 15];
  }
  return s;
}
static std::string hex(const Bytes &b) { return hex(b.data(), b.size()); }
static std::string q(const std::string &s) { return "\"" + s + "\""; }  // plain ASCII only
static std::string num(long long v) { return std::to_string(v); }

// {"k": v, ...} in insertion order.
struct Obj {
  std::string s;
  Obj &add(const char *k, const std::string &v) {
    s += (s.empty() ? "" : ", ") + q(k) + ": " + v;
    return *this;
  }
  std::string str() const { return "{" + s + "}"; }
};

static std::vector<std::string> g_records;
static void record(const char *name, const char *kind, const uint8_t *p, size_t n, const Obj &expect) {
  Obj o;
  o.add("name", q(name)).add("kind", q(kind)).add("hex", q(hex(p, n))).add("expect", expect.str());
  g_records.push_back("    " + o.str());
}

struct FakeLink : fk::Link {
  fk::Transport t = fk::Transport::BLUETOOTH;
  int slot = -1;
  fk::Transport transport() const override { return t; }
  int phone_slot() const override { return slot; }
  uint16_t update_chunk_max() const override { return t == fk::Transport::BLUETOOTH ? 240 : 0; }  // MTU 247
  fk::Outcome forget_me(bool) override { return fk::Outcome::ok(); }
  fk::Outcome issue_wifi_key(uint8_t id[16], uint8_t secret[32]) override {
    if (t != fk::Transport::BLUETOOTH)
      return fk::Link::issue_wifi_key(id, secret);
    for (int i = 0; i < 16; i++)
      id[i] = uint8_t(0xA0 + i);
    for (int i = 0; i < 32; i++)
      secret[i] = uint8_t(0x40 + i);
    return fk::Outcome::ok();
  }
};

// Answers the board firmware update commands as the board does at the given step.
struct FakeUpdater : fk::BoardUpdater {
  fk::UpdateStatus st;
  uint32_t resume_at = 0;
  fk::Outcome begin_result = fk::Outcome::ok(), finish_result = fk::Outcome::ok();
  fk::Outcome update_begin(uint32_t, const uint8_t *, uint32_t *offset) override {
    *offset = resume_at;
    return begin_result;
  }
  void update_status(fk::UpdateStatus &out) const override { out = st; }
  fk::Outcome update_finish() override { return finish_result; }
  void update_abort() override {}
};

// Keeps one phone's preferences and answers as PushEngine does (GET always shows bit 10).
struct FakePush : fk::PushControl {
  fk::PushPrefs p;
  bool prefs_get(int, fk::PushPrefs &out) const override {
    out = p;
    out.alerts |= 1u << fk::push::CO_BIT;
    return true;
  }
  fk::Outcome prefs_set(int, const fk::PushPrefs &in) override {
    p = in;
    return fk::Outcome::ok();
  }
};

struct FakeBoard : fk::BoardSettings {
  fk::BoardUpdater *upd = nullptr;
  fk::PushControl *psh = nullptr;
  fk::RelayControl *rel = nullptr;
  fk::BoardUpdater *updater() override { return upd; }
  fk::PushControl *push() override { return psh; }
  fk::RelayControl *relay() override { return rel; }
  fk::Outcome set_pin(uint32_t) override { return fk::Outcome::ok(); }
  const fk::history::Store *hist = nullptr;
  const fk::history::Store *history() const override { return hist; }
  bool has_serial = true;
  bool board_ids(fk::BoardIds &out) const override {
    out = fk::BoardIds{};
    if (has_serial)
      std::strcpy(out.serial, "FK2-000123");
    const uint8_t wifi[6] = {0x02, 0x00, 0x00, 0x12, 0x34, 0x56}, bt[6] = {0x02, 0x00, 0x00, 0x12, 0x34, 0x58};
    std::memcpy(out.wifi_mac, wifi, 6);
    std::memcpy(out.bluetooth_mac, bt, 6);
    return true;
  }
  std::string name;
  fk::Outcome name_set(const uint8_t *n, size_t len) override {
    name.assign(reinterpret_cast<const char *>(n), len);
    return fk::Outcome::ok();
  }
  void wifi_status(fk::WifiStatus &w) const override {
    w.state = fk::WifiState::CONNECTED;
    w.rssi = -58;
    w.ip[0] = 192, w.ip[1] = 168, w.ip[2] = 1, w.ip[3] = 20;
    std::strcpy(w.ssid, "Home");
    std::strcpy(w.host, "flamekeeper-a1b2c3");
  }
  fk::Outcome wifi_set(const uint8_t *, size_t, const uint8_t *, size_t) override { return fk::Outcome::ok(); }
  fk::Outcome wifi_off() override { return fk::Outcome::ok(); }
  fk::HaState ha_state() const override { return fk::HaState::OFF; }
  bool ha_key_set() const override { return false; }
  fk::Outcome ha_set(bool) override { return fk::Outcome::ok(); }
  fk::Outcome ha_key(uint8_t out[32]) override {
    std::memset(out, 0, 32);
    return fk::Outcome::ok();
  }
  fk::Outcome ha_key_new(uint8_t out[32]) override {
    std::memset(out, 0, 32);
    return fk::Outcome::ok();
  }
};

// Rev A2's two wires, at fixed readings: AUX1 12.6 V, AUX2 closed to ground.
struct VectorWires : fk::AuxHardware {
  size_t wires() const override { return 2; }
  float volts(size_t i) const override { return i == 0 ? 12.6f : 0.0f; }
  bool has_contact(size_t i) const override { return i == 1; }
  bool contact_low(size_t i) const override { return i == 1; }
  void drive(size_t, bool) override {}
};

struct Rig {
  FakeHeater h;
  fk::Controller c{&h};
  fk::Automation a{c};  // the automation commands and State's automation bytes
  fk::AuxIo x{c, &a};   // the AUX wires (none unless a test gives it some)
  FakeLink link;
  FakeBoard board;
  Bytes run(const Bytes &cmd) {
    uint8_t out[ble::RESULT_MAX];
    size_t n = ble::handle_command(cmd.data(), cmd.size(), c, link, board, out, sizeof(out));
    return Bytes(out, out + n);
  }
};

static Obj result_expect(const Bytes &r) {
  Obj o;
  o.add("requestId", num(r[0])).add("opcode", num(r[1])).add("code", num(r[2]))
      .add("data", q(hex(r.data() + 3, r.size() - 3)));
  return o;
}

static void records() {
  // --- Info: disjoint bit subsets, and every number distinct ---
  {
    struct V {
      const char *name;
      uint32_t mask;  // the capability bits as Info carries them (bits 6 and 8 are the board's; bit 4 is never set)
      bool locked, pin;
      uint16_t wait_s;
      fk::WifiState wifi;
      fk::HaState ha;
      uint8_t ver[3];
      uint32_t build;
      const char *heater_name;
    };
    // Masks 0x2a, 0x4c and 0x60 give each of bits 1 to 5 its own on/off pattern. Bit 6 is always set. Flags bits 0 and 1
    // do the same. Flags bit 2 (set up) follows bit 0 of the mask. Flags bits 4-7 are the records revision.
    const V vs[] = {
        {"info, capabilities 0x16f, flags bits 0 and 1, pairing locked 300 s", 0x16F, true, true, 300,
         fk::WifiState::CONNECTED, fk::HaState::WAITING, {1, 2, 3}, 1795000000u, "Garage heater"},
        {"info, capabilities 0x6a, no flags", 0x6A, false, false, 0, fk::WifiState::FAILED,
         fk::HaState::CONNECTED, {0, 10, 255}, 1, ""},
        {"info, capabilities 0x14c, flags bits 0 and 1, pairing locked 65535 s", 0x14C, true, true,
         65535, fk::WifiState::CONNECTING, fk::HaState::OFF, {255, 0, 7}, 0xFFFFFFFEu, "Chalet \u2013 S\u00fcd \u2744"},
        {"info, capabilities 0x60, no flags", 0x60, false, false, 0, fk::WifiState::OFF,
         fk::HaState::WAITING, {0, 0, 0}, 0, "abcdefghijklmnopqrstuvwxyz012"},
        {"info, capabilities 0x841, the heater's fault log, pairing locked 10 s", 0x841, true, false, 10,
         fk::WifiState::CONNECTED, fk::HaState::CONNECTED, {0, 2, 0}, 1795000000u, "flamekeeper-a1b2c3"},
        {"info, capabilities 0x1041, the web page and HTTP API", 0x1041, false, false, 0, fk::WifiState::CONNECTED,
         fk::HaState::OFF, {0, 3, 0}, 1795000000u, "Cabin heater"},
        {"info, capabilities 0x51, the wired sensor port", 0x51, false, false, 0, fk::WifiState::OFF,
         fk::HaState::OFF, {0, 3, 0}, 1795000000u, "Van heater"},
        {"info, capabilities 0x5041, room readings through the HTTP API", 0x5041, false, false, 0,
         fk::WifiState::CONNECTED, fk::HaState::OFF, {1, 0, 4}, 1795000000u, "Cabin heater"},
    };
    for (const V &v : vs) {
      fk::BoardInfo p;
      p.pairing_locked = v.locked;
      p.pairing_wait_s = v.wait_s;
      p.wifi = v.wifi;
      p.pin_changed = v.pin;
      p.ha = v.ha;
      uint8_t out[ble::INFO_MAX];
      std::strncpy(p.name, v.heater_name, fk::HEATER_NAME_MAX);
      p.can_update = (v.mask & 0x100) != 0;
      p.has_http_api = (v.mask & 0x1000) != 0;
      p.version[0] = v.ver[0], p.version[1] = v.ver[1], p.version[2] = v.ver[2];
      p.build_utc = v.build;
      p.configured = (v.mask & 0x01) != 0;
      // The safety MCU's version: 0.0.0 until it answers (the first vector).
      const bool mcu = &v != &vs[0];
      if (mcu)
        p.safety_version[0] = 0, p.safety_version[1] = 1, p.safety_version[2] = 16;
      // The heater also reports bit 4 (parameters): Info leaves it out.
      size_t n = ble::encode_info((v.mask & 0xBF) | 0x10 | ((v.mask & 0x800) ? fk::cap::FAULT_LOG : 0) |
                                      ((v.mask & 0x10) ? fk::cap::WIRED_ROOM : 0) |
                                      ((v.mask & 0x4000) ? fk::cap::WEB_ROOM : 0), p, out);
      CHECK_EQ(n, 17 + std::strlen(v.heater_name) + 3);
      uint32_t caps = v.mask;
      auto bit = [&](int i) { return std::string((caps >> i) & 1 ? "true" : "false"); };
      Obj cp;
      cp.add("fanOnly", bit(0)).add("temperature", bit(1)).add("prime", bit(2)).add("primeStop", bit(3))
          .add("wiredRoom", bit(4)).add("roomSource", bit(5)).add("haSwitch", bit(6))
          .add("bluetoothRoom", bit(7)).add("boardUpdate", bit(8)).add("heaterLog", bit(11)).add("httpApi", bit(12))
          .add("webApiRoom", bit(14));
      Obj e;
      e.add("major", num(ble::PROTOCOL_MAJOR))
          .add("board", num(ble::BOARD_FLAMEKEEPER_REV_A2))
          .add("pairingLocked", v.locked ? "true" : "false")
          .add("capabilities", cp.str()).add("wifi", num(int(v.wifi)))
          .add("pinChanged", v.pin ? "true" : "false")
          .add("homeAssistant", num(int(v.ha)))
          .add("firmwareVersion", q(num(v.ver[0]) + "." + num(v.ver[1]) + "." + num(v.ver[2])))
          .add("buildUtc", num(v.build)).add("pairingWaitS", num(v.wait_s)).add("name", q(v.heater_name))
          .add("configured", p.configured ? "true" : "false").add("recordsRevision", num(ble::RECORDS_REVISION))
          .add("safetyVersion", q(mcu ? "0.1.16" : "0.0.0"));
      record(v.name, "info", out, n, e);
    }

  }

  // --- State, heating from a phone ---
  {
    Rig r;
    r.h.caps |= fk::cap::ROOM_SOURCE;
    CHECK(r.run({2, ble::op::SET_HEAT_MODE, 0})[2] == 0);
    CHECK(r.run({3, ble::op::SET_POWER, 45})[2] == 0);
    CHECK(r.run({4, ble::op::SET_TARGET, 0xD7, 0x00})[2] == 0);  // 21.5 C
    CHECK(r.run({5, ble::op::SET_MODE, 1})[2] == 0);
    r.h.st.state = fk::HeaterState::HEATING;
    r.h.st.answering = true;
    r.h.st.fault_log_seq = 7;
    r.c.room().set_source(fk::RoomSource::WIRED);
    r.c.room().wired(19.3f, 1000);
    r.c.tick(1000, false);
    const fk::Status &s = r.c.status();
    uint8_t out[ble::STATE_SIZE];
    size_t n = ble::encode_state(s, out);
    CHECK_EQ(n, 40);
    CHECK_EQ(s.fault_log_seq, 7);
    CHECK(s.run_source == fk::Source::PHONE);
    Obj e;
    e.add("heaterAnswering", "true").add("failsafeStopped", "false").add("selfTestFailed", "false")
        .add("thermostatPaused", "false").add("sootDraining", "false").add("requestedMode", num(int(fk::Mode::HEAT)))
        .add("heatMode", num(int(fk::HeatMode::POWER))).add("power", "45").add("targetC", "21.5")
        .add("roomC", "19.3").add("roomSource", num(int(fk::RoomSource::WIRED)))
        .add("heaterState", num(int(fk::HeaterState::HEATING)))
        .add("controllerStatus", num(int(s.control))).add("fault", "0").add("primeSecondsLeft", "0")
        .add("failsafeSecondsLeft", "null").add("runSource", num(int(fk::Source::PHONE)))
        .add("stagedChanges", "0").add("alerts", "0").add("automatic", "0").add("fuelLeft", "null")
        .add("stopWaiting", "false").add("timerSlot", "null").add("runEndUtc", "null")
        .add("runId", num(s.run_id)).add("heaterLogSeq", "7").add("startAtUtc", "null").add("startAtMinutes", "0")
        .add("sootPercent", "0");  // the meter is on (reminder 50 h) and empty
    CHECK(s.run_id == 1);
    CHECK_EQ(out[39], 0);
    record("state, heating from a phone", "state", out, n, e);
  }

  // --- State flags: masks 0x0b, 0x01, 0x0a, 0x03 ---
  // Each of bits 0, 1 and 3 has its own pattern over the four records (0: 1101, 1: 1011, 3: 1010); bit 2
  // is not used. Bit 3 shows the soot burn-off. The record does not send the update flag: heater state 8
  // shows an update.
  const uint8_t state_masks[4] = {0x0B, 0x01, 0x0A, 0x03};
  for (int i = 0; i < 4; i++) {
    uint8_t m = state_masks[i];
    bool odd = i % 2 == 1;
    fk::Status s;
    s.answering = m & 0x01;
    s.failsafe_stopped = m & 0x02;
    s.update_running = m & 0x08;
    s.soot_draining = m & 0x08;
    s.soot_pct = odd ? 42 : 0xFF;
    s.params_pending = uint8_t(i * 2);
    s.mode = odd ? fk::Mode::FAN : fk::Mode::HEAT;
    s.heat_mode = odd ? fk::HeatMode::TEMPERATURE : fk::HeatMode::POWER;
    s.power = odd ? 100 : 30;
    s.target_c = odd ? 35.0f : 5.0f;
    s.room_c = odd ? -3.2f : NAN;
    s.room_source = odd ? fk::RoomSource::WIRED : fk::RoomSource::HOME_ASSISTANT;
    s.state = odd ? fk::HeaterState::COOLING : fk::HeaterState::STARTING;
    s.control = odd ? fk::ControlStatus::STOPPING : fk::ControlStatus::NO_REPLY;
    s.fault = odd ? fk::Fault::FLAME_OUT : fk::Fault::NONE;
    s.prime_left_s = odd ? 25 : 0;
    s.failsafe_left_s = odd ? 600 : UINT32_MAX;
    s.heat_source = odd ? fk::Source::WIFI_APP : fk::Source::BOARD;
    s.alerts = odd ? 0x0555 : 0x0AAA;
    s.automatic = odd ? 0x05 : 0x0A;
    s.fuel_left = odd ? 37 : 0xFF;
    s.timer_slot = odd ? 3 : 0xFF;
    s.run_end_utc = odd ? 1768199400u : 0;
    s.run_id = odd ? 0xA5C30007u : 0x00010001u;
    s.thermo_paused = odd;  // bit 6
    s.self_test_failed = odd ? 0x10 : 0;  // bit 2: the pump drew no current at power-up
    s.fault_log_seq = odd ? 201 : 0;
    s.start_at_utc = odd ? 1768195800u : 0;
    s.start_at_min = odd ? 45 : 0;
    uint8_t out[ble::STATE_SIZE];
    size_t n = ble::encode_state(s, out);
    CHECK_EQ(out[0], m | (odd ? 0x44 : 0));
    auto b = [&](int bit) { return std::string((m >> bit) & 1 ? "true" : "false"); };
    Obj e;
    e.add("heaterAnswering", b(0)).add("failsafeStopped", b(1)).add("selfTestFailed", odd ? "true" : "false")
        .add("thermostatPaused", odd ? "true" : "false").add("sootDraining", b(3)).add("requestedMode", num(int(s.mode)))
        .add("heatMode", num(int(s.heat_mode))).add("power", num(s.power)).add("targetC", odd ? "35" : "5")
        .add("roomC", odd ? "-3.2" : "null").add("roomSource", num(int(s.room_source)))
        .add("heaterState", num(int(s.state))).add("controllerStatus", num(int(s.control)))
        .add("fault", num(int(s.fault))).add("primeSecondsLeft", num(s.prime_left_s))
        .add("failsafeSecondsLeft", odd ? "600" : "null").add("runSource", num(int(s.heat_source)))
        .add("stagedChanges", num(s.params_pending)).add("alerts", num(s.alerts))
        .add("automatic", num(s.automatic)).add("fuelLeft", odd ? "37" : "null")
        .add("stopWaiting", "false").add("timerSlot", odd ? "3" : "null")
        .add("runEndUtc", odd ? "1768199400" : "null")
        .add("runId", num(s.run_id)).add("heaterLogSeq", odd ? "201" : "0")
        .add("startAtUtc", odd ? "1768195800" : "null").add("startAtMinutes", odd ? "45" : "0")
        .add("sootPercent", odd ? "42" : "null");
    char name[48];
    std::snprintf(name, sizeof(name), "state, flags 0x%02x", m);
    record(name, "state", out, n, e);
  }

  // --- State: a stop asked while the heater does not answer (SET_MODE off answered 01) ---
  {
    fk::Status s;
    s.answering = false;
    s.stop_waiting = true;
    s.mode = fk::Mode::OFF;
    s.state = fk::HeaterState::UNKNOWN;
    s.control = fk::ControlStatus::NO_REPLY;
    s.power = 45;
    s.target_c = 21.5f;
    uint8_t out[ble::STATE_SIZE];
    size_t n = ble::encode_state(s, out);
    CHECK(out[22] == 0x01 && out[0] == 0x00 && out[1] == 0 && out[9] == 0 && out[10] == 5);
    Obj e;
    e.add("heaterAnswering", "false").add("failsafeStopped", "false").add("selfTestFailed", "false")
        .add("thermostatPaused", "false").add("sootDraining", "false").add("requestedMode", "0")
        .add("heatMode", "0").add("power", "45").add("targetC", "21.5").add("roomC", "null")
        .add("roomSource", num(int(s.room_source))).add("heaterState", "0").add("controllerStatus", "5")
        .add("fault", "0").add("primeSecondsLeft", "0").add("failsafeSecondsLeft", "null").add("runSource", "0")
        .add("stagedChanges", "0").add("alerts", "0").add("automatic", num(s.automatic)).add("fuelLeft", "null")
        .add("stopWaiting", "true").add("timerSlot", "null").add("runEndUtc", "null").add("runId", "0")
        .add("heaterLogSeq", "0").add("startAtUtc", "null").add("startAtMinutes", "0")
        .add("sootPercent", "null");
    record("state, a stop waits for the heater", "state", out, n, e);
  }

  // --- State: a heat run the thermostat holds off, the heater off (state 9, flags bit 6), room source 5 ---
  {
    fk::Status s;
    s.answering = true;
    s.mode = fk::Mode::HEAT;
    s.heat_mode = fk::HeatMode::TEMPERATURE;
    s.state = fk::HeaterState::PAUSED;
    s.control = fk::ControlStatus::IDLE;
    s.thermo_paused = true;
    s.room_source = fk::RoomSource::WEB_API;
    s.heat_source = fk::Source::PHONE;
    s.power = 45;
    s.target_c = 21.5f;
    s.run_id = 0x00010002u;
    uint8_t out[ble::STATE_SIZE];
    size_t n = ble::encode_state(s, out);
    CHECK(out[0] == 0x41 && out[9] == 9);
    Obj e;
    e.add("heaterAnswering", "true").add("failsafeStopped", "false").add("selfTestFailed", "false")
        .add("thermostatPaused", "true").add("sootDraining", "false").add("requestedMode", "1")
        .add("heatMode", "1").add("power", "45").add("targetC", "21.5").add("roomC", "null")
        .add("roomSource", num(int(s.room_source))).add("heaterState", "9").add("controllerStatus", "0")
        .add("fault", "0").add("primeSecondsLeft", "0").add("failsafeSecondsLeft", "null").add("runSource", num(int(fk::Source::PHONE)))
        .add("stagedChanges", "0").add("alerts", "0").add("automatic", num(s.automatic)).add("fuelLeft", "null")
        .add("stopWaiting", "false").add("timerSlot", "null").add("runEndUtc", "null").add("runId", num(s.run_id))
        .add("heaterLogSeq", "0").add("startAtUtc", "null").add("startAtMinutes", "0")
        .add("sootPercent", "null");
    record("state, a thermostat pause (heater state 9)", "state", out, n, e);
  }

  // --- State: a check up runs (requested mode 4), the heater in fan only, no run ---
  {
    fk::Status s;
    s.answering = true;
    s.mode = fk::Mode::CHECKUP;
    s.state = fk::HeaterState::FAN_ONLY;
    s.control = fk::ControlStatus::RUNNING;
    s.run_source = fk::Source::PHONE;  // the session's: State's run source is the heat run's
    s.power = 45;
    s.target_c = 21.5f;
    uint8_t out[ble::STATE_SIZE];
    size_t n = ble::encode_state(s, out);
    Obj e;
    e.add("heaterAnswering", "true").add("failsafeStopped", "false").add("selfTestFailed", "false")
        .add("thermostatPaused", "false").add("sootDraining", "false").add("requestedMode", "4")
        .add("heatMode", num(int(s.heat_mode))).add("power", "45").add("targetC", "21.5").add("roomC", "null")
        .add("roomSource", num(int(s.room_source))).add("heaterState", num(int(fk::HeaterState::FAN_ONLY)))
        .add("controllerStatus", num(int(fk::ControlStatus::RUNNING)))
        .add("fault", "0").add("primeSecondsLeft", "0").add("failsafeSecondsLeft", "null").add("runSource", "0")
        .add("stagedChanges", "0").add("alerts", "0").add("automatic", num(s.automatic)).add("fuelLeft", "null")
        .add("stopWaiting", "false").add("timerSlot", "null").add("runEndUtc", "null").add("runId", "0")
        .add("heaterLogSeq", "0").add("startAtUtc", "null").add("startAtMinutes", "0")
        .add("sootPercent", "null");
    record("state, a check up (requested mode 4)", "state", out, n, e);
  }

  // --- Telemetry ---
  {
    fk::Status s;
    s.heat_exchanger_c = 187.26f;
    s.supply_v = 12.34f;
    s.fan_rpm = 3412.0f;
    s.pump_hz = 2.8f;
    s.glow_w = 76.4f;
    s.glow_target_w = 90.0f;
    s.power_pct = 55.4f;
    s.fault_reason = 8;
    s.intake_c = -12.0f;
    s.co_ppm = 3.0f;
    s.altitude_m = 1712.4f;
    s.run_time_s = 123456.7f;
    s.fan_v = 7.856f;
    s.glow_v = 9.5f;
    s.glow_a = 8.04f;
    s.pressure_hpa = 1013.27f;
    s.co_state = 3;  // ok
    s.run_s = 8040;  // this run: 2 h 14 min
    s.room_wired_c = 19.4f;
    s.room_ha_c = 21.06f;
    s.room_bt_c = -4.5f;
    s.room_web_c = 20.5f;
    s.altitude_trim_pct = -17;
    s.fuel_trim_pct = -12;
    s.altitude_smoothed_m = 1705.6f;
    s.target_pct = 55;  // at the target power on the fan, with the fuel trimmed 12 % (OVH-15)
    s.power_reason = 8;
    s.overheat_trim_pct = 12;
    s.board_temp_c = 41.26f;
    s.power_parts = {fk::PowerParts::SUM, 52, 5, -3, 53};
    uint8_t out[ble::TELEMETRY_SIZE];
    size_t n = ble::encode_telemetry(s, out);
    CHECK_EQ(n, 59);
    Obj e;
    e.add("exchangerC", "187.3").add("supplyV", "12.34").add("fanRpm", "3412").add("pumpHz", "2.8")
        .add("glowW", "76").add("powerPercent", "55").add("faultReason", "8").add("intakeC", "-12")
        .add("coPpm", "3").add("altitudeM", "1712").add("runningSeconds", "123456").add("fanV", "7.86")
        .add("glowV", "9.5").add("glowA", "8.04").add("pressureHpa", "1013.3").add("coState", "3")
        .add("runSeconds", "8040").add("roomWiredC", "19.4").add("roomHomeAssistantC", "21.1")
        .add("roomBluetoothC", "-4.5").add("altitudeTrimPercent", "-17").add("fuelTrimPercent", "-12")
        .add("altitudeSmoothedM", "1706").add("targetPercent", "55").add("powerReason", "8")
        .add("overheatTrimPercent", "12").add("boardC", "41.3").add("glowTargetW", "90");
    Obj old = e;
    // What the thermostat's power is made of: a shorter record has none, code 0 has a code only.
    auto parts = [](Obj &o, const char *code, const char *asked, const char *min, const char *room, const char *boost) {
      o.add("thermostatPowerCode", code).add("askedPercent", asked).add("minPartPercent", min);
      o.add("roomPartPercent", room).add("boostPartPercent", boost);
    };
    e.add("roomWebApiC", "20.5");
    Obj bench = e, fallback = e;
    parts(e, "1", "52", "5", "-3", "53");
    record("telemetry, every value", "telemetry", out, n, e);
    parts(bench, "null", "null", "null", "null", "null");
    record("telemetry, 54 bytes (no thermostat power parts)", "telemetry", out, 54, bench);
    s.power_parts = {fk::PowerParts::NO_ROOM, 52, 0, 0, 0};
    ble::encode_telemetry(s, out);
    parts(fallback, "4", "52", "0", "0", "0");
    record("telemetry, thermostat with no room temperature", "telemetry", out, n, fallback);
    // Firmware 1.0.0 to 1.0.3 sends the first 52 bytes: no reading from the HTTP API.
    old.add("roomWebApiC", "null");
    parts(old, "null", "null", "null", "null", "null");
    record("telemetry, 52 bytes (firmware before 1.0.4)", "telemetry", out, 52, old);

    fk::Status u;  // everything unknown
    n = ble::encode_telemetry(u, out);
    Obj z;
    z.add("exchangerC", "null").add("supplyV", "null").add("fanRpm", "null").add("pumpHz", "null")
        .add("glowW", "null").add("powerPercent", "null").add("faultReason", "0").add("intakeC", "null")
        .add("coPpm", "null").add("altitudeM", "null").add("runningSeconds", "null").add("fanV", "null")
        .add("glowV", "null").add("glowA", "null").add("pressureHpa", "null").add("coState", "0")
        .add("runSeconds", "0").add("roomWiredC", "null").add("roomHomeAssistantC", "null")
        .add("roomBluetoothC", "null").add("altitudeTrimPercent", "null").add("fuelTrimPercent", "0")
        .add("altitudeSmoothedM", "null").add("targetPercent", "0").add("powerReason", "0")
        .add("overheatTrimPercent", "0").add("boardC", "null").add("glowTargetW", "null")
        .add("roomWebApiC", "null");
    parts(z, "0", "null", "null", "null", "null");
    record("telemetry, everything unknown", "telemetry", out, n, z);
  }

  // --- Results ---
  {
    Rig r;  // the heater is not answering: a start is refused with the backend's reason
    r.h.st.answering = false;
    Bytes refusal = r.run({7, ble::op::SET_MODE, 1});
    CHECK(refusal[2] == uint8_t(fk::Result::NO_REPLY));
    r.h.st.answering = true;
    Obj e = result_expect(refusal);
    e.add("text", q(std::string((const char *) refusal.data() + 3, refusal.size() - 3)));
    record("result, refusal (no reply)", "result", refusal.data(), refusal.size(), e);

    // An opcode nobody uses is refused as unknown.
    Bytes unknown = r.run({8, 0x05, 1});
    CHECK(unknown[2] == uint8_t(fk::Result::UNKNOWN_OPCODE));
    Obj e1 = result_expect(unknown);
    e1.add("text", q(std::string((const char *) unknown.data() + 3, unknown.size() - 3)));
    record("result, unknown opcode (05)", "result", unknown.data(), unknown.size(), e1);

    struct P {
      uint16_t id;
      uint8_t flags;
      fk::Unit unit;
      uint8_t decimals;
      int32_t min, max, step;
      const char *name;
      fk::ParamGroup group;
      fk::ParamLevel level;
      int32_t def;  // with flag bit 3 (default known)
    };
    using G = fk::ParamGroup;
    using L = fk::ParamLevel;
    const P ps[] = {
        {0x0105, fk::pflag::NEEDS_OFF, fk::Unit::CELSIUS, 1, -150, 2500, 5, "Start temperature", G::START_UP,
         L::ADVANCED, 0},
        {0x0201, uint8_t(fk::pflag::READ_ONLY | fk::pflag::BOARD), fk::Unit::CELSIUS_DIFFERENCE, 1, 0, 100, 5,
         "Thermostat band", G::THERMOSTAT, L::BASIC, 0},
        {0x0302, fk::pflag::BOARD, fk::Unit::SECONDS, 0, 0, 3600, 10, "Delay", G::SHUT_DOWN, L::EXPERT, 0},
        {0x0403, fk::pflag::READ_ONLY, fk::Unit::RPM, 0, 0, 6000, 1, "Fan speed", G::FAN, L::ADVANCED, 0},
        {0x0504, uint8_t(fk::pflag::NEEDS_OFF | fk::pflag::DEFAULT_KNOWN), fk::Unit::PERCENT_90W, 0, 45, 100, 1,
         "Glow plug power", G::GLOW_PLUG, L::ADVANCED, 100},
    };
    for (const P &p : ps) {
      r.h.params.push_back({});
      FakeHeater::Param &hp = r.h.params.back();
      hp.info.id = p.id;
      hp.info.flags = p.flags;
      hp.info.unit = p.unit;
      hp.info.decimals = p.decimals;
      hp.info.min = p.min;
      hp.info.max = p.max;
      hp.info.step = p.step;
      hp.info.name = p.name;
      hp.info.group = p.group;
      hp.info.level = p.level;
      hp.info.def = p.def;
    }
    r.h.params[0].help = "Shell temperature at which the start counts as done. Higher waits longer.";
    for (uint8_t i = 0; i < 5; i++) {
      const P &p = ps[i];
      const bool def = (p.flags & fk::pflag::DEFAULT_KNOWN) != 0;
      Bytes d = r.run({uint8_t(9 + i), ble::op::PARAM_DESCRIBE, i});
      CHECK(d[2] == 0);
      Obj pd;
      pd.add("index", num(i)).add("count", num(d[4])).add("id", num(p.id))
          .add("needsHeaterOff", (p.flags & fk::pflag::NEEDS_OFF) ? "true" : "false")
          .add("boardSetting", (p.flags & fk::pflag::BOARD) ? "true" : "false")
          .add("readOnly", (p.flags & fk::pflag::READ_ONLY) ? "true" : "false")
          .add("unit", num(int(p.unit))).add("decimals", num(p.decimals)).add("group", num(int(p.group)))
          .add("level", num(int(p.level))).add("min", num(p.min)).add("max", num(p.max)).add("step", num(p.step))
          .add("defaultKnown", def ? "true" : "false").add("default", def ? num(p.def) : "null")
          .add("name", q(p.name));
      Obj e2 = result_expect(d);
      e2.add("paramDescription", pd.str());
      static const char *const names[5] = {
          "result, PARAM_DESCRIBE flags 0x01 (needs heater off; start-up, advanced)",
          "result, PARAM_DESCRIBE flags 0x06 (read only, board setting; unit 10, thermostat, basic)",
          "result, PARAM_DESCRIBE flags 0x02 (board setting; shut-down, expert)",
          "result, PARAM_DESCRIBE flags 0x04 (read only; fan, advanced)",
          "result, PARAM_DESCRIBE flags 0x09 (needs heater off, default known 100; unit 15, glow plug, advanced)"};
      record(names[i], "result", d.data(), d.size(), e2);
    }

    // PARAM_DESCRIBE_ID: the same answer, found by id (0x0302, index 2).
    {
      Bytes d = r.run({13, ble::op::PARAM_DESCRIBE_ID, 0x02, 0x03});
      CHECK(d[2] == 0 && d[3] == 2);
      const P &p = ps[2];
      Obj pd;
      pd.add("index", "2").add("count", num(d[4])).add("id", num(p.id)).add("needsHeaterOff", "false")
          .add("boardSetting", "true").add("readOnly", "false").add("unit", num(int(p.unit)))
          .add("decimals", num(p.decimals)).add("group", num(int(p.group))).add("level", num(int(p.level)))
          .add("min", num(p.min)).add("max", num(p.max)).add("step", num(p.step))
          .add("defaultKnown", "false").add("default", "null").add("name", q(p.name));
      Obj e2 = result_expect(d);
      e2.add("paramDescription", pd.str());
      record("result, PARAM_DESCRIBE_ID 0x0302", "result", d.data(), d.size(), e2);
    }

    // PARAM_GROUP: the first group and the fourth, by name.
    for (uint8_t gi : {uint8_t(0), uint8_t(3)}) {
      Bytes g = r.run({uint8_t(20 + gi), ble::op::PARAM_GROUP, gi});
      CHECK(g[2] == 0);
      const uint8_t *p = g.data() + 3;
      const std::string name((const char *) p + 3, g.size() - 3 - 3);
      Obj pg;
      pg.add("index", num(p[0])).add("count", num(p[1])).add("group", num(p[2])).add("name", q(name));
      Obj e4 = result_expect(g);
      e4.add("paramGroup", pg.str());
      record(gi == 0 ? "result, PARAM_GROUP 0" : "result, PARAM_GROUP 3", "result", g.data(), g.size(), e4);
    }

    // PARAM_HELP: a heater parameter's description, and a board setting's.
    for (uint16_t id : {uint16_t(0x0105), uint16_t(fk::T_CYCLE)}) {
      Bytes hb = r.run({30, ble::op::PARAM_HELP, uint8_t(id), uint8_t(id >> 8)});
      CHECK(hb[2] == 0);
      Obj ph;
      ph.add("id", num(id)).add("text", q(std::string((const char *) hb.data() + 5, hb.size() - 5)));
      Obj e5 = result_expect(hb);
      e5.add("paramHelp", ph.str());
      record(id == 0x0105 ? "result, PARAM_HELP (heater parameter)" : "result, PARAM_HELP (board setting)", "result",
             hb.data(), hb.size(), e5);
    }

    r.link.slot = 2;  // the phone's key slot
    Bytes k = r.run({4, ble::op::WIFI_KEY});
    CHECK(k.size() == 3 + 49 && k[2] == 0 && k[3 + 48] == 2);
    Obj kk;
    kk.add("id", q(hex(k.data() + 3, 16))).add("secret", q(hex(k.data() + 19, 32))).add("slot", "2");
    Obj e3 = result_expect(k);
    e3.add("wifiKey", kk.str());
    record("result, WIFI_KEY", "result", k.data(), k.size(), e3);
  }

  // --- Event 05: Wi-Fi changed ---
  {
    fk::WifiStatus ws;
    ws.state = fk::WifiState::CONNECTED;
    ws.ip[0] = 192, ws.ip[1] = 168, ws.ip[2] = 1, ws.ip[3] = 20;
    std::strcpy(ws.ssid, "Home");
    uint8_t out[ble::RESULT_MAX];
    size_t n = ble::encode_wifi_event(&ws, nullptr, out, sizeof(out));
    Bytes b(out, out + n);
    Obj ch;
    ch.add("ok", "true").add("address", q("192.168.1.20")).add("ssid", q("Home"));
    Obj e = result_expect(b);
    e.add("wifiChanged", ch.str());
    record("event 05, Wi-Fi connected", "result", out, n, e);

    n = ble::encode_wifi_event(nullptr, "wrong password", out, sizeof(out));
    Bytes f(out, out + n);
    Obj ch2;
    ch2.add("ok", "false").add("reason", q("wrong password"));
    Obj e2 = result_expect(f);
    e2.add("wifiChanged", ch2.str());
    record("event 05, Wi-Fi failed", "result", out, n, e2);
  }

  // --- clock, meters, timers, thermometers, event 08 ---
  {
    Rig r;
    const uint32_t utc = 1768194000u;  // 2026-01-12 05:00 UTC, a Monday
    const char *tz = "CET-1CEST,M3.5.0,M10.5.0/3";
    // TIME_ZONE_SET sets the board's zone: the POSIX string and its IANA name. CLOCK_SET sets only the time.
    Bytes zs = {38, ble::op::TIME_ZONE_SET, uint8_t(std::strlen(tz))};
    zs.insert(zs.end(), tz, tz + std::strlen(tz));
    const char *iana = "Europe/Berlin";
    zs.push_back(uint8_t(std::strlen(iana)));
    zs.insert(zs.end(), iana, iana + std::strlen(iana));
    Obj zc;
    zc.add("requestId", num(zs[0])).add("opcode", num(zs[1])).add("args", q(hex(zs.data() + 2, zs.size() - 2)));
    record("command TIME_ZONE_SET Europe/Berlin", "command", zs.data(), zs.size(), zc);
    CHECK(r.run(zs)[2] == 0);
    Bytes cs = {39, ble::op::CLOCK_SET, uint8_t(utc), uint8_t(utc >> 8), uint8_t(utc >> 16), uint8_t(utc >> 24)};
    Obj cc;
    cc.add("requestId", num(cs[0])).add("opcode", num(cs[1])).add("args", q(hex(cs.data() + 2, cs.size() - 2)));
    record("command CLOCK_SET 1768194000", "command", cs.data(), cs.size(), cc);
    CHECK(r.run(cs)[2] == 0);
    Bytes g = r.run({40, ble::op::CLOCK_GET});
    CHECK(g[2] == 0);
    Obj ck;
    ck.add("utc", num(utc)).add("source", "1").add("trusted", "true").add("zoneSet", "true")
        .add("offsetNowS", "3600").add("nextTransitionUtc", "1774746000").add("offsetAfterS", "7200")
        .add("timeZone", q(tz)).add("zoneName", q(iana));
    Obj e = result_expect(g);
    e.add("clock", ck.str());
    record("result, CLOCK_GET", "result", g.data(), g.size(), e);
    {
      // After a power cut, no Wi-Fi and no phone yet: the saved time, an estimate; no zone set.
      Rig cut;
      cut.a.restore_estimated(1768190000u, 0);
      Bytes ge = cut.run({41, ble::op::CLOCK_GET});
      CHECK(ge[2] == 0 && ge[8] == 0x00);
      Obj ce;
      ce.add("utc", "1768190000").add("source", "4").add("trusted", "false").add("zoneSet", "false")
          .add("offsetNowS", "0").add("nextTransitionUtc", "0").add("offsetAfterS", "0").add("timeZone", q(""))
          .add("zoneName", q(""));
      Obj ee = result_expect(ge);
      ee.add("clock", ce.str());
      record("result, CLOCK_GET estimated after a power cut, no zone", "result", ge.data(), ge.size(), ee);
    }

    fk::FuelMeter m;  // an hour at 2 Hz today and half an hour yesterday, 22 mL / 1000 strokes, glow plug 90 s
    const int32_t today = int32_t((utc + 3600) / 86400);
    for (int i = 0; i < 1800; i++)
      m.add(1.0f, 2.0f, 0.022f, true, false, utc - 86400 + uint32_t(i), today - 1);
    m.new_run();
    for (int i = 0; i < 3600; i++)
      m.add(1.0f, 2.0f, 0.022f, true, i < 90, utc - 3600 + uint32_t(i), today);
    r.a.load_meter(m.saved());
    Bytes mt = r.run({41, ble::op::METERS});
    CHECK(mt.size() == 3 + 92);
    auto u32_at = [&](int i) {
      const uint8_t *p = mt.data() + 3 + 4 * i;
      return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
    };
    auto val = [&](int i) { return u32_at(i) == 0xFFFFFFFFu ? std::string("null") : num(u32_at(i)); };
    static const char *const KEYS[9] = {"runFuelMl",  "runBurnS",  "runGlowS",  "monthFuelMl", "monthBurnS",
                                        "lifeFuelMl", "lifeBurnS", "lifeGlowS", "tankUsedMl"};
    Obj mo;
    for (int i = 0; i < 9; i++)
      mo.add(KEYS[i], val(i));
    std::string days = "[";
    for (int d = 0; d < 7; d++) {
      Obj dd;
      dd.add("fuelMl", val(9 + 2 * d)).add("burnS", val(10 + 2 * d));
      days += (d ? ", " : "") + dd.str();
    }
    mo.add("days", days + "]");
    Obj e1 = result_expect(mt);
    e1.add("meters", mo.str());
    record("result, METERS (an hour today, half an hour yesterday)", "result", mt.data(), mt.size(), e1);
    {  // METERS before the board knows the time: the 30 days and each day unknown
      Rig none;
      Bytes mn = none.run({41, ble::op::METERS});
      CHECK(mn.size() == 3 + 92 && mn[3 + 12] == 0xFF && mn[3 + 36] == 0xFF);
      Obj no;
      for (const char *k : {"runFuelMl", "runBurnS", "runGlowS"})
        no.add(k, "0");
      no.add("monthFuelMl", "null").add("monthBurnS", "null");
      for (const char *k : {"lifeFuelMl", "lifeBurnS", "lifeGlowS", "tankUsedMl"})
        no.add(k, "0");
      std::string nd = "[";
      for (int d = 0; d < 7; d++)
        nd += std::string(d ? ", " : "") + "{\"fuelMl\": null, \"burnS\": null}";
      no.add("days", nd + "]");
      Obj en = result_expect(mn);
      en.add("meters", no.str());
      record("result, METERS with no time", "result", mn.data(), mn.size(), en);
    }

    {  // START_AT_GET: heat to 21.5 °C until turned off, at 06:10 UTC; then none
      const uint32_t at = utc + 600;
      CHECK(r.a.start_at(at, fk::Automation::RunSpec{0, 1, 1, 0, 215}).accepted());
      Bytes sg = r.run({44, ble::op::START_AT_GET});
      CHECK(sg.size() == 3 + ble::START_AT_SIZE);
      Obj so;
      so.add("startUtc", num(at)).add("minutes", "0").add("mode", "1").add("heatMode", "1").add("power", "0")
          .add("target", "21.5");
      Obj es = result_expect(sg);
      es.add("startAt", so.str());
      record("result, START_AT_GET heat to 21.5 °C until turned off", "result", sg.data(), sg.size(), es);
      CHECK(r.a.start_at(0, fk::Automation::RunSpec{}).accepted());
      Bytes s0 = r.run({45, ble::op::START_AT_GET});
      Obj z;
      z.add("startUtc", "null").add("minutes", "0").add("mode", "0").add("heatMode", "0").add("power", "0")
          .add("target", "0");
      Obj e0 = result_expect(s0);
      e0.add("startAt", z.str());
      record("result, START_AT_GET with none", "result", s0.data(), s0.size(), e0);
    }

    {  // CHECKUP_STATUS before any check up, then at the pump with the fan slow at Fan max
      Bytes c0 = r.run({46, ble::op::CHECKUP_STATUS});
      CHECK(c0.size() == 3 + fk::Checkup::STATUS_SIZE);
      Obj k0;
      k0.add("step", "0").add("why", "0").add("code", "0").add("verdicts", "[0, 0, 0, 0, 0]")
          .add("selfTestFailed", "0").add("fanMinAsked", "null").add("fanMinRpm", "null")
          .add("fanMaxAsked", "null").add("fanMaxRpm", "null").add("fanMaxA", "null").add("plugMohm", "null")
          .add("plugA", "null").add("plugV", "null").add("plugType", "0").add("plugWarning", "false")
          .add("exchangerC", "null").add("boardC", "null").add("strokePeakMa", "null").add("supplyMinV", "null")
          .add("pumpLineMa", "null").add("fanLinePct", "10");
      Obj e0 = result_expect(c0);
      e0.add("checkupStatus", k0.str());
      record("result, CHECKUP_STATUS before any check up", "result", c0.data(), c0.size(), e0);

      CHECK(r.a.checkup().start(fk::Source::PHONE).accepted());
      fk::CheckupReading &k = r.h.ck;
      k.step = k.at = fk::Checkup::PUMP;
      k.self_test_failed = 0, k.plug_verdict = 0, k.plug_type = 12, k.strokes = 0;
      k.fan_min_target = 1500, k.fan_min_rpm = 1480, k.fan_max_target = 4500, k.fan_max_rpm = 3800, k.fan_max_ca = 152;
      k.plug_mohm = 620, k.glow_ca = 1890, k.glow_cv = 1172, k.hx_c10 = -35, k.board_c10 = 120;
      k.stroke_ma = 0xFFFF, k.rise_ma = 300, k.supply_min_cv = 1188;
      r.h.has_ck = true;
      r.a.checkup().tick();
      Bytes c1 = r.run({47, ble::op::CHECKUP_STATUS});
      Obj k1;
      k1.add("step", "5").add("why", "0").add("code", "0").add("verdicts", "[1, 2, 1, 1, 0]")
          .add("selfTestFailed", "0").add("fanMinAsked", "1500").add("fanMinRpm", "1480")
          .add("fanMaxAsked", "4500").add("fanMaxRpm", "3800").add("fanMaxA", "1.52").add("plugMohm", "620")
          .add("plugA", "18.9").add("plugV", "11.72").add("plugType", "1").add("plugWarning", "false")
          .add("exchangerC", "-3.5").add("boardC", "12").add("strokePeakMa", "null").add("supplyMinV", "11.88")
          .add("pumpLineMa", "300").add("fanLinePct", "10");
      Obj e1 = result_expect(c1);
      e1.add("checkupStatus", k1.str());
      record("result, CHECKUP_STATUS at the pump (fan slow at Fan max, 12 V plug)", "result", c1.data(), c1.size(), e1);
      CHECK(r.c.set_mode(fk::Mode::OFF, fk::Source::PHONE).accepted());
      r.h.has_ck = false;
    }

    {  // CHECKUP_STATUS: a plug warning at the glow step, an end by a fan fault, a stop, a refusal
      auto run_to = [&](const fk::CheckupReading &k) {
        CHECK(r.a.checkup().start(fk::Source::PHONE).accepted());
        r.h.ck = k;
        r.h.has_ck = true;
        r.a.checkup().tick();
      };
      auto after = [&](uint8_t id, const char *name, Obj &k) {
        Bytes b = r.run({id, ble::op::CHECKUP_STATUS});
        CHECK(b.size() == 3 + fk::Checkup::STATUS_SIZE);
        Obj e = result_expect(b);
        e.add("checkupStatus", k.str());
        record(name, "result", b.data(), b.size(), e);
        CHECK(r.c.set_mode(fk::Mode::OFF, fk::Source::PHONE).accepted());
        r.h.has_ck = false;
      };
      fk::CheckupReading w;  // a 24 V plug on 12 V: the GLW-13 warning
      w.step = w.at = fk::Checkup::GLOW;
      w.plug_verdict = 1, w.plug_type = 24;
      w.fan_min_target = 1500, w.fan_min_rpm = 1490, w.plug_mohm = 1850, w.glow_ca = 640, w.glow_cv = 1180;
      w.hx_c10 = 150, w.board_c10 = 140, w.rise_ma = 300, w.supply_min_cv = 1190;
      run_to(w);
      Obj kw;
      kw.add("step", "3").add("why", "0").add("code", "0").add("verdicts", "[1, 0, 2, 1, 0]")
          .add("selfTestFailed", "0").add("fanMinAsked", "1500").add("fanMinRpm", "1490")
          .add("fanMaxAsked", "null").add("fanMaxRpm", "null").add("fanMaxA", "null").add("plugMohm", "1850")
          .add("plugA", "6.4").add("plugV", "11.8").add("plugType", "2").add("plugWarning", "true")
          .add("exchangerC", "15").add("boardC", "14").add("strokePeakMa", "null").add("supplyMinV", "11.9")
          .add("pumpLineMa", "300").add("fanLinePct", "10");
      after(48, "result, CHECKUP_STATUS at the glow plug with the plug warning (a 24 V plug on 12 V)", kw);

      fk::CheckupReading f;  // the fan stalls in the sweep
      f.step = fk::Checkup::ENDED, f.at = fk::Checkup::SWEEP, f.fault = uint8_t(fk::Fault::FAN);
      f.plug_verdict = 0, f.plug_type = 12;
      f.fan_min_target = 1500, f.fan_min_rpm = 1490, f.fan_max_target = 4500, f.fan_max_rpm = 600, f.fan_max_ca = 40;
      f.plug_mohm = 620, f.glow_ca = 1890, f.glow_cv = 1172, f.hx_c10 = 120, f.board_c10 = 130;
      f.rise_ma = 300, f.supply_min_cv = 1185;
      run_to(f);
      Obj kf;
      kf.add("step", "8").add("why", "2").add("code", num(int(fk::Fault::FAN))).add("verdicts", "[1, 2, 1, 1, 3]")
          .add("selfTestFailed", "0").add("fanMinAsked", "1500").add("fanMinRpm", "1490")
          .add("fanMaxAsked", "4500").add("fanMaxRpm", "600").add("fanMaxA", "0.4").add("plugMohm", "620")
          .add("plugA", "18.9").add("plugV", "11.72").add("plugType", "1").add("plugWarning", "false")
          .add("exchangerC", "12").add("boardC", "13").add("strokePeakMa", "null").add("supplyMinV", "11.85")
          .add("pumpLineMa", "300").add("fanLinePct", "10");
      after(49, "result, CHECKUP_STATUS ended by a fan fault in the sweep", kf);

      fk::CheckupReading t;  // stopped (SET_MODE off) at the fan
      t.step = fk::Checkup::ENDED, t.at = fk::Checkup::FAN;
      t.hx_c10 = 180, t.board_c10 = 170, t.supply_min_cv = 1201;
      run_to(t);
      Obj kt;
      kt.add("step", "8").add("why", "1").add("code", "0").add("verdicts", "[1, 3, 3, 1, 3]")
          .add("selfTestFailed", "0").add("fanMinAsked", "null").add("fanMinRpm", "null")
          .add("fanMaxAsked", "null").add("fanMaxRpm", "null").add("fanMaxA", "null").add("plugMohm", "null")
          .add("plugA", "null").add("plugV", "null").add("plugType", "0").add("plugWarning", "false")
          .add("exchangerC", "18").add("boardC", "17").add("strokePeakMa", "null").add("supplyMinV", "12.01")
          .add("pumpLineMa", "null").add("fanLinePct", "10");
      after(50, "result, CHECKUP_STATUS stopped at the fan", kt);

      CHECK(r.a.checkup().start(fk::Source::PHONE).accepted());  // the safety MCU refuses: still hot
      r.h.refuse_start(uint8_t(fk::Reason::STILL_HOT));
      Obj kr;
      kr.add("step", "8").add("why", "3").add("code", num(int(fk::Reason::STILL_HOT))).add("verdicts", "[3, 3, 3, 3, 3]")
          .add("selfTestFailed", "0").add("fanMinAsked", "null").add("fanMinRpm", "null")
          .add("fanMaxAsked", "null").add("fanMaxRpm", "null").add("fanMaxA", "null").add("plugMohm", "null")
          .add("plugA", "null").add("plugV", "null").add("plugType", "0").add("plugWarning", "false")
          .add("exchangerC", "null").add("boardC", "null").add("strokePeakMa", "null").add("supplyMinV", "null")
          .add("pumpLineMa", "null").add("fanLinePct", "10");
      after(51, "result, CHECKUP_STATUS refused by the safety MCU (still hot)", kr);
    }

    {  // EXCHANGER_MARKS: no heater marks named on this board
      Bytes xm = r.run({43, ble::op::EXCHANGER_MARKS});
      CHECK(xm.size() == 3 + ble::EXCHANGER_MARKS_SIZE);
      Obj xo;
      xo.add("hardwareCutoff", "false").add("cooldownEndC", "null").add("glowOffC", "null")
          .add("sootFloorC", "135").add("burnoffC", "200").add("derateC", "null").add("overheatStopC", "null");
      Obj xe = result_expect(xm);
      xe.add("exchangerMarks", xo.str());
      record("result, EXCHANGER_MARKS (board marks only)", "result", xm.data(), xm.size(), xe);
    }

    {  // GAUGE_MARKS: a heater with pump and fan settings, the fan's limit the top of its max's range
      const size_t before = r.h.params.size();
      auto add = [&r](uint16_t id, fk::Unit unit, uint8_t dec, int32_t lo, int32_t hi, int32_t v) {
        r.h.params.push_back({{id, 0, unit, dec, lo, hi, 1, "x"}, {true, false, v, 0}});
      };
      add(0x80, fk::Unit::HERTZ, 1, 5, 30, 12);
      add(0x81, fk::Unit::HERTZ, 1, 20, 60, 43);
      add(9, fk::Unit::HERTZ, 1, 20, 60, 55);
      add(0x82, fk::Unit::RPM, 0, 1000, 3000, 1450);
      add(0x83, fk::Unit::RPM, 0, 3000, 5000, 4800);
      r.c.set_gauge_params({0x80, 0x81, 9, 0x82, 0x83, 0, 0, 0});
      Bytes gm = r.run({44, ble::op::GAUGE_MARKS});
      CHECK(gm.size() == 3 + ble::GAUGE_MARKS_SIZE);
      Obj go;
      go.add("pumpMinHz", "1.2").add("pumpMaxHz", "4.3").add("pumpLimitHz", "5.5").add("fanMinRpm", "1450")
          .add("fanMaxRpm", "4800").add("fanLimitRpm", "5000").add("fanOnlyMinRpm", "null")
          .add("fanOnlyMaxRpm", "null");
      Obj ge = result_expect(gm);
      ge.add("gaugeMarks", go.str());
      record("result, GAUGE_MARKS (pump and fan settings, fan limit from its range)", "result", gm.data(), gm.size(),
             ge);
      r.c.set_gauge_params({});
      r.h.params.resize(before);
    }

    fk::TimerSpec t;  // weekdays 06:30, 90 min, temperature 21.5 C
    t.flags = fk::TimerSpec::ENABLED;
    t.days = 0x1F;
    t.start_min = 390;
    t.duration_min = 90;
    t.mode = 1;
    t.heat_mode = 1;
    t.power = 50;
    t.target_x10 = 215;
    CHECK(r.a.timer_set(2, t).accepted());
    fk::TimerSpec o;  // a one-off: fan only at 40 % for 20 min
    o.flags = fk::TimerSpec::ENABLED | fk::TimerSpec::ONE_OFF;
    o.once_utc = utc + 86400;
    o.duration_min = 20;
    o.mode = 2;
    o.power = 40;
    CHECK(r.a.timer_set(5, o).accepted());
    for (uint8_t slot : {uint8_t(2), uint8_t(5), uint8_t(0)}) {
      Bytes tg = r.run({42, ble::op::TIMER_GET, slot});
      CHECK(tg[2] == 0);
      fk::TimerSpec x;
      r.a.timer_get(slot, x);
      Obj to;
      to.add("slot", num(slot)).add("slots", "8").add("enabled", x.enabled() ? "true" : "false")
          .add("oneOff", x.one_off() ? "true" : "false").add("days", num(x.days)).add("startMinute", num(x.start_min))
          .add("onceUtc", num(x.once_utc)).add("durationMinutes", num(x.duration_min)).add("mode", num(x.mode))
          .add("heatMode", num(x.heat_mode)).add("power", num(x.power));
      char tc[16];
      std::snprintf(tc, sizeof(tc), "%g", x.target_x10 / 10.0);
      to.add("targetC", tc);
      Obj e2 = result_expect(tg);
      e2.add("timer", to.str());
      record(slot == 2 ? "result, TIMER_GET (weekdays 06:30)" : slot == 5 ? "result, TIMER_GET (one-off, fan only)"
                                                                          : "result, TIMER_GET (empty slot)",
             "result", tg.data(), tg.size(), e2);
    }

    r.c.tick(1000, false);
    r.run({43, ble::op::SENSOR_SCAN, 30});
    const uint8_t addr[6] = {0xC0, 0xFF, 0xEE, 0x12, 0x34, 0x56};
    fk::ThermoReading rd;
    rd.kind = fk::ThermoKind::XIAOMI_CUSTOM;
    rd.temperature_c = -4.2f;
    rd.humidity_pct = 71.0f;
    rd.battery_pct = 93;
    r.a.sensors().advert(addr, -67, "ATC_123456", rd, 1000);
    Bytes sf = r.run({44, ble::op::SENSOR_FOUND, 0});
    CHECK(sf[2] == 0);
    Obj so;
    so.add("index", "0").add("count", "1").add("scanning", "true").add("chosen", "false")
        .add("address", q("C0:FF:EE:12:34:56")).add("kind", "2").add("rssi", "-67").add("temperatureC", "-4.2")
        .add("humidity", "71").add("battery", "93").add("name", q("ATC_123456"));
    Obj e3 = result_expect(sf);
    e3.add("sensorFound", so.str());
    record("result, SENSOR_FOUND", "result", sf.data(), sf.size(), e3);
    r.a.sensor_use(addr, fk::ThermoKind::XIAOMI_CUSTOM);
    Bytes ss = r.run({45, ble::op::SENSOR_STATUS});
    CHECK(ss[2] == 0);
    Obj sto;
    sto.add("address", q("C0:FF:EE:12:34:56")).add("kind", "2").add("rssi", "-67").add("temperatureC", "-4.2")
        .add("humidity", "71").add("battery", "93").add("ageSeconds", "0");
    Obj e4 = result_expect(ss);
    e4.add("sensorStatus", sto.str());
    record("result, SENSOR_STATUS", "result", ss.data(), ss.size(), e4);
    {  // SENSOR_DETAILS: the chosen Xiaomi (custom firmware) has a name and no model code
      Bytes sd = r.run({46, ble::op::SENSOR_DETAILS});
      CHECK(sd[2] == 0 && sd.size() == 3 + 9 + 10 + 1);
      Obj sdo;
      sdo.add("address", q("C0:FF:EE:12:34:56")).add("kind", "2").add("model", "null").add("name", q("ATC_123456"))
          .add("modelName", q(""));
      Obj e6 = result_expect(sd);
      e6.add("sensorDetails", sdo.str());
      record("result, SENSOR_DETAILS (a Xiaomi, no model code)", "result", sd.data(), sd.size(), e6);
    }
    {  // ...and a SwitchBot Outdoor Meter: model 'w' (0x77)
      Rig sw;
      const uint8_t service[] = {0x77, 0x00, 0x64};
      const uint8_t maker[] = {0x69, 0x09, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x8b, 0x03, 0x05, 0x99, 0x32, 0x00};
      fk::ThermoReading swr;
      CHECK(fk::parse_switchbot_meter(service, sizeof(service), maker, sizeof(maker), swr));
      const uint8_t swa[6] = {0xD4, 0x12, 0x34, 0x56, 0x78, 0x9A};
      sw.a.sensors().scan(10, 1000);
      sw.a.sensors().advert(swa, -58, "WoIOSensor", swr, 1000);
      sw.a.sensor_use(swa, fk::ThermoKind::SWITCHBOT);
      Bytes sd = sw.run({47, ble::op::SENSOR_DETAILS});
      CHECK(sd[2] == 0 && sd[3 + 7] == 0x77 && sd.size() == 3 + 9 + 10 + 1 + 13);
      Obj sdo;
      sdo.add("address", q("D4:12:34:56:78:9A")).add("kind", num(int(fk::ThermoKind::SWITCHBOT))).add("model", "119")
          .add("name", q("WoIOSensor")).add("modelName", q("Outdoor Meter"));
      Obj e7 = result_expect(sd);
      e7.add("sensorDetails", sdo.str());
      record("result, SENSOR_DETAILS (a SwitchBot Outdoor Meter)", "result", sd.data(), sd.size(), e7);
    }

    uint8_t out[ble::RESULT_MAX];
    size_t n = ble::encode_event(fk::Event::ALERT, fk::Result::OK, 0, "fuel low: about 14 % left", out, sizeof(out));
    CHECK(n == 3 + 1 + 25 && out[4] == 'f');
    Bytes ev(out, out + n);
    Obj al;
    al.add("bit", "0").add("text", q("fuel low: about 14 % left"));
    Obj e5 = result_expect(ev);
    e5.add("alert", al.str());
    record("event 08, alert (fuel low)", "result", out, n, e5);

    // Event 0A: the safety MCU refused a start; u8 why, then the text.
    n = ble::encode_event(fk::Event::START_REFUSED, fk::Result::REFUSED, 25,
                          "the heater is still hot: it must cool down first", out, sizeof(out));
    CHECK(n == 3 + 1 + 48 && out[2] == 0x2F && out[3] == 25);
    Bytes ev0a(out, out + n);
    Obj sr;
    sr.add("why", "25").add("text", q("the heater is still hot: it must cool down first"));
    Obj e0a = result_expect(ev0a);
    e0a.add("startRefused", sr.str());
    record("event 0A, start refused (still hot)", "result", out, n, e0a);

    // Event 0B: the check up's step (here 3, the glow plug), no text.
    n = ble::encode_event(fk::Event::CHECKUP_STEP, fk::Result::OK, 3, "", out, sizeof(out));
    CHECK(n == 3 + 1 && out[1] == 0x0B && out[3] == 3);
    Bytes ev0b(out, out + n);
    Obj ks;
    ks.add("step", "3");
    Obj e0b = result_expect(ev0b);
    e0b.add("checkupStep", ks.str());
    record("event 0B, check up step (glow plug)", "result", out, n, e0b);

    // Event 01 with the one parameter the heater refused: u16 id, then the text.
    n = ble::encode_event(fk::Event::PARAMS_APPLIED, fk::Result::OUT_OF_RANGE, 0x0105, "Parameter 5 refused", out,
                          sizeof(out));
    CHECK(n == 3 + 2 + 19 && out[3] == 0x05 && out[4] == 0x01 && out[5] == 'P');
    Bytes ev01(out, out + n);
    Obj ap;
    ap.add("id", "261").add("text", q("Parameter 5 refused"));
    Obj e01 = result_expect(ev01);
    e01.add("applied", ap.str());
    record("event 01, a value refused (12, id)", "result", out, n, e01);
  }

  // --- event log, glow plug health ---
  {
    Rig r;
    const uint32_t utc = 1768194000u;
    r.a.log().add(fk::LogKind::BOARD_STARTED, 0, 1, 0, 0);
    r.a.log().add(fk::LogKind::RUN_STARTED, uint8_t(fk::Source::PHONE), 1, 0, utc);
    r.a.log().add(fk::LogKind::LOW_BATTERY_STOP, 0, 0, 11300, utc + 3600);
    Bytes lg = r.run({50, ble::op::LOG_READ, 2, 0, 0, 0});
    CHECK(lg[2] == 0 && lg.size() == 3 + 5 + 2 * 16);
    Obj lo;
    std::string recs = "[";
    {
      Obj a;
      a.add("seq", "2").add("utc", num(utc)).add("kind", "1").add("source", "2").add("a", "1").add("b", "0");
      Obj b;
      b.add("seq", "3").add("utc", num(utc + 3600)).add("kind", "9").add("source", "0").add("a", "0")
          .add("b", "11300");
      recs += a.str() + ", " + b.str() + "]";
    }
    lo.add("newest", "3").add("records", recs);
    Obj e = result_expect(lg);
    e.add("log", lo.str());
    record("result, LOG_READ from 2", "result", lg.data(), lg.size(), e);

    // Mode changes: fan only (18), heat out of it (a run starts, heat to temperature), fan off (2).
    Rig mr;
    mr.a.log().add(fk::LogKind::MODE_CHANGED, uint8_t(fk::Source::PHONE), 2, 0, utc);
    mr.a.log().add(fk::LogKind::RUN_STARTED, uint8_t(fk::Source::HOME_ASSISTANT), 1, 1, utc + 60);
    mr.a.log().add(fk::LogKind::MODE_CHANGED, uint8_t(fk::Source::PHONE), 2, 0, utc + 600);
    mr.a.log().add(fk::LogKind::STOP_ASKED, uint8_t(fk::Source::WIFI_APP), 2, 0, utc + 900);
    Bytes ml = mr.run({51, ble::op::LOG_READ, 1, 0, 0, 0});
    CHECK(ml[2] == 0 && ml.size() == 3 + 5 + 4 * 16);
    std::string mrecs = "[";
    const struct {
      int kind, source, a, b;
      uint32_t utc;
    } mc[] = {{18, 2, 2, 0, utc}, {1, 1, 1, 1, utc + 60}, {18, 2, 2, 0, utc + 600}, {2, 4, 2, 0, utc + 900}};
    for (int i = 0; i < 4; i++) {
      Obj o;
      o.add("seq", num(i + 1)).add("utc", num(mc[i].utc)).add("kind", num(mc[i].kind)).add("source", num(mc[i].source))
          .add("a", num(mc[i].a)).add("b", num(mc[i].b));
      mrecs += (i ? ", " : "") + o.str();
    }
    mrecs += "]";
    Obj mo;
    mo.add("newest", "4").add("records", mrecs);
    Obj me = result_expect(ml);
    me.add("log", mo.str());
    record("result, LOG_READ of mode changes (kinds 18, 1, 2)", "result", ml.data(), ml.size(), me);

    // --- setup: a run refused on a board not set up (2D), SETUP (stored, then event 09) ---
    {
      Rig su;
      su.c.load_configured(false);
      auto add = [&su](uint16_t id, fk::Unit unit, uint8_t dec, int32_t lo, int32_t hi, int32_t v) {
        su.h.params.push_back({{id, fk::pflag::NEEDS_OFF, unit, dec, lo, hi, 1, "x"}, {true, false, v, 0}});
      };
      add(0x80, fk::Unit::HERTZ, 1, 5, 30, 10);
      add(0x81, fk::Unit::HERTZ, 1, 20, 60, 40);
      add(0x82, fk::Unit::RPM, 0, 1000, 3000, 1500);
      add(0x83, fk::Unit::RPM, 0, 3000, 6000, 4000);
      su.c.set_gauge_params({0x80, 0x81, 9, 0x82, 0x83, 0, 0, 0});
      Bytes rf = su.run({55, ble::op::SET_MODE, 1});
      CHECK(rf[2] == uint8_t(fk::Result::NOT_SET_UP));
      record("result, SET_MODE refused: not set up (2D)", "result", rf.data(), rf.size(), result_expect(rf));
      // 5 kW, 12 V: fuel 1.20-4.20 Hz, fan 1450-5250 rpm, pump 22.0 mL, cut-off 11.5 V, altitude on.
      Bytes sc = {56, ble::op::SETUP, 120, 0, 0xA4, 0x01, 0xAA, 0x05, 0x82, 0x14, 220, 0, 115, 0, 1};
      Obj scc;
      scc.add("requestId", num(sc[0])).add("opcode", num(sc[1])).add("args", q(hex(sc.data() + 2, sc.size() - 2)));
      record("command SETUP (5 kW, 12 V)", "command", sc.data(), sc.size(), scc);
      // The fake heater confirms during the apply, so setup ends at once. A board answers 01, then sends event 09.
      Bytes sr2 = su.run(sc);
      CHECK(sr2[2] == 0 && su.c.configured());
      record("result, SETUP", "result", sr2.data(), sr2.size(), result_expect(sr2));
      uint8_t out[ble::RESULT_MAX];
      size_t n = ble::encode_event(fk::Event::SETUP, fk::Result::OK, 0, "", out, sizeof(out));
      Bytes ev(out, out + n);
      record("event 09, setup done", "result", out, n, result_expect(ev));
    }
    {  // HA_ROOM_SET and PUMP_SIZE_SET: the commands (their results carry no data)
      Bytes hr = {58, ble::op::HA_ROOM_SET, 26};
      const char *entity = "sensor.bedroom_temperature";
      hr.insert(hr.end(), entity, entity + 26);
      Obj hc;
      hc.add("requestId", num(hr[0])).add("opcode", num(hr[1])).add("args", q(hex(hr.data() + 2, hr.size() - 2)));
      record("command HA_ROOM_SET sensor.bedroom_temperature", "command", hr.data(), hr.size(), hc);
      Bytes ps = {59, ble::op::PUMP_SIZE_SET, 0xA0, 0x00, 1};  // 16.0 mL, a different pump: the rates follow
      Obj pc;
      pc.add("requestId", num(ps[0])).add("opcode", num(ps[1])).add("args", q(hex(ps.data() + 2, ps.size() - 2)));
      record("command PUMP_SIZE_SET 16.0 mL, a different pump", "command", ps.data(), ps.size(), pc);
    }
    {  // the low battery cut-off (11.5 V, a 12 V system's) against a 24 V supply: a start refused (2E)
      Rig mv;
      mv.h.st.supply_v = 25.1f;
      Bytes rf = mv.run({57, ble::op::SET_MODE, 1});
      CHECK(rf[2] == uint8_t(fk::Result::MISMATCH));
      record("result, SET_MODE refused: low battery cut-off mismatch (2E)", "result", rf.data(), rf.size(), result_expect(rf));
    }

    // --- the AUX wires: a record set and read back, the status ---
    {
      Rig ar;
      VectorWires hw;
      ar.x.set_hardware(&hw);
      // AUX2: a thermostat contact, dry contact, hold 0.5 s (threshold unused, 6.0 V)
      Bytes set = ar.run({60, ble::op::AUX_SET, 1, 1, 0x40, 5, 0, 60, 0, 0, 0});
      CHECK(set.size() == 3 && set[2] == 0);
      record("result, AUX_SET AUX2 thermostat contact (dry)", "result", set.data(), set.size(), result_expect(set));
      Bytes bad = ar.run({61, ble::op::AUX_SET, 0, 1, 0x40, 5, 0, 60, 0, 0, 0});
      CHECK(bad[2] == uint8_t(fk::Result::OUT_OF_RANGE));
      record("result, AUX_SET refused: a dry contact on AUX1 (12)", "result", bad.data(), bad.size(), result_expect(bad));
      Bytes get = ar.run({62, ble::op::AUX_GET, 1});
      CHECK(get.size() == 3 + 10 && get[4] == 2);
      record("result, AUX_GET AUX2 (wires 2)", "result", get.data(), get.size(), result_expect(get));
      Bytes sw = ar.run({64, ble::op::AUX_SWITCH, 0, 1});
      CHECK(sw[2] == uint8_t(fk::Result::NOT_SUPPORTED));
      record("result, AUX_SWITCH refused: AUX1 is not a switch (13)", "result", sw.data(), sw.size(), result_expect(sw));
      Bytes v1 = ar.run({65, ble::op::AUX_SET, 0, 5, 0, 0, 0, 0, 0, 0, 0});  // AUX1: a voltage reading
      CHECK(v1[2] == 0);
      ar.c.tick(1000, false);
      ar.x.tick(1000);
      Bytes st2 = ar.run({66, ble::op::AUX_STATUS});
      // wires 2; AUX1 function 5, 12.60 V; AUX2 function 1, present and dry, 0.00 V
      CHECK(st2.size() == 3 + 9 && st2[3] == 2 && st2[4] == 5 && st2[6] == 0xEC && st2[7] == 0x04 && st2[8] == 1 &&
            st2[9] == 0x09);
      record("result, AUX_STATUS: AUX1 voltage 12.60 V, AUX2 thermostat contact closed", "result", st2.data(),
             st2.size(), result_expect(st2));
    }

    // --- the soot buildup: SOOT_RESET (logged as kind 16, a = 1) ---
    {
      Rig sr;
      Bytes rs = sr.run({52, ble::op::SOOT_RESET});
      CHECK(rs.size() == 3 && rs[2] == 0);
      record("result, SOOT_RESET", "result", rs.data(), rs.size(), result_expect(rs));
      const uint32_t seq = sr.a.log().newest();
      Bytes sl = sr.run({53, ble::op::LOG_READ, uint8_t(seq), uint8_t(seq >> 8), uint8_t(seq >> 16), uint8_t(seq >> 24)});
      CHECK(sl[2] == 0 && sl.size() == 3 + 5 + 16);
      fk::LogRecord rec;
      CHECK(sr.a.log().read(seq, &rec, 1) == 1 && rec.kind == uint8_t(fk::LogKind::SOOT_CLEARED) && rec.a == 1);
      Obj so;
      Obj sa;
      sa.add("seq", num(seq)).add("utc", rec.utc == 0 ? "null" : num(rec.utc)).add("kind", "16").add("source", "0").add("a", "1").add("b", "0");
      so.add("newest", num(seq)).add("records", "[" + sa.str() + "]");
      Obj se = result_expect(sl);
      se.add("log", so.str());
      record("result, LOG_READ of a soot reset (kind 16, a = 1)", "result", sl.data(), sl.size(), se);
    }

    // --- a snapshot (LOG_DETAIL): a fading flame, its alert record carrying the reason in b ---
    {
      Rig sr;
      fk::Automation::Snapshot slots[fk::Automation::SNAPSHOTS]{};
      sr.a.use_snapshots([&](size_t i, fk::Automation::Snapshot &x) { x = slots[i]; return slots[i].check != 0; },
                        [&](size_t i, const fk::Automation::Snapshot &x) { slots[i] = x; });
      uint32_t t = 1000;
      auto tick = [&](uint32_t ms) {
        for (uint32_t end = t + ms; int32_t(end - t) > 0; t += 500) {
          sr.c.tick(t, false);
          sr.a.tick(t);
        }
      };
      CHECK(sr.c.set_mode(fk::Mode::HEAT, fk::Source::PHONE).accepted());
      sr.h.st.state = fk::HeaterState::HEATING;
      sr.h.st.pump_hz = 1.6f;
      sr.h.st.fan_rpm = 2075.0f;
      sr.h.st.heat_exchanger_c = 187.0f;
      tick(30 * 60 * 1000);
      while (!(sr.c.status().alerts & fk::alert::BURN)) {
        sr.h.st.heat_exchanger_c -= 4.0f;
        tick(10000);
      }
      const uint32_t seq = sr.a.log().newest();
      const uint8_t s0 = uint8_t(seq), s1 = uint8_t(seq >> 8), s2 = uint8_t(seq >> 16), s3 = uint8_t(seq >> 24);
      Bytes alr = sr.run({51, ble::op::LOG_READ, s0, s1, s2, s3});
      CHECK(alr[2] == 0 && alr.size() == 3 + 5 + 16 && alr[3 + 5 + 8] == uint8_t(fk::LogKind::ALERT));
      Obj ar;
      ar.add("seq", num(seq)).add("kind", "5").add("a", "2").add("b", num(fk::snap::FADE_WARNING));
      Obj ea = result_expect(alr);
      ea.add("record", ar.str());
      record("result, LOG_READ of a burn alert (b = reason 4, fading flame)", "result", alr.data(), alr.size(), ea);

      Bytes c0 = {52, ble::op::LOG_DETAIL, s0, s1, s2, s3, 0};
      Obj ce;
      ce.add("requestId", "52").add("opcode", num(ble::op::LOG_DETAIL)).add("args", q(hex(c0.data() + 2, 5)));
      record("command LOG_DETAIL, part 0", "command", c0.data(), c0.size(), ce);
      Bytes p0 = sr.run(c0);
      CHECK(p0[2] == 0 && p0.size() == 3 + 5 + ble::STATE_SIZE + sizeof(fk::Automation::Snapshot::telemetry));
      Obj d0;
      d0.add("seq", num(seq)).add("reason", num(p0[7])).add("state", q(hex(p0.data() + 8, ble::STATE_SIZE)))
          .add("telemetry", q(hex(p0.data() + 8 + ble::STATE_SIZE, sizeof(fk::Automation::Snapshot::telemetry))));
      Obj e0 = result_expect(p0);
      e0.add("snapshot", d0.str());
      record("result, LOG_DETAIL part 0 (the readings)", "result", p0.data(), p0.size(), e0);

      Bytes p1 = sr.run({53, ble::op::LOG_DETAIL, s0, s1, s2, s3, 1});
      CHECK(p1[2] == 0 && p1.size() == 3 + 40);
      const uint8_t *w = p1.data() + 3;
      std::string below = "[";
      for (int i = 0; i < w[2]; i++)
        below += (i ? ", " : "") + num(w[3 + i]);
      below += "]";
      Obj d1;
      d1.add("top", num(int16_t(w[0] | (w[1] << 8)))).add("n", num(w[2])).add("below", below)
          .add("sinceCut", num(w[33])).add("fuelRef", num(w[34])).add("airRef", num(w[35] | (w[36] << 8)))
          .add("steadyS", num(w[37] | (w[38] << 8)));
      Obj e1 = result_expect(p1);
      e1.add("window", d1.str());
      record("result, LOG_DETAIL part 1 (the burn window)", "result", p1.data(), p1.size(), e1);

      Bytes no = sr.run({54, ble::op::LOG_DETAIL, uint8_t(seq - 1), uint8_t((seq - 1) >> 8), 0, 0, 0});
      CHECK(no[2] == uint8_t(fk::Result::OUT_OF_RANGE));
      record("result, LOG_DETAIL refused 12, no readings kept", "result", no.data(), no.size(), result_expect(no));
    }

    // --- LOG_DETAIL part 2: the safety MCU's record of a failed power-up test (event 19, reason 20).
    // The record is the link codec's own bytes; the values are an open pump circuit with a supply of
    // about 13.6 V and VDDA 3.3 V.
    {
      Rig sr;
      fk::Automation::Snapshot slots[fk::Automation::SNAPSHOTS]{};
      sr.a.use_snapshots([&](size_t i, fk::Automation::Snapshot &x) { x = slots[i]; return slots[i].check != 0; },
                        [&](size_t i, const fk::Automation::Snapshot &x) { slots[i] = x; });
      uint32_t t = 1000;
      auto tick = [&](uint32_t ms) {
        for (uint32_t end = t + ms; int32_t(end - t) > 0; t += 500) {
          sr.c.tick(t, false);
          sr.a.tick(t);
        }
      };
      tick(60 * 1000);
      link_snapshot m{};
      m.kind = LINK_SNAP_POWER_UP;
      m.step = 7;  // the heartbeat running
      m.failed = 0x0010;  // pump no current
      m.lines = LINK_SNAP_OVERHEAT_N | LINK_SNAP_PUMP_HS_FLT_N | (3u << LINK_SNAP_HB_SHIFT) | LINK_SNAP_PUMP_CMD;
      m.uptime_ms = 1712;
      m.hb_ms = 412;
      const uint16_t adc[LINK_SNAP_ADC] = {3, 2, 888, 5, 4, 2050, 1980, 1075, 1489, 610};
      std::memcpy(m.adc, adc, sizeof(adc));
      m.pump_peak_ma = 12;
      m.hx_x16 = 32800;
      m.vin = 1075;
      m.stroke_ma = 0xFFFF;
      m.decay_ma = 0xFFFF;
      m.vdda_mv = 3301;
      CHECK(link_encode_snapshot(&m, sr.h.mcu_snap[1]) == fk::MCU_SNAPSHOT_SIZE);
      sr.h.mcu_snap_new[1] = true;
      sr.h.st.self_test_failed = m.failed;
      tick(2000);
      const uint32_t seq = sr.a.log().newest();
      const uint8_t s0 = uint8_t(seq), s1 = uint8_t(seq >> 8);
      Bytes p2 = sr.run({55, ble::op::LOG_DETAIL, s0, s1, 0, 0, 2});
      CHECK(p2[2] == 0 && p2.size() == 3 + fk::MCU_SNAPSHOT_SIZE);
      std::string a = "[";
      for (int i = 0; i < LINK_SNAP_ADC; i++)
        a += (i ? ", " : "") + num(m.adc[i]);
      a += "]";
      Obj d;
      d.add("kind", num(m.kind)).add("code", num(m.code)).add("why", num(m.why)).add("step", num(m.step))
          .add("failed", num(m.failed)).add("logSeq", num(m.log_seq)).add("lines", num(m.lines))
          .add("uptimeMs", num(m.uptime_ms)).add("hbMs", num(m.hb_ms)).add("adc", a)
          .add("pumpPeakMa", num(m.pump_peak_ma)).add("hxX16", num(m.hx_x16)).add("vin", num(m.vin))
          .add("strokeMa", num(m.stroke_ma)).add("decayMa", num(m.decay_ma)).add("lowStrokes", num(m.low_strokes))
          .add("fanRpm", num(m.fan_rpm)).add("fanTarget", num(m.fan_target)).add("stepS", num(m.step_s))
          .add("vddaMv", num(m.vdda_mv));
      Obj e = result_expect(p2);
      e.add("safetyRecord", d.str());
      record("result, LOG_DETAIL part 2 (the safety chip's record of a failed power-up test)", "result", p2.data(),
             p2.size(), e);
      Bytes none = sr.run({56, ble::op::LOG_DETAIL, uint8_t(seq - 1), uint8_t((seq - 1) >> 8), 0, 0, 2});
      CHECK(none[2] == uint8_t(fk::Result::OUT_OF_RANGE));
    }

    fk::Automation::Maintenance m{};
    m.check = fk::Automation::MAINTENANCE_CHECK;
    m.glow_baseline_mohm = 1000;
    m.glow_starts = 4;
    m.glow_n = 4;
    m.glow_readings[0] = 1010;
    m.glow_readings[1] = 990;
    m.glow_readings[2] = 1000;
    m.glow_readings[3] = 1350;
    r.a.load_maintenance(m);
    Bytes gh = r.run({51, ble::op::GLOW_HEALTH});
    CHECK(gh[2] == 0 && gh.size() == 3 + 7 + 8);
    Obj go;
    go.add("baselineMohm", "1000").add("lastMohm", "1350").add("starts", "4").add("readingsMohm", "[1010, 990, 1000, 1350]");
    Obj e2 = result_expect(gh);
    e2.add("glowHealth", go.str());
    record("result, GLOW_HEALTH", "result", gh.data(), gh.size(), e2);
  }

  // --- the heater's fault log: HEATER_LOG pages, HEATER_LOG_CLEAR ---
  {
    Rig r;
    r.h.caps |= fk::cap::FAULT_LOG;
    auto entry = [](uint8_t kind, uint8_t code, uint8_t why, uint8_t step, uint8_t seq, int8_t board, int16_t hx,
                    uint16_t supply, uint32_t up) {
      fk::HeaterLogEntry e;
      e.kind = kind, e.code = code, e.why = why, e.step = step, e.seq = seq;
      e.board_c = board, e.hx_c10 = hx, e.supply_cv = supply, e.uptime_s = up;
      return e;
    };
    // Newest first: an overheat during a run, a dead-man stop during the warm-up (heat exchanger and
    // board unknown), a watchdog reset that started a cooldown.
    r.h.log.push_back(entry(fk::HEATER_LOG_FAULT, 6, 5, 6, 12, 46, 2513, 2380, 12307));
    r.h.log.push_back(entry(fk::HEATER_LOG_FAULT, 0, 2, 5, 11, -128, INT16_MIN, 1190, 59));
    r.h.log.push_back(entry(fk::HEATER_LOG_RESET, 2, 0, 8, 10, -5, -45, 2410, 0));
    r.h.st.fault_log_count = 3;
    r.h.st.fault_log_seq = 12;
    auto expect_entry = [](const fk::HeaterLogEntry &e) {
      Obj o;
      o.add("kind", num(e.kind)).add("code", num(e.code)).add("why", num(e.why)).add("step", num(e.step))
          .add("seq", num(e.seq)).add("boardC", e.board_c == -128 ? "null" : num(e.board_c))
          .add("heatExchangerC", e.hx_c10 == INT16_MIN ? "null" : (e.hx_c10 < 0 ? "-" : "") +
                                     num(std::abs(e.hx_c10) / 10) + "." + num(std::abs(e.hx_c10) % 10))
          .add("supplyV", e.supply_cv == 0xFFFF ? "null" : num(e.supply_cv / 100) + "." +
                                                             (e.supply_cv % 100 < 10 ? "0" : "") + num(e.supply_cv % 100))
          .add("uptimeSeconds", num(e.uptime_s));
      return o.str();
    };
    Bytes hl = r.run({60, ble::op::HEATER_LOG, 0});
    CHECK(hl[2] == 0 && hl.size() == 3 + 1 + 3 * 14 && hl[3] == 3);
    Obj lo;
    lo.add("count", "3").add("entries", "[" + expect_entry(r.h.log[0]) + ", " + expect_entry(r.h.log[1]) + ", " +
                                            expect_entry(r.h.log[2]) + "]");
    Obj e = result_expect(hl);
    e.add("heaterLog", lo.str());
    record("result, HEATER_LOG from 0", "result", hl.data(), hl.size(), e);
    Bytes h2 = r.run({61, ble::op::HEATER_LOG, 2});
    CHECK(h2[2] == 0 && h2.size() == 3 + 1 + 14);
    Obj l2;
    l2.add("count", "3").add("entries", "[" + expect_entry(r.h.log[2]) + "]");
    Obj e2 = result_expect(h2);
    e2.add("heaterLog", l2.str());
    record("result, HEATER_LOG from 2", "result", h2.data(), h2.size(), e2);
    Bytes hc = r.run({62, ble::op::HEATER_LOG_CLEAR});
    CHECK(hc[2] == 0 && hc.size() == 3 && r.h.log.empty());
    record("result, HEATER_LOG_CLEAR", "result", hc.data(), hc.size(), result_expect(hc));
  }

  // --- SET_NAME: the heater's name, 0-29 bytes of UTF-8 (0 bytes: the board's default) ---
  {
    Rig r;
    auto named = [&](const char *name, const Bytes &cmd, uint8_t want) {
      Obj e;
      e.add("requestId", num(cmd[0])).add("opcode", num(cmd[1])).add("args", q(hex(cmd.data() + 2, cmd.size() - 2)));
      record((std::string("command ") + name).c_str(), "command", cmd.data(), cmd.size(), e);
      Bytes out = r.run(cmd);
      CHECK_EQ(out[2], want);
      record((std::string("result ") + name).c_str(), "result", out.data(), out.size(), result_expect(out));
    };
    Bytes garage = {0x50, ble::op::SET_NAME};
    for (char ch : std::string("Garage heater"))
      garage.push_back(uint8_t(ch));
    named("SET_NAME Garage heater", garage, 0x00);
    CHECK(r.board.name == "Garage heater");
    named("SET_NAME empty, the board's default", {0x51, ble::op::SET_NAME}, 0x00);
    named("SET_NAME refused 12, not UTF-8", {0x52, ble::op::SET_NAME, 'A', 0xC3}, 0x12);
    named("SET_NAME refused 12, a control character", {0x53, ble::op::SET_NAME, 'A', 0x0A, 'B'}, 0x12);
    Bytes thirty = {0x54, ble::op::SET_NAME};
    thirty.insert(thirty.end(), 30, uint8_t('x'));
    named("SET_NAME refused 12, 30 bytes", thirty, 0x12);
  }

  // --- WIFI_STATUS: state, signal, IPv4, the host name (for <host>.local), the SSID ---
  {
    Rig r;
    Bytes out = r.run({0x55, ble::op::WIFI_STATUS});
    CHECK(out[2] == 0 && out.size() == 3 + 6 + 1 + 18 + 4);
    Obj w;
    w.add("state", "2").add("rssi", "-58").add("ip", q("192.168.1.20")).add("host", q("flamekeeper-a1b2c3"))
        .add("ssid", q("Home"));
    Obj e = result_expect(out);
    e.add("wifiStatus", w.str());
    record("result, WIFI_STATUS connected, host flamekeeper-a1b2c3", "result", out.data(), out.size(), e);
  }

  // --- BOARD_IDS: the serial (none: length 0), the Wi-Fi MAC, the Bluetooth address (made up) ---
  {
    Rig r;
    auto ids = [&](const char *name, const char *serial) {
      Bytes out = r.run({0x56, ble::op::BOARD_IDS});
      CHECK(out[2] == 0);
      Obj b;
      b.add("serial", serial == nullptr ? "null" : q(serial)).add("wifiMac", q("02:00:00:12:34:56"))
          .add("bluetoothMac", q("02:00:00:12:34:58"));
      Obj e = result_expect(out);
      e.add("boardIds", b.str());
      record(name, "result", out.data(), out.size(), e);
    };
    Bytes cmd = {0x56, ble::op::BOARD_IDS};
    Obj c;
    c.add("requestId", num(cmd[0])).add("opcode", num(cmd[1])).add("args", q(""));
    record("command BOARD_IDS", "command", cmd.data(), cmd.size(), c);
    ids("result, BOARD_IDS with serial FK2-000123", "FK2-000123");
    r.board.has_serial = false;
    ids("result, BOARD_IDS, no serial", nullptr);
  }

  // --- HISTORY_READ: a marker (a run started at 1768194000), then three samples 15 s apart ---
  {
    Rig r;
    static uint32_t words[fk::history::RamRing::HEADER_WORDS + 25] = {};
    fk::history::RamRing ring(words, sizeof(words) / 4, 1000);
    r.board.hist = &ring;
    fk::history::Recorder rec(ring);
    fk::Status st;
    st.answering = true;
    st.state = fk::HeaterState::STARTING;
    st.run_id = 0x00010001;  // a run the board started: why 0
    st.heat_exchanger_c = 21.4f, st.fan_rpm = 1450, st.pump_hz = 1.2f, st.glow_w = 84, st.glow_a = 7.8f;
    st.glow_target_w = 90;
    st.room_c = 18.5f, st.supply_v = 12.25f, st.power_pct = 1;
    st.co_state = uint8_t(fk::CoState::WARMING_UP), st.co_ppm = 0;  // no CO value yet
    rec.tick(1000, 1768194000u, true, st);  // records 1000 (marker) and 1001
    st.state = fk::HeaterState::HEATING;
    st.heat_exchanger_c = 96.3f, st.fan_rpm = 2650, st.pump_hz = 2.35f, st.glow_w = 0, st.glow_a = 0, st.power_pct = 45;
    st.glow_target_w = 0;
    st.co_state = uint8_t(fk::CoState::OK), st.co_ppm = 12;  // 10 ppm in 5 ppm steps
    rec.tick(16000, 1768194015u, true, st);  // 1002
    st.heat_exchanger_c = NAN, st.intake_c = -3.0f;
    rec.tick(31000, 1768194030u, true, st);  // 1003
    Bytes cmd = {0x57, ble::op::HISTORY_READ, 0xE8, 0x03, 0, 0, 11};  // from 1000, at most 11
    Obj c;
    c.add("requestId", num(cmd[0])).add("opcode", num(cmd[1])).add("args", q(hex(cmd.data() + 2, cmd.size() - 2)));
    record("command HISTORY_READ from 1000, at most 11", "command", cmd.data(), cmd.size(), c);
    Bytes out = r.run(cmd);
    CHECK(out[2] == 0 && out.size() == 3 + 10 + 4 * fk::history::RECORD);
    Obj e = result_expect(out);
    e.add("history",
          "{\"first\": 1000, \"next\": 1004, \"intervalS\": 15, \"records\": ["
          "{\"marker\": true, \"utc\": 1768194000, \"why\": 0}, "
          "{\"state\": 2, \"heatExchangerC\": 21.4, \"fanRpm\": 1450, \"pumpHz\": 1.2, \"glowW\": 84, "
          "\"glowA\": 7.8, \"intakeC\": null, \"roomC\": 18.5, \"supplyV\": 12.25, \"powerPercent\": 1, \"glowTargetW\": 90, \"coPpm\": null}, "
          "{\"state\": 3, \"heatExchangerC\": 96.3, \"fanRpm\": 2650, \"pumpHz\": 2.35, \"glowW\": 0, "
          "\"glowA\": 0, \"intakeC\": null, \"roomC\": 18.5, \"supplyV\": 12.25, \"powerPercent\": 45, \"glowTargetW\": 0, \"coPpm\": 10}, "
          "{\"state\": 3, \"heatExchangerC\": null, \"fanRpm\": 2650, \"pumpHz\": 2.35, \"glowW\": 0, "
          "\"glowA\": 0, \"intakeC\": -3, \"roomC\": 18.5, \"supplyV\": 12.25, \"powerPercent\": 45, \"glowTargetW\": 0, \"coPpm\": 10}]}");
    record("result, HISTORY_READ a marker and three samples", "result", out.data(), out.size(), e);
    Bytes none = r.run({0x58, ble::op::HISTORY_READ, 0xEC, 0x03, 0, 0, 11});  // from 1004: nothing newer
    CHECK(none[2] == 0 && none.size() == 13 && none[12] == 0);
    record("result, HISTORY_READ nothing newer than 1004", "result", none.data(), none.size(), result_expect(none));
  }
  {
    // After a power cut, before a source sets the clock, the marker's time is an estimate (byte 7
    // bit 0). The real time then starts a new segment (why 1, clock set).
    Rig r;
    static uint32_t words[fk::history::RamRing::HEADER_WORDS + 25] = {};
    fk::history::RamRing ring(words, sizeof(words) / 4, 2000);
    r.board.hist = &ring;
    fk::history::Recorder rec(ring);
    fk::Status st;
    st.answering = true;
    st.state = fk::HeaterState::HEATING;
    st.run_id = 0x00010001;
    st.fan_rpm = 2100, st.supply_v = 12.5f, st.power_pct = 20, st.room_c = 19.0f;
    rec.tick(1000, 1768190001u, false, st);   // 2000 marker (estimated), 2001 sample
    rec.tick(10000, 1768194000u, true, st);  // 2002 marker (clock set), 2003 sample
    Bytes out = r.run({0x59, ble::op::HISTORY_READ, 0xD0, 0x07, 0, 0, 11});
    CHECK(out[2] == 0 && out[12] == 4 && out[13 + 7] == 0x01 && out[13 + 2 * fk::history::RECORD + 7] == 0x00);
    Obj e = result_expect(out);
    e.add("history",
          "{\"first\": 2000, \"next\": 2004, \"intervalS\": 15, \"records\": ["
          "{\"marker\": true, \"utc\": 1768190001, \"why\": 0, \"estimated\": true}, "
          "{\"state\": 3, \"heatExchangerC\": null, \"fanRpm\": 2100, \"pumpHz\": null, \"glowW\": null, "
          "\"glowA\": null, \"intakeC\": null, \"roomC\": 19, \"supplyV\": 12.5, \"powerPercent\": 20, \"glowTargetW\": null, \"coPpm\": null}, "
          "{\"marker\": true, \"utc\": 1768194000, \"why\": 1, \"estimated\": false}, "
          "{\"state\": 3, \"heatExchangerC\": null, \"fanRpm\": 2100, \"pumpHz\": null, \"glowW\": null, "
          "\"glowA\": null, \"intakeC\": null, \"roomC\": 19, \"supplyV\": 12.5, \"powerPercent\": 20, \"glowTargetW\": null, \"coPpm\": null}]}");
    record("result, HISTORY_READ an estimated marker, then the clock set", "result", out.data(), out.size(), e);
  }
  {
    // A checkpoint (why 4) comes after 200 samples, in the same run and segment. Its time is the time
    // of the next sample, 15 s after the sample before it.
    Rig r;
    static uint32_t words[fk::history::RamRing::HEADER_WORDS + 30] = {};  // 12 records
    fk::history::RamRing ring(words, sizeof(words) / 4, 3000);
    r.board.hist = &ring;
    fk::history::Recorder rec(ring);
    fk::Status st;
    st.answering = true;
    st.state = fk::HeaterState::HEATING;
    st.run_id = 0x00010001;
    st.fan_rpm = 2100, st.supply_v = 12.5f, st.power_pct = 20, st.room_c = 19.0f;
    // 3000 marker, 3001-3200 samples, 3201 checkpoint, 3202-3207 samples.
    for (uint32_t t = 0; t <= 205 * 15000; t += 1000)
      rec.tick(t, 1768194000u + t / 1000, true, st);
    Bytes out = r.run({0x5A, ble::op::HISTORY_READ, 0x7E, 0x0C, 0, 0, 6});  // from 3198, at most 6
    CHECK(out[2] == 0 && out[12] == 6 && out[13 + 3 * fk::history::RECORD] == 0x00 &&
          out[13 + 3 * fk::history::RECORD + 1] == 0xF0 && out[13 + 3 * fk::history::RECORD + 6] == 4);
    Obj e = result_expect(out);
    const char *sample =
        "{\"state\": 3, \"heatExchangerC\": null, \"fanRpm\": 2100, \"pumpHz\": null, \"glowW\": null, "
        "\"glowA\": null, \"intakeC\": null, \"roomC\": 19, \"supplyV\": 12.5, \"powerPercent\": 20, \"glowTargetW\": null, \"coPpm\": null}";
    std::string h = std::string("{\"first\": 3198, \"next\": 3208, \"intervalS\": 15, \"records\": [") + sample +
                    ", " + sample + ", " + sample +
                    ", {\"marker\": true, \"utc\": 1768197000, \"why\": 4, \"estimated\": false}, " + sample +
                    ", " + sample + "]}";
    e.add("history", h);
    record("result, HISTORY_READ across a checkpoint", "result", out.data(), out.size(), e);
  }

  {
    // The hour after a run ends: a why 5 marker (its bytes 8-9 hold 300), then a sample every 300 s.
    // These samples belong to no run.
    Rig r;
    static uint32_t words[fk::history::RamRing::HEADER_WORDS + 30] = {};  // 12 records
    fk::history::RamRing ring(words, sizeof(words) / 4, 4000);
    r.board.hist = &ring;
    fk::history::Recorder rec(ring);
    fk::Status st;
    st.answering = true;
    st.state = fk::HeaterState::HEATING;
    st.run_id = 0x00010001;
    st.fan_rpm = 2100, st.supply_v = 12.5f, st.power_pct = 20, st.room_c = 19.0f;
    rec.tick(0, 1768194000u, true, st);  // 4000 marker, 4001 sample
    st.state = fk::HeaterState::OFF;
    st.fan_rpm = 0, st.room_c = 18.5f;
    // 4002-4241 the hour's samples (a checkpoint at 4201), 4243 the why 5 marker at 3615 s, 4244-4245.
    for (uint32_t t = 15000; t <= 3915000; t += 1000)
      rec.tick(t, 1768194000u + t / 1000, true, st);
    Bytes out = r.run({0x5B, ble::op::HISTORY_READ, 0x92, 0x10, 0, 0, 11});  // from 4242
    CHECK(out[2] == 0 && out[12] == 4 && out[13 + fk::history::RECORD + 6] == 5 &&
          out[13 + fk::history::RECORD + 8] == 0x2C && out[13 + fk::history::RECORD + 9] == 0x01);
    Obj e = result_expect(out);
    const char *sample =
        "{\"state\": 1, \"heatExchangerC\": null, \"fanRpm\": 0, \"pumpHz\": null, \"glowW\": null, "
        "\"glowA\": null, \"intakeC\": null, \"roomC\": 18.5, \"supplyV\": 12.5, \"powerPercent\": 20, \"glowTargetW\": null, \"coPpm\": null}";
    std::string h = std::string("{\"first\": 4242, \"next\": 4246, \"intervalS\": 15, \"records\": [") + sample +
                    ", {\"marker\": true, \"utc\": 1768197615, \"why\": 5, \"estimated\": false, \"intervalS\": 300}, " +
                    sample + ", " + sample + "]}";
    e.add("history", h);
    record("result, HISTORY_READ the hour after a run over: every 300 s", "result", out.data(), out.size(), e);
  }

  // --- RUN_UNTIL: the current run, whoever started it, stops at a UTC time (0 = no end) ---
  {
    Rig r;
    auto cmd_vec = [&](const char *name, const Bytes &cmd) {
      Obj e;
      e.add("requestId", num(cmd[0])).add("opcode", num(cmd[1])).add("args", q(hex(cmd.data() + 2, cmd.size() - 2)));
      record(name, "command", cmd.data(), cmd.size(), e);
    };
    auto res = [&](const char *name, const Bytes &cmd) {
      Bytes out = r.run(cmd);
      record(name, "result", out.data(), out.size(), result_expect(out));
      return out;
    };
    const uint32_t now_utc = 1768194000u;  // the board's clock
    const uint32_t end = now_utc + 45 * 60;  // "stop in 45 min"
    const Bytes until = {0x40, ble::op::RUN_UNTIL, uint8_t(end), uint8_t(end >> 8), uint8_t(end >> 16),
                         uint8_t(end >> 24)};
    const Bytes clear = {0x41, ble::op::RUN_UNTIL, 0, 0, 0, 0};
    cmd_vec("command RUN_UNTIL, 45 minutes from 1768194000", until);
    cmd_vec("command RUN_UNTIL 0, no end", clear);
    CHECK(res("result RUN_UNTIL refused 2f, the heater is not running", until)[2] == 0x2F);
    CHECK(set_clock_tz(r.a, now_utc, "UTC0", fk::ClockSource::APP, 0).accepted());
    CHECK(r.run({0x42, ble::op::SET_MODE, 1})[2] == 0);
    r.h.st.state = fk::HeaterState::HEATING;
    r.h.st.answering = true;
    r.c.tick(1000, false);
    r.a.tick(1000);
    CHECK(res("result RUN_UNTIL ok", until)[2] == 0);
    CHECK_EQ(r.c.status().run_end_utc, end);
    {
      // State: a run a phone started, with no timer, that stops in 45 minutes.
      fk::Status st = r.c.status();
      st.target_c = 21.5f;
      st.room_c = NAN;
      st.room_source = fk::RoomSource::WIRED;
      st.run_id = 0x00010003u;
      uint8_t rec[ble::STATE_SIZE];
      size_t n = ble::encode_state(st, rec);
      Obj e;
      e.add("heaterAnswering", "true").add("failsafeStopped", "false").add("selfTestFailed", "false")
          .add("thermostatPaused", "false").add("requestedMode", num(int(st.mode)))
          .add("heatMode", num(int(st.heat_mode))).add("power", num(st.power)).add("targetC", "21.5")
          .add("roomC", "null").add("roomSource", num(int(fk::RoomSource::WIRED)))
          .add("heaterState", num(int(fk::HeaterState::HEATING))).add("controllerStatus", num(int(st.control)))
          .add("fault", "0").add("primeSecondsLeft", "0").add("failsafeSecondsLeft", "null")
          .add("runSource", num(int(fk::Source::PHONE))).add("stagedChanges", "0").add("alerts", num(st.alerts))
          .add("automatic", num(st.automatic)).add("fuelLeft", "null").add("stopWaiting", "false")
          .add("timerSlot", "null").add("runEndUtc", num(end)).add("runId", num(st.run_id))
          .add("heaterLogSeq", "0");
      CHECK(st.failsafe_left_s == UINT32_MAX && st.fuel_left == 0xFF && st.timer_slot == 0xFF && rec[0] == 0x01);
      record("state, a phone's run that stops in 45 minutes (RUN_UNTIL)", "state", rec, n, e);
    }
    const Bytes past = {0x43, ble::op::RUN_UNTIL, uint8_t(now_utc), uint8_t(now_utc >> 8), uint8_t(now_utc >> 16),
                        uint8_t(now_utc >> 24)};
    CHECK(res("result RUN_UNTIL out of range 12, the end has passed", past)[2] == 0x12);
    CHECK(res("result RUN_UNTIL 0 ok", clear)[2] == 0);
    CHECK_EQ(r.c.status().run_end_utc, 0);
  }

  // --- Event 06: the heater's answer to FAULT_RESET (the texts LinkClient sends) ---
  {
    struct V {
      const char *name;
      fk::Result r;
      const char *text;
    };
    const V vs[] = {
        {"event 06, fault cleared", fk::Result::OK, "fault cleared"},
        {"event 06, the heater kept the fault", fk::Result::REFUSED,
         "the heater kept the fault (its cause may still be there)"},
    };
    for (const V &v : vs) {
      uint8_t out[ble::RESULT_MAX];
      size_t n = ble::encode_event(fk::Event::FAULT_RESET, v.r, 0, v.text, out, sizeof(out));
      Bytes b(out, out + n);
      Obj e = result_expect(b);
      e.add("text", q(v.text));
      record(v.name, "result", out, n, e);
    }
  }
}

// Board firmware updates (PROTOCOL.md): command results, the data record, and State's flag bit 4.
static void update_records() {
  Rig r;
  FakeUpdater u;
  r.board.upd = &u;
  Bytes begin = {0x31, ble::op::UPDATE_BEGIN, 0xF4, 0xFF, 0x16, 0x00};  // 1507316 bytes
  for (int i = 0; i < 32; i++)
    begin.push_back(uint8_t(0xA0 + i));
  auto result = [&](const char *name, const Bytes &cmd) {
    Bytes out = r.run(cmd);
    Obj e = result_expect(out);
    record(name, "result", out.data(), out.size(), e);
    return out;
  };
  auto cmd_vec = [&](const char *name, const Bytes &cmd) {
    Obj e;
    e.add("requestId", num(cmd[0])).add("opcode", num(cmd[1])).add("args", q(hex(cmd.data() + 2, cmd.size() - 2)));
    record(name, "command", cmd.data(), cmd.size(), e);
  };
  cmd_vec("command UPDATE_BEGIN, 1507316 bytes, SHA-256 a0..bf", begin);
  // Over Bluetooth at MTU 247: the chunk is MTU - 7.
  u.resume_at = 0;
  CHECK(result("result UPDATE_BEGIN, new: offset 0, chunk 240", begin).size() == 9);
  u.resume_at = 245760;
  CHECK(result("result UPDATE_BEGIN, resumed at 245760, chunk 240", begin).size() == 9);
  // Over Wi-Fi or the relay: refused before the board looks at the image.
  r.link.t = fk::Transport::WIFI;
  result("result UPDATE_BEGIN refused 28, over Wi-Fi", begin);
  r.link.t = fk::Transport::BLUETOOTH;
  u.begin_result = fk::Outcome::refuse(fk::Result::NOT_OFF, "the heater is not off yet (wait for the cooldown)");
  result("result UPDATE_BEGIN refused 20, heater not off", begin);
  u.begin_result = fk::Outcome::refuse(fk::Result::TOO_BIG, "the image does not fit the board's update slot");
  result("result UPDATE_BEGIN refused 2A, too big", begin);
  u.begin_result = fk::Outcome::refuse(fk::Result::BUSY, "another update is under way");
  result("result UPDATE_BEGIN refused 22, busy", begin);
  // Status, mid-way and after a rollback.
  u.st.state = fk::UpdateState::RECEIVING;
  u.st.size = 1507316;
  u.st.received = 245760;
  for (int i = 0; i < 32; i++)
    u.st.sha256[i] = uint8_t(0xA0 + i);
  u.st.last = fk::UpdateLast::NOTHING;
  CHECK(result("result UPDATE_STATUS, receiving 245760 of 1507316", {0x32, ble::op::UPDATE_STATUS}).size() == 45);
  u.st = fk::UpdateStatus{};
  u.st.last = fk::UpdateLast::ROLLED_BACK;
  result("result UPDATE_STATUS, none, last update rolled back", {0x33, ble::op::UPDATE_STATUS});
  // Finish: ok, and each refusal.
  result("result UPDATE_FINISH ok", {0x34, ble::op::UPDATE_FINISH});
  u.finish_result = fk::Outcome::refuse(fk::Result::HASH_MISMATCH, "not every byte has arrived yet");
  result("result UPDATE_FINISH refused 2B, bytes missing", {0x35, ble::op::UPDATE_FINISH});
  u.finish_result = fk::Outcome::refuse(fk::Result::BAD_IMAGE,
                                        "the image is not signed by a key this board trusts, or not valid");
  result("result UPDATE_FINISH refused 2C, bad signature", {0x36, ble::op::UPDATE_FINISH});
  result("result UPDATE_ABORT ok", {0x37, ble::op::UPDATE_ABORT});
  r.board.upd = nullptr;
  result("result UPDATE_STATUS refused 13, not in this build", {0x38, ble::op::UPDATE_STATUS});

  // A data record (Bluetooth 1006, written without response; never answered).
  Bytes data = {0x00, 0xC0, 0x03, 0x00, 0x11, 0x22, 0x33, 0x44};  // 4 image bytes at 245760
  Obj de;
  de.add("offset", "245760").add("bytes", q("11223344"));
  record("update data at 245760, 4 bytes", "updateData", data.data(), data.size(), de);
  // State flag bit 4.
  fk::Status s;
  s.answering = true;
  s.state = fk::HeaterState::OFF;
  s.board_updating = true;
  uint8_t st[ble::STATE_SIZE];
  ble::encode_state(s, st);
  CHECK((st[0] & 0x10) != 0);
  Obj e;
  e.add("heaterAnswering", "true").add("boardUpdateRunning", "true").add("flagsByte", num(st[0]));
  record("state flags, board firmware update running", "stateFlags", st, 1, e);
}

// Remote support access (PROTOCOL.md): a code, and the key and relay token that the support tool
// derives from it.
static std::string support_vectors() {
  uint8_t board_id[16], seed[16], id[16], secret[32], t[32], th[32];
  for (int i = 0; i < 16; i++)
    board_id[i] = uint8_t(0x10 + i), seed[i] = uint8_t(0xA0 + i);
  char code[fk::SupportAccess::CODE_TEXT + 1];
  CHECK(fk::SupportAccess::encode_code(board_id, seed, code));
  CHECK(fk::SupportAccess::derive(seed, id, secret));
  CHECK(fk::relay::relay_token(secret, 32, t) && fk::crypto::sha256({{t, 32}}, th));
  Obj o;
  o.add("boardIdHex", q(hex(board_id, 16))).add("seed", q(hex(seed, 16))).add("code", q(code))
      .add("keyId", q(hex(id, 16))).add("keySecret", q(hex(secret, 32))).add("relayToken", q(hex(t, 32)))
      .add("relayTokenHash", q(hex(th, 32)));
  return o.str();
}

// The internet relay and push notifications (PROTOCOL.md).
static std::string relay_vectors() {
  namespace rl = fk::relay;
  uint8_t secret[32];
  std::memset(secret, 0x09, 32);
  uint8_t t[32], th[32], p[16];
  rl::relay_token(secret, 32, t);
  cr::sha256({{t, 32}}, th);
  rl::push_key(secret, 32, p);
  // The board whose private key is 1: its public key is G.
  uint8_t one[32] = {};
  one[31] = 1;
  rl::Identity g;
  CHECK(g.load(one, [](uint8_t *o, size_t n) { test_rng(o, n); }));
  char id[27];
  rl::id_text(g.id(), id);
  uint8_t ch[32];
  std::memset(ch, 0x01, 32);
  uint8_t sb[160];
  size_t sbn = rl::auth_signed_bytes(ch, "relay.flamekeeper.app", sb, sizeof(sb));
  rl::RosterEntry e{2, {}};
  std::memcpy(e.hash, th, 32);
  uint8_t roster[64];
  size_t rn = rl::encode_roster(&e, 1, roster, sizeof(roster));
  uint8_t close[5];
  rl::encode_close(1, 4001, close);
  const uint8_t open[4] = {0, 4, 1, 2};

  // A push: fuel low (bit 0, class 1), combined with "no clock" (bit 5), to the phone in slot 2.
  fk::Status s;
  s.alerts = 0x0021;
  s.fuel_left = 12;
  s.supply_v = 12.34f;
  s.fault = fk::Fault::NONE;
  s.fault_reason = 0;
  s.co_ppm = NAN;
  s.room_c = 4.8f;
  s.target_c = 21.0f;
  s.run_end_utc = 0;
  fk::PushEngine::Item lead{0, 0, 0, 1234, 1795000000u};
  uint8_t payload[100];
  size_t pn = fk::PushEngine::encode_payload(lead, 0, s, "fuel low: 12 % left", payload, sizeof(payload));
  uint8_t nonce[12];
  for (int i = 0; i < 12; i++)
    nonce[i] = uint8_t(0xC0 + i);
  uint8_t blob[200];
  size_t bn = fk::PushEngine::seal_blob(p, nonce, g.id(), 1, payload, pn, blob, sizeof(blob));
  std::vector<uint8_t> push = {0, 6, 1, 1, 2, uint8_t(bn)};
  push.insert(push.end(), blob, blob + bn);

  // The preference commands, from the phone in slot 2 over Bluetooth.
  Rig r;
  FakePush fp;
  r.board.psh = &fp;
  r.link.slot = 2;
  const Bytes prefs_cmd = {0x61, ble::op::PUSH_PREFS, 0xEF, 0x0F, 0x05, 0x03};  // u16 alerts, u8 events, u8 flags
  const Bytes prefs_res = r.run(prefs_cmd);
  CHECK(prefs_res.size() == 3 && prefs_res[2] == 0);
  const Bytes get_cmd = {0x62, ble::op::PUSH_PREFS_GET};
  const Bytes get_res = r.run(get_cmd);
  CHECK(get_res.size() == 7 && get_res[3] == 0xEF && get_res[4] == 0x0F && get_res[5] == 0x05 && get_res[6] == 0x03);

  // The live card (LIVE): a run a phone in slot 2 started, heating by temperature, ending at 21:45.
  fk::PushEngine::LiveContent lc;
  lc.state = uint8_t(fk::HeaterState::HEATING);
  lc.kind = 0;
  lc.source = uint8_t(fk::Source::PHONE);
  lc.fault = 0;
  lc.alerts = 0x0001;           // fuel low
  lc.room_c10 = 184;            // 18.4 C
  lc.target_c10 = 215;          // 21.5 C
  lc.power = 60;
  lc.run_end_utc = 1795003500u;
  lc.started_utc = 1794999600u;
  lc.fuel_left = 37;
  uint8_t live_rec[fk::push::LIVE_RECORD_SIZE];
  fk::PushEngine::encode_live_record(1795000000u, lc, 42, 1, live_rec);  // run 42, its first LIVE
  fk::PushEngine::LiveContent lu;  // everything unknown or none
  lu.state = uint8_t(fk::HeaterState::UNKNOWN);
  uint8_t live_unknown[fk::push::LIVE_RECORD_SIZE];
  fk::PushEngine::encode_live_record(0, lu, 42, 2, live_unknown);
  // The same run in a thermostat pause: the heater off, heat still asked (asked bit 1).
  fk::PushEngine::LiveContent lp = lc;
  lp.state = uint8_t(fk::HeaterState::OFF);
  lp.asked = fk::push::LIVE_ASKED_PAUSE;
  uint8_t live_paused[fk::push::LIVE_RECORD_SIZE];
  fk::PushEngine::encode_live_record(1795000900u, lp, 42, 3, live_paused);
  // Off asked, the heater still stopping (asked bit 0).
  fk::PushEngine::LiveContent lo = lc;
  lo.state = uint8_t(fk::HeaterState::STOPPING);
  lo.asked = fk::push::LIVE_ASKED_OFF;
  uint8_t live_ending[fk::push::LIVE_RECORD_SIZE];
  fk::PushEngine::encode_live_record(1795001800u, lo, 42, 4, live_ending);
  // Whole frames: start, update, end, for the phone in slot 2 (run id 42, which it started).
  // The record signed by the board's relay key (REL-34), as the frames carry it.
  uint8_t live_signed[fk::push::LIVE_SIGNED_SIZE];
  std::memcpy(live_signed, live_rec, sizeof(live_rec));
  CHECK(fk::PushEngine::sign_live_record(g, [](uint8_t *o, size_t n) { test_rng(o, n); }, live_signed));
  std::vector<uint8_t> live_msg = {'f', 'k', '1', ' ', 'l', 'i', 'v', 'e'};
  live_msg.insert(live_msg.end(), g.id(), g.id() + 16);
  live_msg.insert(live_msg.end(), live_rec, live_rec + sizeof(live_rec));
  auto live_frame = [&](uint8_t event, uint8_t flags) {
    std::vector<uint8_t> m(fk::PushEngine::LIVE_HEADER_SIZE);
    fk::PushEngine::encode_live_header(event, flags, 42, 0x04, m.data());
    m.insert(m.end(), live_signed, live_signed + sizeof(live_signed));
    return m;
  };
  const std::vector<uint8_t> live_start = live_frame(fk::push::LIVE_START, fk::push::LIVE_IMPORTANT);
  const std::vector<uint8_t> live_update = live_frame(fk::push::LIVE_UPDATE, 0);
  const std::vector<uint8_t> live_end = live_frame(fk::push::LIVE_END, fk::push::LIVE_IMPORTANT | fk::push::LIVE_FAULT_END);
  CHECK(live_start.size() == 9 + fk::push::LIVE_SIGNED_SIZE && live_paused[28] == 0x02 && live_ending[28] == 0x01);
  // RELAY_KEY (A6): the key the phone stores to check the live records.
  struct KeyRelay : fk::RelayControl {
    const rl::Identity *id;
    void relay_status(fk::RelayStatus &st, uint32_t) const override {
      st.has_id = true;
      std::memcpy(st.id, id->id(), 16);
      std::memcpy(st.public_key, id->public_key(), 65);
    }
    fk::Outcome relay_set(bool, const uint8_t *, size_t) override { return fk::Outcome::ok(); }
  } kr;
  kr.id = &g;
  Rig rk;
  rk.board.rel = &kr;
  const Bytes key_cmd = {0x7E, ble::op::RELAY_KEY};
  const Bytes key_res = rk.run(key_cmd);
  CHECK(key_res.size() == 3 + 65 && std::memcmp(key_res.data() + 3, g.public_key(), 65) == 0);

  // Three more pushes to the phone in slot 2, each as payload, nonce and blob.
  struct PV {
    const char *name;
    fk::PushEngine::Item lead;
    uint8_t flags;
    fk::Status s;
    const char *text;
  };
  std::vector<PV> pv(3);
  // A CO alarm (bit 10, class 3), the first repeat, delayed (the relay was down when it rose).
  pv[0].name = "CO alarm, repeat 1, delayed";
  pv[0].lead = {0, 10, 0, 5678, 1795001234u};
  pv[0].flags = 0x01 | (1 << 1);
  pv[0].s.alerts = 0x0400;
  pv[0].s.co_ppm = 212;
  pv[0].s.fuel_left = 64;
  pv[0].s.supply_v = 12.71f;
  pv[0].s.room_c = 18.5f;
  pv[0].s.target_c = 21.0f;
  pv[0].text = "CO 212 ppm: heater stopped";
  // A timer started the heater (event 2, source 6), with the timer's run end.
  pv[1].name = "timer started the heater";
  pv[1].lead = {1, 2, 6, 5690, 1795003600u};
  pv[1].s.alerts = 0;
  pv[1].s.co_ppm = 0;
  pv[1].s.fuel_left = 63;
  pv[1].s.supply_v = 12.62f;
  pv[1].s.room_c = 9.4f;
  pv[1].s.target_c = 19.5f;
  pv[1].s.run_end_utc = 1795010800u;
  pv[1].text = nullptr;
  // Every value unknown: no clock (record time 0), no tank size, no supply, CO, room or target
  // reading, no timer, no text; leading alert bit 9.
  pv[2].name = "every value unknown";
  pv[2].lead = {0, 9, 0, 5700, 0};
  pv[2].s.alerts = 0x0200;
  pv[2].s.fault_reason = 0xFF;
  pv[2].s.target_c = NAN;
  pv[2].text = nullptr;
  std::string pushes = "[";
  for (size_t i = 0; i < pv.size(); i++) {
    const PV &v = pv[i];
    uint8_t pl[100];
    const size_t pln = fk::PushEngine::encode_payload(v.lead, v.flags, v.s, v.text, pl, sizeof(pl));
    CHECK(pln >= fk::push::PAYLOAD_FIXED);
    uint8_t nc[12];
    for (int j = 0; j < 12; j++)
      nc[j] = uint8_t(0xD0 + 0x10 * i + j);
    const uint8_t cls = pl[8];
    uint8_t bl[200];
    const size_t bln = fk::PushEngine::seal_blob(p, nc, g.id(), cls, pl, pln, bl, sizeof(bl));
    CHECK(bln == pln + 28);
    Obj po;
    po.add("name", q(v.name)).add("class", num(cls)).add("slot", "2").add("payload", q(hex(pl, pln)))
        .add("nonce", q(hex(nc, 12))).add("blob", q(hex(bl, bln)));
    pushes += (i ? ",\n      " : "\n      ") + po.str();
  }
  pushes += "\n    ]";
  CHECK(pv[0].lead.code == fk::push::CO_BIT && fk::push::alert_class(10) == 3);

  Obj o;
  o.add("keySecret", q(hex(secret, 32))).add("relayToken", q(hex(t, 32))).add("relayTokenHash", q(hex(th, 32)))
      .add("pushKey", q(hex(p, 16))).add("boardPublicKey", q(hex(g.public_key(), 65)))
      .add("boardIdHex", q(hex(g.id(), 16))).add("boardId", q(id))
      .add("authSignedBytes", q(hex(sb, sbn)))
      .add("roster", q(hex(roster, rn))).add("open", q(hex(open, 4))).add("close", q(hex(close, 5)))
      .add("pushPayload", q(hex(payload, pn))).add("pushNonce", q(hex(nonce, 12)))
      .add("pushClass", "1").add("pushBlob", q(hex(blob, bn))).add("pushMessage", q(hex(push)))
      .add("pushPrefsCommand", q(hex(prefs_cmd))).add("pushPrefsResult", q(hex(prefs_res)))
      .add("pushPrefsGetCommand", q(hex(get_cmd))).add("pushPrefsGetResult", q(hex(get_res)))
      .add("liveRecord", q(hex(live_rec, sizeof(live_rec))))
      .add("liveRecordFields", "{\"utc\": 1795000000, \"state\": 3, \"kind\": 0, "
                               "\"source\": 2, \"fault\": 0, \"alerts\": 1, \"roomC\": 18.4, \"targetC\": 21.5, "
                               "\"power\": 60, \"runEndUtc\": 1795003500, \"burnoffEndUtc\": 0, "
                               "\"startedUtc\": 1794999600, \"fuelLeft\": 37, \"asked\": 0, \"runId\": 42, \"seq\": 1}")
      .add("liveRecordUnknown", q(hex(live_unknown, sizeof(live_unknown))))
      .add("liveRecordUnknownFields", "{\"utc\": 0, \"state\": 0, \"kind\": 0, "
                                      "\"source\": 0, \"fault\": 0, \"alerts\": 0, \"roomC\": null, \"targetC\": null, "
                                      "\"power\": null, \"runEndUtc\": 0, \"burnoffEndUtc\": 0, \"startedUtc\": 0, "
                                      "\"fuelLeft\": null, \"asked\": 0, \"runId\": 42, \"seq\": 2}")
      .add("liveRecordPaused", q(hex(live_paused, sizeof(live_paused))))
      .add("liveRecordPausedFields", "{\"utc\": 1795000900, \"state\": 1, \"kind\": 0, "
                                     "\"source\": 2, \"fault\": 0, \"alerts\": 1, \"roomC\": 18.4, \"targetC\": 21.5, "
                                     "\"power\": 60, \"runEndUtc\": 1795003500, \"burnoffEndUtc\": 0, "
                                     "\"startedUtc\": 1794999600, \"fuelLeft\": 37, \"asked\": 2, \"runId\": 42, \"seq\": 3}")
      .add("liveRecordEnding", q(hex(live_ending, sizeof(live_ending))))
      .add("liveRecordEndingFields", "{\"utc\": 1795001800, \"state\": 5, \"kind\": 0, "
                                     "\"source\": 2, \"fault\": 0, \"alerts\": 1, \"roomC\": 18.4, \"targetC\": 21.5, "
                                     "\"power\": 60, \"runEndUtc\": 1795003500, \"burnoffEndUtc\": 0, "
                                     "\"startedUtc\": 1794999600, \"fuelLeft\": 37, \"asked\": 1, \"runId\": 42, \"seq\": 4}")
      .add("liveSignedBytes", q(hex(live_msg))).add("liveSignature", q(hex(live_signed + fk::push::LIVE_RECORD_SIZE, 64)))
      .add("relayKeyCommand", q(hex(key_cmd))).add("relayKeyResult", q(hex(key_res)))
      .add("liveStart", q(hex(live_start))).add("liveUpdate", q(hex(live_update))).add("liveEnd", q(hex(live_end)))
      .add("pushes", pushes);
  return o.str();
}

static std::string sign_in() {
  fk::Access access{test_rng};
  fk::WifiSession board{access};
  std::vector<Bytes> to_app;
  fk::WifiSession::Send send = [&](const uint8_t *p, size_t n) { to_app.emplace_back(p, p + n); };
  uint8_t cmd[w::FRAME_MAX];
  size_t cmd_len = 0;
  auto feed = [&](const Bytes &f) {
    return board.receive(f.data(), f.size(), send, cmd, &cmd_len, sizeof(cmd));
  };

  const uint8_t owner[6] = {1, 2, 3, 4, 5, 6};
  const fk::WifiKey *k = access.issue_app_key(owner);
  Bytes id(k->id, k->id + 16), secret(k->secret, k->secret + 32);

  board.start(send);
  CHECK(to_app.size() == 1 && to_app[0].size() == 17 && to_app[0][0] == w::HELLO);
  Bytes hello = to_app[0];
  Bytes board_nonce(hello.begin() + 1, hello.end());

  Bytes app_nonce(16);
  test_rng(app_nonce.data(), 16);
  Bytes sign = {w::SIGN_IN, 0};
  sign.insert(sign.end(), id.begin(), id.end());
  sign.insert(sign.end(), app_nonce.begin(), app_nonce.end());
  uint8_t mac[32];
  const uint8_t label[] = {'f', 'k', '1', ' ', 'a', 'p', 'p'};
  cr::hmac_sha256(secret.data(), 32, {{label, 7}, {board_nonce.data(), 16}, {app_nonce.data(), 16}}, mac);
  sign.insert(sign.end(), mac, mac + 32);
  CHECK(feed(sign) == fk::WifiSession::Step::CONTINUE);
  CHECK(board.signed_in());
  CHECK(to_app.size() == 2);
  Bytes signed_in = to_app[1];
  CHECK(signed_in.size() == 35 && signed_in[0] == w::SIGNED_IN && signed_in[1] == 0);

  // The app's keys, as the protocol derives them (app -> board: first key and third salt).
  Bytes salt = board_nonce;
  salt.insert(salt.end(), app_nonce.begin(), app_nonce.end());
  uint8_t okm[40];
  cr::hkdf_sha256(salt.data(), 32, secret.data(), 32, "fk1 session", okm, 40);
  const uint8_t *k_to_board = okm, *s_to_board = okm + 32;
  uint64_t sent = 0;
  auto app_frame = [&](const Bytes &rec, uint8_t type = w::COMMAND) {
    Bytes f(1 + rec.size() + 16);
    f[0] = type;
    uint8_t n[12];
    std::memcpy(n, s_to_board, 4);
    for (int i = 0; i < 8; i++)
      n[4 + i] = uint8_t(sent >> (8 * i));
    sent++;
    CHECK(cr::gcm_seal(k_to_board, n, f.data(), 1, rec.data(), rec.size(), f.data() + 1));
    return f;
  };

  // The conversation: SET_POWER in, its Result out, SET_TARGET in, then a State out.
  Rig rig;
  rig.link.t = fk::Transport::WIFI;
  CHECK(rig.run({2, ble::op::SET_MODE, 1})[2] == 0);
  Bytes cmd1 = {3, ble::op::SET_POWER, 45};
  Bytes cmd2 = {4, ble::op::SET_TARGET, 0xE1, 0x00};  // 22.5 C
  Bytes f1 = app_frame(cmd1);
  CHECK(feed(f1) == fk::WifiSession::Step::COMMAND);
  CHECK(cmd_len == cmd1.size() && std::memcmp(cmd, cmd1.data(), cmd_len) == 0);
  Bytes result_rec = rig.run(Bytes(cmd, cmd + cmd_len));
  CHECK(result_rec.size() == 3 && result_rec[2] == 0);
  Bytes f2 = app_frame(cmd2);
  CHECK(feed(f2) == fk::WifiSession::Step::COMMAND);
  CHECK(cmd_len == cmd2.size() && std::memcmp(cmd, cmd2.data(), cmd_len) == 0);
  CHECK(rig.run(Bytes(cmd, cmd + cmd_len))[2] == 0);
  rig.h.st.state = fk::HeaterState::HEATING;
  rig.h.st.answering = true;
  rig.c.tick(1000, false);
  uint8_t state_rec[ble::STATE_SIZE];
  CHECK_EQ(ble::encode_state(rig.c.status(), state_rec), 40);

  uint8_t sealed[64];
  size_t n = board.seal(w::STATE, state_rec, sizeof(state_rec), sealed, sizeof(sealed));
  CHECK_EQ(n, ble::STATE_SIZE + w::SEAL_OVERHEAD);
  Bytes board_state(sealed, sealed + n);
  n = board.seal(w::RESULT, result_rec.data(), result_rec.size(), sealed, sizeof(sealed));
  CHECK_EQ(n, 3 + w::SEAL_OVERHEAD);
  Bytes board_result(sealed, sealed + n);

  auto frame = [](const char *dir, uint8_t type, const Bytes &rec, const Bytes &f) {
    Obj o;
    o.add("dir", q(dir)).add("type", num(type)).add("recordHex", q(hex(rec))).add("frameHex", q(hex(f)));
    return "      " + o.str();
  };
  Bytes st(state_rec, state_rec + sizeof(state_rec));
  std::string frames = frame("fromBoard", w::STATE, st, board_state) + ",\n" +
                       frame("fromBoard", w::RESULT, result_rec, board_result) + ",\n" +
                       frame("toBoard", w::COMMAND, cmd1, f1) + ",\n" + frame("toBoard", w::COMMAND, cmd2, f2);
  Obj o;
  o.add("keyId", q(hex(id))).add("secret", q(hex(secret))).add("boardNonce", q(hex(board_nonce)))
      .add("appNonce", q(hex(app_nonce))).add("helloFrame", q(hex(hello))).add("signInFrame", q(hex(sign)))
      .add("signedInFrame", q(hex(signed_in))).add("frames", "[\n" + frames + "\n    ]");
  return o.str();
}

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: dump_vectors <output.json>\n");
    return 2;
  }
  records();
  update_records();
  std::string signin = sign_in();
  std::string json = "{\n  \"records\": [\n";
  for (size_t i = 0; i < g_records.size(); i++)
    json += g_records[i] + (i + 1 < g_records.size() ? ",\n" : "\n");
  json += "  ],\n  \"signIn\": " + signin + ",\n  \"relay\": " + relay_vectors() + ",\n  \"support\": " +
          support_vectors() + "\n}\n";
  FILE *f = std::fopen(argv[1], "w");
  if (!f) {
    std::perror(argv[1]);
    return 2;
  }
  std::fputs(json.c_str(), f);
  std::fclose(f);
  return report("dump_vectors");
}
