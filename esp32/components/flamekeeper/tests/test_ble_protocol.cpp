// BLE records and the command handler, byte for byte against PROTOCOL.md.
#include <algorithm>

#include "fake_heater.h"

#include "../ble_protocol.h"
#include "../checkup.h"

namespace ble = fk::ble;
using fk::Mode;
using fk::Result;
using fk::Source;

struct FakeLink : fk::Link {
  fk::Transport t = fk::Transport::BLUETOOTH;
  int me = 0, keys = 0;
  bool bond = false;
  bool sup = false;  // the support tool's session
  fk::Transport transport() const override { return t; }
  bool support() const override { return sup; }
  uint16_t update_chunk_max() const override { return 240; }  // a Bluetooth link at ATT MTU 247
  fk::Outcome forget_me(bool b) override {
    me++;
    bond = b;
    return fk::Outcome::ok();
  }
  fk::Outcome issue_wifi_key(uint8_t id[16], uint8_t secret[32]) override {
    if (t != fk::Transport::BLUETOOTH)
      return fk::Link::issue_wifi_key(id, secret);
    keys++;
    std::memset(id, 0x11, 16);
    std::memset(secret, 0x22, 32);
    return fk::Outcome::ok();
  }
};

struct FakeUpdater : fk::BoardUpdater {
  uint32_t size = 0, offset = 0;
  uint8_t sha[32]{};
  fk::Outcome begin_result = fk::Outcome::ok(), finish_result = fk::Outcome::ok();
  int finishes = 0, aborts = 0;
  fk::Outcome update_begin(uint32_t sz, const uint8_t h[32], uint32_t *off) override {
    if (!begin_result.accepted())
      return begin_result;
    size = sz;
    std::memcpy(sha, h, 32);
    *off = offset;
    return fk::Outcome::ok();
  }
  void update_status(fk::UpdateStatus &st) const override {
    st.state = fk::UpdateState::RECEIVING;
    st.size = size;
    st.received = offset;
    std::memcpy(st.sha256, sha, 32);
    st.last = fk::UpdateLast::ROLLED_BACK;
  }
  fk::Outcome update_finish() override {
    finishes++;
    return finish_result;
  }
  void update_abort() override { aborts++; }
};

struct FakeRelay : fk::RelayControl {
  bool on = false;
  std::string host;
  void relay_status(fk::RelayStatus &st, uint32_t) const override {
    st.on = on;
    st.state = on ? fk::RelayState::CONNECTED : fk::RelayState::OFF;
    st.has_id = true;
    for (int i = 0; i < 16; i++)
      st.id[i] = uint8_t(0x60 + i);
    st.public_key[0] = 0x04;
    st.public_key[64] = 0x7E;
    st.since_s = on ? 0 : 0xFFFFFFFFu;
    std::snprintf(st.host, sizeof(st.host), "%s", host.c_str());
  }
  fk::Outcome relay_set(bool o, const uint8_t *h, size_t n) override {
    on = o;
    host.assign((const char *) h, n);
    return fk::Outcome::ok();
  }
};

struct FakeSupport : fk::SupportControl {
  bool on = false;
  int sets = 0;
  Source who = Source::NONE;
  void support_status(fk::SupportStatus &st) const override {
    st = fk::SupportStatus{};
    st.on = on;
    st.hours = on ? 24 : 0;
    st.left_s = on ? 86400 : 0;
    st.end_utc = on ? 1800000000u : 0;
    if (on)
      std::strcpy(st.code, "0123-4567-89AB-CDEF-GHJK-MNPQ-RSTV-WXYZ-0123-4567-89AB-CDEF-GHJK-MNPQ");
  }
  fk::Outcome support_set(uint8_t hours, Source w) override {
    sets++;
    who = w;
    on = hours != 0;
    return fk::Outcome::ok();
  }
};

struct FakeBoard : fk::BoardSettings {
  fk::SupportControl *sup = nullptr;
  fk::SupportControl *support() override { return sup; }
  fk::BoardUpdater *upd = nullptr;
  fk::BoardUpdater *updater() override { return upd; }
  fk::RelayControl *rel = nullptr;
  fk::RelayControl *relay() override { return rel; }
  uint32_t pin = 0;
  std::string ssid, wifi_pw;
  bool ha_on = false, key_set = false;
  int resets = 0;
  fk::Outcome reset_result = fk::Outcome::ok();
  fk::Outcome factory_reset_from_app() override {
    if (reset_result.result == Result::OK)
      resets++;
    return reset_result;
  }
  int wifi_offs = 0, new_keys = 0;
  fk::Outcome set_pin(uint32_t p) override {
    pin = p;
    return fk::Outcome::ok();
  }
  void pairings(fk::Pairings &out) const override { out = fk::Pairings{1, 8, 2, 8}; }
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
  std::string name = "unset";
  fk::Outcome name_set(const uint8_t *n, size_t len) override {
    name.assign(reinterpret_cast<const char *>(n), len);
    return fk::Outcome::ok();
  }
  void wifi_status(fk::WifiStatus &w) const override {
    w.state = fk::WifiState::CONNECTED;
    w.rssi = -61;
    w.ip[0] = 192, w.ip[1] = 168, w.ip[2] = 1, w.ip[3] = 20;
    std::strcpy(w.ssid, "Home");
    std::strcpy(w.host, "flamekeeper-a1b2c3");
  }
  fk::Outcome wifi_set(const uint8_t *s, size_t sl, const uint8_t *pw, size_t len) override {
    ssid.assign((const char *) s, sl);
    wifi_pw.assign((const char *) pw, len);
    return fk::Outcome::ok();
  }
  fk::Outcome wifi_off() override {
    wifi_offs++;
    return fk::Outcome::ok();
  }
  fk::HaState ha_state() const override { return ha_on ? fk::HaState::WAITING : fk::HaState::OFF; }
  bool ha_key_set() const override { return key_set; }
  fk::Outcome ha_set(bool on) override {
    ha_on = on;
    return fk::Outcome::ok();
  }
  fk::Outcome ha_key(uint8_t out[32]) override {
    std::memset(out, 0x33, 32);
    return fk::Outcome::ok();
  }
  fk::Outcome ha_key_new(uint8_t out[32]) override {
    new_keys++;
    std::memset(out, 0x44, 32);
    return fk::Outcome::ok();
  }
  fk::Controller *room_c = nullptr;  // HA_ROOM_SET: the hub's path, here straight to the controller
  int room_sets = 0;
  fk::Outcome set_ha_room_entity(const char *id, size_t len) override {
    if (room_c == nullptr)
      return fk::BoardSettings::set_ha_room_entity(id, len);
    room_sets++;
    return room_c->set_ha_entity(id, len) ? fk::Outcome::ok() : fk::Outcome::refuse(Result::OUT_OF_RANGE, "x");
  }
};

static uint16_t u16(const uint8_t *p) { return uint16_t(p[0] | (p[1] << 8)); }
static int32_t i32(const uint8_t *p) { return int32_t(uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24)); }

struct Rig {
  FakeHeater h;
  fk::Controller c{&h};
  FakeLink link;
  FakeBoard board;
  uint8_t out[ble::RESULT_MAX];
  size_t n = 0;
  size_t cmd(std::initializer_list<uint8_t> bytes) { return cmdv(std::vector<uint8_t>(bytes)); }
  size_t cmdv(const std::vector<uint8_t> &in) {
    n = ble::handle_command(in.data(), in.size(), c, link, board, out, sizeof(out));
    return n;
  }
  Result res() const { return Result(out[2]); }
  std::string text() const { return std::string((const char *) out + 3, n - 3); }
};

// HA_ROOM_SET: the same as Home Assistant's "Room temperature sensor" text. A bad entity id is
// refused before the board sees it; n = 0 clears; a board without the sensor refuses.
static void test_ha_room_set() {
  Rig r;
  r.cmd({1, ble::op::HA_ROOM_SET, 0});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  r.board.room_c = &r.c;
  const std::string id = "sensor.bedroom_temperature";
  std::vector<uint8_t> in = {2, ble::op::HA_ROOM_SET, uint8_t(id.size())};
  in.insert(in.end(), id.begin(), id.end());
  r.cmdv(in);
  CHECK(r.res() == Result::OK && r.n == 3);
  CHECK(id == r.c.ha_entity());
  r.cmd({3, ble::op::HA_ROOM_STATUS});
  CHECK(r.res() == Result::OK && (r.out[3] & 0x02) && r.out[6] == id.size());
  r.cmd({4, ble::op::HA_ROOM_SET, 7, 'S', 'e', 'n', 's', 'o', 'r', '!'});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  CHECK_EQ(r.board.room_sets, 1);
  CHECK(id == r.c.ha_entity());
  r.cmd({5, ble::op::HA_ROOM_SET, 3, 'a', '.', 'b', 'c'});
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({6, ble::op::HA_ROOM_SET});
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({7, ble::op::HA_ROOM_SET, 0});
  CHECK(r.res() == Result::OK);
  CHECK(r.c.ha_entity()[0] == '\0');
}

// PUMP_SIZE_SET: the size and how (the rescale itself: test_controller.cpp).
static void test_pump_size_set() {
  Rig r;
  r.cmd({1, ble::op::PUMP_SIZE_SET, 0xA0, 0x00, 2});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({2, ble::op::PUMP_SIZE_SET, 0xA0, 0x00});
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({3, ble::op::PUMP_SIZE_SET, 0xA0, 0x00, 0});  // 16.0 mL, the rates stay
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.c.tuning().extra(fk::F_PUMP_SIZE), 160);
  r.cmd({4, ble::op::PUMP_SIZE_SET, 0xA0, 0x00, 1});  // no pump rate settings on this heater
  CHECK(r.res() == Result::NOT_SUPPORTED);
}

static void test_uuid() {
  uint8_t b[16];
  ble::uuid_bytes(0x1002, b);
  // 81ce1002-024c-414c-9ca7-e0972fed52ee, least significant byte first
  const uint8_t want[16] = {0xee, 0x52, 0xed, 0x2f, 0x97, 0xe0, 0xa7, 0x9c,
                            0x4c, 0x41, 0x4c, 0x02, 0x02, 0x10, 0xce, 0x81};
  CHECK(std::memcmp(b, want, 16) == 0);
}

static void test_info() {
  uint8_t out[ble::INFO_MAX];
  fk::BoardInfo p;
  p.pin_changed = true;
  p.wifi = fk::WifiState::CONNECTED;
  p.ha = fk::HaState::WAITING;
  p.version[0] = 1, p.version[1] = 2, p.version[2] = 3;
  p.build_utc = 1795000000u;
  CHECK_EQ(ble::encode_info(0xFFFFFFFFu, p, out), 20);
  CHECK_EQ(out[16], 0);  // no name
  CHECK(out[17] == 0 && out[18] == 0 && out[19] == 0);  // the safety MCU not known yet
  // The heater's name after the fixed part: u8 length, the UTF-8 bytes.
  // Then the safety MCU's version.
  std::strcpy(p.name, "Garage heater");
  p.safety_version[0] = 0, p.safety_version[1] = 1, p.safety_version[2] = 16;
  CHECK_EQ(ble::encode_info(0xFFFFFFFFu, p, out), 17 + 13 + 3);
  CHECK(out[16] == 13 && std::memcmp(out + 17, "Garage heater", 13) == 0);
  CHECK(out[30] == 0 && out[31] == 1 && out[32] == 16);
  p.name[0] = 0;
  CHECK_EQ(out[0], 1);
  CHECK_EQ(out[1], 2);
  CHECK_EQ(out[2], 0x42);  // the PIN changed; not set up (bit 2); records revision (bits 4-7) is 4 in every 1.x: released
                           // apps refuse a board with another one
  // The heater's bits 0-3 and 5, bit 4 (the wired sensor port), bit 7 (Bluetooth thermometers),
  // bit 10 (a Home Assistant room sensor), bit 11 (the heater's fault log), bit 14 (room readings
  // through the HTTP API); bit 6 (the board's) is always set.
  CHECK_EQ(u16(out + 3), 0x4CFF);
  CHECK_EQ(out[5], 2);
  CHECK_EQ(out[6], 1);
  CHECK(out[7] == 1 && out[8] == 2 && out[9] == 3);
  CHECK_EQ(uint32_t(i32(out + 10)), 1795000000u);
  p.can_update = true;
  ble::encode_info(0, p, out);
  CHECK_EQ(u16(out + 3), 0x0140);  // bit 8: board firmware updates; bit 6 always
  p.can_update = false;
  p.pin_changed = true;
  ble::encode_info(fk::cap::FAN_ONLY, p, out);
  CHECK_EQ(u16(out + 3), 0x0041);
  CHECK_EQ(out[2], 0x42);
  p.configured = true;  // set up: bit 2
  ble::encode_info(0, p, out);
  CHECK_EQ(out[2], 0x46);
  p.configured = false;
  CHECK_EQ(u16(out + 14), 0);
  // Pairing locked by failed PINs, with the seconds left.
  p.pin_changed = false;
  p.pairing_locked = true;
  p.pairing_wait_s = 300;
  ble::encode_info(0, p, out);
  CHECK_EQ(out[2], 0x41);
  CHECK_EQ(u16(out + 14), 300);
  p.pairing_locked = false;  // the seconds count only while locked
  ble::encode_info(0, p, out);
  CHECK_EQ(out[2], 0x40);  // bit 3 is not used and stays 0
  CHECK_EQ(u16(out + 14), 0);
}

static void test_state_and_telemetry() {
  fk::Status s;
  uint8_t out[64];
  // Everything unknown.
  s.target_c = NAN;
  CHECK_EQ(ble::encode_state(s, out), 40);
  CHECK_EQ(out[39], 0xFF);  // no soot meter
  CHECK_EQ(out[32], 0);  // the heater's fault log: empty, or none
  CHECK(i32(out + 33) == 0 && u16(out + 37) == 0);  // no start to come
  CHECK_EQ(out[0], 0);
  CHECK_EQ(u16(out + 4), 0x8000);
  CHECK_EQ(u16(out + 6), 0x8000);
  CHECK_EQ(out[12], 0);       // not running
  CHECK_EQ(out[13], 0);       // nothing staged
  CHECK_EQ(u16(out + 16), 0xFFFF);
  CHECK_EQ(u16(out + 18), 0);  // no alerts, nothing automatic, no tank
  CHECK_EQ(out[20], 0);
  CHECK_EQ(out[21], 0xFF);
  CHECK_EQ(out[22], 0);       // no stop waits for the heater
  CHECK_EQ(out[23], 0xFF);    // no timer run
  CHECK_EQ(i32(out + 24), 0);
  CHECK_EQ(i32(out + 28), 0);  // no run
  // During the stop or the cooldown, State still names the source that started the run.
  s.ending_source = Source::TIMER;
  ble::encode_state(s, out);
  CHECK_EQ(out[12], uint8_t(Source::TIMER));
  s.ending_source = Source::NONE;
  CHECK_EQ(ble::encode_telemetry(s, out), 59);
  CHECK_EQ(out[54], 0);  // no parts
  CHECK(out[45] == 0 && out[46] == 0 && out[47] == 0);  // nothing asked, no trim
  CHECK_EQ(u16(out + 48), 0x8000);                      // no board temperature
  CHECK_EQ(u16(out + 0), 0x8000);
  CHECK_EQ(u16(out + 2), 0x8000);
  for (int at : {4, 6, 8, 10, 12, 14, 16, 20, 24, 50})
    CHECK_EQ(u16(out + at), 0xFFFF);
  CHECK_EQ(out[18], 0xFF);
  CHECK_EQ(u16(out + 22), 0x8000);
  CHECK_EQ(uint32_t(i32(out + 26)), 0xFFFFFFFFu);
  CHECK_EQ(out[30], 0);  // CO sensor not fitted
  CHECK_EQ(i32(out + 31), 0);  // no run
  for (int at : {35, 37, 39, 52})
    CHECK_EQ(u16(out + at), 0x8000);  // no room reading from any source
  s.room_wired_c = 18.25f;
  s.room_ha_c = -2.0f;
  ble::encode_telemetry(s, out);
  CHECK_EQ(int16_t(u16(out + 35)), 183);
  CHECK_EQ(int16_t(u16(out + 37)), -20);
  CHECK_EQ(u16(out + 39), 0x8000);
  s.room_wired_c = NAN;
  s.room_ha_c = NAN;
  s.board_temp_c = 41.26f;
  ble::encode_telemetry(s, out);
  CHECK_EQ(int16_t(u16(out + 48)), 413);
  s.board_temp_c = NAN;
  // The fuel trim: the altitude's (off: 0x80), the one in effect, the smoothed altitude.
  ble::encode_telemetry(s, out);
  CHECK_EQ(out[41], 0x80);
  CHECK_EQ(out[42], 0);
  CHECK_EQ(u16(out + 43), 0x8000);
  s.altitude_trim_pct = -17;
  s.fuel_trim_pct = -12;
  s.altitude_smoothed_m = 1712.6f;
  ble::encode_telemetry(s, out);
  CHECK_EQ(int8_t(out[41]), -17);
  CHECK_EQ(int8_t(out[42]), -12);
  CHECK_EQ(int16_t(u16(out + 43)), 1713);
  s.altitude_trim_pct = INT8_MIN;
  s.fuel_trim_pct = 0;
  s.altitude_smoothed_m = NAN;

  s.answering = true;
  s.failsafe_stopped = true;
  s.params_pending = 3;
  s.update_running = true;
  s.mode = Mode::HEAT;
  s.heat_mode = fk::HeatMode::TEMPERATURE;
  s.power = 70;
  s.target_c = 21.5f;
  s.room_c = -3.24f;
  s.room_source = fk::RoomSource::WIRED;
  s.state = fk::HeaterState::HEATING;
  s.control = fk::ControlStatus::RUNNING;
  s.fault = fk::Fault::FLAME_OUT;
  s.prime_left_s = 12;
  s.failsafe_left_s = 600;
  s.heat_source = Source::HOME_ASSISTANT;
  ble::encode_state(s, out);
  CHECK_EQ(out[0], 0x03);  // bit 3 stays 0: heater state 8 shows an update
  s.thermo_paused = true;
  ble::encode_state(s, out);
  CHECK_EQ(out[0], 0x43);  // bit 6: the thermostat holds the run off
  s.thermo_paused = false;
  s.self_test_failed = 1u << 4;  // the pump drew no current at power-up
  ble::encode_state(s, out);
  CHECK_EQ(out[0], 0x07);  // bit 2: starts refused until a reset tests again
  s.self_test_failed = 0;
  ble::encode_state(s, out);
  CHECK_EQ(out[1], 1);
  CHECK_EQ(out[2], 1);
  CHECK_EQ(out[3], 70);
  CHECK_EQ(int16_t(u16(out + 4)), 215);
  CHECK_EQ(int16_t(u16(out + 6)), -32);
  CHECK_EQ(out[8], 3);
  CHECK_EQ(out[9], 3);
  CHECK_EQ(out[10], 2);  // running
  CHECK_EQ(out[11], 8);
  CHECK_EQ(out[12], 1);
  CHECK_EQ(out[13], 3);
  CHECK_EQ(u16(out + 14), 12);
  CHECK_EQ(u16(out + 16), 600);
  s.failsafe_left_s = 70000;  // held below the marker
  ble::encode_state(s, out);
  CHECK_EQ(u16(out + 16), 0xFFFF);
  s.fault_log_seq = 201;  // the heater's fault log's newest entry: read it again when this changes
  ble::encode_state(s, out);
  CHECK_EQ(out[32], 201);

  s.heat_exchanger_c = 187.26f;
  s.supply_v = 12.34f;
  s.fan_rpm = 3412.0f;
  s.pump_hz = 2.8f;
  s.glow_w = 0.0f;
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
  s.co_state = 3;
  ble::encode_telemetry(s, out);
  CHECK_EQ(int16_t(u16(out + 0)), 1873);
  CHECK_EQ(int16_t(u16(out + 2)), -120);
  CHECK_EQ(u16(out + 4), 1234);
  CHECK_EQ(u16(out + 6), 3412);
  CHECK_EQ(u16(out + 8), 786);
  CHECK_EQ(u16(out + 10), 280);
  CHECK_EQ(u16(out + 12), 0);
  CHECK_EQ(u16(out + 14), 950);
  CHECK_EQ(u16(out + 16), 804);
  CHECK_EQ(out[18], 55);
  CHECK_EQ(out[19], 8);
  CHECK_EQ(u16(out + 20), 3);
  CHECK_EQ(int16_t(u16(out + 22)), 1712);
  CHECK_EQ(u16(out + 24), 10133);
  CHECK_EQ(i32(out + 26), 123456);
  CHECK_EQ(out[30], 3);
  // The encoder holds an out-of-range value at the limit and never wraps it into a marker.
  s.supply_v = 900.0f;
  s.heat_exchanger_c = -5000.0f;
  ble::encode_telemetry(s, out);
  CHECK_EQ(u16(out + 4), 65534);
  CHECK_EQ(int16_t(u16(out + 0)), -32767);
}

static void test_commands() {
  Rig r;
  // Malformed.
  CHECK_EQ(r.cmd({}), 0);
  CHECK_EQ(r.cmd({0, ble::op::SET_POWER, 3}), 0);  // id 0 is for events
  CHECK_EQ(r.cmd({9}), 3 + 9);
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({9, ble::op::SET_POWER});
  CHECK(r.res() == Result::BAD_LENGTH);
  CHECK_EQ(r.out[0], 9);
  CHECK_EQ(r.out[1], ble::op::SET_POWER);
  r.cmd({9, ble::op::SET_POWER, 3, 4});
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({9, 0x05});
  CHECK(r.res() == Result::UNKNOWN_OPCODE);
  CHECK(r.h.calls.empty());

  // The heater does not answer: the board refuses a start with the backend's reason, and keeps a power.
  r.h.st.answering = false;
  r.cmd({1, ble::op::SET_MODE, 1});
  CHECK(r.res() == Result::NO_REPLY);
  CHECK(r.text() == "the heater does not answer");
  r.cmd({2, ble::op::SET_POWER, 60});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.h.st.power, 60);
  r.cmd({2, ble::op::SET_POWER, 1});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.h.st.power, 1);
  r.cmd({2, ble::op::SET_POWER, 0});  // the scale starts at 1 %
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({2, ble::op::SET_POWER, 101});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  CHECK_EQ(r.h.st.power, 1);

  // An opcode nobody uses.
  r.cmd({3, 0x05, 1});
  CHECK(r.res() == Result::UNKNOWN_OPCODE);
  r.h.st.answering = true;

  // SET_MODE cannot prime: that needs PRIME_START with the confirmation.
  r.cmd({4, ble::op::SET_MODE, 3});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({5, ble::op::PRIME_START, 0x00});
  CHECK(r.res() == Result::NOT_CONFIRMED);
  CHECK(r.h.st.mode == Mode::OFF);
  r.cmd({5, ble::op::PRIME_START, ble::PRIME_CONFIRM});
  CHECK(r.res() == Result::OK);
  CHECK(r.h.st.mode == Mode::PRIME);
  CHECK_EQ(int(r.c.status().run_source), int(Source::PHONE));
  r.cmd({6, ble::op::PRIME_STOP});
  CHECK(r.res() == Result::OK);
  CHECK(r.h.st.mode == Mode::OFF);

  r.cmd({7, ble::op::SET_MODE, 1});
  CHECK(r.res() == Result::OK);
  CHECK(r.h.st.mode == Mode::HEAT);
  r.cmd({8, ble::op::SET_HEAT_MODE, 1});
  CHECK(r.res() == Result::OK);
  CHECK(r.c.status().heat_mode == fk::HeatMode::TEMPERATURE);  // held by the controller
  r.cmd({8, ble::op::SET_HEAT_MODE, 2});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  // 22.5 C = 225 = 0x00E1; -1 C = 0xFFF6 (out of range); the "unknown" marker.
  r.cmd({9, ble::op::SET_TARGET, 0xE1, 0x00});
  CHECK(r.res() == Result::OK);
  CHECK(r.h.st.target_c == 22.5f);
  r.cmd({9, ble::op::SET_TARGET, 0xF6, 0xFF});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({9, ble::op::SET_TARGET, 0x00, 0x80});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({10, ble::op::SET_ROOM_SOURCE, 0});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({10, ble::op::SET_ROOM_SOURCE, 3});
  CHECK(r.res() == Result::NOT_SUPPORTED);  // no wired sensor port
  r.c.set_wired_room(true);
  r.cmd({10, ble::op::SET_ROOM_SOURCE, 3});
  CHECK(r.res() == Result::OK);
  CHECK(r.c.status().room_source == fk::RoomSource::WIRED);

  r.cmd({11, ble::op::FORGET_ME});
  CHECK(r.link.me == 1 && !r.link.bond);
  // MAC-43: the production bench removes its bond too, over Bluetooth only, and reads the counts.
  r.cmd({12, ble::op::FORGET_ME, 0x01});
  CHECK(r.res() == Result::OK && r.link.me == 2 && r.link.bond);
  r.cmd({13, ble::op::FORGET_ME, 0x02});
  CHECK(r.res() == Result::OUT_OF_RANGE && r.link.me == 2);
  r.link.t = fk::Transport::WIFI;
  r.cmd({14, ble::op::FORGET_ME, 0x01});
  CHECK(r.res() == Result::BLUETOOTH_ONLY && r.link.me == 2);
  r.link.t = fk::Transport::BLUETOOTH;
  CHECK_EQ(r.cmd({15, ble::op::PAIRINGS}), 3u + 4);
  CHECK(r.out[3] == 1 && r.out[4] == 8 && r.out[5] == 2 && r.out[6] == 8);
}

static std::vector<uint8_t> with_fields(uint8_t req, uint8_t opcode, const std::string &a, const std::string &b) {
  std::vector<uint8_t> v = {req, opcode, uint8_t(a.size())};
  v.insert(v.end(), a.begin(), a.end());
  v.push_back(uint8_t(b.size()));
  v.insert(v.end(), b.begin(), b.end());
  return v;
}

static void test_board_commands() {
  Rig r;
  // Commands over Wi-Fi run with their own source.
  r.link.t = fk::Transport::WIFI;
  r.cmd({2, ble::op::SET_MODE, 1});
  CHECK_EQ(int(r.c.status().run_source), int(Source::WIFI_APP));
  r.cmd({3, ble::op::SET_MODE, 0});
  // Source 8 is not used: it has no name.
  CHECK(std::strcmp(fk::source_name(Source(8)), "None") == 0);

  // HISTORY_READ: refused on a board that keeps none, and for 0 records.
  r.cmd({6, ble::op::HISTORY_READ, 0, 0, 0, 0, 11});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  r.cmd({6, ble::op::HISTORY_READ, 0, 0, 0, 0});
  CHECK(r.res() == Result::BAD_LENGTH);

  // BOARD_IDS: u8 n, the serial, the Wi-Fi MAC, the Bluetooth address; n = 0 when there is none.
  CHECK_EQ(r.cmd({6, ble::op::BOARD_IDS}), 3 + 1 + 10 + 12);
  CHECK(r.out[3] == 10 && std::string((const char *) r.out + 4, 10) == "FK2-000123");
  CHECK(r.out[14] == 0x02 && r.out[19] == 0x56 && r.out[20] == 0x02 && r.out[25] == 0x58);
  r.board.has_serial = false;
  CHECK_EQ(r.cmd({6, ble::op::BOARD_IDS}), 3 + 1 + 12);
  CHECK(r.res() == Result::OK && r.out[3] == 0 && r.out[4] == 0x02 && r.out[15] == 0x58);
  r.cmd({6, ble::op::BOARD_IDS, 0});
  CHECK(r.res() == Result::BAD_LENGTH);

  // SET_NAME: 0-29 bytes of UTF-8 text; anything else is refused and leaves the name alone.
  r.cmd({5, ble::op::SET_NAME, 'G', 0xC3, 0xBC, 'n', 't', 'e', 'r'});  // "Günter"
  CHECK(r.res() == Result::OK && r.board.name == "G\xC3\xBCnter");
  std::vector<uint8_t> longest = {5, ble::op::SET_NAME};
  for (int i = 0; i < 9; i++)
    longest.insert(longest.end(), {0xE2, 0x9D, 0x84});  // 27 bytes of snowflakes
  longest.insert(longest.end(), {'o', 'k'});
  r.cmdv(longest);
  CHECK(r.res() == Result::OK && r.board.name.size() == 29);
  longest.push_back('!');
  r.cmdv(longest);
  CHECK(r.res() == Result::OUT_OF_RANGE && r.board.name.size() == 29);
  const std::vector<std::vector<uint8_t>> bad_names = {
      {'A', 0xC3},              // cut short
      {0xC0, 0xAF},             // overlong '/'
      {0xED, 0xA0, 0x80},       // a surrogate
      {0xF4, 0x90, 0x80, 0x80}, // above U+10FFFF
      {'A', 0x0A, 'B'},         // a control character
      {'A', 0x7F},              // DEL
      {0xC2, 0x85},             // a C1 control (NEL)
      {0x80},                   // a stray continuation byte
  };
  for (const auto &b : bad_names) {
    std::vector<uint8_t> c = {5, ble::op::SET_NAME};
    c.insert(c.end(), b.begin(), b.end());
    r.cmdv(c);
    CHECK(r.res() == Result::OUT_OF_RANGE && r.board.name.size() == 29);
  }
  r.cmd({5, ble::op::SET_NAME});  // empty: the board's default
  CHECK(r.res() == Result::OK && r.board.name.empty());

  // WIFI_KEY: Bluetooth only.
  r.cmd({4, ble::op::WIFI_KEY});
  CHECK(r.res() == Result::BLUETOOTH_ONLY);
  r.link.t = fk::Transport::BLUETOOTH;
  CHECK_EQ(r.cmd({4, ble::op::WIFI_KEY}), 3 + 49);
  CHECK_EQ(r.out[3 + 48], 0xFF);  // the fake link has no slot
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.out[3], 0x11);
  CHECK_EQ(r.out[3 + 16], 0x22);

  // PIN_SET
  r.cmd({5, ble::op::PIN_SET, 0x3F, 0x42, 0x0F, 0x00});  // 999999
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.board.pin, 999999);
  r.cmd({5, ble::op::PIN_SET, 0x40, 0x42, 0x0F, 0x00});  // 1000000
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({5, ble::op::PIN_SET, 1, 2, 3});
  CHECK(r.res() == Result::BAD_LENGTH);

  // 0x41 is not used: an unknown opcode.
  r.cmdv(with_fields(6, 0x41, "", "correct horse"));
  CHECK(r.res() == Result::UNKNOWN_OPCODE);

  // Wi-Fi
  CHECK_EQ(r.cmd({7, ble::op::WIFI_STATUS}), 3 + 6 + 1 + 18 + 4);
  CHECK_EQ(r.out[3], 2);
  CHECK_EQ(int8_t(r.out[4]), -61);
  CHECK_EQ(r.out[5], 192);
  CHECK_EQ(r.out[9], 18);  // the host name, then the SSID
  CHECK(std::string((const char *) r.out + 10, 18) == "flamekeeper-a1b2c3");
  CHECK(std::string((const char *) r.out + 28, 4) == "Home");
  r.cmdv(with_fields(8, ble::op::WIFI_SET, "HomeAP", "password1"));
  CHECK(r.res() == Result::OK);
  CHECK(r.board.ssid == "HomeAP" && r.board.wifi_pw == "password1");
  r.cmdv(with_fields(8, ble::op::WIFI_SET, "Open", ""));
  CHECK(r.res() == Result::OK);
  r.cmdv(with_fields(8, ble::op::WIFI_SET, "", "password1"));
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmdv(with_fields(8, ble::op::WIFI_SET, std::string(33, 's'), "password1"));
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmdv(with_fields(8, ble::op::WIFI_SET, "HomeAP", "1234567"));
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmdv(with_fields(8, ble::op::WIFI_SET, "HomeAP", std::string(64, 'p')));
  CHECK(r.res() == Result::OUT_OF_RANGE);
  std::vector<uint8_t> bad = with_fields(8, ble::op::WIFI_SET, "HomeAP", "password1");
  bad.push_back(0);  // a trailing byte
  r.cmdv(bad);
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({8, ble::op::WIFI_SET, 5, 'a'});  // the field runs past the end
  CHECK(r.res() == Result::BAD_LENGTH);
  // The longest command fits COMMAND_MAX.
  CHECK(with_fields(8, ble::op::WIFI_SET, std::string(32, 's'), std::string(63, 'p')).size() <= ble::COMMAND_MAX);
  r.cmd({9, ble::op::WIFI_OFF});
  CHECK_EQ(r.board.wifi_offs, 1);

  // Home Assistant
  CHECK_EQ(r.cmd({10, ble::op::HA_STATUS}), 4);
  CHECK_EQ(r.out[3], 0);
  r.cmd({11, ble::op::HA_SET, 1});
  CHECK(r.res() == Result::OK);
  CHECK(r.board.ha_on);
  r.cmd({11, ble::op::HA_SET, 2});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  CHECK_EQ(r.cmd({12, ble::op::HA_KEY}), 3 + 32);
  CHECK_EQ(r.out[3], 0x33);
  CHECK_EQ(r.cmd({13, ble::op::HA_KEY_NEW}), 3 + 32);
  CHECK_EQ(r.out[3], 0x44);
  CHECK_EQ(r.board.new_keys, 1);
  // A switch restarts the board, so the board refuses it while the heater runs.
  r.cmd({14, ble::op::SET_MODE, 1});
  r.cmd({15, ble::op::HA_SET, 0});
  CHECK(r.res() == Result::NOT_OFF);
  CHECK(r.board.ha_on);
  r.cmd({16, ble::op::SET_MODE, 0});
  r.cmd({17, ble::op::HA_SET, 0});
  CHECK(r.res() == Result::OK);
}

// The factory reset from the app needs a paired phone over Bluetooth and the user's confirmation.
// The reset restarts the board, so the board refuses it while the heater runs, stops, cools down or
// gets an update.
static void test_factory_reset() {
  Rig r;
  r.h.st.answering = true;
  r.c.refresh();
  r.link.t = fk::Transport::WIFI;
  r.cmd({1, ble::op::FACTORY_RESET, ble::RESET_CONFIRM});
  CHECK(r.res() == Result::BLUETOOTH_ONLY);
  r.link.t = fk::Transport::RELAY;
  r.cmd({1, ble::op::FACTORY_RESET, ble::RESET_CONFIRM});
  CHECK(r.res() == Result::BLUETOOTH_ONLY);
  r.link.t = fk::Transport::HTTP_API;
  r.cmd({1, ble::op::FACTORY_RESET, ble::RESET_CONFIRM});
  CHECK(r.res() == Result::BLUETOOTH_ONLY);
  r.link.t = fk::Transport::BLUETOOTH;
  r.cmd({2, ble::op::FACTORY_RESET, 0x00});
  CHECK(r.res() == Result::NOT_CONFIRMED);
  r.cmd({2, ble::op::FACTORY_RESET});
  CHECK(r.res() == Result::BAD_LENGTH);
  CHECK_EQ(r.board.resets, 0);
  // A run, then its cooldown: refused.
  r.cmd({3, ble::op::SET_MODE, 1});
  r.cmd({4, ble::op::FACTORY_RESET, ble::RESET_CONFIRM});
  CHECK(r.res() == Result::NOT_OFF && r.text() == "turn the heater off first");
  r.cmd({5, ble::op::SET_MODE, 0});
  r.h.st.state = fk::HeaterState::COOLING;
  r.c.refresh();
  r.cmd({6, ble::op::FACTORY_RESET, ble::RESET_CONFIRM});
  CHECK(r.res() == Result::NOT_OFF);
  r.h.st.state = fk::HeaterState::OFF;
  r.h.st.update_running = true;
  r.c.refresh();
  r.cmd({7, ble::op::FACTORY_RESET, ble::RESET_CONFIRM});
  CHECK(r.res() == Result::BUSY);
  CHECK_EQ(r.board.resets, 0);
  r.h.st.update_running = false;
  r.c.refresh();
  // The board's own refusal goes to the app. When the heater is off and idle, the reset starts.
  r.board.reset_result = fk::Outcome::refuse(Result::BUSY, "a board firmware update is being installed");
  r.cmd({8, ble::op::FACTORY_RESET, ble::RESET_CONFIRM});
  CHECK(r.res() == Result::BUSY);
  r.board.reset_result = fk::Outcome::ok();
  CHECK_EQ(r.cmd({9, ble::op::FACTORY_RESET, ble::RESET_CONFIRM}), 3u);
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.board.resets, 1);
}

static void test_update_commands() {
  Rig r;
  // No updater in this build: refused, capability bit 8 off.
  r.cmd({1, ble::op::UPDATE_STATUS});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  FakeUpdater u;
  r.board.upd = &u;
  std::vector<uint8_t> begin = {2, ble::op::UPDATE_BEGIN, 0x40, 0x42, 0x0F, 0x00};  // 1000000 bytes
  for (int i = 0; i < 32; i++)
    begin.push_back(uint8_t(i));
  u.offset = 8192;  // a resumed update
  CHECK_EQ(r.cmdv(begin), 9);
  CHECK(r.res() == Result::OK && u.size == 1000000 && u.sha[31] == 31);
  CHECK_EQ(uint32_t(i32(r.out + 3)), 8192u);
  CHECK_EQ(u16(r.out + 7), 240);
  // Over Wi-Fi or the relay: refused, the update goes over Bluetooth only.
  r.link.t = fk::Transport::WIFI;
  r.cmdv(begin);
  CHECK(r.res() == Result::BLUETOOTH_ONLY && r.text() == "firmware updates go over Bluetooth");
  r.link.t = fk::Transport::BLUETOOTH;
  begin.pop_back();
  r.cmdv(begin);
  CHECK(r.res() == Result::BAD_LENGTH);
  begin.push_back(31);
  u.begin_result = fk::Outcome::refuse(Result::NOT_OFF, "the heater is not off yet");
  r.cmdv(begin);
  CHECK(r.res() == Result::NOT_OFF && r.text() == "the heater is not off yet");
  // Status: state, size, received, SHA-256, last result.
  CHECK_EQ(r.cmd({3, ble::op::UPDATE_STATUS}), 3u + 42u);
  CHECK(r.out[3] == 1 && uint32_t(i32(r.out + 4)) == 1000000u && uint32_t(i32(r.out + 8)) == 8192u);
  CHECK(r.out[12] == 0 && r.out[43] == 31 && r.out[44] == 2);
  u.finish_result = fk::Outcome::refuse(Result::BAD_IMAGE, "not signed");
  r.cmd({4, ble::op::UPDATE_FINISH});
  CHECK(r.res() == Result::BAD_IMAGE && u.finishes == 1);
  r.cmd({5, ble::op::UPDATE_ABORT});
  CHECK(r.res() == Result::OK && u.aborts == 1);
  r.cmd({6, ble::op::UPDATE_ABORT, 0});
  CHECK(r.res() == Result::BAD_LENGTH);
  // State flag bit 4 while it runs.
  fk::Status s;
  s.board_updating = true;
  uint8_t st[ble::STATE_SIZE];
  ble::encode_state(s, st);
  CHECK(st[0] & 0x10);
}

static void test_relay_commands() {
  Rig r;
  r.cmd({1, ble::op::RELAY_STATUS});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  FakeRelay fr;
  r.board.rel = &fr;
  // Status, off: on 0, state 0, id, since never, phones 0, default host.
  CHECK_EQ(r.cmd({2, ble::op::RELAY_STATUS}), 3u + 1 + 1 + 16 + 4 + 1 + 1);
  CHECK(r.out[5] == 0x60);
  // The key the live records are signed with.
  CHECK_EQ(r.cmd({9, ble::op::RELAY_KEY}), 3u + 65);
  CHECK(r.out[3] == 0x04 && r.out[67] == 0x7E);
  CHECK_EQ(r.cmd({2, ble::op::RELAY_STATUS}), 3u + 1 + 1 + 16 + 4 + 1 + 1);
  CHECK(r.out[3] == 0 && r.out[4] == 0 && r.out[5] == 0x60 && r.out[20] == 0x6F);
  CHECK(uint32_t(i32(r.out + 21)) == 0xFFFFFFFFu && r.out[25] == 0 && r.out[26] == 0);
  // On with a host.
  std::vector<uint8_t> set = {3, ble::op::RELAY_SET, 1, 9};
  for (char ch : std::string("relay.lan"))
    set.push_back(uint8_t(ch));
  r.cmdv(set);
  CHECK(r.res() == Result::OK && fr.on && fr.host == "relay.lan");
  CHECK_EQ(r.cmd({4, ble::op::RELAY_STATUS}), 3u + 24 + 9);
  CHECK(r.out[3] == 1 && r.out[4] == 2 && r.out[26] == 9 && std::memcmp(r.out + 27, "relay.lan", 9) == 0);
  // Default host; bad host; bad lengths; a value other than 0 or 1.
  r.cmd({5, ble::op::RELAY_SET, 1, 0});
  CHECK(r.res() == Result::OK && fr.host.empty());
  r.cmd({6, ble::op::RELAY_SET, 1, 3, 'a', ' ', 'b'});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({7, ble::op::RELAY_SET, 1, 3, 'a'});
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({8, ble::op::RELAY_SET, 2, 0});
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({9, ble::op::RELAY_SET, 0, 0});
  CHECK(r.res() == Result::OK && !fr.on);
  // Capability bit 9 and State flag bit 5.
  fk::BoardInfo p;
  p.has_relay = true;
  uint8_t info[ble::INFO_MAX];
  ble::encode_info(0, p, info);
  CHECK(u16(info + 3) == 0x0240);
  fk::Status s;
  s.relay_phones = 1;
  uint8_t st[ble::STATE_SIZE];
  ble::encode_state(s, st);
  CHECK(st[0] & 0x20);
}

static void test_unsupported() {
  Rig r;
  r.h.caps = 0;
  r.cmd({1, ble::op::SET_MODE, 2});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  r.cmd({1, ble::op::PRIME_START, ble::PRIME_CONFIRM});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  // No heater parameters: the table is the board's own (fuel trim first).
  r.cmd({1, ble::op::PARAM_DESCRIBE, 0});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(u16(r.out + 3 + 2), fk::T_FUEL_TRIM);
  CHECK_EQ(r.out[3 + 1], fk::Tuning::count());
  r.cmd({1, ble::op::PARAM_DESCRIBE, uint8_t(fk::Tuning::count())});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({1, ble::op::PARAM_APPLY});
  CHECK(r.res() == Result::NOT_SUPPORTED);
}

static void test_heater_log() {
  Rig r;
  // No fault log in this heater: not supported, either way.
  r.cmd({1, ble::op::HEATER_LOG, 0});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  r.cmd({2, ble::op::HEATER_LOG_CLEAR});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  CHECK_EQ(r.h.log_clears, 0);
  // Ten entries, newest first: a page of 8, then 2. Each entry is the link's 14 bytes.
  r.h.caps |= fk::cap::FAULT_LOG;
  for (int i = 10; i >= 1; i--) {
    fk::HeaterLogEntry e;
    e.kind = i == 1 ? fk::HEATER_LOG_RESET : fk::HEATER_LOG_FAULT;
    e.code = uint8_t(i == 1 ? 2 : 6);
    e.why = 5;
    e.step = 6;
    e.seq = uint8_t(i);
    e.board_c = -12;
    e.hx_c10 = 2513;
    e.supply_cv = 2380;
    e.uptime_s = 0x01020304u;
    r.h.log.push_back(e);
  }
  r.h.st.fault_log_count = 10;
  r.h.st.fault_log_seq = 10;
  r.cmd({3, ble::op::HEATER_LOG, 0});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.n, 3 + 1 + 8 * 14);
  CHECK(r.n <= ble::RESULT_MAX);
  CHECK_EQ(r.out[3], 10);  // entries in the log
  const uint8_t first[14] = {1, 6, 5, 6, 10, 0xF4, 0xD1, 0x09, 0x4C, 0x09, 4, 3, 2, 1};
  CHECK(std::memcmp(r.out + 4, first, 14) == 0);
  CHECK_EQ(r.out[4 + 7 * 14 + 4], 3);  // the eighth: seq 3
  r.cmd({4, ble::op::HEATER_LOG, 8});
  CHECK_EQ(r.n, 3 + 1 + 2 * 14);
  CHECK(r.out[4 + 14] == 2 && r.out[4 + 14 + 1] == 2 && r.out[4 + 14 + 4] == 1);  // a reset, the watchdog
  r.cmd({5, ble::op::HEATER_LOG, 10});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.n, 3 + 1);
  r.cmd({6, ble::op::HEATER_LOG});
  CHECK(r.res() == Result::BAD_LENGTH);
  // A clear goes through the controller to the heater.
  r.cmd({7, ble::op::HEATER_LOG_CLEAR, 0});
  CHECK(r.res() == Result::BAD_LENGTH);
  r.cmd({8, ble::op::HEATER_LOG_CLEAR});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.h.log_clears, 1);
  r.cmd({9, ble::op::HEATER_LOG, 0});
  CHECK_EQ(r.n, 3 + 1);
  CHECK_EQ(r.out[3], 0);
}

static void test_params() {
  Rig r;
  r.h.params.push_back({{14, fk::pflag::NEEDS_OFF | fk::pflag::DEFAULT_KNOWN, fk::Unit::SECONDS, 1, 20, 150, 5,
                         "Self-test time", fk::ParamGroup::START_UP, fk::ParamLevel::EXPERT, 50},
                        {true, false, 50, 0},
                        "How long the fan runs its check at start-up."});
  r.h.params.push_back({{0x0A01, fk::pflag::BOARD, fk::Unit::RPM, 0, -1000, 1000, 50,
                         "A parameter name that is much longer than forty bytes in all"},
                        {false, false, 0, 0}});
  r.cmd({1, ble::op::PARAM_DESCRIBE, 0});
  CHECK(r.res() == Result::OK);
  const uint8_t *p = r.out + 3;
  CHECK_EQ(p[0], 0);
  CHECK_EQ(p[1], 2 + fk::Tuning::count());  // the heater's two, then the board's own
  CHECK_EQ(u16(p + 2), 14);
  CHECK_EQ(p[4], fk::pflag::NEEDS_OFF | 0x08);  // bit 3: the default is known
  CHECK_EQ(p[5], int(fk::Unit::SECONDS));
  CHECK_EQ(p[6], 1);
  CHECK_EQ(p[7], int(fk::ParamGroup::START_UP));
  CHECK_EQ(p[8], int(fk::ParamLevel::EXPERT));
  CHECK_EQ(i32(p + 9), 20);
  CHECK_EQ(i32(p + 13), 150);
  CHECK_EQ(i32(p + 17), 5);
  CHECK_EQ(i32(p + 21), 50);  // the default
  CHECK(std::string((const char *) p + 25, r.n - 3 - 25) == "Self-test time");
  r.cmd({2, ble::op::PARAM_DESCRIBE, 1});
  CHECK_EQ(r.n, 3 + ble::PARAM_DESC_FIXED + ble::PARAM_NAME_MAX);
  CHECK_EQ(r.out[3 + 4], fk::pflag::BOARD);
  CHECK_EQ(r.out[3 + 7], int(fk::ParamGroup::OTHER));
  CHECK_EQ(i32(r.out + 3 + 9), -1000);
  CHECK_EQ(i32(r.out + 3 + 21), 0);  // no default known
  r.cmd({3, ble::op::PARAM_DESCRIBE, 2});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(u16(r.out + 3 + 2), fk::T_FUEL_TRIM);
  CHECK_EQ(r.out[3 + 4], fk::pflag::BOARD | fk::pflag::DEFAULT_KNOWN);  // every board setting has one
  r.cmd({3, ble::op::PARAM_DESCRIBE, uint8_t(2 + fk::Tuning::count())});
  CHECK(r.res() == Result::OUT_OF_RANGE);

  r.cmd({4, ble::op::PARAM_GET, 14, 0});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.n, 14);
  CHECK_EQ(u16(r.out + 3), 14);
  CHECK_EQ(r.out[5], 0x01);
  CHECK_EQ(i32(r.out + 6), 50);
  CHECK_EQ(i32(r.out + 10), 50);
  // 70 = 0x46; -500 = 0xFFFFFE0C
  r.cmd({5, ble::op::PARAM_SET, 14, 0, 0x46, 0, 0, 0});
  CHECK(r.res() == Result::OK);
  r.cmd({5, ble::op::PARAM_SET, 0x01, 0x0A, 0x0C, 0xFE, 0xFF, 0xFF});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.h.params[1].value.staged_value, -500);
  r.cmd({6, ble::op::PARAM_GET, 14, 0});
  CHECK_EQ(r.out[5], 0x03);
  CHECK_EQ(i32(r.out + 10), 70);
  r.cmd({7, ble::op::PARAM_SET, 14, 0, 0xFF, 0, 0, 0});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({8, ble::op::PARAM_GET, 99, 0});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({9, ble::op::PARAM_APPLY, 1});
  CHECK(r.res() == Result::BAD_LENGTH);  // PARAM_APPLY takes no argument: every Apply saves
  r.cmd({9, ble::op::PARAM_APPLY});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.h.params[0].value.value, 70);
  r.cmd({10, ble::op::PARAM_DISCARD});
  CHECK(r.res() == Result::OK);

  // PARAM_DESCRIBE_ID: the same answer as PARAM_DESCRIBE, by id.
  r.cmd({2, ble::op::PARAM_DESCRIBE, 1});
  std::vector<uint8_t> by_index(r.out + 3, r.out + r.n);
  r.cmd({2, ble::op::PARAM_DESCRIBE_ID, 0x01, 0x0A});
  CHECK(r.res() == Result::OK);
  CHECK(std::vector<uint8_t>(r.out + 3, r.out + r.n) == by_index);
  CHECK_EQ(r.out[3], 1);  // its index
  r.cmd({3, ble::op::PARAM_DESCRIBE_ID, uint8_t(fk::T_MAX_POWER), uint8_t(fk::T_MAX_POWER >> 8)});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(u16(r.out + 3 + 2), fk::T_MAX_POWER);
  CHECK_EQ(i32(r.out + 3 + 13), 100);
  r.cmd({3, ble::op::PARAM_DESCRIBE_ID, uint8_t(fk::F_PUMP_SIZE), uint8_t(fk::F_PUMP_SIZE >> 8)});
  CHECK_EQ(i32(r.out + 3 + 21), 220);  // Pump size's default, 22.0 mL
  r.cmd({3, ble::op::PARAM_DESCRIBE_ID, 99, 0});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({3, ble::op::PARAM_DESCRIBE_ID, 99});
  CHECK(r.res() == Result::BAD_LENGTH);

  // PARAM_HELP: the heater's text, the board's own, none, unknown.
  r.cmd({11, ble::op::PARAM_HELP, 14, 0});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(u16(r.out + 3), 14);
  CHECK(std::string((const char *) r.out + 5, r.n - 5) == "How long the fan runs its check at start-up.");
  r.cmd({12, ble::op::PARAM_HELP, 0x01, 0x0A});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.n, 5);  // a parameter with no description
  r.cmd({13, ble::op::PARAM_HELP, uint8_t(fk::T_CYCLE), uint8_t(fk::T_CYCLE >> 8)});
  CHECK(r.res() == Result::OK);
  CHECK(r.n > 5 + 20);
  CHECK(r.n <= 5 + fk::PARAM_HELP_MAX);
  r.cmd({14, ble::op::PARAM_HELP, 99, 0});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({15, ble::op::PARAM_HELP, 14});
  CHECK(r.res() == Result::BAD_LENGTH);
}

// PARAM_GROUP gives the groups that have parameters, in menu order, with their names. PARAM_DESCRIBE
// gives the group of each parameter.
// GAUGE_MARKS gives the pump and fan settings that the board's YAML names. With no limit setting, the
// fan's limit is the top of the Fan max range. 0xFFFF marks a value the heater lacks or has not sent.
static void test_gauge_marks() {
  Rig r;
  r.cmd({1, ble::op::GAUGE_MARKS});  // nothing named: none of them
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.n, 3 + ble::GAUGE_MARKS_SIZE);
  for (size_t i = 0; i < 8; i++)
    CHECK_EQ(u16(r.out + 4 + 2 * i), 0xFFFF);
  auto add = [&r](uint16_t id, fk::Unit unit, uint8_t dec, int32_t lo, int32_t hi, int32_t v, bool known = true) {
    r.h.params.push_back({{id, 0, unit, dec, lo, hi, 1, "x"}, {known, false, v, 0}});
  };
  add(0x80, fk::Unit::HERTZ, 1, 5, 30, 12);
  add(0x81, fk::Unit::HERTZ, 1, 20, 60, 43);
  add(9, fk::Unit::HERTZ, 1, 20, 60, 55);
  add(0x82, fk::Unit::RPM, 0, 1000, 3000, 1450);
  add(0x83, fk::Unit::RPM, 0, 3000, 5000, 4800);
  r.c.set_gauge_params({0x80, 0x81, 9, 0x82, 0x83, 0, 0, 0});
  r.cmd({2, ble::op::GAUGE_MARKS});
  CHECK(r.res() == Result::OK);
  CHECK_EQ(r.out[3], 0);
  CHECK_EQ(u16(r.out + 4), 120);    // pump min, 0.01 Hz
  CHECK_EQ(u16(r.out + 6), 430);    // pump max
  CHECK_EQ(u16(r.out + 8), 550);    // pump limit: its own setting
  CHECK_EQ(u16(r.out + 10), 1450);  // fan min, rpm
  CHECK_EQ(u16(r.out + 12), 4800);  // fan max
  CHECK_EQ(u16(r.out + 14), 5000);  // fan limit: the top of Fan max's range
  CHECK_EQ(u16(r.out + 16), 0xFFFF);  // no fan-only range of its own
  CHECK_EQ(u16(r.out + 18), 0xFFFF);
  r.h.params[1].value.known = false;  // a value the heater has not told yet
  r.cmd({3, ble::op::GAUGE_MARKS});
  CHECK_EQ(u16(r.out + 6), 0xFFFF);
}

// The frozen core (PROTOCOL.md, Versioning). An app must always read a board's version and update the
// board over Bluetooth. These values never change: a change here breaks old apps and boards.
static void test_frozen_core() {
  static_assert(ble::PROTOCOL_MAJOR == 1, "frozen");
  static_assert(ble::INFO_FIXED == 16, "frozen: Info's head");
  static_assert(ble::op::UPDATE_BEGIN == 0x90 && ble::op::UPDATE_STATUS == 0x91 && ble::op::UPDATE_FINISH == 0x92 &&
                    ble::op::UPDATE_ABORT == 0x93,
                "frozen: the update opcodes");
  static_assert(ble::CAP_BOARD_UPDATE == 1u << 8, "frozen: capability bit 8");
  static_assert(fk::UPDATE_HASH_SIZE == 32, "frozen: UPDATE_BEGIN's SHA-256");
  fk::BoardInfo p;
  p.version[0] = 4, p.version[1] = 5, p.version[2] = 6;
  p.build_utc = 0x11223344u;
  p.can_update = true;
  std::strcpy(p.name, "H");
  uint8_t out[64];
  CHECK_EQ(ble::encode_info(0, p, out), 21);
  CHECK(out[0] == 1 && out[1] == 2);                    // protocol major, board
  CHECK_EQ(out[2] >> 4, ble::RECORDS_REVISION);         // the records revision
  CHECK(u16(out + 3) & 0x0100);                         // board updates
  CHECK(out[7] == 4 && out[8] == 5 && out[9] == 6);     // version
  CHECK_EQ(uint32_t(i32(out + 10)), 0x11223344u);       // build
  CHECK(out[16] == 1 && out[17] == 'H');                // the name after the 16-byte head
  // The Result record: request id, opcode, code, then data or text.
  Rig r;
  r.cmd({7, ble::op::UPDATE_STATUS, 1});
  CHECK(r.out[0] == 7 && r.out[1] == ble::op::UPDATE_STATUS && r.res() != Result::OK);
}

static void test_param_groups() {
  Rig r;
  r.h.params.push_back({{14, fk::pflag::NEEDS_OFF, fk::Unit::SECONDS, 1, 20, 150, 5, "Self-test time",
                         fk::ParamGroup::START_UP, fk::ParamLevel::EXPERT},
                        {true, false, 50, 0}});
  r.h.params.push_back({{2, 0, fk::Unit::UNITLESS, 0, 0, 1, 1, "Mystery"}, {true, false, 0, 0}});  // no group
  // In menu order: thermostat, frost protection, room temperature, fuel use, battery, fuel pump (fuel
  // trim), fan (fan trim), the heater's start-up, altitude, maintenance, then Other.
  const uint8_t want_codes[] = {1, 9, 10, 8, 11, 2, 3, 4, 7, 12, 0};
  const size_t groups = sizeof(want_codes);
  for (size_t i = 0; i < groups; i++) {
    r.cmd({1, ble::op::PARAM_GROUP, uint8_t(i)});
    CHECK(r.res() == Result::OK);
    const uint8_t *p = r.out + 3;
    CHECK_EQ(p[0], i);
    CHECK_EQ(p[1], groups);
    CHECK_EQ(p[2], want_codes[i]);
    std::string name((const char *) p + 3, r.n - 3 - 3);
    CHECK(name == fk::param_group_name(fk::ParamGroup(want_codes[i])));
  }
  r.cmd({2, ble::op::PARAM_GROUP, uint8_t(groups)});
  CHECK(r.res() == Result::OUT_OF_RANGE);
  r.cmd({3, ble::op::PARAM_GROUP});
  CHECK(r.res() == Result::BAD_LENGTH);
  // Every parameter's group is one PARAM_GROUP lists.
  for (size_t i = 0; i < r.c.param_count(); i++) {
    r.cmd({4, ble::op::PARAM_DESCRIBE, uint8_t(i)});
    bool listed = false;
    for (uint8_t code : want_codes)
      listed = listed || r.out[3 + 7] == code;
    CHECK(listed);
  }
}

static void test_events() {
  uint8_t out[ble::RESULT_MAX];
  size_t n = ble::encode_event(fk::Event::PARAM_CHANGED, Result::OK, 0x0102, nullptr, out, sizeof(out));
  CHECK_EQ(n, 5);
  CHECK_EQ(out[0], 0);
  CHECK_EQ(out[1], 3);
  CHECK_EQ(u16(out + 3), 0x0102);
  n = ble::encode_event(fk::Event::FAILSAFE_STOP, Result::OK, 0, "gone", out, sizeof(out));
  CHECK_EQ(n, 7);
  CHECK(std::string((const char *) out + 3, 4) == "gone");
  // The encoder cuts a long text to the record size.
  std::string long_text(200, 'x');
  n = ble::encode_event(fk::Event::PARAMS_APPLIED, Result::REFUSED, 0, long_text.c_str(), out, sizeof(out));
  CHECK_EQ(n, ble::RESULT_MAX);

  fk::WifiStatus w;
  w.ip[0] = 192, w.ip[1] = 168, w.ip[2] = 1, w.ip[3] = 20;
  std::strcpy(w.ssid, "Van");
  n = ble::encode_wifi_event(&w, nullptr, out, sizeof(out));
  CHECK_EQ(n, 3 + 4 + 3);
  CHECK_EQ(out[1], 5);
  CHECK_EQ(out[2], 0);
  CHECK_EQ(out[3], 192);
  n = ble::encode_wifi_event(nullptr, "no answer", out, sizeof(out));
  CHECK_EQ(out[2], 0x2F);
  CHECK(std::string((const char *) out + 3, n - 3) == "no answer");
}

// HTTP_API_* (B0-B4): a build without the API says so; with it, the switch and the token reach the
// board, from any app's link but never from the API itself (source 9).
struct ApiBoard : FakeBoard {
  bool on = false, token = false, required = true;
  bool http_api_supported() const override { return true; }
  uint8_t http_api_flags() const override { return (on ? 1 : 0) | (token ? 2 : 0); }
  fk::Outcome http_api_set(bool v) override {
    on = v;
    if (!v)
      token = false;
    return fk::Outcome::ok();
  }
  fk::Outcome http_api_token_new(char out[fk::HTTP_API_TEXT + 1]) override {
    if (!on)
      return fk::Outcome::refuse(fk::Result::REFUSED, "switch it on first");
    token = true;
    memcpy(out, "abcdefghijklmnopqrstuv", 23);
    return fk::Outcome::ok();
  }
  fk::Outcome http_api_token_revoke() override {
    token = false;
    return fk::Outcome::ok();
  }
  fk::Outcome http_api_token_required(bool v) override {
    required = v;
    return fk::Outcome::ok();
  }
};

static void test_http_api_commands() {
  Rig r;  // a FakeBoard: no API on this build
  r.cmd({1, ble::op::HTTP_API_STATUS});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  FakeHeater h;
  fk::Controller c{&h};
  FakeLink link;
  ApiBoard b;
  uint8_t out[ble::RESULT_MAX];
  auto run = [&](std::initializer_list<uint8_t> in) {
    std::vector<uint8_t> v(in);
    return ble::handle_command(v.data(), v.size(), c, link, b, out, sizeof(out));
  };
  CHECK_EQ(run({2, ble::op::HTTP_API_STATUS}), 4);
  CHECK(out[2] == 0 && out[3] == 0);
  run({3, ble::op::HTTP_API_TOKEN_NEW});
  CHECK(Result(out[2]) == Result::REFUSED);
  CHECK_EQ(run({4, ble::op::HTTP_API_SET, 2}), 3 + strlen("0 off, 1 on"));
  CHECK(Result(out[2]) == Result::OUT_OF_RANGE);
  run({5, ble::op::HTTP_API_SET, 1});
  CHECK(Result(out[2]) == Result::OK && b.on);
  CHECK_EQ(run({6, ble::op::HTTP_API_TOKEN_NEW}), 3 + 22);
  CHECK(Result(out[2]) == Result::OK && memcmp(out + 3, "abcdefghijklmnopqrstuv", 22) == 0);
  run({8, ble::op::HTTP_API_STATUS});
  CHECK_EQ(out[3], 3);
  run({9, ble::op::HTTP_API_TOKEN_REVOKE});
  CHECK(Result(out[2]) == Result::OK && !b.token);
  run({10, ble::op::HTTP_API_TOKEN_REQUIRED, 0});
  CHECK(Result(out[2]) == Result::OK && !b.required);
  run({10, ble::op::HTTP_API_TOKEN_REQUIRED, 1});
  CHECK(Result(out[2]) == Result::OK && b.required);
  run({10, ble::op::HTTP_API_TOKEN_REQUIRED, 2});
  CHECK(Result(out[2]) == Result::OUT_OF_RANGE);
  run({11, ble::op::HTTP_API_STATUS, 0});  // no arguments
  CHECK(Result(out[2]) == Result::BAD_LENGTH);
  // Over Wi-Fi and the relay too; never from the API itself.
  link.t = fk::Transport::WIFI;
  run({12, ble::op::HTTP_API_SET, 0});
  CHECK(Result(out[2]) == Result::OK && !b.on);
  link.t = fk::Transport::HTTP_API;
  run({13, ble::op::HTTP_API_SET, 1});
  CHECK(Result(out[2]) == Result::REFUSED && !b.on);
  run({13, ble::op::HTTP_API_TOKEN_REQUIRED, 0});
  CHECK(Result(out[2]) == Result::REFUSED && b.required);
  // A run started through the API is source 9, "Web page or API".
  run({14, ble::op::SET_MODE, 2});
  CHECK(Result(out[2]) == Result::OK);
  CHECK(c.status().run_source == fk::Source::HTTP_API);
  CHECK(std::string(fk::source_name(fk::Source::HTTP_API)) == "Web page or API");
  // Info capability bit 12.
  fk::BoardInfo p;
  p.has_http_api = true;
  uint8_t info[ble::INFO_MAX];
  ble::encode_info(0, p, info);
  CHECK_EQ(u16(info + 3), 0x1040);
}

// Remote support access: only a phone turns it on, and the code goes only to a phone.
static void test_support_commands() {
  Rig r;
  r.cmd({1, ble::op::SUPPORT_STATUS});
  CHECK(r.res() == Result::NOT_SUPPORTED);
  FakeSupport fs;
  r.board.sup = &fs;
  CHECK_EQ(r.cmd({2, ble::op::SUPPORT_STATUS}), 3u + 11);
  CHECK(r.out[3] == 0 && r.out[13] == 0);
  // On from a phone over Bluetooth: the answer has the code.
  CHECK_EQ(r.cmd({3, ble::op::SUPPORT_SET, 24}), 3u + 11 + 69);
  CHECK(r.res() == Result::OK && fs.on && fs.who == Source::PHONE);
  CHECK(r.out[3] == 0x05 && r.out[4] == 24 && i32(r.out + 5) == 86400 && r.out[13] == 69);
  // The HTTP API cannot turn it on, and gets no code.
  r.link.t = fk::Transport::HTTP_API;
  r.cmd({4, ble::op::SUPPORT_SET, 168});
  CHECK(r.res() == Result::NOT_ALLOWED && fs.sets == 1);
  CHECK_EQ(r.cmd({5, ble::op::SUPPORT_STATUS}), 3u + 11);
  // The support tool reads the status without the code, and cannot turn it on or off.
  r.link.t = fk::Transport::RELAY;
  r.link.sup = true;
  CHECK_EQ(r.cmd({6, ble::op::SUPPORT_STATUS}), 3u + 11);
  CHECK(r.out[3] == 0x05 && r.out[13] == 0);
  r.cmd({7, ble::op::SUPPORT_SET, 24});
  CHECK(r.res() == Result::NOT_ALLOWED && fs.sets == 1);
  r.cmd({8, ble::op::SUPPORT_SET, 0});
  CHECK(r.res() == Result::NOT_ALLOWED && fs.on && fs.sets == 1);
  // A phone over the relay turns it off.
  r.link.sup = false;
  r.cmd({9, ble::op::SUPPORT_SET, 0});
  CHECK(r.res() == Result::OK && !fs.on && fs.who == Source::RELAY_APP);
  // Capability bit 13 and State flag bit 7.
  fk::BoardInfo p;
  p.has_support = true;
  uint8_t info[ble::INFO_MAX];
  ble::encode_info(0, p, info);
  CHECK(u16(info + 3) == 0x2040);
  fk::Status st;
  st.support_on = true;
  uint8_t rec[ble::STATE_SIZE];
  ble::encode_state(st, rec);
  CHECK(rec[0] & 0x80);
}

// A support session reads and never writes: only the read commands below pass. Every other opcode
// is refused with 30 before it runs, whatever its data, also an opcode that does not exist yet.
static void test_support_rights() {
  const std::vector<uint8_t> reads = {
      ble::op::HEATER_LOG,     ble::op::BOARD_IDS,         ble::op::HISTORY_READ,   ble::op::EXCHANGER_MARKS,
      ble::op::GAUGE_MARKS,    ble::op::PARAM_DESCRIBE,    ble::op::PARAM_GET,      ble::op::PARAM_GROUP,
      ble::op::PARAM_HELP,     ble::op::PARAM_DESCRIBE_ID, ble::op::WIFI_STATUS,    ble::op::HA_STATUS,
      ble::op::CLOCK_GET,      ble::op::METERS,            ble::op::TIMER_GET,      ble::op::LOG_READ,
      ble::op::GLOW_HEALTH,    ble::op::LOG_DETAIL,        ble::op::SENSOR_FOUND,   ble::op::SENSOR_STATUS,
      ble::op::SENSOR_DETAILS, ble::op::AUX_GET,           ble::op::AUX_STATUS,     ble::op::HA_ROOM_STATUS,
      ble::op::UPDATE_STATUS,  ble::op::RELAY_STATUS,      ble::op::SUPPORT_STATUS, ble::op::HTTP_API_STATUS,
      ble::op::START_AT_GET,   ble::op::RELAY_KEY};
  Rig r;
  FakeSupport fs;
  fs.on = true;
  r.board.sup = &fs;
  r.link.t = fk::Transport::RELAY;
  r.link.sup = true;
  for (int op = 1; op < 256; op++) {
    const bool read = std::find(reads.begin(), reads.end(), uint8_t(op)) != reads.end();
    for (uint8_t data : {0, 1, 24, 0xA5}) {
      r.cmdv({1, uint8_t(op), data});
      if (read != (r.res() != Result::NOT_ALLOWED))
        std::printf("support rights: opcode %02X data %02X\n", op, data);
      CHECK(read == (r.res() != Result::NOT_ALLOWED));
    }
  }
  CHECK_EQ(r.link.me, 0);  // FORGET_ME never ran
  CHECK(fs.on && fs.sets == 0);
  CHECK(r.h.calls.empty());  // nothing reached the heater
  // The run: no start and no stop, the fan and priming included.
  r.link.sup = false;
  r.cmd({2, ble::op::SET_MODE, 2});
  CHECK(r.res() == Result::OK && r.h.st.mode == Mode::FAN);
  r.link.sup = true;
  for (uint8_t mode : {0, 1, 2}) {
    r.cmd({3, ble::op::SET_MODE, mode});
    CHECK(r.res() == Result::NOT_ALLOWED && r.h.st.mode == Mode::FAN);
  }
  r.cmd({4, ble::op::SET_POWER, 50});
  CHECK(r.res() == Result::NOT_ALLOWED);
  r.cmd({5, ble::op::PRIME_STOP});
  CHECK(r.res() == Result::NOT_ALLOWED && r.h.st.mode == Mode::FAN);
}

// CHECKUP_START's guards, before the board looks at the heater: Bluetooth only, and the A5 confirmation.
// The fault reset, the heater update and the setup commands reach the controller.
static void test_checkup_and_heater_commands() {
  Rig r;
  r.link.t = fk::Transport::WIFI;
  r.cmd({1, ble::op::CHECKUP_START, ble::PRIME_CONFIRM});
  CHECK(r.res() == Result::BLUETOOTH_ONLY);
  r.link.t = fk::Transport::BLUETOOTH;
  r.cmd({2, ble::op::CHECKUP_START, 0x00});
  CHECK(r.res() == Result::NOT_CONFIRMED);
  CHECK(r.h.calls.empty());

  r.h.st.fault = fk::Fault::OVERHEAT;
  r.cmd({3, ble::op::FAULT_RESET});
  CHECK(r.res() == Result::OK && r.h.fault_resets == 1);
  r.cmd({4, ble::op::HEATER_UPDATE});
  CHECK(r.res() == Result::NOT_SUPPORTED);  // this heater updates nothing by itself
  // SETUP with its fuel rate low (3.55 Hz) above its high (1.20 Hz): refused with the reason.
  r.cmd({5, ble::op::SETUP, 0x63, 0x01, 0x78, 0x00, 0xDC, 0x05, 0x94, 0x11, 0xDC, 0x05, 0x00, 0x00, 0x00});
  CHECK(r.res() == Result::OUT_OF_RANGE && r.text() == "fuel rate: low must be below high");
}

// FW-63, FW-65: the check up's sensor verdict on a warm heater, and a start refused with no reason.
static void test_checkup_verdicts() {
  using fk::Checkup;
  Rig r;
  Checkup k(r.c);
  uint8_t b[Checkup::STATUS_SIZE];
  // A heater still warm from a run: 45 C, the board 25 C. Both sensors read: it cannot judge.
  CHECK(k.start(Source::PHONE).accepted());
  r.h.ck = fk::CheckupReading{};
  r.h.ck.step = r.h.ck.at = Checkup::FAN;
  r.h.ck.hx_c10 = 450, r.h.ck.board_c10 = 250;
  r.h.has_ck = true;
  k.tick();
  CHECK(k.verdict(Checkup::SENSORS_ITEM) == Checkup::CANNOT);
  r.h.ck.hx_c10 = 330;  // cool
  k.tick();
  CHECK(k.verdict(Checkup::SENSORS_ITEM) == Checkup::FINE);
  r.h.ck.hx_c10 = -50, r.h.ck.board_c10 = 200;  // OVH-6: far under the board, below 0 C
  k.tick();
  CHECK(k.verdict(Checkup::SENSORS_ITEM) == Checkup::LOOK);
  r.h.ck.hx_c10 = INT16_MIN;  // open
  k.tick();
  CHECK(k.verdict(Checkup::SENSORS_ITEM) == Checkup::LOOK);
  CHECK(r.c.set_mode(Mode::OFF, Source::PHONE).accepted());
  r.h.has_ck = false;

  // The safety MCU refuses the start with no reason (busy): the status says ended, refused, as the
  // end event does.
  Checkup q(r.c);
  int ends = 0;
  q.on_end([&](uint8_t step, uint8_t why, uint8_t) { ends += step == Checkup::ENDED && why == Checkup::REFUSED; });
  CHECK(q.start(Source::PHONE).accepted());
  r.h.refuse_start(0);
  q.encode(b);
  CHECK(ends == 1 && b[0] == Checkup::ENDED && b[1] == Checkup::REFUSED && b[2] == 0 && b[3] == Checkup::CANNOT);
}

int main() {
  test_support_commands();
  test_support_rights();
  test_ha_room_set();
  test_pump_size_set();
  test_http_api_commands();
  test_uuid();
  test_info();
  test_state_and_telemetry();
  test_commands();
  test_board_commands();
  test_factory_reset();
  test_update_commands();
  test_relay_commands();
  test_unsupported();
  test_heater_log();
  test_params();
  test_gauge_marks();
  test_frozen_core();
  test_param_groups();
  test_events();
  test_checkup_and_heater_commands();
  test_checkup_verdicts();
  return report("ble_protocol");
}
