// The HTTP API: the switch and the token, the checks from the one table, the status
// answer against the table's field list, and the commands each write becomes.
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "../automation.h"
#include "../ble_protocol.h"
#include "../http_api.h"
#include "fake_heater.h"

namespace ble = esphome::flamekeeper::ble;
namespace api = esphome::flamekeeper::webapi;
using fk::HttpApi;

static void counter_rng(uint8_t *out, size_t n) {
  static uint8_t x = 1;
  for (size_t i = 0; i < n; i++)
    out[i] = x++;
}

struct Rig {
  FakeHeater h;
  fk::Controller c{&h};
  std::vector<std::vector<uint8_t>> sent;
  fk::Result answer{fk::Result::OK};
  uint32_t utc{0};
  HttpApi a{c, counter_rng,
            [this](const uint8_t *in, size_t len, uint8_t *out, size_t cap) {
              this->sent.emplace_back(in, in + len);
              out[0] = in[0];
              out[1] = in[1];
              out[2] = uint8_t(this->answer);
              const char *t = this->answer == fk::Result::OK ? "" : "the heater must be off";
              size_t n = strlen(t);
              memcpy(out + 3, t, n);
              (void) cap;
              return 3 + n;
            },
            [this]() { return this->utc; }};
  char token[HttpApi::TEXT_SIZE + 1]{};
  uint32_t now{1000};

  Rig() {
    a.set_on(true);
    a.new_token(token);
    c.refresh();
  }
  HttpApi::Reply get(const std::string &path, const std::string &auth) {
    HttpApi::Request r;
    r.method = api::Method::GET;
    r.path = std::string(api::PREFIX) + path;
    r.authorization = auth;
    r.now_ms = now;
    return a.handle(r);
  }
  HttpApi::Reply post(const std::string &path, const std::string &body, bool with_token = true) {
    HttpApi::Request r;
    r.method = api::Method::POST;
    r.path = std::string(api::PREFIX) + path;
    r.body = body;
    r.authorization = with_token ? bearer() : "";
    r.now_ms = now;
    return a.handle(r);
  }
  std::string bearer() const { return std::string("Bearer ") + token; }
};

static bool has(const std::string &s, const std::string &part) { return s.find(part) != std::string::npos; }

// The top-level keys of a JSON object, in order (values may be objects or arrays).
static std::vector<std::string> keys(const std::string &s) {
  std::vector<std::string> out;
  int depth = 0;
  bool in_string = false;
  std::string cur;
  bool reading_key = false;
  for (size_t i = 0; i < s.size(); i++) {
    char ch = s[i];
    if (in_string) {
      if (ch == '\\') {
        i++;
        continue;
      }
      if (ch == '"') {
        in_string = false;
        if (reading_key && depth == 1 && i + 1 < s.size() && s[i + 1] == ':')
          out.push_back(cur);
        reading_key = false;
        continue;
      }
      cur += ch;
      continue;
    }
    if (ch == '"') {
      in_string = true;
      cur.clear();
      reading_key = true;
    } else if (ch == '{' || ch == '[') {
      depth++;
    } else if (ch == '}' || ch == ']') {
      depth--;
    }
  }
  return out;
}

static void test_base64() {
  uint8_t in[16], back[16];
  for (int i = 0; i < 16; i++)
    in[i] = uint8_t(i * 17 + 3);
  char text[23];
  fk::base64url_encode16(in, text);
  CHECK_EQ(strlen(text), 22);
  CHECK(fk::base64url_decode16(text, 22, back) && memcmp(in, back, 16) == 0);
  uint8_t ff[16];
  memset(ff, 0xFF, 16);
  fk::base64url_encode16(ff, text);
  CHECK(std::string(text) == "_____________________w");
  CHECK(!fk::base64url_decode16(text, 21, back));
  text[3] = '+';  // not base64url
  CHECK(!fk::base64url_decode16(text, 22, back));
  CHECK(!fk::base64url_decode16("_____________________x", 22, back));  // spare bits set
}

static void test_switch_and_token() {
  Rig r;
  CHECK_EQ(r.a.status_flags(), 0x0B);
  CHECK(r.a.dirty());
  // Off: every API path answers 503 off, before any token check or path lookup.
  r.a.set_on(false);
  for (const char *p : {"/status", "/nothing"}) {
    HttpApi::Reply x = r.get(p, "");
    CHECK_EQ(x.status, 503);
    CHECK(has(x.body, "\"error\":\"off\""));
  }
  r.a.set_on(true);
  CHECK(!r.a.has_token());  // the switch-off deleted it
  r.a.new_token(r.token);
  CHECK_EQ(r.get("/status", "").status, 401);
  CHECK(has(r.get("/status", "Bearer nope").body, "bad_token"));
  CHECK_EQ(r.get("/status", r.bearer()).status, 200);
  CHECK_EQ(r.get("/status?x=1", r.bearer()).status, 200);
  // A new token replaces the current one at once. After a revoke, no token gets in.
  std::string old = r.bearer();
  r.a.new_token(r.token);
  CHECK_EQ(r.get("/status", old).status, 401);
  CHECK_EQ(r.get("/status", r.bearer()).status, 200);
  r.a.revoke_token();
  CHECK_EQ(r.get("/status", r.bearer()).status, 401);
  CHECK_EQ(r.a.status_flags(), 0x09);
  // The switch and the token stay over restarts.
  r.a.new_token(r.token);
  uint8_t saved[HttpApi::SERIALIZED_SIZE];
  r.a.serialize(saved);
  Rig other;
  CHECK(other.a.deserialize(saved, sizeof(saved)));
  CHECK_EQ(other.get("/status", r.bearer()).status, 200);
  CHECK(!other.a.deserialize(saved, sizeof(saved) - 1));
  other.a.clear();
  CHECK(!other.a.on() && !other.a.has_token());
}

// No token required: a request needs none, but a page from another website still gets nothing. The
// token is required again after off and on, and after a factory reset.
static void test_no_token_required() {
  Rig r;
  uint8_t saved[HttpApi::SERIALIZED_SIZE];
  r.a.serialize(saved);
  CHECK_EQ(saved[0], 0x03);  // the record that 1.0.x wrote: a token is required
  r.a.set_token_required(false);
  CHECK_EQ(r.a.status_flags(), 0x0F);
  CHECK_EQ(r.get("/status", "").status, 200);
  for (int i = 0; i < 8; i++)
    CHECK_EQ(r.get("/status", "Bearer wrong").status, 200);  // ignored, and not paced
  // A write needs the JSON content type: a form on another website cannot send it.
  auto post = [&](const char *type, const char *path, const char *body) {
    HttpApi::Request q;
    q.method = api::Method::POST;
    q.path = std::string(api::PREFIX) + path;
    q.body = body;
    q.content_type = type;
    return r.a.handle(q).status;
  };
  for (const char *type : {"", "text/plain", "application/x-www-form-urlencoded", "multipart/form-data",
                           "application/jsonx", "text/plain; application/json"}) {
    CHECK_EQ(post(type, "/mode", "{\"mode\": \"heat\"}"), 400);
    CHECK_EQ(post(type, "/alerts/clear", ""), 400);
  }
  CHECK(r.sent.empty());
  CHECK_EQ(post("application/json; charset=utf-8", "/mode", "{\"mode\": \"heat\"}"), 200);
  CHECK_EQ(r.sent.size(), 1);
  // The setting stays over a restart, with the token. The token works when it is required again.
  r.a.serialize(saved);
  Rig other;
  CHECK(other.a.deserialize(saved, sizeof(saved)) && !other.a.token_required());
  other.a.set_token_required(true);
  CHECK_EQ(other.get("/status", "").status, 401);
  CHECK_EQ(other.get("/status", r.bearer()).status, 200);
  r.a.set_on(false);
  r.a.set_on(true);
  CHECK(r.a.token_required());
  CHECK_EQ(r.get("/status", "").status, 401);
  r.a.set_token_required(false);
  r.a.clear();
  CHECK(r.a.token_required());
}

static void test_other_websites() {
  const char *name = "heater.local", *ip = "10.0.0.5";
  CHECK(fk::host_is_board("Heater.local:80", name, ip) && fk::host_is_board("10.0.0.5", name, ip));
  for (const char *host : {"", ":80", "evil.example", "heater.local.evil.example", "10.0.0.50"})
    CHECK(!fk::host_is_board(host, name, ip));
  CHECK(!fk::host_is_board("", "", ""));  // a board with no address yet
  CHECK(fk::origin_is_board("http://heater.local", name, ip) && fk::origin_is_board("http://10.0.0.5:80", name, ip));
  for (const char *origin : {"null", "http://evil.example", "https://heater.local", "http://evil.example/heater.local",
                             "http://heater.local@evil.example", "file://"})
    CHECK(!fk::origin_is_board(origin, name, ip));
}

static void test_wrong_token_pace() {
  Rig r;
  for (int i = 0; i < 5; i++)
    CHECK_EQ(r.get("/status", "Bearer wrong").status, 401);
  CHECK_EQ(r.get("/status", "Bearer wrong").status, 429);
  CHECK_EQ(r.get("/status", r.bearer()).status, 200);  // the pace limit never applies to the right token
  r.now += 1000;
  CHECK_EQ(r.get("/status", "Bearer wrong").status, 401);
}

static void test_routing_and_checks() {
  Rig r;
  CHECK_EQ(r.get("/nothing", r.bearer()).status, 404);
  CHECK(has(r.get("/nothing", r.bearer()).body, "no_such_endpoint"));
  CHECK_EQ(r.get("/mode", r.bearer()).status, 404);  // wrong method
  CHECK_EQ(r.post("/power", "{\"percent\": 101}").status, 400);
  CHECK_EQ(r.post("/power", "{\"percent\": 60.5}").status, 400);
  CHECK_EQ(r.post("/power", "{\"percent\": \"60\"}").status, 400);
  CHECK_EQ(r.post("/power", "{\"percent\": 60, \"x\": 1}").status, 400);
  CHECK_EQ(r.post("/power", "{\"percent\": 60").status, 400);
  CHECK_EQ(r.post("/power", "{}").status, 400);
  CHECK_EQ(r.post("/power", "{\"percent\": {\"a\": 1}}").status, 400);
  CHECK(r.sent.empty());  // nothing reached the controller
  CHECK_EQ(r.post("/power", "{\"percent\": 60}", false).status, 401);
  HttpApi::Reply x = r.post("/power", " { \"percent\" : 60 } ");
  CHECK_EQ(x.status, 200);
  CHECK(x.body == "{\"ok\":true}");
  CHECK(r.sent.size() == 1 && r.sent[0] == (std::vector<uint8_t>{1, ble::op::SET_POWER, 60}));
}

static void test_commands() {
  Rig r;
  CHECK_EQ(r.post("/mode", "{\"mode\": \"heat\"}").status, 200);
  CHECK(r.sent.back() == (std::vector<uint8_t>{1, ble::op::SET_MODE, 1}));
  CHECK_EQ(r.post("/mode", "{\"mode\": \"fan\"}").status, 200);
  CHECK(r.sent.back() == (std::vector<uint8_t>{1, ble::op::SET_MODE, 2}));
  CHECK_EQ(r.post("/mode", "{\"mode\": \"prime\"}").status, 400);  // never through the API
  // minutes: needs the clock, then sets the run's end after the start.
  size_t before = r.sent.size();
  HttpApi::Reply x = r.post("/mode", "{\"mode\": \"heat\", \"minutes\": 30}");
  CHECK_EQ(x.status, 409);
  CHECK(has(x.body, "know the time"));
  CHECK_EQ(r.sent.size(), before);  // the board starts nothing without its end
  r.utc = 1800000000u;
  CHECK_EQ(r.post("/mode", "{\"mode\": \"heat\", \"minutes\": 30}").status, 200);
  const uint32_t end = 1800000000u + 1800;
  CHECK(r.sent.back() == (std::vector<uint8_t>{2, ble::op::RUN_UNTIL, uint8_t(end), uint8_t(end >> 8),
                                               uint8_t(end >> 16), uint8_t(end >> 24)}));
  CHECK_EQ(r.post("/mode", "{\"mode\": \"off\", \"minutes\": 30}").status, 400);
  CHECK_EQ(r.post("/mode", "{\"mode\": \"heat\", \"minutes\": 1441}").status, 400);
  CHECK_EQ(r.post("/heat-mode", "{\"heat_mode\": \"temperature\"}").status, 200);
  CHECK(r.sent.back() == (std::vector<uint8_t>{1, ble::op::SET_HEAT_MODE, 1}));
  CHECK_EQ(r.post("/target", "{\"celsius\": 21.5}").status, 200);
  CHECK(r.sent.back() == (std::vector<uint8_t>{1, ble::op::SET_TARGET, 215, 0}));
  CHECK_EQ(r.post("/target", "{\"celsius\": 4.9}").status, 400);  // the heater's own range
  CHECK_EQ(r.post("/target", "{\"celsius\": 35.1}").status, 400);
  // A room reading is no command: the answer says if it is in use, and status gives it with its age.
  const size_t commands = r.sent.size();
  r.c.tick(5000, false);
  CHECK(r.post("/room-temperature", "{\"celsius\": 20.5}").body == "{\"ok\":true,\"in_use\":false}");
  CHECK(r.c.set_room_source(fk::RoomSource::WEB_API, fk::Source::PHONE).accepted());
  CHECK(r.post("/room-temperature", "{\"celsius\": 20.5}").body == "{\"ok\":true,\"in_use\":true}");
  CHECK_EQ(r.post("/room-temperature", "{\"celsius\": 61}").status, 400);
  r.c.refresh();
  CHECK(has(r.a.status_json(), "\"room_c\":20.5,\"room_source\":\"web_api\"") && has(r.a.status_json(), "\"room_age_s\":0"));
  CHECK_EQ(r.sent.size(), commands);
  CHECK_EQ(r.post("/alerts/clear", "").status, 200);
  CHECK(r.sent.back() == (std::vector<uint8_t>{1, ble::op::ALERTS_CLEAR, 0xFF, 0xFF}));
  // A refusal comes back as 409 with the protocol's result code and its text.
  r.answer = fk::Result::NOT_OFF;
  x = r.post("/mode", "{\"mode\": \"heat\"}");
  CHECK_EQ(x.status, 409);
  CHECK(has(x.body, "\"error\":\"refused\"") && has(x.body, "\"result\":32") && has(x.body, "must be off"));
  r.answer = fk::Result::OUT_OF_RANGE;
  CHECK_EQ(r.post("/power", "{\"percent\": 5}").status, 400);
}

static void test_status() {
  Rig r;
  r.h.st.heat_exchanger_c = 142.46f;
  r.h.st.fan_rpm = 3150;
  r.h.st.pump_hz = 2.5f;
  r.c.refresh();
  std::string s = r.a.status_json();
  std::vector<std::string> k = keys(s);
  CHECK_EQ(k.size(), api::STATUS_FIELD_COUNT);
  for (size_t i = 0; i < api::STATUS_FIELD_COUNT && i < k.size(); i++)
    if (k[i] != api::STATUS_FIELDS[i].name)
      std::printf("FAIL status field %zu: %s, the table says %s\n", i, k[i].c_str(), api::STATUS_FIELDS[i].name),
          g_failures++;
  CHECK(has(s, "\"state\":\"off\""));
  CHECK(has(s, "\"heat_exchanger_c\":142.5"));
  CHECK(has(s, "\"fan_rpm\":3150"));
  CHECK(has(s, "\"pump_hz\":2.50"));
  CHECK(has(s, "\"intake_c\":null"));
  CHECK(has(s, "\"fault\":null"));
  CHECK(has(s, "\"alerts\":[]"));
  CHECK(has(s, "\"fuel_left_l\":null"));
  CHECK(has(s, "\"run_started_by\":null"));
  CHECK(has(s, "\"target_min_c\":5.0") && has(s, "\"target_max_c\":35.0") && has(s, "\"minutes_max\":1440"));
  // The carbon marks are the settings; this heater has no exchanger parameters.
  CHECK(has(s, "\"heat_exchanger_marks_c\":{\"cooldown_end\":null,\"carbon_builds_below\":135,"));
  CHECK(has(s, "\"power_reason\":\"at_target\""));
  // The fuel rate in L/h: the pump's 2.5 Hz times the set pump size. It is null when the
  // heater is silent.
  char rate[48];
  std::snprintf(rate, sizeof(rate), "\"fuel_rate_l_h\":%.2f", 2.5 * r.c.tuning().pump_ml_per_stroke() * 3.6);
  CHECK(has(s, rate));
  r.h.st.answering = false;
  r.c.refresh();
  CHECK(has(r.a.status_json(), "\"fuel_rate_l_h\":null"));
  r.h.st.answering = true;
  r.c.refresh();
  // A fault, with its text and the retrying flag of the heater.
  r.h.st.fault = fk::Fault::OVERHEAT;
  r.c.refresh();
  s = r.a.status_json();
  CHECK(has(s, "\"fault\":{\"code\":6,") && has(s, "\"retrying\":false"));
}

// GET /status read back: a heat run from a phone, one alert, a CO heater check try, and the check up's
// mode word.
static void test_status_readback() {
  Rig r;
  r.c.on_refresh([](fk::Status &st) { st.alerts = 1u << 0; });
  CHECK(r.c.set_mode(fk::Mode::HEAT, fk::Source::PHONE).accepted());
  r.h.st.state = fk::HeaterState::HEATING;
  r.h.st.co_check_try = 2;
  r.h.st.co_check_passed = true;
  r.h.st.co_check_before = 1800;
  r.h.st.co_check_after = 1200;
  r.h.st.co_check_board_c = 21.5f;
  r.h.st.co_check_recover = 1750;
  r.c.refresh();
  std::string s = r.a.status_json();
  CHECK(has(s, "\"state\":\"heating\"") && has(s, "\"mode\":\"heat\""));
  CHECK(has(s, "\"run_started_by\":\"phone\"") && has(s, "\"run_ends_at\":null"));
  CHECK(has(s, std::string("\"alerts\":[\"") + fk::alert_name(0) + "\"]"));
  CHECK(has(s, "\"co_check\":{\"try\":2,\"passed\":true,\"before\":1800,\"after\":1200,\"board_c\":21.5,\"recover\":1750}"));
  r.h.st.co_check_recover = 0xFFFF;  // not known yet
  r.c.refresh();
  CHECK(has(r.a.status_json(), "\"board_c\":21.5,\"recover\":null}"));
  CHECK(has(r.a.status_json(), "\"thermostat_power\":null"));  // power mode
  // Temperature mode, 0.5 C below the target: a quarter of the band.
  CHECK(r.c.set_heat_mode(fk::HeatMode::TEMPERATURE, fk::Source::PHONE).accepted());
  CHECK(r.c.set_target(20.0f, fk::Source::PHONE).accepted());
  CHECK(r.c.set_room_source(fk::RoomSource::HOME_ASSISTANT, fk::Source::PHONE).accepted());
  r.c.room().home_assistant(19.5f);
  r.h.st.target_pct = 50;
  r.c.tick(1000, true);
  r.c.tick(2000, true);
  s = r.a.status_json();
  CHECK(has(s, "\"target_power_percent\":26") && has(s, "\"thermostat_power\":{\"limit\":\"none\",\"asked_percent\":"));
  CHECK(has(s, "\"minimum_percent\":1,\"thermostat_percent\":25,\"boost_percent\":0,"));
  CHECK(has(s, "\"ramp_percent_per_minute\":10,\"pauses_at_c\":null}"));
  Rig q;  // a check up: no heat run
  q.h.st.state = fk::HeaterState::FAN_ONLY;
  q.h.st.mode = fk::Mode::CHECKUP;
  q.c.refresh();
  s = q.a.status_json();
  CHECK(has(s, "\"mode\":\"check_up\"") && has(s, "\"run_started_by\":null"));
}

int main() {
  test_base64();
  test_switch_and_token();
  test_no_token_required();
  test_other_websites();
  test_wrong_token_pace();
  test_routing_and_checks();
  test_commands();
  test_status();
  test_status_readback();
  return report("http_api");
}
