// The HTTP API: the switch and the token, the checks from the one table, the status
// answer against the table's field list, and the commands each write becomes.
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "../ble_protocol.h"
#include "../http_api.h"
#include "../panel_listen.h"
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
  CHECK_EQ(r.a.status_flags(), 0x03);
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
  CHECK_EQ(r.a.status_flags(), 0x01);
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
  // The panel port: null without one; else the setting, the type heard and the last frame.
  CHECK(has(s, "\"panel\":null"));
  fk::PanelLog panel;
  r.c.set_panel(&panel);
  panel.listener().set_setting(fk::PanelSetting::TYPE_B, 1000);
  std::vector<uint8_t> f = {0xAA, 0x66, 0x02, 0x0B, 0, 0, 0, 0, 5, 0x06, 0x02, 21, 0, 0, 0};
  uint8_t sum = 0;
  for (size_t i = 2; i < f.size(); i++)
    sum = uint8_t(sum + f[i]);
  f.push_back(sum);
  uint32_t t = 1000;
  for (uint8_t b : f)
    panel.feed(b, t++);
  panel.tick(4000);
  s = r.a.status_json();
  CHECK(has(s, "\"panel\":{\"setting\":\"type_b\",\"heard\":\"type_b\",\"frames\":1,\"bad_frames\":0,\"bytes_type_a\":0,\"bytes_type_b\":16,"));
  CHECK(has(s, "\"recent\":[{\"age_s\":2,\"count\":1,\"text\":\"") && has(s, "\"hex\":\"AA 66 02 0B"));
}

int main() {
  test_base64();
  test_switch_and_token();
  test_wrong_token_pace();
  test_routing_and_checks();
  test_commands();
  test_status();
  return report("http_api");
}
