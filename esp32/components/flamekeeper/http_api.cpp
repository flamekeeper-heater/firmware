#include "http_api.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <strings.h>
#include <ctime>
#include <vector>

#include "access.h"
#include "automation.h"
#include "ble_protocol.h"
#include "check_names.h"

namespace esphome {
namespace flamekeeper {

// ---------------------------------------------------------------- base64url

static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";

void base64url_encode16(const uint8_t in[16], char out[23]) {
  size_t o = 0;
  for (size_t i = 0; i < 16; i += 3) {
    uint32_t v = uint32_t(in[i]) << 16;
    if (i + 1 < 16)
      v |= uint32_t(in[i + 1]) << 8;
    if (i + 2 < 16)
      v |= in[i + 2];
    out[o++] = B64[(v >> 18) & 63];
    out[o++] = B64[(v >> 12) & 63];
    if (i + 1 < 16)
      out[o++] = B64[(v >> 6) & 63];
    if (i + 2 < 16)
      out[o++] = B64[v & 63];
  }
  out[o] = 0;  // 22 characters
}

static int b64_value(char c) {
  if (c >= 'A' && c <= 'Z')
    return c - 'A';
  if (c >= 'a' && c <= 'z')
    return c - 'a' + 26;
  if (c >= '0' && c <= '9')
    return c - '0' + 52;
  if (c == '-')
    return 62;
  if (c == '_')
    return 63;
  return -1;
}

bool base64url_decode16(const char *in, size_t len, uint8_t out[16]) {
  if (len != HttpApi::TEXT_SIZE)
    return false;
  uint32_t acc = 0;
  int bits = 0;
  size_t o = 0;
  for (size_t i = 0; i < len; i++) {
    int v = b64_value(in[i]);
    if (v < 0)
      return false;
    acc = (acc << 6) | uint32_t(v);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (o < 16)
        out[o++] = uint8_t(acc >> bits);
    }
  }
  return o == 16 && (acc & ((1u << bits) - 1)) == 0;  // the 2 spare bits are 0
}

// ---------------------------------------------------------------- the switch and the token

void HttpApi::set_on(bool on) {
  if (on == this->on_)
    return;
  this->on_ = on;
  this->controller_.set_web_api_on(on);
  if (!on) {
    this->revoke_token();  // off deletes the token; after on, the API needs a new token
    this->open_ = false;
  }
  this->dirty_ = true;
}

void HttpApi::new_token(char out[TEXT_SIZE + 1]) {
  this->random_(this->token_, SECRET_SIZE);
  this->has_token_ = true;
  this->dirty_ = true;
  base64url_encode16(this->token_, out);
}

void HttpApi::revoke_token() {
  memset(this->token_, 0, sizeof(this->token_));
  this->has_token_ = false;
  this->dirty_ = true;
}

void HttpApi::set_token_required(bool required) {
  if (required != this->open_)
    return;
  this->open_ = !required;
  this->dirty_ = true;
}

uint8_t HttpApi::status_flags() const {
  return (this->on_ ? 0x01 : 0) | (this->has_token_ ? 0x02 : 0) | (this->open_ ? 0x04 : 0) | 0x08;
}

void HttpApi::serialize(uint8_t out[SERIALIZED_SIZE]) const {
  out[0] = (this->on_ ? 0x01 : 0) | (this->has_token_ ? 0x02 : 0) | (this->open_ ? 0x04 : 0);
  memcpy(out + 1, this->token_, SECRET_SIZE);
}

bool HttpApi::deserialize(const uint8_t *in, size_t len) {
  if (len != SERIALIZED_SIZE || (in[0] & ~0x07) != 0)
    return false;
  this->on_ = (in[0] & 0x01) != 0;
  this->controller_.set_web_api_on(this->on_);
  this->has_token_ = (in[0] & 0x02) != 0;
  this->open_ = (in[0] & 0x04) != 0;
  memcpy(this->token_, in + 1, SECRET_SIZE);
  return true;
}

void HttpApi::clear() {
  this->on_ = false;
  this->controller_.set_web_api_on(false);
  this->open_ = false;
  this->revoke_token();
}

// ---------------------------------------------------------------- JSON out

namespace {

struct Json {
  std::string s;
  bool first{true};
  void key(const char *k) {
    if (!this->first)
      this->s += ',';
    this->first = false;
    this->s += '"';
    this->s += k;
    this->s += "\":";
  }
  void str(const char *k, const char *v) {
    this->key(k);
    quote(this->s, v);
  }
  void null(const char *k) {
    this->key(k);
    this->s += "null";
  }
  void boolean(const char *k, bool v) {
    this->key(k);
    this->s += v ? "true" : "false";
  }
  void integer(const char *k, long v) {
    this->key(k);
    char b[24];
    snprintf(b, sizeof(b), "%ld", v);
    this->s += b;
  }
  // A number with `decimals` places, null when unknown.
  void number(const char *k, float v, int decimals) {
    this->key(k);
    if (std::isnan(v)) {
      this->s += "null";
      return;
    }
    char b[24];
    snprintf(b, sizeof(b), "%.*f", decimals, double(v));
    this->s += b;
  }
  void maybe_int(const char *k, float v) {
    if (std::isnan(v))
      this->null(k);
    else
      this->integer(k, std::lround(v));
  }
  void raw(const char *k, const std::string &v) {
    this->key(k);
    this->s += v;
  }
  static void quote(std::string &out, const char *v) {
    out += '"';
    for (const char *p = v; *p != 0; p++) {
      char c = *p;
      if (c == '"' || c == '\\') {
        out += '\\';
        out += c;
      } else if (uint8_t(c) < 0x20) {
        char b[8];
        snprintf(b, sizeof(b), "\\u%04x", unsigned(uint8_t(c)));
        out += b;
      } else {
        out += c;
      }
    }
    out += '"';
  }
  std::string done() { return "{" + this->s + "}"; }
};

const char *state_word(HeaterState s) {
  switch (s) {
    case HeaterState::OFF: return "off";
    case HeaterState::STARTING: return "starting";
    case HeaterState::HEATING: return "heating";
    case HeaterState::FAN_ONLY: return "fan_only";
    case HeaterState::STOPPING: return "stopping";
    case HeaterState::COOLING: return "cooling_down";
    case HeaterState::PRIMING: return "priming";
    case HeaterState::UPDATING: return "updating";
    case HeaterState::PAUSED: return "paused";
    default: return "unknown";
  }
}

const char *control_word(ControlStatus s) {
  switch (s) {
    case ControlStatus::IDLE: return "idle";
    case ControlStatus::STARTING: return "starting";
    case ControlStatus::RUNNING: return "running";
    case ControlStatus::PRIMING: return "priming";
    case ControlStatus::STOPPING: return "stopping";
    default: return "no_reply";
  }
}

const char *mode_word(Mode m) {
  switch (m) {
    case Mode::HEAT: return "heat";
    case Mode::FAN: return "fan";
    case Mode::PRIME: return "priming";
    case Mode::CHECKUP: return "check_up";
    default: return "off";
  }
}

const char *room_word(RoomSource r) {
  switch (r) {
    case RoomSource::HOME_ASSISTANT: return "home_assistant";
    case RoomSource::BLUETOOTH: return "bluetooth";
    case RoomSource::INTAKE: return "intake";
    case RoomSource::WEB_API: return "web_api";
    default: return "wired";
  }
}

const char *co_word(uint8_t co) {
  static const char *const NAMES[] = {"not_fitted", "warming_up", "learning", "ok", "alarm", "fault", "too_cold"};
  return co < 7 ? NAMES[co] : "not_fitted";
}

// The power reason codes of Telemetry byte 46 (PROTOCOL.md).
const char *power_reason_word(uint8_t reason) {
  static const char *const NAMES[] = {"at_target",     "not_heating", "starting",      "ignition",  "purge",
                                      "warm_up",       "ramping",     "fan_behind",    "overheat_trim", "board_hot",
                                      "current_limit", "stopping",    "fault",         "thermostat_pause"};
  return reason < sizeof(NAMES) / sizeof(NAMES[0]) ? NAMES[reason] : "unknown";
}

const char *source_word(Source s) {
  switch (s) {
    case Source::HOME_ASSISTANT: return "home_assistant";
    case Source::PHONE: return "phone";
    case Source::BOARD: return "board";
    case Source::WIFI_APP: return "wifi_app";
    case Source::FROST: return "frost";
    case Source::TIMER: return "timer";
    case Source::RELAY_APP: return "relay_app";
    case Source::HTTP_API: return "http_api";
    case Source::WIRED: return "wired_input";
    case Source::SUPPORT: return "remote_support";
    case Source::USB: return "usb";
    default: return nullptr;
  }
}

}  // namespace

std::string HttpApi::status_json() const {
  const Status &s = this->controller_.status();
  Json j;
  // In the order of webapi::STATUS_FIELDS (a host test checks the names and the order).
  j.str("name", this->name_.c_str());
  j.str("state", state_word(s.state));
  j.str("controller", control_word(s.control));
  j.boolean("heater_answering", s.answering);
  if (s.wifi_boot != nullptr)
    j.str("wifi_boot", s.wifi_boot);
  else
    j.null("wifi_boot");
  j.str("mode", mode_word(s.mode));
  j.str("heat_mode", s.heat_mode == HeatMode::TEMPERATURE ? "temperature" : "power");
  j.integer("power_percent", s.power);
  j.maybe_int("running_power_percent", s.power_pct);
  j.integer("target_power_percent", s.target_pct);
  j.str("power_reason", power_reason_word(s.power_reason));
  j.number("target_c", s.target_c, 1);
  j.number("room_c", s.room_c, 1);
  j.str("room_source", room_word(s.room_source));
  j.number("heat_exchanger_c", s.heat_exchanger_c, 1);
  const Controller::ExchangerParams &m = this->controller_.exchanger_params();
  const Tuning &t = this->controller_.tuning();
  const bool soot = t.extra(M_SOOT_TRACK) != 0;
  Json marks;
  marks.number("cooldown_end", this->controller_.param_number(m.cooldown_end), 0);
  marks.number("carbon_builds_below", soot ? float(t.extra(M_SOOT_FLOOR)) : NAN, 0);
  marks.number("carbon_burns_off_above", soot ? float(t.extra(M_BURNOFF_C)) : NAN, 0);
  marks.number("derate", this->controller_.param_number(m.derate), 0);
  marks.number("stop", this->controller_.param_number(m.stop), 0);
  j.raw("heat_exchanger_marks_c", marks.done());
  j.number("intake_c", s.intake_c, 1);
  j.number("board_c", s.board_temp_c, 1);
  j.number("supply_v", s.supply_v, 2);
  j.maybe_int("fan_rpm", s.fan_rpm);
  j.maybe_int("fan_target_rpm", s.fan_target_rpm);
  j.number("fan_v", s.fan_v, 2);
  j.number("fan_a", s.fan_a, 2);
  j.maybe_int("hall_edges", s.hall_edges);
  j.number("pump_hz", s.pump_hz, 2);
  j.number("glow_w", s.glow_w, 0);
  j.number("glow_target_w", s.glow_target_w, 0);
  j.number("glow_v", s.glow_v, 2);
  j.number("glow_a", s.glow_a, 2);
  j.maybe_int("co_ppm", s.co_ppm);
  j.str("co_sensor", co_word(s.co_state));
  if (s.co_check_try == 0) {
    j.null("co_check");
  } else {
    Json k;
    k.integer("try", s.co_check_try);
    k.boolean("passed", s.co_check_passed);
    k.integer("before", s.co_check_before);
    k.integer("after", s.co_check_after);
    k.number("board_c", s.co_check_board_c, 1);
    if (s.co_check_recover == 0xFFFF)
      k.null("recover");
    else
      k.integer("recover", s.co_check_recover);
    j.raw("co_check", k.done());
  }
  j.maybe_int("altitude_m", s.altitude_m);
  Source run = s.heat_source != Source::NONE ? s.heat_source : s.ending_source;
  const char *by = source_word(run);
  if (by == nullptr)
    j.null("run_started_by");
  else
    j.str("run_started_by", by);
  j.integer("run_s", long(s.run_s));
  if (s.run_end_utc == 0) {
    j.null("run_ends_at");
  } else {
    time_t t = time_t(s.run_end_utc);
    struct tm tm {};
    gmtime_r(&t, &tm);
    char b[24];
    strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%SZ", &tm);
    j.str("run_ends_at", b);
  }
  if (s.fault == Fault::NONE) {
    j.null("fault");
  } else {
    char text[96];
    fault_reason_text(s, text, sizeof(text));
    Json f;
    f.integer("code", int(s.fault));
    f.str("text", strcmp(text, "None") == 0 ? fault_name(s.fault) : text);
    f.boolean("retrying", fault_retrying(s));
    j.raw("fault", f.done());
  }
  if (s.fault_reason == 0)
    j.null("fault_reason");
  else
    j.integer("fault_reason", s.fault_reason);
  std::string alerts = "[";
  for (uint8_t bit = 0; bit < 16; bit++) {
    if (!(s.alerts & (1u << bit)))
      continue;
    const char *name = alert_name(bit);
    if (name == nullptr)
      continue;
    if (alerts.size() > 1)
      alerts += ',';
    Json::quote(alerts, name);
  }
  alerts += ']';
  j.raw("alerts", alerts);
  if (s.mcu_known) {
    char failed[96];
    self_test_text(s.self_test_failed, failed, sizeof(failed));
    j.integer("mcu_checks", s.mcu_checks);
    j.str("self_test", failed);
    j.integer("self_test_peak_ma", s.self_test_peak_ma);
    j.str("pump_fault", pump_fault_text(s.pump_fault));
  } else {
    j.null("mcu_checks");
    j.null("self_test");
    j.null("self_test_peak_ma");
    j.null("pump_fault");
  }
  j.maybe_int("pump_end_ma", s.pump_end_ma);
  j.maybe_int("pump_mid_ma", s.pump_mid_ma);
  j.maybe_int("pump_decay_ma", s.pump_decay_ma);
  j.maybe_int("pump_low_strokes", s.pump_low_strokes);
  j.number("pump_low_v", s.pump_low_v, 2);
  const float tank_l = this->controller_.tuning().tank_ml() / 1000.0f;
  const bool tank = s.fuel_left != 0xFF && tank_l > 0;
  if (tank) {
    j.integer("fuel_left_percent", s.fuel_left);
    j.number("fuel_left_l", tank_l * s.fuel_left / 100.0f, 1);
    j.number("tank_l", tank_l, 1);
  } else {
    j.null("fuel_left_percent");
    j.null("fuel_left_l");
    j.null("tank_l");
  }
  j.integer("fuel_low_percent", t.extra(F_LOW_ALERT));
  j.integer("fuel_stop_percent", t.extra(F_STOP_AT));
  j.number("fuel_rate_l_h", fuel_rate_l_h(s, this->controller_.tuning()), 2);
  const Automation *a = this->controller_.automation();
  if (a != nullptr) {
    const FuelMeter::Saved &m = a->meter().saved();
    j.number("run_fuel_l", m.run_fuel_ml / 1000.0f, 3);
    j.number("fuel_used_l", float(m.life_fuel_ml / 1000.0), 2);
    j.number("burner_h", float(m.life_burn_s / 3600.0), 1);
    j.number("glow_plug_h", float(m.life_glow_s / 3600.0), 2);
  } else {
    j.null("run_fuel_l");
    j.null("fuel_used_l");
    j.null("burner_h");
    j.null("glow_plug_h");
  }
  if (s.soot_pct == 0xFF)
    j.null("carbon_buildup_percent");
  else
    j.integer("carbon_buildup_percent", s.soot_pct);
  if (s.failsafe_left_s == UINT32_MAX)
    j.null("failsafe_left_s");
  else
    j.integer("failsafe_left_s", long(s.failsafe_left_s));
  Json l;
  const Heater *h = this->controller_.heater();
  l.number("target_min_c", h != nullptr ? h->min_target() : NAN, 1);
  l.number("target_max_c", h != nullptr ? h->max_target() : NAN, 1);
  l.number("target_step_c", webapi::TARGET_STEP_C, 1);
  l.integer("power_min_percent", webapi::POWER_MIN);
  l.integer("power_max_percent", webapi::POWER_MAX);
  l.integer("power_step_percent", 1);
  l.integer("minutes_max", webapi::MINUTES_MAX);
  j.raw("limits", l.done());
  j.str("firmware", this->firmware_.c_str());
  j.integer("firmware_build", long(this->build_utc_));
  if (this->updates_ == nullptr) {
    j.null("update");
  } else {
    UpdateStatus us;
    this->updates_->update_status(us);
    static const char *const LAST[] = {"none", "installed", "went_back", "dropped"};
    Json u;
    u.str("state", us.state == UpdateState::INSTALLING   ? "installing"
                   : us.state != UpdateState::NONE       ? "receiving"
                   : this->updates_->confirming()        ? "confirming"
                                                         : "none");
    u.integer("percent", us.size != 0 ? long(uint64_t(us.received) * 100 / us.size) : 0);
    u.str("last", LAST[uint8_t(us.last)]);
    j.raw("update", u.done());
  }
  const uint32_t age_s = this->controller_.room().age_s(this->controller_.now());
  if (age_s == UINT32_MAX)
    j.null("room_age_s");
  else
    j.integer("room_age_s", long(age_s));
  const PowerParts &p = s.power_parts;
  if (p.code == PowerParts::NONE) {
    j.null("thermostat_power");
  } else {
    static const char *const LIMITS[] = {"", "none", "max", "min", "no_room_temperature"};
    Json t;
    t.str("limit", LIMITS[p.code]);
    t.integer("asked_percent", p.asked);
    t.integer("minimum_percent", p.minimum);
    t.integer("thermostat_percent", p.room);
    t.integer("boost_percent", p.boost);
    const ThermostatSettings &ts = this->controller_.tuning().thermostat();
    const float ramp = s.state != HeaterState::HEATING ? 0.0f  // a start holds its power
                       : p.asked < s.target_pct ? ts.ramp_up : p.asked > s.target_pct ? ts.ramp_down : 0.0f;
    t.maybe_int("ramp_percent_per_minute", ramp > 0.0f ? ramp : NAN);
    t.number("pauses_at_c", ts.cycle ? s.target_c + ts.stop_above : NAN, 1);
    j.raw("thermostat_power", t.done());
  }
  return j.done();
}

// ---------------------------------------------------------------- JSON in (a flat object)

namespace {

struct Value {
  enum Kind { STRING, NUMBER, BOOL, NUL } kind;
  std::string text;  // the value of a string, or the text of a number or literal
};
struct Pair {
  std::string key;
  Value value;
};

void skip_ws(const std::string &s, size_t &i) {
  while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r'))
    i++;
}

bool parse_string(const std::string &s, size_t &i, std::string &out) {
  if (i >= s.size() || s[i] != '"')
    return false;
  i++;
  while (i < s.size()) {
    char c = s[i++];
    if (c == '"')
      return true;
    if (c != '\\') {
      out += c;
      continue;
    }
    if (i >= s.size())
      return false;
    char e = s[i++];
    switch (e) {
      case '"': case '\\': case '/': out += e; break;
      case 'n': out += '\n'; break;
      case 't': out += '\t'; break;
      case 'r': out += '\r'; break;
      case 'b': out += '\b'; break;
      case 'f': out += '\f'; break;
      default: return false;  // \u and other escapes: no parameter needs them
    }
  }
  return false;
}

// A flat JSON object of strings, numbers, booleans and null; false for other input. An empty body
// is an empty object.
bool parse_object(const std::string &s, std::vector<Pair> &out) {
  size_t i = 0;
  skip_ws(s, i);
  if (i == s.size())
    return true;
  if (s[i] != '{')
    return false;
  i++;
  skip_ws(s, i);
  if (i < s.size() && s[i] == '}') {
    i++;
    skip_ws(s, i);
    return i == s.size();
  }
  for (;;) {
    Pair p;
    skip_ws(s, i);
    if (!parse_string(s, i, p.key))
      return false;
    skip_ws(s, i);
    if (i >= s.size() || s[i++] != ':')
      return false;
    skip_ws(s, i);
    if (i >= s.size())
      return false;
    if (s[i] == '"') {
      p.value.kind = Value::STRING;
      if (!parse_string(s, i, p.value.text))
        return false;
    } else if (s.compare(i, 4, "true") == 0 || s.compare(i, 5, "false") == 0) {
      p.value.kind = Value::BOOL;
      p.value.text = s[i] == 't' ? "true" : "false";
      i += s[i] == 't' ? 4 : 5;
    } else if (s.compare(i, 4, "null") == 0) {
      p.value.kind = Value::NUL;
      i += 4;
    } else {
      size_t start = i;
      while (i < s.size() && (strchr("+-0123456789.eE", s[i]) != nullptr))
        i++;
      if (i == start)
        return false;
      p.value.kind = Value::NUMBER;
      p.value.text = s.substr(start, i - start);
    }
    out.push_back(p);
    skip_ws(s, i);
    if (i < s.size() && s[i] == ',') {
      i++;
      continue;
    }
    if (i < s.size() && s[i] == '}') {
      i++;
      skip_ws(s, i);
      return i == s.size();
    }
    return false;
  }
}

bool to_number(const std::string &text, double &out) {
  char *end = nullptr;
  out = strtod(text.c_str(), &end);
  return end != nullptr && *end == 0 && std::isfinite(out);
}

}  // namespace

// ---------------------------------------------------------------- requests

bool host_is_board(std::string host, const char *name, const char *ip) {
  const size_t colon = host.rfind(':');  // ":80"
  if (colon != std::string::npos && host.find(']') == std::string::npos)
    host.resize(colon);
  return !host.empty() && (strcasecmp(host.c_str(), name) == 0 || host == ip);
}

bool origin_is_board(const std::string &origin, const char *name, const char *ip) {
  static const char HTTP[] = "http://";
  const size_t n = sizeof(HTTP) - 1;
  return strncasecmp(origin.c_str(), HTTP, n) == 0 && origin.find('/', n) == std::string::npos &&
         host_is_board(origin.substr(n), name, ip);
}

bool HttpApi::is_api_path(const std::string &path) {
  const size_t n = strlen(webapi::PREFIX);
  return path.compare(0, n, webapi::PREFIX) == 0 && (path.size() == n || path[n] == '/' || path[n] == '?');
}

HttpApi::Reply HttpApi::error_(int status, const char *name, const std::string &text, int result) const {
  Json j;
  j.str("error", name);
  j.str("text", text.c_str());
  if (result >= 0)
    j.integer("result", result);
  return Reply{status, j.done()};
}

bool HttpApi::token_ok_(const std::string &authorization) const {
  static const char BEARER[] = "Bearer ";
  if (!this->has_token_ || authorization.compare(0, sizeof(BEARER) - 1, BEARER) != 0)
    return false;
  uint8_t given[SECRET_SIZE];
  const std::string text = authorization.substr(sizeof(BEARER) - 1);
  if (!base64url_decode16(text.c_str(), text.size(), given))
    return false;
  return equal_ct(given, SECRET_SIZE, this->token_, SECRET_SIZE);
}

// The content type, with or without parameters ("; charset=utf-8").
static bool is_type(const std::string &content_type, const char *want) {
  const size_t n = strlen(want);
  return strncasecmp(content_type.c_str(), want, n) == 0 &&
         (content_type.size() == n || content_type[n] == ';' || content_type[n] == ' ');
}

bool HttpApi::pace_wrong_(uint32_t now_ms) {
  const uint32_t second = now_ms / 1000;
  if (second != this->wrong_second_) {
    this->wrong_second_ = second;
    this->wrong_count_ = 0;
  }
  if (this->wrong_count_ >= WRONG_PER_SECOND)
    return false;
  this->wrong_count_++;
  return true;
}

// The path after PREFIX, without the query string.
static std::string endpoint_path(const std::string &path) {
  const std::string p = path.substr(strlen(webapi::PREFIX));
  return p.substr(0, p.find('?'));
}

static const webapi::Endpoint *find_endpoint(webapi::Method method, const std::string &path) {
  for (const webapi::Endpoint &x : webapi::ENDPOINTS)
    if (x.method == method && path == x.path)
      return &x;
  return nullptr;
}

const webapi::Endpoint *HttpApi::admit_(const Request &r, Reply &refusal) {
  if (!this->on_) {
    refusal = this->error_(503, "off", "The web page and API are switched off in the Flamekeeper app.");
    return nullptr;
  }
  const std::string path = endpoint_path(r.path);
  const webapi::Endpoint *e = find_endpoint(r.method, path);
  if (e == nullptr) {
    refusal = this->error_(404, "no_such_endpoint", "No such endpoint: " + path);
    return nullptr;
  }
  if (!this->open_ && e->needs_token && !this->token_ok_(r.authorization)) {
    refusal = this->pace_wrong_(r.now_ms)
                  ? this->error_(401, "bad_token", "No token, or a wrong one: send Authorization: Bearer <token>.")
                  : this->error_(429, "too_many_wrong_tokens", "Too many wrong tokens; wait a second.");
    return nullptr;
  }
  // A form on another website cannot send these content types, and the board answers no preflight.
  const char *want = e->action == webapi::Action::UPDATE                       ? webapi::IMAGE_TYPE
                     : this->open_ && r.method == webapi::Method::POST ? "application/json"
                                                                       : nullptr;
  if (want != nullptr && !is_type(r.content_type, want)) {
    refusal = this->error_(400, "bad_parameter", std::string("Send Content-Type: ") + want + ".");
    return nullptr;
  }
  return e;
}

HttpApi::Reply HttpApi::handle(const Request &r) {
  Reply refusal;
  const webapi::Endpoint *e = this->admit_(r, refusal);
  return e != nullptr ? this->run_(*e, r.body) : refusal;
}

// ---------------------------------------------------------------- POST /update

void HttpApi::set_firmware(const uint8_t version[3], uint32_t build_utc) {
  char b[16];
  snprintf(b, sizeof(b), "%u.%u.%u", version[0], version[1], version[2]);
  this->firmware_ = b;
  this->build_utc_ = build_utc;
}

bool HttpApi::is_update(const Request &r) {
  const webapi::Endpoint *e = find_endpoint(r.method, endpoint_path(r.path));
  return e != nullptr && e->action == webapi::Action::UPDATE;
}

HttpApi::Reply HttpApi::update_begin(const Request &r, uint32_t size) {
  Reply refusal;
  if (this->admit_(r, refusal) == nullptr)
    return refusal;
  if (this->updates_ == nullptr)
    return this->outcome_reply_(Result::NOT_SUPPORTED, "this build takes no firmware updates");
  if (size == 0)
    return this->error_(400, "bad_parameter", "Send the image as the body, with its Content-Length.");
  const Outcome o = this->updates_->stream_begin(size);
  return this->outcome_reply_(o.result, o.reason);
}

HttpApi::Reply HttpApi::update_data(const uint8_t *data, size_t len) {
  if (!this->on_) {
    this->updates_->stream_drop();
    return this->error_(503, "off", "The web page and API were switched off in the Flamekeeper app.");
  }
  const Outcome o = this->updates_->stream_data(data, len);
  return this->outcome_reply_(o.result, o.reason);
}

HttpApi::Reply HttpApi::update_stalled() {
  this->updates_->stream_drop();
  return this->error_(408, "upload_stalled", "The image stopped arriving. Nothing changed on the board.");
}

// ---------------------------------------------------------------- the other endpoints

HttpApi::Reply HttpApi::outcome_reply_(Result res, const std::string &text) const {
  if (res == Result::OK)
    return Reply{200, "{\"ok\":true}"};
  if (res == Result::OUT_OF_RANGE || res == Result::BAD_LENGTH)
    return this->error_(400, "bad_parameter", text.empty() ? "a parameter is out of range" : text);
  return this->error_(409, "refused", text.empty() ? "refused" : text, int(res));
}

HttpApi::Reply HttpApi::command_reply_(const uint8_t *cmd, size_t len, int *result_out) {
  uint8_t out[ble::RESULT_MAX];
  size_t n = this->command_(cmd, len, out, sizeof(out));
  if (n < 3)
    return this->error_(503, "busy", "The board did not answer; try again.");
  const Result res = Result(out[2]);
  if (result_out != nullptr)
    *result_out = int(res);
  return this->outcome_reply_(res, std::string(reinterpret_cast<const char *>(out + 3), n - 3));
}

HttpApi::Reply HttpApi::run_(const webapi::Endpoint &e, const std::string &body) {
  std::vector<Pair> pairs;
  if (!parse_object(body, pairs))
    return this->error_(400, "bad_parameter", "The body must be a flat JSON object.");
  // Check each parameter against its declaration: known, of its type, in its range or values.
  std::vector<const Value *> got(e.param_count, nullptr);
  for (const Pair &p : pairs) {
    int at = -1;
    for (uint8_t i = 0; i < e.param_count; i++)
      if (p.key == e.params[i].name)
        at = i;
    if (at < 0)
      return this->error_(400, "bad_parameter", "Unknown parameter: " + p.key);
    got[at] = &p.value;
  }
  std::vector<double> num(e.param_count, NAN);
  std::vector<int> pick(e.param_count, -1);
  for (uint8_t i = 0; i < e.param_count; i++) {
    const webapi::Param &d = e.params[i];
    const Value *v = got[i];
    if (v == nullptr || v->kind == Value::NUL) {
      if (d.required)
        return this->error_(400, "bad_parameter", std::string("Missing parameter: ") + d.name);
      continue;
    }
    if (d.type == webapi::Type::STRING) {
      if (v->kind != Value::STRING)
        return this->error_(400, "bad_parameter", std::string(d.name) + " must be a string");
      if (d.values != nullptr) {
        for (uint8_t k = 0; k < d.value_count; k++)
          if (v->text == d.values[k])
            pick[i] = k;
        if (pick[i] < 0)
          return this->error_(400, "bad_parameter", std::string(d.name) + " has no value \"" + v->text + "\"");
      }
    } else {
      double x;
      if (v->kind != Value::NUMBER || !to_number(v->text, x))
        return this->error_(400, "bad_parameter", std::string(d.name) + " must be a number");
      if (d.type == webapi::Type::INTEGER && x != std::floor(x))
        return this->error_(400, "bad_parameter", std::string(d.name) + " must be a whole number");
      if ((!std::isnan(d.min) && x < d.min) || (!std::isnan(d.max) && x > d.max)) {
        char b[96];
        snprintf(b, sizeof(b), "%s must be %g to %g", d.name, double(d.min), double(d.max));
        return this->error_(400, "bad_parameter", b);
      }
      num[i] = x;
    }
  }

  uint8_t cmd[8] = {1};
  switch (e.action) {
    case webapi::Action::STATUS:
      return Reply{200, this->status_json()};
    case webapi::Action::MODE: {
      const Mode mode = Mode(pick[0]);  // off, heat, fan: the protocol's own numbers
      const bool minutes = !std::isnan(num[1]);
      uint32_t end = 0;
      if (minutes) {
        if (mode == Mode::OFF)
          return this->error_(400, "bad_parameter", "minutes goes with heat or fan, not off");
        const uint32_t utc = this->clock_ ? this->clock_() : 0;
        if (utc == 0)
          return this->error_(409, "refused", "The board does not know the time yet, so a run cannot be given an end.",
                              int(Result::REFUSED));
        end = utc + uint32_t(num[1]) * 60;
      }
      cmd[1] = ble::op::SET_MODE;
      cmd[2] = uint8_t(mode);
      int res = -1;
      Reply reply = this->command_reply_(cmd, 3, &res);
      if (!minutes || res != int(Result::OK))
        return reply;
      uint8_t until[6] = {2, ble::op::RUN_UNTIL, uint8_t(end), uint8_t(end >> 8), uint8_t(end >> 16),
                          uint8_t(end >> 24)};
      return this->command_reply_(until, sizeof(until));
    }
    case webapi::Action::HEAT_MODE:
      cmd[1] = ble::op::SET_HEAT_MODE;
      cmd[2] = uint8_t(pick[0]);
      return this->command_reply_(cmd, 3);
    case webapi::Action::POWER:
      cmd[1] = ble::op::SET_POWER;
      cmd[2] = uint8_t(num[0]);
      return this->command_reply_(cmd, 3);
    case webapi::Action::TARGET: {
      const Heater *h = this->controller_.heater();
      if (h != nullptr && (num[0] < h->min_target() - 0.001 || num[0] > h->max_target() + 0.001)) {
        char b[80];
        snprintf(b, sizeof(b), "celsius must be %.1f to %.1f", double(h->min_target()), double(h->max_target()));
        return this->error_(400, "bad_parameter", b);
      }
      const int16_t c10 = int16_t(std::lround(num[0] * 10));
      cmd[1] = ble::op::SET_TARGET;
      cmd[2] = uint8_t(c10);
      cmd[3] = uint8_t(uint16_t(c10) >> 8);
      return this->command_reply_(cmd, 4);
    }
    case webapi::Action::ROOM_TEMPERATURE: {
      // A reading, not a command: it goes to the controller with no log entry.
      Controller &c = this->controller_;
      c.room().web_api(float(num[0]), c.now());
      Json j;
      j.boolean("ok", true);
      j.boolean("in_use", c.room().source() == RoomSource::WEB_API);
      return Reply{200, j.done()};
    }
    case webapi::Action::ALERTS_CLEAR:
      cmd[1] = ble::op::ALERTS_CLEAR;
      cmd[2] = 0xFF;
      cmd[3] = 0xFF;
      return this->command_reply_(cmd, 4);
    case webapi::Action::UPDATE:
      break;  // update_begin() takes it
  }
  return this->error_(404, "no_such_endpoint", "No such endpoint");
}

}  // namespace flamekeeper
}  // namespace esphome
