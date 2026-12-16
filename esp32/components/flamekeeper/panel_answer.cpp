#include "panel_answer.h"

#include <cmath>
#include <cstring>

#include "automation.h"

namespace esphome {
namespace flamekeeper {

bool panel_b_parse(const uint8_t *f, size_t n, PanelBRequest &out) {
  if (n != 16 || f[0] != 0xAA || f[1] != 0x66 || f[3] != 0x0B)
    return false;
  out.command = f[2];
  out.level = f[8];
  out.mode = f[9];
  out.kind = f[10];
  out.target = f[11];
  out.temperature = out.kind == 0x03 || out.target != 0;
  return true;
}

int panel_b_percent(uint8_t level) {
  if (level < 1)
    level = 1;
  if (level > 10)
    level = 10;
  return level * 10;
}

uint8_t panel_b_level(int percent) {
  const int level = (percent + 5) / 10;  // to the nearest 10 %, a half up
  return uint8_t(level < 1 ? 1 : level > 10 ? 10 : level);
}

size_t PanelBAnswer::on_frame(const uint8_t *f, size_t n, uint32_t now_ms, uint8_t out[REPLY_SIZE]) {
  PanelBRequest r;
  if (!panel_b_parse(f, n, r))
    return 0;
  // A new run of requests after a pause acts again, even with the same content (a key pressed again).
  if (this->heard_ && now_ms - this->heard_ms_ >= BURST_GAP_MS)
    this->have_last_ = false;
  this->heard_ = true;
  this->heard_ms_ = now_ms;
  if (!this->have_last_ || !r.same_as(this->last_))
    this->act_(r);
  this->last_ = r;
  this->have_last_ = true;
  this->reply_(r.command, out);
  return REPLY_SIZE;
}

void PanelBAnswer::note_(const Outcome &o) {
  if (!o.accepted())
    this->refused_ = o.reason;
}

void PanelBAnswer::settings_(const PanelBRequest &r) {
  const Status &s = this->c_.status();
  if (this->session_ == Session::FAN && r.temperature)
    return;  // temperature mode during fan only: not taken, the fan speed stays
  if (this->session_ == Session::HEAT && r.temperature) {
    if (s.heat_mode != HeatMode::TEMPERATURE)
      this->note_(this->c_.set_heat_mode(HeatMode::TEMPERATURE, Source::PANEL));
    if (r.target != 0 && std::lround(s.target_c) != r.target)
      this->note_(this->c_.set_target(float(r.target), Source::PANEL));
    return;  // the board's thermostat sets the power from the app's room source; the panel's level is its own
  }
  if (this->session_ == Session::HEAT && s.heat_mode != HeatMode::POWER)
    this->note_(this->c_.set_heat_mode(HeatMode::POWER, Source::PANEL));
  // The power in power mode, the fan speed in fan only.
  if (s.power != panel_b_percent(r.level))
    this->note_(this->c_.set_power(panel_b_percent(r.level), Source::PANEL));
}

void PanelBAnswer::act_(const PanelBRequest &r) {
  this->refused_ = "";
  const Status &s = this->c_.status();
  if (r.mode == MODE_STOP) {
    this->session_ = Session::NONE;
    if (s.mode != Mode::OFF)
      this->note_(this->c_.set_mode(Mode::OFF, Source::PANEL));
    return;
  }
  // Prime (03) and other modes are not taken, and nothing after them acts until a stop.
  if (r.mode != MODE_HEAT && r.mode != MODE_FAN) {
    if (this->session_ == Session::NONE)
      this->session_ = Session::NOT_TAKEN;
    return;
  }
  if (r.level < 1 || this->session_ == Session::NOT_TAKEN)
    return;  // level 0 comes just before a stop
  if (this->session_ != Session::NONE) {
    this->settings_(r);  // a level or target change: no start
    return;
  }
  // Only a command 06 opens a session: the panel's polls (02) repeat what it shows, also after an ESP32
  // restart or a stop from the app, and never start a run.
  if (r.command != CMD_START)
    return;
  // The opening frame: heat or fan only, started from off. During a run of the other kind it is
  // refused (a change between heat and fan only needs off first), and its session takes nothing
  // until a stop.
  const Mode want = r.mode == MODE_FAN ? Mode::FAN : Mode::HEAT;
  if (s.mode != Mode::OFF && s.mode != want) {
    this->refused_ = "turn the heater off first: it runs in another mode";
    this->session_ = Session::NOT_TAKEN;
    return;
  }
  this->session_ = want == Mode::FAN ? Session::FAN : Session::HEAT;
  this->settings_(r);
  if (s.mode == Mode::OFF && this->refused_[0] == 0)
    this->note_(this->c_.set_mode(this->session_ == Session::FAN ? Mode::FAN : Mode::HEAT, Source::PANEL));
  if (this->refused_[0] != 0)
    this->session_ = Session::NONE;  // the next change or the same key after a pause tries again
}

void PanelBAnswer::tick(uint32_t now_ms) {
  const Status &s = this->c_.status();
  if (this->heard_ && s.run_source == Source::PANEL && s.mode != Mode::OFF &&
      now_ms - this->heard_ms_ >= SILENT_STOP_MS) {
    this->note_(this->c_.set_mode(Mode::OFF, Source::PANEL));
    this->heard_ = false;
    this->have_last_ = false;
    this->session_ = Session::NONE;
  }
}

static void put16(uint8_t *p, int v) {
  p[0] = uint8_t((v >> 8) & 0xFF);
  p[1] = uint8_t(v & 0xFF);
}
static void put32(uint8_t *p, uint32_t v) {
  p[0] = uint8_t(v >> 24), p[1] = uint8_t(v >> 16), p[2] = uint8_t(v >> 8), p[3] = uint8_t(v);
}
static int scaled(float v, float k, int lo, int hi) {
  if (std::isnan(v))
    return 0;
  long x = std::lround(v * k);
  return int(x < lo ? lo : x > hi ? hi : x);
}

// The run step a type B panel shows: 0 off, 1 self-test, 2 igniting (also priming), 3 heating,
// 4 cooling down, 6 fan.
static uint8_t run_step(const Status &s) {
  switch (s.state) {
    case HeaterState::STARTING: return s.power_reason == uint8_t(PowerReason::STARTING) ? 1 : 2;
    case HeaterState::HEATING: return 3;
    case HeaterState::STOPPING:
    case HeaterState::COOLING: return 4;
    case HeaterState::FAN_ONLY: return 6;
    case HeaterState::PRIMING: return 2;
    default:
      // Asked, not reported yet: the self-test, so the panel sees that the heater took the start.
      return s.control == ControlStatus::STARTING ? 1 : 0;
  }
}

// The E-code a type B panel shows for a fault; E10 (start failure) for a fault it has no code for.
static uint8_t e_code(Fault f) {
  switch (f) {
    case Fault::NONE: return 0;
    case Fault::VOLTAGE:
    case Fault::VOLTAGE_LOW:
    case Fault::VOLTAGE_HIGH: return 1;
    case Fault::GLOW_PLUG: return 3;
    case Fault::PUMP: return 4;
    case Fault::OVERHEAT: return 5;
    case Fault::FAN: return 6;
    case Fault::INTAKE_SENSOR: return 7;
    case Fault::FLAME_OUT: return 8;
    case Fault::TEMP_SENSOR: return 9;
    case Fault::CO: return 11;
    default: return 10;
  }
}

// The status reply: AA 77 <the request's command> 34 <payload of 52> <sum>. Payload offsets:
// 0 run mode, 1 run step, 2 level, 3 E-code, 4-5 version, 6-7 supply 0.1 V, 8-9 altitude
// 0.1 m, 10 aux status (80), 11 fan current 0.1 A, 12-13 heat exchanger 0.1 C, 14-17 run time s,
// 18-19 pump 0.1 Hz, 20 glow plug 0.1 V, 21 glow plug W, 22 glow plug 0.1 A, 23 glow plug 0.1 ohm,
// 24-25 fan rpm, 26-33 start counts (0), 34-37 burner time s, 38-51 0.
void PanelBAnswer::reply_(uint8_t command, uint8_t out[REPLY_SIZE]) const {
  static const int VERSION = 355;  // the mainboard version a type B panel was seen with
  const Status &s = this->c_.status();
  memset(out, 0, REPLY_SIZE);
  out[0] = 0xAA;
  out[1] = 0x77;
  out[2] = command;
  out[3] = 0x34;
  uint8_t *p = out + 4;
  // The run mode: the panel's last byte 6 (02 or 03), else 2; 1 in fan only, as seen to work with
  // the panel. A guess from the request's layout.
  const uint8_t kind = this->have_last_ ? this->last_.kind : 0;
  p[0] = s.mode == Mode::FAN || s.state == HeaterState::FAN_ONLY ? 1 : kind == 0x02 || kind == 0x03 ? kind : 2;
  p[1] = run_step(s);
  // The level: the set power; in temperature mode while it heats, the power the thermostat wants.
  const bool thermo = s.heat_mode == HeatMode::TEMPERATURE && s.state == HeaterState::HEATING && s.target_pct != 0;
  p[2] = panel_b_level(thermo ? s.target_pct : s.power);
  p[3] = e_code(s.fault);
  put16(p + 4, VERSION);
  put16(p + 6, scaled(s.supply_v, 10, 0, 0xFFFF));
  put16(p + 8, scaled(s.altitude_m, 10, 0, 0xFFFF));
  p[10] = 0x80;
  p[11] = uint8_t(scaled(s.fan_a, 10, 0, 255));
  put16(p + 12, scaled(s.heat_exchanger_c, 10, -32768, 32767));
  put32(p + 14, s.run_s);
  put16(p + 18, scaled(s.pump_hz, 10, 0, 0xFFFF));
  p[20] = uint8_t(scaled(s.glow_v, 10, 0, 255));
  p[21] = uint8_t(scaled(s.glow_w, 1, 0, 255));
  p[22] = uint8_t(scaled(s.glow_a, 10, 0, 255));
  if (!std::isnan(s.glow_v) && !std::isnan(s.glow_a) && s.glow_a > 0.5f)
    p[23] = uint8_t(scaled(s.glow_v / s.glow_a, 10, 0, 255));
  put16(p + 24, scaled(s.fan_rpm, 1, 0, 0xFFFF));
  const Automation *a = this->c_.automation();
  if (a != nullptr)
    put32(p + 34, uint32_t(a->meter().saved().life_burn_s));
  uint8_t sum = 0;
  for (size_t i = 2; i < REPLY_SIZE - 1; i++)
    sum = uint8_t(sum + out[i]);
  out[REPLY_SIZE - 1] = sum;
}

}  // namespace flamekeeper
}  // namespace esphome
