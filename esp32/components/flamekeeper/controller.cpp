#include "controller.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace esphome {
namespace flamekeeper {

float RoomTemperature::reading(RoomSource source, uint32_t now) const {
  float v = NAN;
  switch (source) {
    case RoomSource::HOME_ASSISTANT: v = this->ha_c_; break;
    case RoomSource::BLUETOOTH:
      if (this->bt_ms_ != 0 && uint32_t(now - this->bt_ms_) < STALE_MS)
        v = this->bt_c_;
      break;
    case RoomSource::WIRED:
      if (this->wired_ms_ != 0 && uint32_t(now - this->wired_ms_) < STALE_MS)
        v = this->wired_c_;
      break;
    case RoomSource::INTAKE: v = this->intake_c_; break;
    case RoomSource::WEB_API:
      if (this->web_ms_ != 0 && uint32_t(now - this->web_ms_) < STALE_MS)
        v = this->web_c_;
      break;
    default: return NAN;
  }
  return std::isnan(v) ? NAN : v + this->offset_[uint8_t(source)];
}

uint32_t RoomTemperature::age_s(uint32_t now) const {
  if (std::isnan(this->value(now)))
    return UINT32_MAX;
  switch (this->source_) {
    case RoomSource::BLUETOOTH: return uint32_t(now - this->bt_ms_) / 1000;
    case RoomSource::WIRED: return uint32_t(now - this->wired_ms_) / 1000;
    case RoomSource::WEB_API: return uint32_t(now - this->web_ms_) / 1000;
    default: return UINT32_MAX;
  }
}

Controller::Controller(Heater *heater) : heater_(heater) {
  heater->set_listener(this);
  this->apply_tuning_();
  this->refresh_();
}

void Controller::note_(const char *what, const Outcome &o) {
  for (auto &cb : this->request_cbs_)
    cb(Source::BOARD, what, o);
}

Outcome Controller::finish_(const char *what, Source source, const Outcome &outcome) {
  this->refresh_();
  for (auto &cb : this->request_cbs_)
    cb(source, what, outcome);
  return outcome;
}

// The reason the heater refuses a start, from its status. A heat run that the thermostat holds off
// from the start uses it: that run must be one the heater can start now.
static Outcome start_refusal(const HeaterStatus &hs) {
  if (hs.update_running)
    return Outcome::refuse(Result::BUSY, "the safety chip firmware is being updated");
  if (!hs.answering)
    return Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  if (hs.state != HeaterState::OFF)
    return Outcome::refuse(Result::NOT_OFF, "the heater is not off yet (wait for the cooldown)");
  return Outcome::ok();
}

// The checks before the heater starts: every start passes them, also a thermostat restart in a run.
Outcome Controller::start_check_(const HeaterStatus &before, Mode mode, Source source) {
  if (this->board_updating_)
    return Outcome::refuse(Result::BUSY, "the board is installing a firmware update");
  if (!this->configured_ && !this->start_not_set_up_)
    return Outcome::refuse(Result::NOT_SET_UP, "set up needed: finish the heater's setup in the app");
  // Check the low battery cut-off against the measured supply. A cut-off for the other system never
  // trips, or never lets the heater start. A supply above 18 V is a 24 V system, and a cut-off of
  // 18 V or more is for 24 V. No check when the cut-off is off or with no supply reading.
  const int cutoff = this->tuning_.extra(B_CUTOFF);  // 0.1 V
  if (cutoff != 0 && std::isfinite(before.supply_v) && before.supply_v > 1.0f) {
    const bool supply24 = before.supply_v > SUPPLY_24V_ABOVE;
    const bool cutoff24 = cutoff >= int(SUPPLY_24V_ABOVE * 10.0f);
    if (supply24 != cutoff24) {
      std::snprintf(this->mismatch_text_, sizeof(this->mismatch_text_),
                    "Low battery cut-off is %.1f V but the supply reads %.1f V: correct it in Settings",
                    cutoff / 10.0, double(before.supply_v));
      return Outcome::refuse(Result::MISMATCH, this->mismatch_text_);
    }
  }
  for (auto &check : this->start_checks_) {
    Outcome refused = check(source, mode);
    if (!refused.accepted())
      return refused;
  }
  return Outcome::ok();
}

Outcome Controller::set_mode(Mode mode, Source source) {
  HeaterStatus before;
  this->heater_->read_status(before);
  const Mode was = this->user_mode_(before);
  const Outcome o = this->set_mode_(mode, source);
  if (mode == Mode::OFF && o.accepted())
    for (auto &cb : this->stop_cbs_)
      cb(source, was);
  return o;
}

Outcome Controller::set_mode_(Mode mode, Source source) {
  static const char *const WHAT[] = {"off", "heat", "fan only", "priming", "check up"};
  uint8_t m = uint8_t(mode);
  if (m > uint8_t(Mode::CHECKUP))
    return this->finish_("mode", source, Outcome::refuse(Result::OUT_OF_RANGE, "unknown mode"));
  uint32_t caps = this->heater_->capabilities();
  if (mode == Mode::FAN && !(caps & cap::FAN_ONLY))
    return this->finish_(WHAT[m], source, Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no fan-only mode"));
  if (mode == Mode::PRIME && !(caps & cap::PRIME))
    return this->finish_(WHAT[m], source, Outcome::refuse(Result::NOT_SUPPORTED, "this heater cannot prime"));

  HeaterStatus before;
  this->heater_->read_status(before);
  const Mode was = this->user_mode_(before);
  // A check up needs the heater off: a heat run that the thermostat holds off is still on.
  if (mode == Mode::CHECKUP && this->thermo_stopped_)
    return this->finish_(WHAT[m], source, Outcome::refuse(Result::NOT_OFF, "a heat run is on: stop it first"));
  // A heat run that the thermostat holds off has the heater off: fan only or priming is a new start.
  // Heat during fan only is a new start too: the fan stops, and heat starts as from off.
  const bool starts = mode != Mode::OFF && (was == Mode::OFF || (this->thermo_stopped_ && mode != Mode::HEAT) ||
                                            (was == Mode::FAN && mode == Mode::HEAT));
  if (starts) {
    const Outcome refused = this->start_check_(before, mode, source);
    if (!refused.accepted())
      return this->finish_(WHAT[m], source, refused);
  }
  Outcome outcome = Outcome::ok();
  if (mode == Mode::OFF) {
    this->thermo_stopped_ = false;
    this->thermostat_.disable();
    outcome = this->heater_->set_mode(Mode::OFF);
  } else if (this->thermo_stopped_ && mode == Mode::HEAT) {
    // This is already a heat run: the thermostat holds the heater off.
  } else if (mode == Mode::HEAT && this->heat_mode_ == HeatMode::TEMPERATURE &&
             (before.mode == Mode::OFF || before.mode == Mode::FAN)) {
    float room = this->room_.value(this->now_);
    const float start = float(this->heater_->ignition_power());
    this->thermostat_.enable(this->now_, room, this->target_c_, start);
    this->thermostat_.start(start);
    if (!this->thermostat_.want_heat()) {
      // The room is warm enough: the run is on, and the heater starts when the room cools down. Only
      // if the heater can start now; fan only stops.
      outcome = before.mode == Mode::FAN ? this->heater_->set_mode(Mode::OFF) : start_refusal(before);
      if (outcome.accepted())
        this->thermo_stopped_ = true, this->restart_refused_ = false;
      else
        this->thermostat_.disable();
    } else {
      this->demand_sent_ = int(std::lround(this->thermostat_.demand()));
      this->heater_->set_power_demand(uint8_t(this->demand_sent_));
      outcome = this->heater_->set_mode(Mode::HEAT);
      if (!outcome.accepted())
        this->thermostat_.disable();
    }
  } else {
    if (mode != Mode::HEAT || this->heat_mode_ == HeatMode::POWER)
      this->heater_->set_power_demand(this->power_);  // fixed power, or the fan speed
    outcome = this->heater_->set_mode(mode);
    if (outcome.accepted())
      this->thermo_stopped_ = false;  // a refused start keeps the held run
  }
  HeaterStatus after;
  this->heater_->read_status(after);
  const Mode now_mode = this->user_mode_(after);
  // A session starts when the heater goes from off to anything else. The controller keeps its source
  // until the heater is off again, whatever changes on the way (power, target, heat <-> fan,
  // thermostat cycles).
  if (outcome.accepted() && starts && now_mode != Mode::OFF) {
    this->run_source_ = source;
    this->failsafe_stopped_ = false;
    this->ha_lost_ms_ = 0;
  }
  // A run starts with heat, out of any other mode, and a switch to fan only ends it.
  if (outcome.accepted() && was != Mode::HEAT && now_mode == Mode::HEAT) {
    this->heat_source_ = source;
    this->run_slot_ = this->start_slot_;
    if (++this->run_number_ == 0)
      this->run_number_ = 1;  // never 0: State's run id is 0 only with no run
    this->run_start_ms_ = this->now_;
    this->run_shown_ = true;
    this->run_shown_source_ = source;
    this->run_stop_ms_ = 0;
  } else if (outcome.accepted() && was == Mode::HEAT && now_mode != Mode::HEAT && now_mode != Mode::OFF) {
    this->heat_source_ = Source::NONE;
    this->run_shown_ = false;
  }
  const Outcome done = this->finish_(WHAT[m], source, outcome);
  if (outcome.accepted() && now_mode != was && now_mode != Mode::OFF)
    for (auto &cb : this->mode_cbs_)
      cb(source, was, now_mode, this->heat_mode_);
  return done;
}

Outcome Controller::set_heat_mode(HeatMode mode, Source source) {
  if (uint8_t(mode) > uint8_t(HeatMode::TEMPERATURE))
    return this->finish_("heat mode", source, Outcome::refuse(Result::OUT_OF_RANGE, "unknown heat mode"));
  // The controller runs the thermostat; the heater always gets a power demand.
  const bool changed = mode != this->heat_mode_;
  this->heat_mode_ = mode;
  this->demand_sent_ = -1;
  if (mode == HeatMode::POWER) {
    this->thermostat_.disable();
    this->heater_->set_power_demand(this->power_);
  }
  const Outcome done = this->finish_("heat mode", source, Outcome::ok());
  HeaterStatus hs;
  this->heater_->read_status(hs);
  if (changed && this->user_mode_(hs) == Mode::HEAT)
    for (auto &cb : this->mode_cbs_)
      cb(source, Mode::HEAT, Mode::HEAT, mode);
  return done;
}

Outcome Controller::set_power(int percent, Source source) {
  if (percent < 1 || percent > 100)
    return this->finish_("power", source, Outcome::refuse(Result::OUT_OF_RANGE, "the power is 1 to 100 %"));
  this->power_ = uint8_t(percent);
  HeaterStatus hs;
  this->heater_->read_status(hs);
  // In temperature mode the thermostat sets the demand of a heat run; the setting stays for later.
  if (this->heat_mode_ == HeatMode::TEMPERATURE && this->user_mode_(hs) == Mode::HEAT)
    return this->finish_("power", source, Outcome::ok());
  return this->finish_("power", source, this->heater_->set_power_demand(uint8_t(percent)));
}

Outcome Controller::set_target(float celsius, Source source) {
  if (std::isnan(celsius) || celsius < this->heater_->min_target() - 0.01f ||
      celsius > this->heater_->max_target() + 0.01f)
    return this->finish_("target temperature", source,
                         Outcome::refuse(Result::OUT_OF_RANGE, "target temperature out of range"));
  const bool person = source != Source::BOARD && source != Source::TIMER && source != Source::FROST;
  if (person && celsius != this->target_c_)  // the same target sent again holds nothing
    this->thermostat_.target_changed(this->now_);
  this->target_c_ = celsius;
  return this->finish_("target temperature", source, this->heater_->set_target(celsius));
}

Outcome Controller::set_room_source(RoomSource room, Source source) {
  if (room != RoomSource::HOME_ASSISTANT && room != RoomSource::BLUETOOTH && room != RoomSource::WIRED &&
      room != RoomSource::INTAKE && room != RoomSource::WEB_API)
    return this->finish_("room temperature source", source, Outcome::refuse(Result::OUT_OF_RANGE, "unknown source"));
  if (room == RoomSource::WIRED && !this->wired_room_)
    return this->finish_("room temperature source", source,
                         Outcome::refuse(Result::NOT_SUPPORTED, "this board has no wired sensor port"));
  if (room == RoomSource::BLUETOOTH && !this->bluetooth_room_)
    return this->finish_("room temperature source", source,
                         Outcome::refuse(Result::NOT_SUPPORTED, "this board has no Bluetooth thermometers"));
  if (room == RoomSource::WEB_API && !this->web_room_)
    return this->finish_("room temperature source", source,
                         Outcome::refuse(Result::NOT_SUPPORTED, "this board has no web page and API"));
  // The board itself puts back the kept choice at its start, also with the API off.
  if (room == RoomSource::WEB_API && !this->web_api_on_ && source != Source::BOARD)
    return this->finish_("room temperature source", source,
                         Outcome::refuse(Result::REFUSED, "switch on the web page and API first"));
  this->room_.set_source(room);
  return this->finish_("room temperature source", source, Outcome::ok());
}

void Controller::set_web_api_on(bool on) {
  this->web_api_on_ = on;
  if (!on)
    this->room_.web_api(NAN, this->now_);
}

Outcome Controller::stop_prime(Source source) {
  if (!(this->heater_->capabilities() & cap::PRIME_STOP))
    return this->finish_("stop priming", source,
                         Outcome::refuse(Result::NOT_SUPPORTED, "set the heater to off to stop priming"));
  Outcome o = this->heater_->stop_prime();
  if (o.accepted())
    for (auto &cb : this->stop_cbs_)  // a stop someone asked for, like off
      cb(source, Mode::PRIME);
  return this->finish_("stop priming", source, o);
}

Outcome Controller::start_firmware_update(Source source) {
  if (this->board_updating_)
    return this->finish_("heater firmware update", source,
                         Outcome::refuse(Result::BUSY, "the board is installing a firmware update"));
  return this->finish_("heater firmware update", source, this->heater_->start_firmware_update());
}

Outcome Controller::retry_firmware_update(Source source) {
  if (this->board_updating_)
    return this->finish_("heater firmware update", source,
                         Outcome::refuse(Result::BUSY, "the board is installing a firmware update"));
  return this->finish_("heater firmware update", source, this->heater_->retry_firmware_update());
}

Outcome Controller::param_set(uint16_t id, int32_t value, Source source) {
  if (Tuning::has(id)) {
    Outcome o = this->tuning_.set(id, value);
    if (o.result == Result::OK) {
      this->apply_tuning_();
      if (id != T_FUEL_TRIM && id != T_FAN_TRIM)
        for (auto &cb : this->tuning_cbs_)
          cb(this->tuning_);
      for (auto &cb : this->event_cbs_)
        cb(Event::PARAM_CHANGED, Result::OK, id, "");
    }
    return this->finish_("parameter", source, o);
  }
  if (!(this->heater_->capabilities() & cap::PARAMETERS))
    return this->finish_("parameter", source, Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no parameters"));
  return this->finish_("parameter", source, this->heater_->param_set(id, value));
}

Outcome Controller::param_apply(Source source) {
  if (!(this->heater_->capabilities() & cap::PARAMETERS))
    return this->finish_("save parameters", source, Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no parameters"));
  return this->finish_("save parameters", source, this->heater_->param_apply());
}

Outcome Controller::param_discard(Source source) {
  if (!(this->heater_->capabilities() & cap::PARAMETERS))
    return this->finish_("discard parameter changes", source,
                         Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no parameters"));
  return this->finish_("discard parameter changes", source, this->heater_->param_discard());
}

Outcome Controller::reset_fault(Source source) {
  return this->finish_("reset heater fault", source, this->heater_->reset_fault());
}

Outcome Controller::rerun_self_test(Source source) {
  // reset_fault() runs the test only when it failed and the heater is off; in other states it clears
  // a fault.
  HeaterStatus hs;
  this->heater_->read_status(hs);
  Outcome o = Outcome::ok();
  if (!hs.answering)
    o = Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  else if (hs.self_test_failed == 0)
    o = Outcome::refuse(Result::REFUSED, "the self-test has not failed");
  else if (hs.state != HeaterState::OFF)
    o = Outcome::refuse(Result::NOT_OFF, "turn the heater off first");
  else
    o = this->heater_->reset_fault();
  return this->finish_("run the self-test again", source, o);
}

Outcome Controller::start_latch_test() {
  return this->finish_("start the latch test", Source::USB, this->heater_->start_latch_test());
}

// ---------------------------------------------------------------- the heater's fault log

size_t Controller::fault_log(size_t from, HeaterLogEntry *out, size_t max) const {
  return this->heater_->fault_log(from, out, max);  // as last read, answering or not
}

Outcome Controller::clear_fault_log(Source source) {
  if (!(this->heater_->capabilities() & cap::FAULT_LOG))
    return this->finish_("clear the heater's fault log", source,
                         Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no fault log"));
  return this->finish_("clear the heater's fault log", source, this->heater_->clear_fault_log());
}

size_t Controller::param_count() const {
  size_t n = (this->heater_->capabilities() & cap::PARAMETERS) ? this->heater_->param_count() : 0;
  return n + Tuning::count();
}

bool Controller::param_info(size_t index, ParamInfo &out) const {
  size_t n = (this->heater_->capabilities() & cap::PARAMETERS) ? this->heater_->param_count() : 0;
  if (index < n)
    return this->heater_->param_info(index, out);
  return Tuning::info(index - n, out);
}

bool Controller::param_get(uint16_t id, ParamValue &out) const {
  const bool found = Tuning::has(id) ? this->tuning_.get(id, out)
                                     : (this->heater_->capabilities() & cap::PARAMETERS) && this->heater_->param_get(id, out);
  if (found && !this->configured_ && this->spec_id_(id))
    out.known = false;  // a heater that is not set up has no specifications yet
  return found;
}

// The heater specifications that SETUP writes: the board's own, and the heater's that the YAML names.
bool Controller::spec_id_(uint16_t id) const {
  if (id == 0)
    return false;
  if (id == F_PUMP_SIZE || id == B_CUTOFF || id == A_ENABLED)
    return true;
  const GaugeParams &g = this->gauge_;
  return id == g.pump_min || id == g.pump_max || id == g.fan_min || id == g.fan_max;
}

Outcome Controller::setup(const SetupValues &v, Source source) {
  static const char *WHAT = "setup";
  auto bad = [&](const char *why) { return this->finish_(WHAT, source, Outcome::refuse(Result::OUT_OF_RANGE, why)); };
  if (v.fuel_low_chz >= v.fuel_high_chz)
    return bad("fuel rate: low must be below high");
  if (v.fan_low_rpm >= v.fan_high_rpm)
    return bad("fan speed: low must be below high");
  if (v.altitude_trim > 1)
    return bad("altitude fuel trim: on or off");
  if (this->board_updating_ || this->setup_pending_ || this->pump_size_pending_)
    return this->finish_(WHAT, source, Outcome::refuse(Result::BUSY, "busy: try again in a moment"));
  // Check the board's own settings on a copy first.
  Tuning t = this->tuning_;
  struct Board {
    uint16_t id;
    int32_t value;
    const char *what;
  } board[] = {{F_PUMP_SIZE, v.pump_size, "pump size: 0.0100 to 0.0800 mL"},
               {B_CUTOFF, v.cutoff, "low battery cut-off: 0 (off) or 9.0 to 28.0 V"},
               {A_ENABLED, v.altitude_trim, "altitude fuel trim"}};
  for (const Board &b : board)
    if (t.set(b.id, b.value).result != Result::OK)
      return bad(b.what);
  // The heater's four, in each parameter's own scale, range and step.
  const GaugeParams &g = this->gauge_;
  struct HeaterValue {
    uint16_t id;
    float value;  // in the parameter's own unit
    const char *what;
    int32_t raw;
    bool use;  // the heater has it
  } heater[] = {{g.pump_min, v.fuel_low_chz / 100.0f, "fuel rate low", 0, false},
                {g.pump_max, v.fuel_high_chz / 100.0f, "fuel rate high", 0, false},
                {g.fan_min, float(v.fan_low_rpm), "fan speed low", 0, false},
                {g.fan_max, float(v.fan_high_rpm), "fan speed high", 0, false}};
  const bool has_params = (this->heater_->capabilities() & cap::PARAMETERS) != 0;
  size_t staged = 0;
  for (HeaterValue &h : heater) {
    if (h.id == 0 || !has_params)
      continue;
    ParamInfo info;
    bool found = false;
    for (size_t i = 0, n = this->heater_->param_count(); i < n && !found; i++)
      found = this->heater_->param_info(i, info) && info.id == h.id;
    if (!found)
      continue;
    const float scale = std::pow(10.0f, float(info.decimals));
    h.raw = int32_t(std::lround(h.value * scale));
    if (std::fabs(h.raw - h.value * scale) > 0.01f || h.raw < info.min || h.raw > info.max ||
        (info.step > 1 && (h.raw - info.min) % info.step != 0)) {
      std::snprintf(this->setup_text_, sizeof(this->setup_text_), "%s: %g to %g%s", h.what, info.min / scale,
                    info.max / scale, info.unit == Unit::RPM ? " rpm" : " Hz");
      return bad(this->setup_text_);
    }
    h.use = true;
    staged++;
  }
  HeaterStatus hs;
  this->heater_->read_status(hs);
  if (staged != 0) {
    if (!hs.answering)
      return this->finish_(WHAT, source, Outcome::refuse(Result::NO_REPLY, "the heater does not answer"));
    if (hs.state != HeaterState::OFF || this->user_mode_(hs) != Mode::OFF)
      return this->finish_(WHAT, source, Outcome::refuse(Result::NOT_OFF, "the heater must be off"));
    if (hs.params_pending != 0)
      return this->finish_(WHAT, source,
                           Outcome::refuse(Result::BUSY, "setting changes are staged: save or discard them first"));
    for (const HeaterValue &h : heater) {
      if (!h.use)
        continue;
      Outcome o = this->heater_->param_set(h.id, h.raw);
      if (!o.accepted()) {
        this->heater_->param_discard();
        return this->finish_(WHAT, source, o);
      }
    }
  }
  // All checked: the board's settings, then the heater's apply.
  this->tuning_ = t;
  this->apply_tuning_();
  for (auto &cb : this->tuning_cbs_)
    cb(this->tuning_);
  if (staged == 0) {
    this->setup_done_(Result::OK, "");
    return this->finish_(WHAT, source, Outcome::ok());
  }
  // Pending first: a heater may confirm within param_apply itself.
  this->setup_pending_ = true;
  this->setup_since_ms_ = this->now_;
  Outcome o = this->heater_->param_apply();
  if (!o.accepted()) {
    this->setup_pending_ = false;
    this->heater_->param_discard();
    return this->finish_(WHAT, source, o);
  }
  if (!this->setup_pending_)  // confirmed already
    return this->finish_(WHAT, source, this->configured_ ? Outcome::ok() : Outcome::refuse(Result::REFUSED, "the heater refused the new settings"));
  return this->finish_(WHAT, source, Outcome::stored("saving in the heater"));
}

Outcome Controller::set_pump_size(int32_t size, bool rescale, Source source) {
  static const char *WHAT = "pump size";
  if (!rescale)
    return this->param_set(F_PUMP_SIZE, size, source);
  Tuning check = this->tuning_;
  if (check.set(F_PUMP_SIZE, size).result != Result::OK)
    return this->finish_(WHAT, source, Outcome::refuse(Result::OUT_OF_RANGE, "pump size: 0.0100 to 0.0800 mL"));
  ParamValue old_size;
  if (!this->param_get(F_PUMP_SIZE, old_size) || !old_size.known || old_size.value <= 0)
    return this->finish_(WHAT, source, Outcome::refuse(Result::NOT_SUPPORTED, "the pump size is not known yet"));
  // Pump min, Pump max, then the prime rate where the heater has one.
  const uint16_t ids[3] = {this->gauge_.pump_min, this->gauge_.pump_max, this->gauge_.pump_prime};
  const int count = ids[2] != 0 ? 3 : 2;
  const bool has_params = (this->heater_->capabilities() & cap::PARAMETERS) != 0;
  ParamInfo info[3];
  int32_t raw[3];
  for (int k = 0; k < count; k++) {
    bool found = false;
    for (size_t i = 0, n = has_params ? this->heater_->param_count() : 0; ids[k] != 0 && i < n && !found; i++)
      found = this->heater_->param_info(i, info[k]) && info[k].id == ids[k];
    if (!found)
      return this->finish_(WHAT, source, Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no pump rate settings"));
  }
  HeaterStatus hs;
  this->heater_->read_status(hs);
  if (!hs.answering)
    return this->finish_(WHAT, source, Outcome::refuse(Result::NO_REPLY, "the heater does not answer"));
  if (hs.state != HeaterState::OFF || this->user_mode_(hs) != Mode::OFF)
    return this->finish_(WHAT, source, Outcome::refuse(Result::NOT_OFF, "the heater must be off"));
  if (this->board_updating_ || this->setup_pending_ || this->pump_size_pending_)
    return this->finish_(WHAT, source, Outcome::refuse(Result::BUSY, "busy: try again in a moment"));
  if (hs.params_pending != 0)
    return this->finish_(WHAT, source,
                         Outcome::refuse(Result::BUSY, "setting changes are staged: save or discard them first"));
  for (int k = 0; k < count; k++) {
    ParamValue v;
    if (!this->heater_->param_get(ids[k], v) || !v.known)
      return this->finish_(WHAT, source, Outcome::refuse(Result::NO_REPLY, "the heater's pump rates are not known yet"));
    // The same fuel per hour with the new pump, held to the parameter's step.
    const double want = double(v.value) * double(old_size.value) / double(size);
    const int32_t step = info[k].step > 1 ? info[k].step : 1;
    raw[k] = info[k].min + int32_t(std::lround((want - info[k].min) / step)) * step;
    if (k == 2) {
      raw[k] = raw[k] < info[k].min ? info[k].min : (raw[k] > info[k].max ? info[k].max : raw[k]);
    } else if (raw[k] < info[k].min || raw[k] > info[k].max) {
      const float scale = std::pow(10.0f, float(info[k].decimals));
      if (k == 1 && raw[k] > info[k].max)  // the top of Pump max's range is the pump's limit (PMP-4)
        std::snprintf(this->pump_text_, sizeof(this->pump_text_),
                      "this pump is too small: pump max would be %g Hz, above the %g Hz pump limit", raw[k] / scale,
                      info[k].max / scale);
      else
        std::snprintf(this->pump_text_, sizeof(this->pump_text_), "%s: %g Hz with this pump, outside %g to %g Hz",
                      k == 0 ? "pump min" : "pump max", raw[k] / scale, info[k].min / scale, info[k].max / scale);
      return this->finish_(WHAT, source, Outcome::refuse(Result::OUT_OF_RANGE, this->pump_text_));
    }
  }
  if (raw[0] >= raw[1])
    return this->finish_(WHAT, source, Outcome::refuse(Result::OUT_OF_RANGE, "pump rate: min must stay below max"));
  for (int k = 0; k < count; k++) {
    Outcome o = this->heater_->param_set(ids[k], raw[k]);
    if (!o.accepted()) {
      this->heater_->param_discard();
      return this->finish_(WHAT, source, o);
    }
  }
  // Pending first: a heater may confirm within param_apply itself.
  this->pump_size_pending_ = true;
  this->pump_size_new_ = size;
  this->pump_size_since_ms_ = this->now_;
  Outcome o = this->heater_->param_apply();
  if (!o.accepted()) {
    this->pump_size_pending_ = false;
    this->heater_->param_discard();
    return this->finish_(WHAT, source, o);
  }
  if (!this->pump_size_pending_)  // confirmed already
    return this->finish_(WHAT, source, this->pump_size_ok_ ? Outcome::ok()
                                                            : Outcome::refuse(Result::REFUSED, "the heater refused the new pump rates"));
  return this->finish_(WHAT, source, Outcome::stored("saving in the heater"));
}

void Controller::pump_size_done_(Result r) {
  this->pump_size_pending_ = false;
  this->pump_size_ok_ = r == Result::OK;
  if (r == Result::OK)
    this->param_set(F_PUMP_SIZE, this->pump_size_new_, Source::BOARD);
}

void Controller::setup_done_(Result r, const char *why) {
  this->setup_pending_ = false;
  if (r == Result::OK && !this->configured_) {
    this->configured_ = true;
    if (this->configured_cb_)
      this->configured_cb_(true);
  }
  for (auto &cb : this->event_cbs_)
    cb(Event::SETUP, r, 0, why);
  this->refresh_();
}

static bool find_param(const Controller &c, uint16_t id, ParamInfo &out) {
  for (size_t i = 0, n = c.param_count(); id != 0 && i < n; i++)
    if (c.param_info(i, out) && out.id == id)
      return true;
  return false;
}

float Controller::param_number(uint16_t id) const {
  ParamValue v;
  ParamInfo info;
  if (id == 0 || !this->param_get(id, v) || !v.known || v.value <= 0 || !find_param(*this, id, info))
    return NAN;
  return float(v.value) / std::pow(10.0f, float(info.decimals));
}

float Controller::param_range_max(uint16_t id) const {
  ParamInfo info;
  return find_param(*this, id, info) ? float(info.max) / std::pow(10.0f, float(info.decimals)) : NAN;
}

const char *Controller::param_help(uint16_t id) const {
  if (Tuning::has(id))
    return Tuning::help(id);
  ParamValue v;
  if (!(this->heater_->capabilities() & cap::PARAMETERS) || !this->heater_->param_get(id, v))
    return nullptr;
  const char *h = this->heater_->param_help(id);
  return h != nullptr ? h : "";
}

void Controller::load_tuning(const Tuning::Store &store) {
  if (this->tuning_.load(store))
    this->apply_tuning_();
}

void Controller::apply_tuning_() {
  this->thermostat_.set(this->tuning_.thermostat());
  for (RoomSource r : {RoomSource::HOME_ASSISTANT, RoomSource::BLUETOOTH, RoomSource::WIRED, RoomSource::INTAKE,
                       RoomSource::WEB_API})
    this->room_.set_offset(r, this->tuning_.offset(r));
  this->altitude_.set(this->tuning_.altitude());
  this->send_trims_();
}

int Controller::fuel_trim_() const {
  int fuel = this->tuning_.fuel_trim() + this->altitude_trim_;
  return fuel < -LINK_TRIM_MAX_PCT ? -LINK_TRIM_MAX_PCT : (fuel > LINK_TRIM_MAX_PCT ? LINK_TRIM_MAX_PCT : fuel);
}

void Controller::send_trims_() {
  int fuel = this->fuel_trim_();
  int fan = this->tuning_.fan_trim();
  if (fuel == this->trims_sent_fuel_ && fan == this->trims_sent_fan_)
    return;
  this->trims_sent_fuel_ = fuel;
  this->trims_sent_fan_ = fan;
  this->heater_->set_trims(fuel, fan);
}

void Controller::set_altitude(float measured) {
  // The board's pressure sensor reads weather as altitude: the offset setting corrects it.
  const float metres = measured + this->tuning_.altitude().offset_m;
  this->altitude_m_ = metres;
  if (!std::isnan(metres))
    this->altitude_.sample(this->now_, metres);
}

// Once a second: in temperature mode the thermostat sets the demand of a heat run. With cycling on,
// it also stops and restarts the heater (each restart is a new start).
void Controller::thermostat_step_(uint32_t now) {
  HeaterStatus hs;
  this->heater_->read_status(hs);
  const bool heat_run = this->user_mode_(hs) == Mode::HEAT;
  if (!heat_run || this->heat_mode_ != HeatMode::TEMPERATURE) {
    if (this->thermostat_.enabled())
      this->thermostat_.disable();
    if (heat_run && this->thermo_stopped_ && hs.state == HeaterState::OFF) {
      // The heat mode changed to power while the thermostat held the heater off: a heat run heats.
      this->heater_->set_power_demand(this->power_);
      this->thermostat_restart_(hs, "restart at the power setting");
    }
    return;
  }
  float room = this->room_.value(now);
  const bool starting = hs.state == HeaterState::STARTING;
  const bool lighting = starting && (before_flame(hs.power_reason) || hs.power_reason == uint8_t(PowerReason::NOT_HEATING));
  if (!this->thermostat_.enabled()) {  // power level to temperature mode in a run: from the power it has
    this->thermostat_.enable(now, room, this->target_c_, hs.power_pct >= 0.0f ? hs.power_pct : float(this->power_));
    if (starting && !lighting)
      this->thermostat_.start(float(this->power_));  // the flame is young: what is asked stays
  }
  // THM-2: each start until its flame, also a restart after a pause and the heater's own retry.
  if (lighting || (this->thermo_stopped_ && hs.state == HeaterState::OFF))
    this->thermostat_.start(float(this->heater_->ignition_power()));
  ThermostatOutput out = this->thermostat_.update(now, room, this->target_c_, hs.state == HeaterState::HEATING);
  int demand = int(std::lround(out.demand));
  if (demand != this->demand_sent_) {
    this->demand_sent_ = demand;
    this->heater_->set_power_demand(uint8_t(demand));
  }
  if (!out.want_heat && !this->thermo_stopped_ && hs.mode == Mode::HEAT &&
      (hs.state == HeaterState::STARTING || hs.state == HeaterState::HEATING)) {
    this->thermo_stopped_ = true, this->restart_refused_ = false;
    this->note_("thermostat: room above the stop point, heater off", this->heater_->set_mode(Mode::OFF));
  } else if (out.want_heat && this->thermo_stopped_ && hs.state == HeaterState::OFF && hs.fault != Fault::NONE) {
    // A fault during the off period (for example, an overheat in the cooldown): the run ends, no restart.
    this->thermo_stopped_ = false;
    this->thermostat_.disable();
    this->note_("thermostat: the heater reports a fault, run ended", Outcome::refuse(Result::REFUSED, "fault"));
  } else if (out.want_heat && this->thermo_stopped_ && hs.state == HeaterState::OFF) {
    this->thermostat_restart_(hs, "thermostat: room below the start point, heater on");
  }
}

// A restart in a run the thermostat holds off passes the start checks, as every start does. A
// refused restart keeps the run held off and tries again each second. The step that makes the check
// ends the run as it stops a running heater, with its log entry and alert: the fuel stop, the AUX
// inputs, CO, and the battery after 30 s below the start limit.
void Controller::thermostat_restart_(const HeaterStatus &hs, const char *what) {
  Outcome o = this->start_check_(hs, Mode::HEAT, this->heat_source_);
  if (!o.accepted()) {
    if (!this->restart_refused_)
      this->note_("thermostat: restart refused, the heater stays off", o);
    this->restart_refused_ = true;
    return;
  }
  this->restart_refused_ = false;
  o = this->heater_->set_mode(Mode::HEAT);
  this->note_(what, o);
  if (o.accepted())
    this->thermo_stopped_ = false;
}

bool Controller::ha_entity_valid(const char *id, size_t len) {
  if (len == 0)
    return true;
  if (len > HA_ENTITY_MAX)
    return false;
  size_t dot = 0;
  for (size_t i = 0; i < len; i++) {
    const char ch = id[i];
    if (ch == '.') {
      if (dot != 0 || i == 0)
        return false;
      dot = i;
    } else if (!((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '_')) {
      return false;
    }
  }
  return dot != 0 && dot + 1 < len;
}

bool Controller::set_ha_entity(const char *id, size_t len) {
  if (!ha_entity_valid(id, len))
    return false;
  if (std::strlen(this->ha_entity_) == len && std::memcmp(this->ha_entity_, id, len) == 0)
    return true;
  std::memcpy(this->ha_entity_, id, len);
  this->ha_entity_[len] = '\0';
  this->room_.home_assistant(NAN);  // the old entity's reading
  return true;
}

void Controller::tick(uint32_t now, bool ha_connected) {
  this->now_ = now;
  this->ha_connected_ = ha_connected;
  if (this->setup_pending_ && uint32_t(now - this->setup_since_ms_) >= SETUP_WAIT_MS)
    this->setup_done_(Result::NO_REPLY, "the heater did not confirm its new settings: try again");
  if (this->pump_size_pending_ && uint32_t(now - this->pump_size_since_ms_) >= SETUP_WAIT_MS)
    this->pump_size_done_(Result::NO_REPLY);
  // A Home Assistant value is current only while the API is connected (Home Assistant sends the
  // state again when it connects again). A stale value keeps the thermostat on an old reading.
  if (!ha_connected)
    this->room_.home_assistant(NAN);

  if (now - this->last_thermo_ms_ >= 1000) {
    this->last_thermo_ms_ = now;
    this->altitude_trim_ = this->altitude_.trim();
    this->thermostat_step_(now);
  }
  this->send_trims_();

  HeaterStatus hs;
  this->heater_->read_status(hs);
  // The safety MCU runs default heater settings (its saved ones were missing or refused): the heater
  // is not set up until SETUP runs again. Each HELLO counts once, so a set-up made after it stays.
  if (hs.mcu_hellos != this->mcu_hellos_seen_) {
    this->mcu_hellos_seen_ = hs.mcu_hellos;
    if ((hs.mcu_checks & LINK_CHECK_PARAMS_DEFAULT) && this->configured_) {
      this->configured_ = false;
      if (this->configured_cb_)
        this->configured_cb_(false);
    }
  }
  const bool was_heating = this->heat_source_ != Source::NONE;
  if (this->user_mode_(hs) == Mode::OFF) {
    this->run_source_ = Source::NONE;
    this->heat_source_ = Source::NONE;
    this->ha_lost_ms_ = 0;
  } else if (this->run_source_ == Source::HOME_ASSISTANT && this->failsafe_ms_ != 0) {
    // Only a run started from Home Assistant stops when Home Assistant goes away.
    if (ha_connected) {
      this->ha_lost_ms_ = 0;
    } else if (this->ha_lost_ms_ == 0) {
      this->ha_lost_ms_ = now == 0 ? 1 : now;
    } else if (uint32_t(now - this->ha_lost_ms_) >= this->failsafe_ms_) {
      static const char *const WHY = "Home Assistant unreachable during a run it started";
      this->thermo_stopped_ = false;
      this->thermostat_.disable();
      this->heater_->set_mode(Mode::OFF);
      this->run_source_ = Source::NONE;
      this->heat_source_ = Source::NONE;
      this->ha_lost_ms_ = 0;
      this->failsafe_stopped_ = true;
      for (auto &cb : this->event_cbs_)
        cb(Event::FAILSAFE_STOP, Result::OK, 0, WHY);
    }
  } else {
    this->ha_lost_ms_ = 0;
  }
  // The run time stops at the stop request. The status shows the run until the heater is really off.
  if (was_heating && this->heat_source_ == Source::NONE)
    this->run_stop_ms_ = now == 0 ? 1 : now;
  if (this->run_shown_ && this->heat_source_ == Source::NONE &&
      (!hs.answering || hs.state == HeaterState::OFF || hs.state == HeaterState::UNKNOWN))
    this->run_shown_ = false;
  this->refresh_();
}

void Controller::refresh_() {
  HeaterStatus &hs = this->status_;
  this->heater_->read_status(hs);
  Status &s = this->status_;
  // What the controller holds rather than the heater.
  s.mode = this->user_mode_(hs);
  s.heat_mode = this->heat_mode_;
  s.power = this->power_;
  s.target_c = this->target_c_;
  s.capabilities = this->heater_->capabilities() | cap::ROOM_SOURCE | cap::TEMPERATURE |
                   (this->bluetooth_room_ ? cap::BLUETOOTH_ROOM : 0) | (this->ha_room_ ? cap::HA_ROOM : 0) |
                   (this->wired_room_ ? cap::WIRED_ROOM : 0) | (this->web_room_ ? cap::WEB_ROOM : 0);
  s.room_source = this->room_.source();
  s.room_ha_c = this->room_.reading(RoomSource::HOME_ASSISTANT, this->now_);
  s.room_bt_c = this->room_.reading(RoomSource::BLUETOOTH, this->now_);
  s.room_wired_c = this->room_.reading(RoomSource::WIRED, this->now_);
  s.room_web_c = this->room_.reading(RoomSource::WEB_API, this->now_);
  s.room_c = this->room_.value(this->now_);
  s.intake_c = this->room_.intake_c();
  if (std::isnan(s.altitude_m))
    s.altitude_m = this->altitude_m_;
  if (std::isnan(s.pressure_hpa))
    s.pressure_hpa = this->pressure_hpa_;
  s.altitude_trim_pct = this->altitude_.active() ? int8_t(this->altitude_trim_) : INT8_MIN;
  s.fuel_trim_pct = s.pump_fuel_trim_pct != INT8_MIN ? s.pump_fuel_trim_pct : int8_t(this->fuel_trim_());
  s.altitude_smoothed_m = this->altitude_.smoothed_m();
  s.run_source = this->run_source_;
  s.heat_source = this->heat_source_;
  const bool shown = this->run_shown_;
  s.run_id = shown ? (uint32_t(this->boot_id_) << 16) | this->run_number_ : 0;
  const uint32_t until = this->run_stop_ms_ != 0 ? this->run_stop_ms_ : this->now_;
  s.run_s = shown ? uint32_t(until - this->run_start_ms_) / 1000 : 0;
  s.ending_source = shown && this->heat_source_ == Source::NONE ? this->run_shown_source_ : Source::NONE;
  s.starter_slot = shown && this->run_slot_ >= 0 ? uint8_t(this->run_slot_) : 0xFF;
  s.board_updating = this->board_updating_;
  s.configured = this->configured_;
  s.failsafe_stopped = this->failsafe_stopped_;
  s.thermo_paused = this->thermo_stopped_ && this->run_source_ != Source::NONE;
  if (s.thermo_paused && s.power_reason != uint8_t(PowerReason::FAULT))
    s.power_reason = uint8_t(PowerReason::THERMOSTAT_PAUSE);
  if (s.thermo_paused && s.state == HeaterState::OFF)
    s.state = HeaterState::PAUSED;  // the heater is off, and the run goes on
  // Temperature mode: the target is the thermostat's power before its ramp (from the flame on, not
  // while it stops); while the ramp still moves the demand to it, the reason is the ramp's.
  const bool phase_target = s.state == HeaterState::STOPPING || s.state == HeaterState::COOLING ||
                            (s.state == HeaterState::STARTING && before_flame(s.power_reason));
  s.power_parts = PowerParts{};
  if (s.target_pct != 0 && !phase_target && this->heat_mode_ == HeatMode::TEMPERATURE &&
      this->thermostat_.want_heat()) {
    s.target_pct = uint8_t(std::lround(this->thermostat_.wanted()));
    s.power_parts = this->thermostat_.parts();
    if (s.power_parts.code != PowerParts::NONE)
      s.power_parts.asked = uint8_t(std::lround(this->thermostat_.demand()));
    if (s.power_reason == uint8_t(PowerReason::AT_TARGET) && int(s.target_pct) != this->demand_sent_)
      s.power_reason = uint8_t(PowerReason::RAMPING);
  }
  if (this->ha_lost_ms_ != 0) {
    uint32_t gone = uint32_t(this->now_ - this->ha_lost_ms_);
    s.failsafe_left_s = gone >= this->failsafe_ms_ ? 0 : (this->failsafe_ms_ - gone + 999) / 1000;
  } else {
    s.failsafe_left_s = UINT32_MAX;
  }
  for (auto &cb : this->refresh_cbs_)
    cb(s);
}

void Controller::on_heater_event(Event event, Result result, uint16_t id, const char *text) {
  if (event == Event::START_REFUSED) {  // the text of the reason (id), from the one table
    const char *why = reason_text(uint8_t(id));
    text = why != nullptr && why[0] != '\0' ? why : "the heater refused the start";
  }
  for (auto &cb : this->event_cbs_)
    cb(event, result, id, text);
  if (event == Event::PARAMS_APPLIED && this->setup_pending_)  // SETUP's outcome follows the apply's
    this->setup_done_(result, result == Result::OK ? "" : text);
  if (event == Event::PARAMS_APPLIED && this->pump_size_pending_)  // so does PUMP_SIZE_SET's
    this->pump_size_done_(result);
}

const char *source_name(Source s) {
  switch (s) {
    case Source::HOME_ASSISTANT: return "Home Assistant";
    case Source::PHONE: return "Phone";
    case Source::BOARD: return "Board";
    case Source::WIFI_APP: return "App over Wi-Fi";
    case Source::RELAY_APP: return "App over the internet";
    case Source::HTTP_API: return "Web page or API";
    case Source::FROST: return "Frost protection";
    case Source::TIMER: return "Timer";
    case Source::WIRED: return "A wired input";
    case Source::SUPPORT: return "Remote support";
    case Source::USB: return "USB port";
    default: return "None";
  }
}

const char *heater_state_name(HeaterState s) {
  switch (s) {
    case HeaterState::OFF: return "Off";
    case HeaterState::STARTING: return "Starting";
    case HeaterState::HEATING: return "Heating";
    case HeaterState::FAN_ONLY: return "Fan only";
    case HeaterState::STOPPING: return "Stopping";
    case HeaterState::COOLING: return "Cooling down";
    case HeaterState::PRIMING: return "Priming";
    case HeaterState::UPDATING: return "Updating safety chip";
    case HeaterState::PAUSED: return "Paused";
    default: return "Unknown";
  }
}

const char *control_status_name(ControlStatus s) {
  switch (s) {
    case ControlStatus::IDLE: return "Idle";
    case ControlStatus::STARTING: return "Starting";
    case ControlStatus::RUNNING: return "Running";
    case ControlStatus::PRIMING: return "Priming";
    case ControlStatus::STOPPING: return "Stopping";
    case ControlStatus::NO_REPLY: return "No reply from the heater";
    default: return "Unknown";
  }
}

const char *power_reason_text(const Status &s) {
  static const char *const NAMES[] = {
      "At target",      "Not heating",      "Starting",  "Lighting",           "Clearing the burner",
      "Warming up",     "Ramping",          "Fan behind", "Heat exchanger hot", "Board hot",
      "Supply current limit", "Stopping", "Fault",     "Paused: warm enough"};
  const PowerReason r = PowerReason(s.power_reason);
  if ((r == PowerReason::AT_TARGET || r == PowerReason::RAMPING) && s.power_parts.code == PowerParts::NO_ROOM)
    return "No room temperature";
  if (r == PowerReason::AT_TARGET && s.power_parts.code == PowerParts::AT_MAX)
    return "At maximum";
  if (r == PowerReason::AT_TARGET && s.power_parts.code == PowerParts::AT_MIN)
    return "At minimum";
  return s.power_reason < sizeof(NAMES) / sizeof(NAMES[0]) ? NAMES[s.power_reason] : "Unknown";
}

const char *param_group_name(ParamGroup g) {
  switch (g) {
    case ParamGroup::THERMOSTAT: return "Thermostat";
    case ParamGroup::FUEL_PUMP: return "Fuel pump";
    case ParamGroup::FAN: return "Fan";
    case ParamGroup::START_UP: return "Start-up";
    case ParamGroup::GLOW_PLUG: return "Glow plug";
    case ParamGroup::SHUT_DOWN: return "Shut-down";
    case ParamGroup::ALTITUDE: return "Altitude";
    case ParamGroup::FUEL_USE: return "Fuel use";
    case ParamGroup::FROST: return "Frost protection";
    case ParamGroup::ROOM: return "Room temperature";
    case ParamGroup::BATTERY: return "Battery";
    case ParamGroup::MAINTENANCE: return "Maintenance";
    default: return "Other";
  }
}

const char *heater_firmware_text(const Heater &h) {
  const char *t = h.firmware_text();
  return t[0] != '\0' ? t : "Unknown";
}

float fuel_rate_l_h(const Status &s, const Tuning &t) {
  return s.answering ? s.pump_hz * t.pump_ml_per_stroke() * 3.6f : NAN;
}

const char *firmware_update_status(const Status &s, const Heater &h) {
  return (s.capabilities & cap::FIRMWARE_UPDATE) ? h.firmware_update_text() : "Not available";
}

// ---------------------------------------------------------------- faults and reasons
//
// The one table for fault and reason codes. Each code has its row here, with its text and the
// alert it raises. A known reason selects the alert. A fault with no reason (or with a reason that
// is not in the table) raises the alert of its fault code. The texts go to Home Assistant ("Fault",
// "Fault reason") and into the alert texts. The apps have their own words for the codes
// (PROTOCOL.md).

namespace {

struct FaultRow {
  Fault fault;
  const char *name;
  FaultAlert alert;
};
const FaultRow FAULTS[] = {
    {Fault::NONE, "None", FaultAlert::NONE},
    {Fault::VOLTAGE, "Supply voltage problem", FaultAlert::BURN},
    {Fault::VOLTAGE_LOW, "Supply voltage low", FaultAlert::BURN},
    {Fault::VOLTAGE_HIGH, "Supply voltage high", FaultAlert::BURN},
    {Fault::GLOW_PLUG, "Glow plug problem", FaultAlert::BURN},
    {Fault::PUMP, "Fuel pump problem", FaultAlert::BURN},
    {Fault::OVERHEAT, "Overheated", FaultAlert::BURN},
    {Fault::FAN, "Fan problem", FaultAlert::BURN},
    {Fault::FLAME_OUT, "Flame went out or no fuel", FaultAlert::BURN},
    {Fault::TEMP_SENSOR, "Heat exchanger sensor problem", FaultAlert::BURN},
    {Fault::START_FAILURE, "Failed to start", FaultAlert::BURN},
    {Fault::CO, "Carbon monoxide too high", FaultAlert::CO_ALARM},
    {Fault::INTAKE_SENSOR, "Board temperature sensor problem", FaultAlert::BURN},
    {Fault::COMMS, "Heater not answering", FaultAlert::BURN},
    {Fault::CONTROLLER, "Safety chip fault", FaultAlert::BURN},
};

struct ReasonRow {
  Reason reason;
  const char *text;  // lower case: it follows "heater fault: Fan (" and starts "Fault reason"
  FaultAlert alert;
  bool retried;  // the safety MCU tries again while the heater starts or runs fan only
};
const ReasonRow REASONS[] = {
    {Reason::NONE, "", FaultAlert::NONE, false},
    {Reason::ASKED, "stopped as asked", FaultAlert::NONE, false},
    {Reason::DEADMAN, "the board lost contact with the heater", FaultAlert::BURN, false},
    {Reason::NO_FLAME, "no flame after every ignition attempt", FaultAlert::BURN, false},
    {Reason::FLAME_LOST, "the flame went out", FaultAlert::BURN, false},
    {Reason::OVERHEAT_LIMIT, "the heat exchanger passed its temperature limit", FaultAlert::BURN, false},
    {Reason::OVERHEAT_LATCH, "the overheat cut-out tripped", FaultAlert::BURN, false},
    {Reason::FAN_STALL, "the fan stalled", FaultAlert::BURN, true},
    {Reason::FAN_SPIN_UP, "the fan did not reach its speed", FaultAlert::BURN, true},
    {Reason::SENSOR_OPEN, "the heat exchanger sensor reads open", FaultAlert::BURN, false},
    {Reason::NO_TEMP_RISE, "the heat exchanger did not warm up", FaultAlert::BURN, false},
    {Reason::SUPPLY, "the supply voltage is out of range", FaultAlert::BURN, false},
    {Reason::COOLDOWN_LIMIT, "the heater did not cool down in time", FaultAlert::BURN, false},
    {Reason::CO, "carbon monoxide alarm", FaultAlert::CO_ALARM, false},
    {Reason::GLOW_STAGE, "the glow plug circuit failed", FaultAlert::BURN, false},
    {Reason::FAN_STAGE, "the fan's drive failed: stuck on, or the fan turned by itself", FaultAlert::BURN, false},
    {Reason::SELF_TEST, "the start-up self-test failed: the board needs checking", FaultAlert::BURN, false},
    {Reason::PUMP_STAGE, "the fuel pump circuit failed", FaultAlert::BURN, false},
    {Reason::BOARD_HOT, "board too hot, even at the lowest power", FaultAlert::BURN, false},
    {Reason::PLUG_TYPE, "glow plug not recognized: let it cool 10 minutes, or check its wires", FaultAlert::BURN, false},
    {Reason::VDDA_HIGH, "the safety chip's 3.3 V supply is too high", FaultAlert::BURN, false},
    {Reason::VDDA_LOW, "the safety chip's 3.3 V supply is too low", FaultAlert::BURN, false},
    {Reason::TICK, "the safety chip's clock check failed", FaultAlert::BURN, false},
    // A refused start: no fault, and no alert (event 0A gives the text).
    {Reason::GLOW_BUDGET, "the glow plug driver is cooling: try again in a few minutes", FaultAlert::NONE, false},
    {Reason::STILL_HOT, "the heater is still hot: it must cool down first", FaultAlert::NONE, false},
    {Reason::GLOW_WINDOW, "the glow plug needs a pause (24 V glow limit)", FaultAlert::NONE, false},
    {Reason::NO_STARTS, "the safety chip takes no starts: its self-test runs or failed", FaultAlert::NONE, false},
    // A new code from the safety MCU (stm32/core/burn.h) needs a Reason value (heater.h) and a row
    // here (a new fault code: a Fault value and a FAULTS row). The loop in test_controller then
    // needs the new last code. The input budget (PWR-1, PWR-2) only limits the glow plug and the
    // fan: it has no code.
};

const FaultRow *fault_row(Fault f) {
  for (const FaultRow &r : FAULTS)
    if (r.fault == f)
      return &r;
  return nullptr;
}

const ReasonRow *reason_row(uint8_t reason) {
  for (const ReasonRow &r : REASONS)
    if (uint8_t(r.reason) == reason)
      return &r;
  return nullptr;
}

}  // namespace

const char *fault_name(Fault f) {
  const FaultRow *r = fault_row(f);
  return r != nullptr ? r->name : "Other fault";
}

const char *reason_text(uint8_t reason) {
  const ReasonRow *r = reason_row(reason);
  return r != nullptr ? r->text : nullptr;
}

bool reason_retried(uint8_t reason) {
  const ReasonRow *r = reason_row(reason);
  return r != nullptr && r->retried;
}

FaultAlert fault_alert(Fault fault, uint8_t reason) {
  if (fault == Fault::NONE)
    return FaultAlert::NONE;
  const ReasonRow *r = reason_row(reason);
  if (r != nullptr && r->reason != Reason::NONE)
    return r->alert;
  const FaultRow *f = fault_row(fault);
  return f != nullptr ? f->alert : FaultAlert::BURN;
}

bool fault_retrying(const HeaterStatus &s) {
  return s.answering && s.fault != Fault::NONE && reason_retried(s.fault_reason) &&
         (s.state == HeaterState::STARTING || s.state == HeaterState::FAN_ONLY);
}

void fault_reason_text(const HeaterStatus &s, char *out, size_t size) {
  if (size == 0)
    return;
  const char *t = s.answering ? reason_text(s.fault_reason) : "";
  if (t == nullptr)
    std::snprintf(out, size, "Reason %u", unsigned(s.fault_reason));
  else if (t[0] == '\0')
    std::snprintf(out, size, "None");
  else
    std::snprintf(out, size, "%c%s%s", std::toupper(static_cast<unsigned char>(t[0])), t + 1,
                  fault_retrying(s) ? ": trying again" : "");
}

const char *co_state_name(const HeaterStatus &s) {
  if (!s.answering)
    return "Unknown";
  switch (CoState(s.co_state)) {
    case CoState::NOT_FITTED: return "Not installed";
    case CoState::WARMING_UP: return "Warming up";
    case CoState::LEARNING: return "Learning clean air";
    case CoState::OK: return "OK";
    case CoState::ALARM: return "Alarm";
    case CoState::SENSOR_FAULT: return "Sensor fault";
    case CoState::TOO_COLD: return "Too cold";
    default: return "Unknown";
  }
}

}  // namespace flamekeeper
}  // namespace esphome
