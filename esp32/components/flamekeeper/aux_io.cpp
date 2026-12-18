#include "aux_io.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "automation.h"

namespace esphome {
namespace flamekeeper {

namespace {

const char *const THERMOSTAT_OPEN[AuxIo::WIRES] = {"the thermostat contact on AUX1 is open",
                                                    "the thermostat contact on AUX2 is open"};
const char *const IGNITION_OFF[AuxIo::WIRES] = {"the ignition input on AUX1 is off", "the ignition input on AUX2 is off"};
const char *const HELD_OFF[AuxIo::WIRES] = {"the AUX1 input holds the heater off", "the AUX2 input holds the heater off"};
const char *const ALARM_WHY[AuxIo::WIRES] = {"an external alarm on AUX1", "an external alarm on AUX2"};

const char *function_name(uint8_t f) {
  switch (f) {
    case aux::THERMOSTAT: return "Thermostat contact";
    case aux::START_STOP: return "Start/stop switch";
    case aux::IGNITION: return "Ignition";
    case aux::STOP_WHEN: return "Stop when present";
    case aux::VOLTAGE: return "Voltage reading";
    case aux::BURNING: return "On while the heater burns";
    case aux::FAN: return "On while the fan runs";
    case aux::FAULT: return "Fault or alarm";
    case aux::LOW: return "Low fuel or battery";
    case aux::SWITCH: return "Switch";
    default: return "Not used";
  }
}

bool can_start(uint8_t f) { return f == aux::THERMOSTAT || f == aux::START_STOP; }

}  // namespace

AuxIo::AuxIo(Controller &controller, Automation *automation) : c_(controller), auto_(automation) {
  this->c_.set_aux(this);
  this->c_.add_start_check([this](Source source, Mode mode) { return this->start_check_(source, mode); });
}

// ---------------------------------------------------------------- records

bool AuxIo::get(size_t wire, AuxRecord &out) const {
  if (wire >= WIRES)
    return false;
  out = this->rec_[wire];
  return true;
}

bool AuxIo::can_dry_(size_t wire) const {
  // A board without the wires answers as rev A2 would: AUX2 has the read-back.
  if (this->wires() == 0)
    return wire == 1;
  return wire < this->wires() && this->hw_->has_contact(wire);
}

Outcome AuxIo::set(size_t wire, const AuxRecord &r) {
  if (wire >= WIRES)
    return Outcome::refuse(Result::OUT_OF_RANGE, "no such wire");
  const uint8_t f = r.function;
  if (f != aux::NONE && !aux::is_input(f) && !aux::is_output(f))
    return Outcome::refuse(Result::OUT_OF_RANGE, "unknown function");
  if (r.reserved != 0)
    return Outcome::refuse(Result::OUT_OF_RANGE, "the reserved field is 0");
  if (r.flags & aux::DRY) {
    if (f != aux::THERMOSTAT && f != aux::START_STOP && f != aux::STOP_WHEN)
      return Outcome::refuse(Result::OUT_OF_RANGE, "only a contact, a switch or a stop input reads a dry contact");
    if (!this->can_dry_(wire))
      return Outcome::refuse(Result::OUT_OF_RANGE, "only AUX2 reads a contact to ground");
  }
  if (f >= aux::THERMOSTAT && f <= aux::STOP_WHEN) {
    if (r.time < 1 || r.time > 600)
      return Outcome::refuse(Result::OUT_OF_RANGE, "the hold time is 0.1 to 60 s");
    if (!(r.flags & aux::DRY) && (r.threshold < 10 || r.threshold > 280))
      return Outcome::refuse(Result::OUT_OF_RANGE, "the threshold is 1.0 to 28.0 V");
  }
  if (f == aux::BURNING && r.time > 600)
    return Outcome::refuse(Result::OUT_OF_RANGE, "the run-on is 0 to 600 s");
  if (f == aux::LOW && ((r.flags & aux::WHICH_MASK) >> aux::WHICH_SHIFT) > 2)
    return Outcome::refuse(Result::OUT_OF_RANGE, "low fuel, low battery or either");
  const Status &s = this->c_.status();
  if (f != this->rec_[wire].function && can_start(this->rec_[wire].function) && s.run_source == Source::WIRED &&
      s.mode != Mode::OFF)
    return Outcome::refuse(Result::NOT_OFF, "a run a wired input started is on: stop it first");
  this->rec_[wire] = r;
  // The input starts afresh (its first reading is no change); an output goes off through the 2 s rule.
  Wire &w = this->w_[wire];
  w.seen = false;
  w.raw_since = 0;
  w.start_pending = false;
  w.switch_on = false;
  w.burned = false;
  w.burn_end_ms = 0;
  w.beep_from = 0;
  if (this->save_cb_) {
    Saved out{SAVED_CHECK, {this->rec_[0], this->rec_[1]}};
    this->save_cb_(out);
  }
  return Outcome::ok();
}

void AuxIo::load(const Saved &in) {
  if (in.check != SAVED_CHECK)
    return;
  for (size_t i = 0; i < WIRES; i++) {
    const uint8_t f = in.records[i].function;
    if (f == aux::NONE || aux::is_input(f) || aux::is_output(f))
      this->rec_[i] = in.records[i];
  }
}

Outcome AuxIo::switch_output(size_t wire, bool on) {
  if (wire >= this->wires())
    return Outcome::refuse(Result::NOT_SUPPORTED, "this board has no such AUX wire");
  if (this->rec_[wire].function != aux::SWITCH)
    return Outcome::refuse(Result::NOT_SUPPORTED, "this wire is not a switch");
  this->w_[wire].switch_on = on;
  return Outcome::ok();
}

// ---------------------------------------------------------------- status

float AuxIo::volts(size_t wire) const {
  if (wire >= this->wires() || !aux::is_input(this->rec_[wire].function))
    return NAN;
  return this->hw_->volts(wire);
}

AuxIo::WireStatus AuxIo::status(size_t wire) const {
  WireStatus out{0, 0, 0xFFFF};
  if (wire >= WIRES)
    return out;
  const AuxRecord &r = this->rec_[wire];
  const Wire &w = this->w_[wire];
  out.function = r.function;
  if (wire >= this->wires())
    return out;
  if (aux::is_input(r.function)) {
    if (w.seen && w.present && r.function != aux::VOLTAGE)
      out.flags |= aux::ST_PRESENT;
    if (r.flags & aux::DRY)
      out.flags |= aux::ST_DRY;
  }
  if (w.on)
    out.flags |= aux::ST_ON;
  if (w.fault)
    out.flags |= aux::ST_FAULT;
  const float v = this->volts(wire);
  if (std::isfinite(v))
    out.centivolts = uint16_t(std::lround(std::max(0.0f, std::min(v * 100.0f, 65534.0f))));
  return out;
}

const char *AuxIo::text(size_t wire) const {
  static char buf[WIRES][48];
  if (wire >= WIRES)
    return "";
  char *t = buf[wire];
  const uint8_t f = this->rec_[wire].function;
  const Wire &w = this->w_[wire];
  const char *name = function_name(f);
  if (f == aux::NONE) {
    std::snprintf(t, sizeof(buf[0]), "%s", name);
  } else if (f == aux::VOLTAGE) {
    const float v = this->volts(wire);
    if (std::isfinite(v))
      std::snprintf(t, sizeof(buf[0]), "%s: %.1f V", name, double(v));
    else
      std::snprintf(t, sizeof(buf[0]), "%s: no reading", name);
  } else if (aux::is_input(f)) {
    const char *word = !w.seen ? "no reading"
                       : f == aux::THERMOSTAT ? (w.present ? "closed" : "open")
                       : f == aux::STOP_WHEN  ? (w.present ? "present" : "absent")
                                              : (w.present ? "on" : "off");
    std::snprintf(t, sizeof(buf[0]), "%s: %s", name, word);
  } else {
    std::snprintf(t, sizeof(buf[0]), "%s: %s", name, w.fault ? "fault" : w.on ? "on" : "off");
  }
  return t;
}

// ---------------------------------------------------------------- the loop

Outcome AuxIo::start_check_(Source, Mode mode) const {
  for (size_t i = 0; i < this->wires(); i++) {
    const Wire &w = this->w_[i];
    if (!w.seen)
      continue;
    switch (this->rec_[i].function) {
      case aux::THERMOSTAT:
        if (!w.present && mode == Mode::HEAT)
          return Outcome::refuse(Result::REFUSED, THERMOSTAT_OPEN[i]);
        break;
      case aux::IGNITION:
        if (!w.present)
          return Outcome::refuse(Result::REFUSED, IGNITION_OFF[i]);
        break;
      case aux::STOP_WHEN:
        if (w.present)
          return Outcome::refuse(Result::REFUSED, HELD_OFF[i]);
        break;
      default:
        break;
    }
  }
  return Outcome::ok();
}

bool AuxIo::read_(size_t wire, uint32_t now) {
  const AuxRecord &r = this->rec_[wire];
  Wire &w = this->w_[wire];
  bool raw;
  if (r.flags & aux::DRY) {
    raw = this->hw_->contact_low(wire);
  } else {
    const float v = this->hw_->volts(wire);
    if (!std::isfinite(v))
      return w.seen;
    raw = v * 10.0f >= float(r.threshold);
  }
  if (r.flags & aux::INVERT)
    raw = !raw;
  if (!w.seen) {  // the first reading sets the state: no change, so nothing starts at power-up
    w.seen = true;
    w.present = raw;
    w.raw_since = 0;
  } else if (raw == w.present) {
    w.raw_since = 0;
  } else if (w.raw_since == 0) {
    w.raw_since = now | 1;
  } else if (uint32_t(now - w.raw_since) >= uint32_t(r.time) * 100u) {
    w.present = raw;
    w.raw_since = 0;
  }
  return true;
}

void AuxIo::act_(size_t wire, bool edge_on, bool edge_off, const Status &s) {
  const AuxRecord &r = this->rec_[wire];
  Wire &w = this->w_[wire];
  const bool running = s.mode != Mode::OFF;
  switch (r.function) {
    case aux::THERMOSTAT:
    case aux::START_STOP: {
      const bool thermostat = r.function == aux::THERMOSTAT;
      if (!thermostat && (r.flags & aux::PUSH)) {
        if (edge_on) {
          if (running)
            this->c_.set_mode(Mode::OFF, Source::WIRED);
          else
            this->c_.set_mode(Mode::HEAT, Source::WIRED);
        }
        return;
      }
      if (edge_on)
        w.start_pending = true;
      if (!w.present) {
        w.start_pending = false;
        // The contact open stops any heat run; the switch off stops any run.
        if (thermostat ? s.mode == Mode::HEAT : (edge_off && running))
          this->c_.set_mode(Mode::OFF, Source::WIRED);
        return;
      }
      if (!w.start_pending)
        return;
      // Fan only takes the start too: the heater stops the fan and starts heat.
      if ((running && s.mode != Mode::FAN) || (thermostat && this->auto_ != nullptr && this->auto_->disarmed())) {
        w.start_pending = false;
      } else if (s.mode == Mode::FAN || s.state == HeaterState::OFF || s.state == HeaterState::UNKNOWN) {
        w.start_pending = false;
        this->c_.set_mode(Mode::HEAT, Source::WIRED);
      }  // else: the heater cools down after the last run; the start waits while the input stays on
      return;
    }
    case aux::IGNITION:
      if (!w.present && running)
        this->c_.set_mode(Mode::OFF, Source::WIRED);
      return;
    case aux::STOP_WHEN:
      if (w.present && running)
        this->c_.set_mode(Mode::OFF, Source::WIRED);
      if (edge_on && (r.flags & aux::ALARM) && this->auto_ != nullptr)
        this->auto_->disarm(ALARM_WHY[wire]);
      return;
    default:
      return;
  }
}

bool AuxIo::want_(size_t wire, const Status &s, uint32_t now) {
  const AuxRecord &r = this->rec_[wire];
  Wire &w = this->w_[wire];
  switch (r.function) {
    case aux::BURNING: {
      const bool burning = s.state == HeaterState::STARTING || s.state == HeaterState::HEATING;
      if (w.burned && !burning)
        w.burn_end_ms = now | 1;
      w.burned = burning;
      return burning || (w.burn_end_ms != 0 && uint32_t(now - w.burn_end_ms) < uint32_t(r.time) * 1000u);
    }
    case aux::FAN:
      return s.state == HeaterState::STARTING || s.state == HeaterState::HEATING ||
             s.state == HeaterState::FAN_ONLY || s.state == HeaterState::STOPPING ||
             s.state == HeaterState::COOLING;
    case aux::FAULT: {
      const bool fault = s.fault != Fault::NONE || s.co_state == uint8_t(CoState::ALARM) ||
                         s.co_state == uint8_t(CoState::SENSOR_FAULT) ||
                         (s.alerts & (alert::BURN | alert::CO_ALARM | alert::CO_SENSOR)) != 0;
      if (!(r.flags & aux::BUZZER))
        return fault;
      if (!fault) {
        w.beep_from = 0;
        return false;
      }
      if (w.beep_from == 0)
        w.beep_from = now | 1;
      // 0.5 s on, 2 s off: turn-offs 2.5 s apart, within the 2 s rule.
      return uint32_t(now - w.beep_from) % (BEEP_ON_MS + BEEP_OFF_MS) < BEEP_ON_MS;
    }
    case aux::LOW: {
      const bool fuel = (s.alerts & (alert::FUEL_LOW | alert::FUEL_STOP)) != 0;
      const bool battery = (s.alerts & alert::BATTERY_LOW) != 0;
      const uint8_t which = (r.flags & aux::WHICH_MASK) >> aux::WHICH_SHIFT;
      return which == 1 ? fuel : which == 2 ? battery : fuel || battery;
    }
    case aux::SWITCH:
      return w.switch_on;
    default:
      return false;  // an input, or no function: the switch stays off
  }
}

void AuxIo::drive_(size_t wire, bool want, uint32_t now) {
  Wire &w = this->w_[wire];
  if (want && !w.on) {
    w.on = true;
    w.on_ms = now;
    this->hw_->drive(wire, true);
  } else if (!want && w.on) {
    // A coil's switch turns off at most once every 2 s; a turn-off that comes sooner waits.
    if (w.off_once && uint32_t(now - w.off_ms) < TURN_OFF_GAP_MS)
      return;
    w.on = false;
    w.off_once = true;
    w.off_ms = now;
    this->hw_->drive(wire, false);
  }
  // The read-back: a switch on must hold the wire at ground (else a short to the supply, or its
  // protection tripped).
  w.fault = w.on && this->hw_->has_contact(wire) && uint32_t(now - w.on_ms) >= SETTLE_MS &&
            !this->hw_->contact_low(wire);
}

void AuxIo::tick(uint32_t now) {
  const size_t n = this->wires();
  for (size_t i = 0; i < n; i++) {
    const uint8_t f = this->rec_[i].function;
    this->drive_(i, this->want_(i, this->c_.status(), now), now);
    if (!aux::is_input(f))
      continue;
    Wire &w = this->w_[i];
    const bool seen = w.seen, was = w.present;
    if (!this->read_(i, now))
      continue;
    const bool edge_on = seen && !was && w.present;
    const bool edge_off = seen && was && !w.present;
    this->act_(i, edge_on, edge_off, this->c_.status());
  }
}

}  // namespace flamekeeper
}  // namespace esphome
