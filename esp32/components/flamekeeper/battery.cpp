#include "battery.h"
#include "automation.h"

#include <cmath>
#include <cstdio>

namespace esphome {
namespace flamekeeper {

namespace {
// A supply below the low battery cut-off for this long stops the heater: a short dip does not.
const uint32_t LOW_DELAY_MS = 30 * 1000;
}  // namespace

void BatteryWatch::step(uint32_t now, const Status &s) {
  Controller &c = this->a_.c_;
  const float cutoff = c.tuning().extra(B_CUTOFF) / 10.0f;
  if (!(cutoff > 0.0f) || !s.answering || !std::isfinite(s.supply_v)) {
    this->low_since_ms_ = 0;
    if (!(cutoff > 0.0f))
      this->a_.set_alert_(alert::BATTERY_LOW, false, "");
    return;
  }
  const float v = s.supply_v;
  if ((this->a_.alerts_ & alert::BATTERY_LOW) && v >= cutoff + CLEAR_V)
    this->a_.set_alert_(alert::BATTERY_LOW, false, "");
  const bool running = s.state == HeaterState::HEATING || s.state == HeaterState::FAN_ONLY;
  const bool starting = s.state == HeaterState::STARTING;
  // A heat run the thermostat holds off, whose restart the start check refuses (below the cut-off
  // + 0.2 V): it ends as a running heater stops.
  const bool held = c.restart_refused();
  // The glow plug pulls any battery down while the heater starts. Only a failing one goes 1 V lower
  // (2 V on a 24 V system: a cut-off of 18 V or more).
  const float sag = cutoff >= Controller::SUPPLY_24V_ABOVE ? START_SAG_24V : START_SAG_12V;
  const float limit = held ? cutoff + START_V : starting ? cutoff - sag : cutoff;
  if (!(running || starting || held) || s.mode == Mode::OFF || v >= limit) {
    this->low_since_ms_ = 0;
    return;
  }
  if (this->low_since_ms_ == 0)
    this->low_since_ms_ = now == 0 ? 1 : now;
  if (uint32_t(now - this->low_since_ms_) < LOW_DELAY_MS || this->a_.stop_asked_)
    return;
  char text[96];
  std::snprintf(text, sizeof(text), held ? "battery low (%.1f V): the heater was not started again"
                                         : "battery low (%.1f V): the heater was stopped", v);
  this->a_.log_(LogKind::LOW_BATTERY_STOP, Source::NONE, 0, uint32_t(std::lround(v * 1000.0f)));
  this->a_.stop_(Source::BOARD);
  this->a_.raise_(alert::BATTERY_LOW, text);
  this->low_since_ms_ = 0;
}

}  // namespace flamekeeper
}  // namespace esphome
