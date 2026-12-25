#include "thermostat.h"

#include <cmath>

namespace esphome {
namespace flamekeeper {

static float hold(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Negative and NaN both become 0.
static float non_negative(float v) { return v >= 0.0f ? v : 0.0f; }

// A gap longer than this (stalled loop, first call) must not make the integral or slew jump.
static const float MAX_DT_S = 10.0f;

void Thermostat::set(const ThermostatSettings &in) {
  ThermostatSettings s = in;
  s.band = s.band >= 0.1f ? s.band : 0.1f;
  s.integral_min = non_negative(s.integral_min);
  s.min_power = hold(s.min_power, float(s.POWER_MIN), float(s.POWER_MAX));
  s.max_power = hold(s.max_power, float(s.POWER_MIN), float(s.POWER_MAX));
  if (s.max_power < s.min_power)
    s.max_power = s.min_power;
  s.ramp_up = non_negative(s.ramp_up);
  s.ramp_down = non_negative(s.ramp_down);
  s.stop_above = non_negative(s.stop_above);
  s.start_below = non_negative(s.start_below);
  s.fallback_power = hold(s.fallback_power, float(s.POWER_MIN), float(s.POWER_MAX));
  s_ = s;
  if (!start_held_)
    demand_ = clamp_power(demand_);
}

float Thermostat::clamp_power(float p) const { return hold(p, s_.min_power, s_.max_power); }

void Thermostat::enable(uint32_t now_ms, float room, float target, float initial_demand) {
  enabled_ = true;
  start_held_ = false;
  integral_ = 0.0f;
  demand_ = clamp_power(std::isnan(initial_demand) ? s_.min_power : initial_demand);
  wanted_ = demand_;
  parts_ = PowerParts{};
  last_ms_ = now_ms;
  want_heat_ = true;
  heat_since_ms_ = now_ms;
  off_expired_ = false;
  target_held_ = false;
  if (s_.cycle && !std::isnan(room) && room >= target + s_.stop_above) {
    // Already too warm: wait for the room to cool, with no minimum off time on top of that.
    want_heat_ = false;
    off_since_ms_ = now_ms;
    off_expired_ = true;
  }
}

void Thermostat::disable() {
  enabled_ = false;
  want_heat_ = false;
}

void Thermostat::start(float demand) {
  demand_ = demand;
  start_held_ = true;
}

void Thermostat::target_changed(uint32_t now_ms) {
  target_held_ = true;
  target_ms_ = now_ms;
}

ThermostatOutput Thermostat::update(uint32_t now_ms, float room, float target, bool burning) {
  if (!enabled_)
    return {false, s_.min_power};

  float dt = float(uint32_t(now_ms - last_ms_)) / 1000.0f;
  if (dt > MAX_DT_S)
    dt = MAX_DT_S;
  last_ms_ = now_ms;

  if (target_held_ && uint32_t(now_ms - target_ms_) >= TARGET_HOLD_MS)
    target_held_ = false;
  bool known = !std::isnan(room);

  if (s_.cycle && known) {
    if (want_heat_) {
      uint64_t run_ms = uint32_t(now_ms - heat_since_ms_);
      if (!target_held_ && room >= target + s_.stop_above && run_ms >= uint64_t(s_.min_run_s) * 1000u) {
        want_heat_ = false;
        off_since_ms_ = now_ms;
        off_expired_ = false;
      }
    } else if (room <= target - s_.start_below) {
      uint64_t off_ms = uint32_t(now_ms - off_since_ms_);
      if (off_expired_ || off_ms >= uint64_t(s_.min_off_s) * 1000u) {
        want_heat_ = true;
        heat_since_ms_ = now_ms;
        integral_ = 0.0f;
      }
    }
  }

  if (!want_heat_)
    return {false, demand_};

  float wanted;
  if (known) {
    float error = target - room;
    float p = error / s_.band;
    // Anti-windup: do not integrate further into a saturated output.
    if (s_.integral_min > 0.0f && burning) {
      float unslewed = p + integral_;
      bool pushing_up = error > 0.0f && unslewed >= 1.0f;
      bool pushing_down = error < 0.0f && unslewed <= 0.0f;
      if (!pushing_up && !pushing_down)
        integral_ = hold(integral_ + p * dt / (s_.integral_min * 60.0f), 0.0f, 1.0f);
    }
    float raw = hold(p + integral_, 0.0f, 1.0f);
    wanted = s_.min_power + raw * (s_.max_power - s_.min_power);
    parts_.code = raw >= 1.0f ? PowerParts::AT_MAX : (raw <= 0.0f ? PowerParts::AT_MIN : PowerParts::SUM);
    parts_.minimum = uint8_t(std::lround(s_.min_power));
    parts_.boost = uint8_t(std::lround(integral_ * (s_.max_power - s_.min_power)));
    parts_.room = int8_t(std::lround(wanted) - parts_.minimum - parts_.boost);
  } else {
    wanted = clamp_power(s_.fallback_power);
    parts_ = PowerParts{PowerParts::NO_ROOM, 0, 0, 0, 0};
  }

  wanted_ = wanted;
  if (burning) {
    float ramp = wanted > demand_ ? s_.ramp_up : s_.ramp_down;
    if (ramp <= 0.0f) {
      demand_ = wanted;
    } else {
      float step = ramp * dt / 60.0f;
      if (wanted > demand_)
        demand_ = wanted - demand_ <= step ? wanted : demand_ + step;
      else
        demand_ = demand_ - wanted <= step ? wanted : demand_ - step;
    }
    if (demand_ == clamp_power(demand_))
      start_held_ = false;  // the ramp brought it between the limits
  }
  if (!start_held_)
    demand_ = clamp_power(demand_);
  return {true, demand_};
}

}  // namespace flamekeeper
}  // namespace esphome
