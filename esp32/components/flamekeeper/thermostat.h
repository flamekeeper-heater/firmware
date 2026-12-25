// Room thermostat (any heater; the controller runs it): makes a power demand (1..100 %) from the room
// temperature and the target, and as an option, stop/restart decisions. Plain C++ with no ESPHome
// dependency, so the host unit tests (tests/) build and use it.
//
// Time is the uint32_t millis() value and wraps: elapsed time is always uint32_t(now - then).
#pragma once

#include <cstdint>

#include "heater.h"

namespace esphome {
namespace flamekeeper {

struct ThermostatSettings {
  float band{2.0f};           // degrees C of error that moves the proportional term from 0 to 100 %
  float integral_min{30.0f};  // integral (reset) time in minutes; 0 = proportional only
  float min_power{1.0f};      // demand limits, percent (1..100, 1 the low end)
  float max_power{100.0f};
  float ramp_up{10.0f};       // slew limits, percent per minute (0 = unlimited)
  float ramp_down{10.0f};
  bool cycle{false};          // may the thermostat stop and restart the heater?
  float stop_above{1.5f};     // cycle: stop when room >= target + stop_above
  float start_below{1.0f};    // cycle: start again when room <= target - start_below
  uint32_t min_run_s{600};    // cycle: never stop sooner than this after a request for heat
  uint32_t min_off_s{300};    // cycle: never restart sooner than this after a request for stop
  float fallback_power{1.0f}; // demand used while the room temperature is unknown (NaN)
  static constexpr int POWER_MIN = 1, POWER_MAX = 100;  // %: the minimum, maximum and fallback powers
};

struct ThermostatOutput {
  bool want_heat;
  float demand;  // percent, min_power..max_power
};

class Thermostat {
 public:
  // Sanitises: band >= 0.1, powers 1..100 with max >= min, negative numbers -> 0.
  void set(const ThermostatSettings &s);
  const ThermostatSettings &settings() const { return s_; }

  // The user switched heat on in thermostat mode. The limits hold initial_demand.
  void enable(uint32_t now_ms, float room, float target, float initial_demand);
  void disable();
  // THM-2: the demand of a start, held as it is until the heater burns: the limits, the room and the
  // target do not move it. From then on it goes to the wanted power on the ramp.
  void start(float demand);
  // A person changed the target: no stop for TARGET_HOLD_MS, so a turn of the dial past a low value
  // does not cost a cooldown and a new start. The demand goes down on its ramp meanwhile.
  static const uint32_t TARGET_HOLD_MS = 60 * 1000;
  void target_changed(uint32_t now_ms);

  // Call about once a second (any interval works). burning = the heater is in its normal run state
  // (it does not start or stop). At other times the heater ignores the demand, so the demand holds.
  ThermostatOutput update(uint32_t now_ms, float room, float target, bool burning);

  bool enabled() const { return enabled_; }
  bool want_heat() const { return want_heat_; }
  float demand() const { return demand_; }
  // The power the controller heads for, before the ramp (min_power..max_power).
  float wanted() const { return wanted_; }
  // What wanted() is made of; its `asked` is not filled.
  const PowerParts &parts() const { return parts_; }

 protected:
  float clamp_power(float p) const;

  ThermostatSettings s_;
  bool enabled_{false};
  bool want_heat_{false};
  bool off_expired_{false};  // min_off_s already satisfied (enable() above the stop threshold)
  bool start_held_{false};   // the demand is a start's: not held to the limits yet
  bool target_held_{false};  // target_changed() was less than TARGET_HOLD_MS ago
  uint32_t target_ms_{0};
  float integral_{0.0f};     // 0..1
  float demand_{0.0f};
  float wanted_{0.0f};
  PowerParts parts_;
  uint32_t last_ms_{0};
  uint32_t heat_since_ms_{0};  // want_heat last became true
  uint32_t off_since_ms_{0};   // want_heat last became false
};

}  // namespace flamekeeper
}  // namespace esphome
