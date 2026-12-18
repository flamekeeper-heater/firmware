// The low battery cut-off: a supply under the cut-off while the heater runs, starts or holds a heat
// run stops it. A part of Automation (automation.h), which steps it.
#pragma once

#include <cstdint>

#include "controller.h"

namespace esphome {
namespace flamekeeper {

class Automation;

class BatteryWatch {
 public:
  // A start (or a held restart) needs the cut-off plus START_V; the alert clears at the cut-off plus
  // CLEAR_V, above the start margin.
  static constexpr float START_V = 0.2f;
  static constexpr float CLEAR_V = 0.5f;
  static_assert(CLEAR_V > START_V, "a cleared alert must allow a start");
  // While the heater starts, the supply may go this far below the cut-off (the glow plug's load).
  static constexpr float START_SAG_12V = 1.0f;
  static constexpr float START_SAG_24V = 2.0f;

  explicit BatteryWatch(Automation &a) : a_(a) {}
  void step(uint32_t now, const Status &s);

 protected:
  Automation &a_;
  uint32_t low_since_ms_{0};
};

}  // namespace flamekeeper
}  // namespace esphome
