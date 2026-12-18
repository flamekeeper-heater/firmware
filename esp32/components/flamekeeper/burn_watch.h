// The burn check of a heat run: the heat exchanger every 10 s over 5 minutes, and the fuel and air
// it burns on, for a flame that fades (OVH-12). A part of Automation (automation.h), which steps it.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "controller.h"

namespace esphome {
namespace flamekeeper {

class Automation;

class BurnWatch {
 public:
  static const size_t HX_WINDOW = 30;  // heat exchanger samples kept, BURN_SAMPLE_MS apart (OVH-12)
  // Heating this long before a check (and before a steady burn counts for the soot meter).
  static const uint32_t SETTLE_MS = 5 * 60 * 1000;

  explicit BurnWatch(Automation &a) : a_(a) {}

  // A new run started.
  void run_started() {
    this->warned_ = false;
    this->heating_since_ms_ = 0;
    this->hx_count_ = 0;
    this->fading_from_c_ = NAN;
  }
  void step(uint32_t now, const Status &s);
  // The heater heats, past SETTLE_MS.
  bool settled(uint32_t now) const {
    return this->heating_since_ms_ != 0 && uint32_t(now - this->heating_since_ms_) >= SETTLE_MS;
  }
  // LOG_DETAIL part 1: the window the burn check judged.
  void encode_window(uint8_t w[40], uint32_t now) const;

 protected:
  Automation &a_;
  float hx_window_[HX_WINDOW];
  size_t hx_count_{0};
  uint32_t hx_last_ms_{0};
  uint32_t heating_since_ms_{0};
  bool warned_{false};         // the fading flame raised its alert this run
  float fuel_ref_hz_{NAN};     // the pump rate since the last fuel cut (it follows rises)
  float air_ref_rpm_{NAN};     // the fan speed since the last air rise (it follows falls)
  uint32_t steady_since_ms_{0};  // fuel and air steady since (the last cut, or heating began)
  float fading_from_c_{NAN};   // the level the fading flame was warned from; NAN = not fading
  size_t hx_since_cut_{0};     // samples since the last fuel cut or air rise (or heating began), up to 30
  uint8_t fade_low_{0};        // samples in a row past the fading line in play (the warning's, then the stop's)
};

}  // namespace flamekeeper
}  // namespace esphome
