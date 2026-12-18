// Maintenance: the glow plug's wear (its resistance at each start) and the carbon buildup (the soot
// meter). A part of Automation (automation.h), which steps it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "controller.h"

namespace esphome {
namespace flamekeeper {

class Automation;

class MaintenanceWatch {
 public:
  // Glow plug readings and the soot meter, kept with the meters.
  static const size_t GLOW_READINGS = 16;
  struct Saved {
    uint32_t check;
    uint16_t glow_baseline_mohm;  // 0xFFFF: none yet
    uint16_t glow_starts;         // readings since the new plug
    uint8_t glow_n;
    uint16_t glow_readings[GLOW_READINGS];  // oldest first
    uint32_t soot_s;  // the soot meter: seconds under the soot floor, minus what hot burns removed
  };
  static const uint32_t CHECK = 0x4D4E5431UL;  // "MNT1"

  explicit MaintenanceWatch(Automation &a) : a_(a) {}

  // A new run started.
  void run_started() {
    this->glow_read_this_run_ = false;
    this->glow_on_since_ms_ = 0;
    this->glow_window_n_ = 0;
  }
  void step_glow(uint32_t now, const Status &s);
  void step_carbon(uint32_t now, const Status &s, float dt);

  // The soot buildup as State byte 39 has it: % of the alert level, 0-250; 0xFF with tracking off.
  uint8_t soot_percent() const;
  bool soot_draining() const { return this->soot_draining_; }
  Outcome soot_reset();
  Outcome glow_new_plug();
  const Saved &saved() const { return this->saved_; }
  void load(const Saved &in) {
    if (in.check == CHECK && in.glow_n <= GLOW_READINGS)
      this->saved_ = in, this->soot_s_ = float(in.soot_s);
  }
  void on_save(std::function<void(const Saved &)> &&cb) { this->save_cb_ = std::move(cb); }
  void save_now() {
    if (this->save_cb_)
      this->save_cb_(this->saved_);
  }

 protected:
  void glow_reading_(uint16_t mohm);

  Automation &a_;
  Saved saved_{CHECK, 0xFFFF, 0, 0, {}, 0};
  float soot_s_{0.0f};          // the soot meter (saved_.soot_s keeps it, whole seconds)
  bool soot_draining_{false};   // the soot burns off now (State flag bit 3)
  uint32_t glow_on_since_ms_{0};
  uint16_t glow_window_[10];
  size_t glow_window_n_{0};
  bool glow_read_this_run_{false};
  std::function<void(const Saved &)> save_cb_;
};

}  // namespace flamekeeper
}  // namespace esphome
