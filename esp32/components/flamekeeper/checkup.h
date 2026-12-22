// The check up (CHK-1 to CHK-5): a short run that the safety MCU drives itself, with no fuel burnt.
// The board starts it, follows the MCU's record, judges each part and keeps the result for
// CHECKUP_STATUS (PROTOCOL.md "Check up").
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "controller.h"

namespace esphome {
namespace flamekeeper {

class Checkup {
 public:
  static const size_t STATUS_SIZE = 40;
  static const uint8_t FAN_LINE_PCT = 10;  // CHK-2: the fan within this share of the speed asked
  // The steps (the MCU's record, CHECKUP_STATUS byte 0).
  enum Step : uint8_t { NONE = 0, SELF_TEST = 1, FAN = 2, GLOW = 3, SWEEP = 4, PUMP = 5, PURGE = 6, DONE = 7, ENDED = 8 };
  enum Why : uint8_t { STOPPED = 1, FAULT = 2, REFUSED = 3 };
  enum Verdict : uint8_t { NOT_YET = 0, FINE = 1, LOOK = 2, CANNOT = 3 };
  enum Item : uint8_t { SELF_TEST_ITEM = 0, FAN_ITEM = 1, GLOW_ITEM = 2, SENSORS_ITEM = 3, PUMP_ITEM = 4, ITEMS = 5 };

  explicit Checkup(Controller &controller);

  Outcome start(Source source);
  // Each loop pass: the MCU's record, the step events and the end.
  void tick();
  void encode(uint8_t *out) const;
  Verdict verdict(Item item) const;
  Source source() const { return this->source_; }

  // A new step (and the end): the step.
  void on_step(std::function<void(uint8_t)> &&cb) { this->step_cb_ = std::move(cb); }
  // The end: the step (DONE or ENDED), the why (0 with DONE), a bit per part to look at again.
  void on_end(std::function<void(uint8_t, uint8_t, uint8_t)> &&cb) { this->end_cb_ = std::move(cb); }

 protected:
  uint8_t step_() const;
  uint8_t why_() const;
  bool ended_() const { return this->step_() == ENDED; }
  bool past_(uint8_t step) const { return this->step_() == DONE || this->r_.at > step; }

  Controller &c_;
  CheckupReading r_{};
  bool have_{false};
  bool following_{false};  // started, not ended yet
  Source source_{Source::NONE};  // who started the last check up
  bool refused_{false};     // the MCU refused the start (event 0A), with any reason, 0 included
  uint8_t refused_why_{0};  // ...its reason
  uint8_t shown_step_{NONE};
  std::function<void(uint8_t)> step_cb_;
  std::function<void(uint8_t, uint8_t, uint8_t)> end_cb_;
};

}  // namespace flamekeeper
}  // namespace esphome
