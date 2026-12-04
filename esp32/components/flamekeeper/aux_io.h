// The AUX1 and AUX2 wires (PROTOCOL.md, AUX wires). Each wire has one job, an input or an output,
// set in the app. Inputs start and stop the heater through the controller like any other source
// (source 10, "a wired input"), and add reasons to refuse a start. Outputs follow the heater's
// state, its faults and alerts, or a switch.
//
// Each wire is a protected open-drain switch to ground and a voltage sense; AUX2 also reads the wire
// back (a dry contact to ground, and the switch's own check). The board's YAML names the pins
// (AuxHardware). A board without them keeps and answers the records, but drives and reads nothing.
//
// Plain C++ (host-tested in tests/test_aux_io.cpp). Time is a wrapping uint32_t millisecond count.
#pragma once

#include <cstdint>
#include <functional>

#include "controller.h"

namespace esphome {
namespace flamekeeper {

class Automation;

// One wire's settings (8 bytes on the wire, little-endian).
struct AuxRecord {
  uint8_t function{0};
  uint8_t flags{0};
  uint16_t time{0};       // inputs: hold time, 0.1 s; output 16: run-on, s
  uint16_t threshold{0};  // sourced inputs: present at or above, 0.1 V
  uint16_t reserved{0};
};

namespace aux {
// functions
static const uint8_t NONE = 0;
static const uint8_t THERMOSTAT = 1, START_STOP = 2, IGNITION = 3, STOP_WHEN = 4, VOLTAGE = 5;
static const uint8_t BURNING = 16, FAN = 17, FAULT = 18, LOW = 19, SWITCH = 20;
// record flags
static const uint8_t INVERT = 1u << 0, PUSH = 1u << 1, ALARM = 1u << 2, BUZZER = 1u << 3;
static const uint8_t WHICH_SHIFT = 4, WHICH_MASK = 3u << 4;  // output 19: 0 either, 1 fuel, 2 battery
static const uint8_t DRY = 1u << 6;
// AUX_STATUS flags
static const uint8_t ST_PRESENT = 1u << 0, ST_ON = 1u << 1, ST_FAULT = 1u << 2, ST_DRY = 1u << 3;
inline bool is_input(uint8_t f) { return f >= THERMOSTAT && f <= VOLTAGE; }
inline bool is_output(uint8_t f) { return f >= BURNING && f <= SWITCH; }
}  // namespace aux

// The board's pins. wires() is 0 on a board without them.
class AuxHardware {
 public:
  virtual ~AuxHardware() = default;
  virtual size_t wires() const = 0;
  virtual float volts(size_t wire) const = 0;          // the wire's voltage; NAN none yet
  virtual bool has_contact(size_t wire) const = 0;     // the wire is read back
  virtual bool contact_low(size_t wire) const = 0;     // ...and the read-back says it is at ground
  virtual void drive(size_t wire, bool on) = 0;        // the switch to ground
};

class AuxIo {
 public:
  static const size_t WIRES = 2;
  static const uint32_t TURN_OFF_GAP_MS = 2000;  // coils: at least this between turn-offs
  static const uint32_t BEEP_ON_MS = 500, BEEP_OFF_MS = 2000;
  static const uint32_t SETTLE_MS = 100;  // the read-back of a switched output is valid after this
  static const uint32_t SAVED_CHECK = 0x41555831UL;  // "AUX1"

  struct Saved {
    uint32_t check;
    AuxRecord records[WIRES];
  };

  // automation may be null (no arming, no alarm option).
  AuxIo(Controller &controller, Automation *automation);

  void set_hardware(AuxHardware *hw) { this->hw_ = hw; }
  size_t wires() const { return this->hw_ != nullptr ? this->hw_->wires() : 0; }

  // --- the app's commands ---
  bool get(size_t wire, AuxRecord &out) const;
  Outcome set(size_t wire, const AuxRecord &r);
  Outcome switch_output(size_t wire, bool on);
  struct WireStatus {
    uint8_t function;
    uint8_t flags;        // aux::ST_*
    uint16_t centivolts;  // 0xFFFF none
  };
  WireStatus status(size_t wire) const;
  // Home Assistant's text: the function and its state in words.
  const char *text(size_t wire) const;
  float volts(size_t wire) const;  // NAN unless the wire is an input and reads

  // Call often (every loop is fine).
  void tick(uint32_t now);

  void load(const Saved &in);
  void on_save(std::function<void(const Saved &)> &&cb) { this->save_cb_ = std::move(cb); }

 protected:
  struct Wire {
    bool seen{false};       // the input got its first reading
    bool present{false};    // after invert and hold time
    bool raw{false};
    uint32_t raw_since{0};  // the raw reading differs from present since (0: it does not)
    bool start_pending{false};
    bool switch_on{false};  // output 20
    bool on{false};         // the switch as driven
    bool off_once{false};
    uint32_t off_ms{0};     // the last turn-off
    bool burned{false};     // output 16: the heater burned at the last tick
    uint32_t burn_end_ms{0};
    uint32_t beep_from{0};
    bool fault{false};
    uint32_t on_ms{0};
  };

  Outcome start_check_(Source source, Mode mode) const;
  bool can_dry_(size_t wire) const;
  bool read_(size_t wire, uint32_t now);  // false: no reading yet
  void act_(size_t wire, bool edge_on, bool edge_off, const Status &s);
  bool want_(size_t wire, const Status &s, uint32_t now);
  void drive_(size_t wire, bool want, uint32_t now);

  Controller &c_;
  Automation *auto_;
  AuxHardware *hw_{nullptr};
  AuxRecord rec_[WIRES];
  Wire w_[WIRES];
  std::function<void(const Saved &)> save_cb_;
};

}  // namespace flamekeeper
}  // namespace esphome
