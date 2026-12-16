// The panel port's type B answer (PROTOCOL.md, "Panel port"): the board answers a type B panel as
// its heater. Each request gets a status reply; a start, a level or target change and a stop from
// the panel go to the controller as source PANEL, with the same checks as from an app. The app and
// the panel work side by side: a request acts only when its content changes, so the last command
// from either one wins. Only a command 06 frame after a stop starts a run, and only from off.
//
// Plain C++, no ESPHome or ESP-IDF headers. The host tests are in tests/test_panel_answer.cpp.
#pragma once

#include <cstddef>
#include <cstdint>

#include "controller.h"

namespace esphome {
namespace flamekeeper {

// A type B request: AA 66 <command> 0B <payload of 11> <sum>.
struct PanelBRequest {
  uint8_t command{0};  // 02 poll, 06 start, stop or a change of mode
  uint8_t level{0};    // 1..10, 0 with no level
  uint8_t mode{0};     // 06 heat, 05 stop, 14 fan, 03 prime
  uint8_t kind{0};     // payload byte 6: 02 heat (at a level or to a target), 03 "Plus", 00 none
  // Temperature mode: a target in byte 7, or "Plus". Target 0 with 00 or 02 is heat at a level.
  bool temperature{false};
  uint8_t target{0};   // the panel's target, C (0: none)
  bool same_as(const PanelBRequest &o) const {
    return level == o.level && mode == o.mode && temperature == o.temperature && target == o.target;
  }
};
bool panel_b_parse(const uint8_t *f, size_t n, PanelBRequest &out);

// Level n is n x 10 % power; a power shows as the nearest level, 1 below 15 %.
int panel_b_percent(uint8_t level);
uint8_t panel_b_level(int percent);

// A type A request: 76 16 <22 bytes> <CRC16 high, low>. The panel's pump, fan, voltage, glow and
// altitude values are its own copy of a heater's tuning: not read.
struct PanelARequest {
  uint8_t command{0};       // 00 none, A0 start, 05 stop
  uint8_t desired{0};       // C: the target, or in fixed rate the position between min_c and max_c
  bool thermostat{false};   // byte 13 = 32; CD fixed rate
  uint8_t min_c{0}, max_c{0};
  bool same_as(const PanelARequest &o) const {
    return command == o.command && desired == o.desired && thermostat == o.thermostat && min_c == o.min_c &&
           max_c == o.max_c;
  }
};
bool panel_a_parse(const uint8_t *f, size_t n, PanelARequest &out);

// Fixed rate: the desired temperature's place between min and max on the power line, 1 % at min,
// 100 % at max.
int panel_a_percent(const PanelARequest &r);

// The type A answer: the same rules as type B. Only a new start command (A0 after a frame without
// it) opens a session and starts heat, only from off; a stop (05) always stops; frames with no command (00) change the target or
// the power within an open session only. A run the panel started stops after 30 s without frames.
class PanelAAnswer {
 public:
  static const size_t REPLY_SIZE = 24;
  static const uint8_t CMD_START = 0xA0, CMD_STOP = 0x05;
  static const uint32_t BURST_GAP_MS = 5000;
  static const uint32_t SILENT_STOP_MS = 30000;

  explicit PanelAAnswer(Controller &c) : c_(c) {}
  size_t on_frame(const uint8_t *f, size_t n, uint32_t now_ms, uint8_t out[REPLY_SIZE]);
  void tick(uint32_t now_ms);
  const char *refused() const { return this->refused_; }

 protected:
  void act_(const PanelARequest &r, bool pressed);
  void settings_(const PanelARequest &r);
  void note_(const Outcome &o);
  void reply_(uint8_t out[REPLY_SIZE]) const;

  Controller &c_;
  PanelARequest last_{};
  bool have_last_{false};
  bool open_{false};  // a session: from a start the board took until a stop
  bool start_failed_{false};
  bool heard_{false};
  uint32_t heard_ms_{0};
  const char *refused_{""};
};

class PanelBAnswer {
 public:
  static const size_t REPLY_SIZE = 57;
  static const uint8_t MODE_HEAT = 0x06, MODE_STOP = 0x05, MODE_FAN = 0x14;
  static const uint8_t CMD_START = 0x06;  // a key press: start, stop or a change of mode (02: a poll)
  static const uint32_t BURST_GAP_MS = 5000;  // a pause this long ends a panel's run of requests
  static const uint32_t SILENT_STOP_MS = 30000;  // a run the panel started stops this long after its last request

  explicit PanelBAnswer(Controller &c) : c_(c) {}
  // A good type B frame from the panel. Acts on it and writes the reply; returns the reply's size
  // (0 when the frame is not a request).
  size_t on_frame(const uint8_t *f, size_t n, uint32_t now_ms, uint8_t out[REPLY_SIZE]);
  // Stops a run the panel started once the panel is silent for SILENT_STOP_MS.
  void tick(uint32_t now_ms);
  // The last refusal from the controller ("" when the last action was accepted), for the log.
  const char *refused() const { return this->refused_; }

 protected:
  enum class Session : uint8_t { NONE, HEAT, FAN, NOT_TAKEN };  // NOT_TAKEN: prime or another mode
  void act_(const PanelBRequest &r);
  void settings_(const PanelBRequest &r);
  void note_(const Outcome &o);
  void reply_(uint8_t command, uint8_t out[REPLY_SIZE]) const;

  Controller &c_;
  PanelBRequest last_{};
  bool have_last_{false};
  // What the panel's opening frame asked (heat or fan only), until its stop. The panel sends later
  // level changes with mode 06 also in fan only: they change the level, and never start a run.
  Session session_{Session::NONE};
  bool heard_{false};
  uint32_t heard_ms_{0};
  const char *refused_{""};
};

}  // namespace flamekeeper
}  // namespace esphome
