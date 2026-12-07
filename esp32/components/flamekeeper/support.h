// Remote support access (PROTOCOL.md): one temporary key for a support tool, on the relay only,
// with a countdown that the board enforces. A paired phone turns it on for 24 hours or 7 days; the
// board then makes a code that the user gives to support.
//
// Plain C++. Host tests are in tests/test_support.cpp. When dirty() is set, the board glue saves
// saved().
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "access.h"
#include "heater.h"

namespace esphome {
namespace flamekeeper {

class SupportAccess {
 public:
  static const size_t SEED_SIZE = 16;
  static const size_t BOARD_ID_SIZE = 16;
  static const size_t CODE_BYTES = 35;     // version, board id, seed, check
  static const size_t CODE_CHARS = 56;     // Crockford base32 of CODE_BYTES
  static const size_t CODE_TEXT = 69;      // in groups of 4, joined by '-'
  static const uint8_t CODE_VERSION = 1;
  // The saved time left is always this much below the time left, or 0. Thus a restart never gives
  // back time, and the board writes the record once in this period.
  static const uint32_t SAVE_STEP_S = 600;
  static bool hours_ok(uint8_t h) { return h == 24 || h == 168; }

  // How support access ended.
  enum class End : uint8_t { TURNED_OFF = 1, TIME_OVER = 2 };

  struct Saved {
    uint32_t check;
    uint8_t hours;  // 0: off
    uint8_t reserved[3];
    uint32_t left_s;   // at or below the time left
    uint32_t end_utc;  // 0: not known
    uint8_t seed[SEED_SIZE];
  };
  // Change this value with the layout of the record.
  static const uint32_t SAVED_CHECK = 0x53555031UL;  // "SUP1"

  using Random = std::function<void(uint8_t *, size_t)>;
  SupportAccess(Access &access, Random random) : access_(access), random_(std::move(random)) {}

  // A saved record at boot (after the key table is loaded). The countdown continues from it.
  void load(const Saved &in, uint32_t now_ms);
  // Turns it on for `hours` (24 or 168) with a new key. trusted_utc: the time now if the clock is
  // trusted, else 0.
  Outcome turn_on(uint8_t hours, uint32_t trusted_utc, uint32_t now_ms);
  // Deletes the key at once. False when it was off.
  bool turn_off();
  // Each loop pass. Returns TIME_OVER once when the time is over, TURNED_OFF once when the key left
  // the table (a factory reset), else 0.
  uint8_t loop(uint32_t now_ms, uint32_t trusted_utc);

  bool on() const { return this->hours_ != 0; }
  uint8_t hours() const { return this->hours_; }
  uint32_t left_s() const { return (this->left_ms_ + 999u) / 1000u; }
  uint32_t end_utc() const { return this->end_utc_; }
  // The code for the user, NUL-terminated (CODE_TEXT characters). False when off.
  bool code(const uint8_t board_id[BOARD_ID_SIZE], char out[CODE_TEXT + 1]) const;

  bool dirty() const { return this->dirty_; }
  void clean() { this->dirty_ = false; }
  const Saved &saved() const { return this->saved_; }

  // The key of a seed (PROTOCOL.md): id = HKDF(seed, "fk1 support id"), secret = HKDF(seed, "fk1
  // support secret").
  static bool derive(const uint8_t seed[SEED_SIZE], uint8_t id[KEY_ID_SIZE], uint8_t secret[KEY_SECRET_SIZE]);
  static bool encode_code(const uint8_t board_id[BOARD_ID_SIZE], const uint8_t seed[SEED_SIZE],
                          char out[CODE_TEXT + 1]);
  // Reads a code as a person may type it. False when it is not a valid code.
  static bool decode_code(const char *text, uint8_t board_id[BOARD_ID_SIZE], uint8_t seed[SEED_SIZE]);

 protected:
  bool install_();
  void off_();
  void save_();

  Access &access_;
  Random random_;
  uint8_t hours_{0};
  uint8_t seed_[SEED_SIZE]{};
  uint32_t left_ms_{0};
  uint32_t end_utc_{0};
  uint32_t last_ms_{0};
  Saved saved_{};
  bool dirty_{false};
};

}  // namespace flamekeeper
}  // namespace esphome
