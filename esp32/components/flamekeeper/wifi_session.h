// One WebSocket connection, board side (PROTOCOL.md): the sign-in with a Wi-Fi key, then
// AES-128-GCM on each frame in both directions. The transport (the HTTP server) only moves
// frames. The records in the frames are the same as on Bluetooth.
//
// Plain C++ on mbedTLS. Host tests in tests/test_wifi_session.cpp use an app-side client.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "access.h"

namespace esphome {
namespace flamekeeper {

namespace wire {
static const uint8_t INFO = 0x01;
static const uint8_t STATE = 0x02;
static const uint8_t TELEMETRY = 0x03;
static const uint8_t COMMAND = 0x04;
static const uint8_t RESULT = 0x05;
// 0x06 (board firmware data) is not used: firmware updates go over Bluetooth only.
static const uint8_t HELLO = 0x10;
static const uint8_t SIGN_IN = 0x11;
static const uint8_t SIGNED_IN = 0x12;
// 0x13-0x15 are reserved: do not use them.

static const size_t NONCE_SIZE = 16;
static const size_t FRAME_MAX = 1024;    // the longest frame either side may send
static const size_t SEAL_OVERHEAD = 17;  // type byte + GCM tag
static const uint32_t SIGN_IN_TIMEOUT_MS = 30000;

// True when the sign-in time of a connection opened at `opened_ms` is over. The difference is
// signed: a stamp a few ms after `now` is a new connection, not 49 days old. This occurs when the
// open gets a new clock value in the same pass that read `now`.
inline bool sign_in_expired(uint32_t now, uint32_t opened_ms) {
  return int32_t(now - opened_ms) > int32_t(SIGN_IN_TIMEOUT_MS);
}
}  // namespace wire

class WifiSession {
 public:
  using Send = std::function<void(const uint8_t *, size_t)>;
  enum class Step : uint8_t { CONTINUE, COMMAND, CLOSE };

  explicit WifiSession(Access &access);
  ~WifiSession();
  WifiSession(const WifiSession &) = delete;
  WifiSession &operator=(const WifiSession &) = delete;

  // Sends Hello (the board's nonce). Call once, after Info.
  void start(const Send &send);
  // A relay channel (PROTOCOL.md): Hello without Info first. The sign-in accepts only a key, and
  // only the phone key that the relay matched (its id here).
  void start_relay(const uint8_t key_id[KEY_ID_SIZE], const Send &send);
  bool relay() const { return this->relay_; }
  // One binary frame from the app. COMMAND: the decrypted Command record is in command
  // (command_cap >= the frame's length). CLOSE: close the connection (close_reason() tells why).
  Step receive(const uint8_t *frame, size_t len, const Send &send, uint8_t *command,
               size_t *command_len, size_t command_cap);

  bool signed_in() const { return this->state_ == State::SIGNED_IN; }
  // The key of the sign-in of this connection (valid after the sign-in).
  const uint8_t *key_id() const { return this->key_id_; }
  const char *close_reason() const { return this->close_reason_; }

  // An encrypted frame for the app (STATE, TELEMETRY, RESULT); out_cap >= len + SEAL_OVERHEAD.
  // Returns its length, or 0 if there is no sign-in or no space.
  size_t seal(uint8_t type, const uint8_t *record, size_t len, uint8_t *out, size_t out_cap);

 protected:
  enum class State : uint8_t { NEW, WAIT_SIGN_IN, SIGNED_IN, CLOSED };

  Step close_(const char *why);
  Step sign_in_key_(const uint8_t *p, size_t n, const Send &send);
  static void nonce_(const uint8_t salt[4], uint64_t counter, uint8_t out[12]);

  Access &access_;
  State state_{State::NEW};
  uint8_t board_nonce_[wire::NONCE_SIZE]{};
  bool relay_{false};
  uint8_t relay_key_id_[KEY_ID_SIZE]{};

  uint8_t key_id_[KEY_ID_SIZE]{};

  uint8_t key_in_[16]{};   // app -> board
  uint8_t key_out_[16]{};  // board -> app
  uint8_t salt_in_[4]{};
  uint8_t salt_out_[4]{};
  uint64_t count_in_{0};
  uint64_t count_out_{0};
  const char *close_reason_{""};
};

}  // namespace flamekeeper
}  // namespace esphome
