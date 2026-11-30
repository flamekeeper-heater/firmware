// BLE pairing rules (PROTOCOL.md): a new phone may pair at any time while the bond table has room,
// with LE Legacy passkey entry and the board's PIN as the passkey: the label's (from its eFuse key,
// "The PIN"), or the one the user set. Pairing attempts are rate-limited, counted across every
// phone (an attacker changes address freely); a bonded phone reconnecting is not a pairing and is
// never delayed.
//
// Plain C++. Host tests are in tests/test_pairing.cpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

namespace esphome {
namespace flamekeeper {

// The pairing rate limits. After an accepted pairing request, the next request waits
// attempt_gap_ms. Thus parallel pairings also get slower. The first free_failures failed pairings
// (a wrong PIN) after the last good pairing add no wait. Each failure after them makes the next
// pairing wait first_delay_ms, then twice as long each time, up to max_delay_ms, from that failure.
// A good pairing, or quiet_ms without a failure, clears the count. The count is in memory only: a
// restart or power cycle clears it.
struct PairingLimits {
  uint32_t attempt_gap_ms;
  uint8_t free_failures;
  uint32_t first_delay_ms;
  uint32_t max_delay_ms;
  uint32_t quiet_ms;
};

// Three free failures (a typing mistake adds no wait), then 10 s, doubled each time to 5 minutes.
// A good pairing or an hour without a failure clears the count.
static constexpr PairingLimits PAIRING_LIMITS{
    /*attempt_gap_ms=*/2000,
    /*free_failures=*/3,
    /*first_delay_ms=*/10 * 1000,
    /*max_delay_ms=*/5 * 60 * 1000,
    /*quiet_ms=*/60 * 60 * 1000,
};

class PairingLimiter {
 public:
  explicit PairingLimiter(const PairingLimits &limits = PAIRING_LIMITS) : limits_(limits) {}

  // A pairing request from a new phone: accepted when the wait is over and the table has room.
  // An accepted request starts the next wait.
  bool accept(uint32_t now, uint8_t bonds, uint8_t max_bonds);
  // How long a pairing request made now would still have to wait (0: it would be accepted).
  uint32_t wait_ms(uint32_t now) const;
  // The wait that remains because of failed pairings (after the free ones), 0 when there is none.
  // Info reports it as "locked".
  uint32_t locked_ms(uint32_t now) const;
  // An accepted pairing failed (a wrong PIN, or any other failure).
  void failed(uint32_t now);
  // A phone paired: clears the failures.
  void paired() { this->failures_ = 0; }

  // Failed pairings after the last good pairing (0 after quiet_ms without a failure).
  uint8_t failures(uint32_t now) const;
  // The wait after the n-th failure after the last good pairing.
  uint32_t delay_after(uint8_t failures) const;

 protected:
  PairingLimits limits_;
  uint8_t failures_{0};
  uint32_t last_ms_{0};    // the last accepted request or failure
  uint32_t delay_ms_{0};   // the wait from last_ms_
  uint32_t failed_ms_{0};  // the last failure (for quiet_ms)
};

static const uint32_t PASSKEY_LIMIT = 1000000;  // six digits: 000000..999999

// A uniform six-digit passkey from a 32-bit random source (hardware RNG on the board).
uint32_t passkey_from_random(const std::function<uint32_t()> &rng);
inline bool passkey_valid(uint32_t key) { return key < PASSKEY_LIMIT; }
// "012345": always six digits; out holds 7 bytes.
void format_passkey(uint32_t key, char *out);

// The label PIN: HMAC(board key, "fk1 pin" || counter), first four bytes big-endian, counters 0,
// 1, ... until one value is below the unbiased limit. hmac computes HMAC-SHA256 with the board's
// key (the C6's HMAC peripheral; production uses the master key and the serial). Returns false if
// the HMAC fails.
using PinHmac = std::function<bool(const uint8_t *message, size_t len, uint8_t out[32])>;
bool label_pin(const PinHmac &hmac, uint32_t *pin);

}  // namespace flamekeeper
}  // namespace esphome
