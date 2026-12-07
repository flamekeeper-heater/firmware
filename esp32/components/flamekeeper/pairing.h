// BLE pairing rules (PROTOCOL.md). A new phone can pair at any time, with LE Legacy passkey entry.
// The passkey is the board's PIN: the PIN on the label (from its eFuse key, "The PIN"), or the PIN
// that the user set. A rate limit applies to pairing attempts, counted across all phones (an
// attacker can change the address freely). The reconnection of a bonded phone is not a pairing and
// never gets a delay. When the bond table is full, the phone with the oldest connection gives its
// place to the phone that paired (BondRecency).
//
// Plain C++. Host tests are in tests/test_pairing.cpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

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

  // A pairing request from a new phone: accepted when the wait is over (a full bond table never
  // causes a refusal). An accepted request starts the next wait.
  bool accept(uint32_t now);
  // The wait that remains for a pairing request at this time (0: the limiter accepts it).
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

// A stored bond as the Bluetooth stack lists it: the address of the bond (the address that the
// stack reports for the phone's connections), and the phone's identity address from its identity
// key (zero if the phone sent none).
struct BondAddrs {
  uint8_t addr[6];
  uint8_t identity[6];
};
// The bonds of a phone known by any of these addresses. The match uses both addresses of each bond
// (a zero identity never matches). Each bond appears once, in list order.
std::vector<size_t> bonds_of(const std::vector<BondAddrs> &bonds, const std::vector<const uint8_t *> &addrs);

// The order of the most recent connections of bonded phones, kept over restarts. When a new phone
// pairs into a full table, it selects the bond to drop. The list holds the bond addresses, most
// recent first. It changes (and needs a save) only when a phone that is not the most recent one
// connects. Thus one phone in daily use writes nothing.
class BondRecency {
 public:
  static const size_t MAX = 16;
  static const size_t SERIALIZED_MAX = 1 + MAX * 6;

  // A bonded phone connected (or paired): it becomes the most recent. True when the order
  // changed.
  bool touch(const uint8_t addr[6]);
  // A bond was removed: its place is also removed. True when the list had it.
  bool forget(const uint8_t addr[6]);
  // The index of the bond with the oldest connection, never the bond of `keep` (matched by its own
  // address). Bonds that are not in this list count as older than all listed bonds. -1 when none.
  int oldest(const std::vector<BondAddrs> &bonds, const uint8_t keep[6]) const;
  size_t size() const { return this->n_; }

  size_t serialize(uint8_t *out, size_t cap) const;
  bool deserialize(const uint8_t *in, size_t len);

 protected:
  int find_(const uint8_t addr[6]) const;
  uint8_t list_[MAX][6]{};
  size_t n_{0};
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
// The board key's check value: the first four bytes of HMAC(board key, "fk1 key check"),
// big-endian. The board logs it; production computes it from the master key and the serial
// (tools/provision.py) to prove the burned key. It tells nothing about the PIN.
bool key_check(const PinHmac &hmac, uint32_t *out);

}  // namespace flamekeeper
}  // namespace esphome
