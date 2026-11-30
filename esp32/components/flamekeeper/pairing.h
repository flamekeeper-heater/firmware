// BLE pairing rules (PROTOCOL.md): a new phone may pair at any time, with LE Legacy passkey entry and the board's PIN as the passkey: the label's (from its eFuse key,
// "The PIN"), or the one the user set. Pairing attempts are rate-limited, counted across every
// phone (an attacker changes address freely); a bonded phone reconnecting is not a pairing and is
// never delayed. When the bond table is full, the phone that connected longest ago makes room for
// one that has just paired (BondRecency).
//
// Plain C++ (host-tested in tests/test_pairing.cpp).
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace esphome {
namespace flamekeeper {

// How fast pairings may be tried. After an accepted pairing request the next waits attempt_gap_ms
// (so pairings started side by side are slowed too). The first free_failures failed pairings (a
// wrong PIN) since the last good one cost nothing more; each further one makes the next pairing
// wait first_delay_ms, then twice as long each time, up to max_delay_ms, counted from that
// failure. A good pairing, or quiet_ms without a failure, clears the count. The count lives in
// memory only: a restart or power cycle clears it.
struct PairingLimits {
  uint32_t attempt_gap_ms;
  uint8_t free_failures;
  uint32_t first_delay_ms;
  uint32_t max_delay_ms;
  uint32_t quiet_ms;
};

// Three free failures (a typing mistake costs nothing), then 10 s doubling to 5 minutes, cleared by
// a good pairing or an hour without a failure.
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
  // refuses it). An accepted request starts the next wait.
  bool accept(uint32_t now);
  // How long a pairing request made now would still have to wait (0: it would be accepted).
  uint32_t wait_ms(uint32_t now) const;
  // The wait left because of failed pairings (beyond the free ones), 0 when there is none: what
  // Info reports as "locked".
  uint32_t locked_ms(uint32_t now) const;
  // An accepted pairing failed (a wrong PIN, or any other failure).
  void failed(uint32_t now);
  // A phone paired: the failures are cleared.
  void paired() { this->failures_ = 0; }

  // Failed pairings since the last good one (0 after quiet_ms without one).
  uint8_t failures(uint32_t now) const;
  // The wait after the n-th failure since the last good pairing.
  uint32_t delay_after(uint8_t failures) const;

 protected:
  PairingLimits limits_;
  uint8_t failures_{0};
  uint32_t last_ms_{0};    // the last accepted request or failure
  uint32_t delay_ms_{0};   // the wait from last_ms_
  uint32_t failed_ms_{0};  // the last failure (for quiet_ms)
};

// A stored bond as the Bluetooth stack lists it: the address it is kept under (the one the stack
// reports for the phone's connections) and the phone's identity address from its identity key
// (zero if it sent none).
struct BondAddrs {
  uint8_t addr[6];
  uint8_t identity[6];
};
// The bonds that belong to a phone known by any of these addresses, matched against both of each
// bond's addresses (a zero identity never matches); each bond once, in list order.
std::vector<size_t> bonds_of(const std::vector<BondAddrs> &bonds, const std::vector<const uint8_t *> &addrs);

// Which bonded phones connected most recently, kept over restarts to pick the one to drop when a new
// phone pairs into a full table. Stored as the bonds' addresses, most recent first; it changes (and
// needs saving) only when a phone that is not already the most recent connects, so one phone in
// daily use writes nothing.
class BondRecency {
 public:
  static const size_t MAX = 16;
  static const size_t SERIALIZED_MAX = 1 + MAX * 6;

  // A bonded phone connected (or just paired): it becomes the most recent. True when the order
  // changed.
  bool touch(const uint8_t addr[6]);
  // A bond went: its place goes too. True when it was listed.
  bool forget(const uint8_t addr[6]);
  // Of these bonds, the index of the one that connected longest ago, never `keep`'s (matched by its
  // own address); bonds this list does not know count as older than any it does. -1 when none.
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

// The label PIN: HMAC(board key, "fk1 pin" || counter), first four bytes big-endian, counters 0, 1,
// ... until one falls below the unbiased limit. hmac computes HMAC-SHA256 under the board's key
// (the C6's HMAC peripheral; production uses the master key and the serial). Returns false if the
// HMAC fails.
using PinHmac = std::function<bool(const uint8_t *message, size_t len, uint8_t out[32])>;
bool label_pin(const PinHmac &hmac, uint32_t *pin);

}  // namespace flamekeeper
}  // namespace esphome
