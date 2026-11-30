// Who may sign in over Wi-Fi (PROTOCOL.md): the phone apps' Wi-Fi keys.
//
// Plain C++, no ESPHome or ESP-IDF headers (host-tested in tests/test_access.cpp). The board glue
// persists what serialize() returns whenever dirty() is set.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "board.h"

namespace esphome {
namespace flamekeeper {

// 2 was a browser's key (retired with the web password sign-in).
enum class KeyKind : uint8_t { FREE = 0, APP = 1 };

struct WifiKey {
  KeyKind kind{KeyKind::FREE};
  uint8_t id[KEY_ID_SIZE]{};
  uint8_t secret[KEY_SECRET_SIZE]{};
  uint8_t owner[6]{};  // the Bluetooth bond's address
};

// Constant-time comparison (false when the lengths differ).
bool equal_ct(const uint8_t *a, size_t a_len, const uint8_t *b, size_t b_len);

class Access {
 public:
  static const size_t APP_KEYS = 8;
  static const size_t ENTRY_SIZE = 1 + KEY_ID_SIZE + KEY_SECRET_SIZE + 6;
  static const size_t SERIALIZED_MAX = 2 + APP_KEYS * ENTRY_SIZE;
  // The record older builds saved: 16 slots (8 phone apps, then 8 browsers), each entry with a u32
  // use counter on the end, always this long.
  static const size_t OLD_SLOTS = 16;
  static const size_t OLD_ENTRY_SIZE = ENTRY_SIZE + 4;
  static const size_t OLD_SERIALIZED_SIZE = 2 + OLD_SLOTS * OLD_ENTRY_SIZE;

  using Random = std::function<void(uint8_t *, size_t)>;
  explicit Access(Random random) : random_(std::move(random)) {}
  void random(uint8_t *out, size_t len) { this->random_(out, len); }

  // --- keys ---
  // A new key for a bonded phone; replaces the phone's previous one. nullptr when the table is full.
  const WifiKey *issue_app_key(const uint8_t owner[6]);
  // The key with this id, or nullptr. Looking a key up changes nothing (a failed sign-in naming a
  // real id must not write to flash: ids travel in the clear).
  const WifiKey *find_key(const uint8_t id[KEY_ID_SIZE]) const;
  bool has_key(const uint8_t id[KEY_ID_SIZE]) const { return this->find_key(id) != nullptr; }
  bool revoke(const uint8_t id[KEY_ID_SIZE]);
  size_t revoke_owner(const uint8_t owner[6]);
  // Revokes every app key whose phone no longer has a Bluetooth bond (bonded(owner) is false):
  // a phone that proved the PIN is never refused a key because of them. Returns how many.
  size_t revoke_unbonded(const std::function<bool(const uint8_t owner[6])> &bonded);
  void clear();
  uint8_t count(KeyKind kind) const;
  // Phone app keys by slot (0..APP_KEYS-1: their place in the table, the relay's roster slots).
  const WifiKey *app_key(size_t slot) const {
    return slot < APP_KEYS && this->keys_[slot].kind == KeyKind::APP ? &this->keys_[slot] : nullptr;
  }
  // The slot of the app key with this id, or of the key issued to this bonded phone; -1 if none.
  int app_slot(const uint8_t id[KEY_ID_SIZE]) const;
  int app_slot_of_owner(const uint8_t owner[6]) const;

  // --- persistence ---
  size_t serialize(uint8_t *out, size_t cap) const;
  bool deserialize(const uint8_t *in, size_t len);
  // The record older builds saved (OLD_SERIALIZED_SIZE bytes): its phone app keys, in their slots;
  // its browser keys are dropped. Leaves dirty() set, so the board saves it in the new format.
  bool deserialize_old(const uint8_t *in, size_t len);
  bool dirty() const { return this->dirty_; }
  void clean() { this->dirty_ = false; }

 protected:
  WifiKey *fresh_(WifiKey *slot, KeyKind kind);
  Random random_;
  WifiKey keys_[APP_KEYS];
  bool dirty_{false};
};

}  // namespace flamekeeper
}  // namespace esphome
