// Who may sign in over Wi-Fi (PROTOCOL.md): the phone apps' Wi-Fi keys.
//
// Plain C++, with no ESPHome or ESP-IDF headers. Host tests are in tests/test_access.cpp.
// When dirty() is set, the board glue saves what serialize() returns.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "board.h"

namespace esphome {
namespace flamekeeper {

// Kind 2 is not used. Older records use it for a browser's key. SUPPORT: the temporary support key
// (support.h): relay only, never saved in this table's record.
enum class KeyKind : uint8_t { FREE = 0, APP = 1, SUPPORT = 3 };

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
  // The older record format: 16 slots (8 phone apps, then 8 browsers). Each entry ends with a u32
  // use counter. The record always has this length.
  static const size_t OLD_SLOTS = 16;
  static const size_t OLD_ENTRY_SIZE = ENTRY_SIZE + 4;
  static const size_t OLD_SERIALIZED_SIZE = 2 + OLD_SLOTS * OLD_ENTRY_SIZE;

  using Random = std::function<void(uint8_t *, size_t)>;
  explicit Access(Random random) : random_(std::move(random)) {}
  void random(uint8_t *out, size_t len) { this->random_(out, len); }

  // --- keys ---
  // Issues a key for a bonded phone and replaces the previous key of that phone.
  // Returns nullptr when the table is full.
  const WifiKey *issue_app_key(const uint8_t owner[6]);
  // The key with this id, or nullptr. A look-up changes nothing: ids travel in the clear, so a
  // failed sign-in with a real id must not write to flash.
  const WifiKey *find_key(const uint8_t id[KEY_ID_SIZE]) const;
  bool has_key(const uint8_t id[KEY_ID_SIZE]) const { return this->find_key(id) != nullptr; }
  bool revoke(const uint8_t id[KEY_ID_SIZE]);
  size_t revoke_owner(const uint8_t owner[6]);
  // Revokes each app key whose phone has no Bluetooth bond (bonded(owner) is false). Thus these
  // keys never cause the refusal of a key to a phone that proved the PIN. Returns the count.
  size_t revoke_unbonded(const std::function<bool(const uint8_t owner[6])> &bonded);
  void clear();
  uint8_t count(KeyKind kind) const;
  // Phone app keys by slot. A slot (0..APP_KEYS-1) is a place in the table and a relay roster slot.
  const WifiKey *app_key(size_t slot) const {
    return slot < APP_KEYS && this->keys_[slot].kind == KeyKind::APP ? &this->keys_[slot] : nullptr;
  }
  // The slot of the app key with this id, or of the key of this bonded phone. -1 if there is none.
  int app_slot(const uint8_t id[KEY_ID_SIZE]) const;
  int app_slot_of_owner(const uint8_t owner[6]) const;

  // --- the support key (support.h) ---
  // Puts the support key in a free slot. Returns the slot, or -1 when the table is full or a support
  // key is already in it. Changes nothing that serialize() writes.
  int install_support(const uint8_t id[KEY_ID_SIZE], const uint8_t secret[KEY_SECRET_SIZE]);
  // Deletes the support key; false when there is none.
  bool remove_support();
  int support_slot() const;
  // The key of a relay roster slot: a phone app key or the support key.
  const WifiKey *relay_key(size_t slot) const {
    return slot < APP_KEYS && this->keys_[slot].kind != KeyKind::FREE ? &this->keys_[slot] : nullptr;
  }
  bool is_support(const uint8_t id[KEY_ID_SIZE]) const {
    const WifiKey *k = this->find_key(id);
    return k != nullptr && k->kind == KeyKind::SUPPORT;
  }

  // --- persistence ---
  size_t serialize(uint8_t *out, size_t cap) const;
  bool deserialize(const uint8_t *in, size_t len);
  // Reads the older record format (OLD_SERIALIZED_SIZE bytes). Phone app keys go into their slots.
  // Browser keys are dropped. dirty() stays set, so the board saves the keys in format 3.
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
