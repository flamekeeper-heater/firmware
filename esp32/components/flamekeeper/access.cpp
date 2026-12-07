#include "access.h"

#include <cstring>

namespace esphome {
namespace flamekeeper {

bool equal_ct(const uint8_t *a, size_t a_len, const uint8_t *b, size_t b_len) {
  if (a_len != b_len)
    return false;
  uint8_t diff = 0;
  for (size_t i = 0; i < a_len; i++)
    diff |= uint8_t(a[i] ^ b[i]);
  return diff == 0;
}

WifiKey *Access::fresh_(WifiKey *slot, KeyKind kind) {
  *slot = WifiKey{};
  slot->kind = kind;
  this->random_(slot->id, KEY_ID_SIZE);
  this->random_(slot->secret, KEY_SECRET_SIZE);
  return slot;
}

const WifiKey *Access::issue_app_key(const uint8_t owner[6]) {
  WifiKey *slot = nullptr;
  for (size_t i = 0; i < APP_KEYS; i++) {
    WifiKey &k = this->keys_[i];
    if (k.kind == KeyKind::APP && memcmp(k.owner, owner, 6) == 0) {
      slot = &k;  // this phone's previous key: replaced
      break;
    }
    if (k.kind == KeyKind::FREE && slot == nullptr)
      slot = &k;
  }
  if (slot == nullptr)
    return nullptr;
  this->fresh_(slot, KeyKind::APP);
  memcpy(slot->owner, owner, 6);
  this->dirty_ = true;
  return slot;
}

const WifiKey *Access::find_key(const uint8_t id[KEY_ID_SIZE]) const {
  for (const WifiKey &k : this->keys_)
    if (k.kind != KeyKind::FREE && equal_ct(k.id, KEY_ID_SIZE, id, KEY_ID_SIZE))
      return &k;
  return nullptr;
}

bool Access::revoke(const uint8_t id[KEY_ID_SIZE]) {
  for (WifiKey &k : this->keys_) {
    if (k.kind != KeyKind::FREE && memcmp(k.id, id, KEY_ID_SIZE) == 0) {
      k = WifiKey{};
      this->dirty_ = true;
      return true;
    }
  }
  return false;
}

size_t Access::revoke_owner(const uint8_t owner[6]) {
  size_t n = 0;
  for (WifiKey &k : this->keys_) {
    if (k.kind == KeyKind::APP && memcmp(k.owner, owner, 6) == 0) {
      k = WifiKey{};
      n++;
    }
  }
  if (n != 0)
    this->dirty_ = true;
  return n;
}

size_t Access::revoke_unbonded(const std::function<bool(const uint8_t owner[6])> &bonded) {
  size_t n = 0;
  for (size_t i = 0; i < APP_KEYS; i++) {
    WifiKey &k = this->keys_[i];
    if (k.kind == KeyKind::APP && !bonded(k.owner)) {
      k = WifiKey{};
      n++;
    }
  }
  if (n != 0)
    this->dirty_ = true;
  return n;
}

void Access::clear() {
  for (WifiKey &k : this->keys_)
    k = WifiKey{};
  this->dirty_ = true;
}

int Access::app_slot(const uint8_t id[KEY_ID_SIZE]) const {
  for (size_t i = 0; i < APP_KEYS; i++)
    if (this->keys_[i].kind == KeyKind::APP && memcmp(this->keys_[i].id, id, KEY_ID_SIZE) == 0)
      return int(i);
  return -1;
}

int Access::app_slot_of_owner(const uint8_t owner[6]) const {
  for (size_t i = 0; i < APP_KEYS; i++)
    if (this->keys_[i].kind == KeyKind::APP && memcmp(this->keys_[i].owner, owner, 6) == 0)
      return int(i);
  return -1;
}

int Access::install_support(const uint8_t id[KEY_ID_SIZE], const uint8_t secret[KEY_SECRET_SIZE]) {
  if (this->support_slot() >= 0)
    return -1;
  for (size_t i = 0; i < APP_KEYS; i++) {
    WifiKey &k = this->keys_[i];
    if (k.kind != KeyKind::FREE)
      continue;
    k = WifiKey{};
    k.kind = KeyKind::SUPPORT;
    memcpy(k.id, id, KEY_ID_SIZE);
    memcpy(k.secret, secret, KEY_SECRET_SIZE);
    return int(i);
  }
  return -1;
}

bool Access::remove_support() {
  const int slot = this->support_slot();
  if (slot < 0)
    return false;
  this->keys_[slot] = WifiKey{};
  return true;
}

int Access::support_slot() const {
  for (size_t i = 0; i < APP_KEYS; i++)
    if (this->keys_[i].kind == KeyKind::SUPPORT)
      return int(i);
  return -1;
}

uint8_t Access::count(KeyKind kind) const {
  uint8_t n = 0;
  for (const WifiKey &k : this->keys_)
    n += k.kind == kind ? 1 : 0;
  return n;
}

// Format 3: u8 version, u8 count, then for each key: u8 slot, id, secret, owner. The record keeps
// the slot: it is the phone's place in the relay roster, and its push preferences use it.
size_t Access::serialize(uint8_t *out, size_t cap) const {
  if (cap < SERIALIZED_MAX)
    return 0;
  size_t n = 2;
  uint8_t count = 0;
  for (size_t i = 0; i < APP_KEYS; i++) {
    const WifiKey &k = this->keys_[i];
    if (k.kind != KeyKind::APP)
      continue;
    out[n++] = uint8_t(i);
    memcpy(out + n, k.id, KEY_ID_SIZE);
    n += KEY_ID_SIZE;
    memcpy(out + n, k.secret, KEY_SECRET_SIZE);
    n += KEY_SECRET_SIZE;
    memcpy(out + n, k.owner, 6);
    n += 6;
    count++;
  }
  out[0] = 3;
  out[1] = count;
  return n;
}

namespace {
// One app key into its slot; a damaged or repeated slot is skipped.
void load_entry(WifiKey *keys, size_t at, const uint8_t *p) {
  if (at >= Access::APP_KEYS || keys[at].kind != KeyKind::FREE)
    return;
  WifiKey &k = keys[at];
  k.kind = KeyKind::APP;
  memcpy(k.id, p, KEY_ID_SIZE);
  memcpy(k.secret, p + KEY_ID_SIZE, KEY_SECRET_SIZE);
  memcpy(k.owner, p + KEY_ID_SIZE + KEY_SECRET_SIZE, 6);
}
}  // namespace

bool Access::deserialize(const uint8_t *in, size_t len) {
  if (len < 2 || in[0] != 3 || in[1] > APP_KEYS || len < 2 + in[1] * ENTRY_SIZE)
    return false;
  for (WifiKey &k : this->keys_)
    k = WifiKey{};
  const uint8_t *p = in + 2;
  for (uint8_t i = 0; i < in[1]; i++, p += ENTRY_SIZE)
    load_entry(this->keys_, p[0], p + 1);
  this->dirty_ = false;
  return true;
}

// Formats 1 and 2: u8 version, u8 count, then for each key: u8 kind (bits 0-3) and, in format 2,
// slot (bits 4-7), then id, secret, owner, u32 use counter. Format 1 packs the keys of each kind
// from the start of their part of the table. Kind 1 is a phone app's key. Kind 2 is a browser's
// key, and the board drops it.
bool Access::deserialize_old(const uint8_t *in, size_t len) {
  const uint8_t version = len >= 2 ? in[0] : 0;
  if ((version != 1 && version != 2) || in[1] > OLD_SLOTS || len < 2 + in[1] * OLD_ENTRY_SIZE)
    return false;
  for (WifiKey &k : this->keys_)
    k = WifiKey{};
  size_t next_app = 0;
  const uint8_t *p = in + 2;
  for (uint8_t i = 0; i < in[1]; i++, p += OLD_ENTRY_SIZE) {
    if (KeyKind(p[0] & 0x0F) != KeyKind::APP)
      continue;
    load_entry(this->keys_, version == 2 ? size_t(p[0] >> 4) : next_app++, p + 1);
  }
  this->dirty_ = true;
  return true;
}

}  // namespace flamekeeper
}  // namespace esphome
