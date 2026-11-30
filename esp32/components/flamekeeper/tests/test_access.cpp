// The phone apps' Wi-Fi keys and their record in flash (PROTOCOL.md).
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

#include "../access.h"
#include "fake_heater.h"

static uint8_t g_byte = 0;
static void counter_rng(uint8_t *out, size_t len) {
  for (size_t i = 0; i < len; i++)
    out[i] = ++g_byte;
}

static void test_app_keys() {
  fk::Access a(counter_rng);
  const uint8_t phone1[6] = {1, 1, 1, 1, 1, 1}, phone2[6] = {2, 2, 2, 2, 2, 2};
  const fk::WifiKey *k1 = a.issue_app_key(phone1);
  CHECK(k1 != nullptr && k1->kind == fk::KeyKind::APP);
  uint8_t id1[16];
  std::memcpy(id1, k1->id, 16);
  CHECK(a.dirty());
  // The same phone again: the table replaces its key and does not add one.
  const fk::WifiKey *k1b = a.issue_app_key(phone1);
  CHECK(std::memcmp(k1b->id, id1, 16) != 0);
  CHECK(a.find_key(id1) == nullptr);
  CHECK_EQ(a.count(fk::KeyKind::APP), 1);
  a.issue_app_key(phone2);
  CHECK_EQ(a.count(fk::KeyKind::APP), 2);
  // A full table refuses a new key. The table never drops an app key.
  for (uint8_t i = 3; i < 10; i++) {
    const uint8_t phone[6] = {i, i, i, i, i, i};
    const fk::WifiKey *k = a.issue_app_key(phone);
    CHECK((i <= 8) == (k != nullptr));
  }
  CHECK_EQ(a.count(fk::KeyKind::APP), 8);
  CHECK_EQ(a.revoke_owner(phone2), 1);
  CHECK_EQ(a.count(fk::KeyKind::APP), 7);
  // Keys of phones that have no bond make room. Only those keys go.
  const uint8_t phone9[6] = {9, 9, 9, 9, 9, 9};
  a.issue_app_key(phone2);
  CHECK(a.issue_app_key(phone9) == nullptr);
  CHECK_EQ(a.revoke_unbonded([](const uint8_t o[6]) { return o[0] != 3 && o[0] != 5; }), 2);
  CHECK_EQ(a.count(fk::KeyKind::APP), 6);
  CHECK(a.app_slot_of_owner(phone1) >= 0 && a.app_slot_of_owner(phone2) >= 0);
  CHECK(a.issue_app_key(phone9) != nullptr);
  CHECK_EQ(a.revoke_unbonded([](const uint8_t *) { return true; }), 0);
  // A key lookup writes nothing (the ids go unencrypted).
  a.clean();
  CHECK(a.find_key(a.app_key(0)->id) != nullptr);
  CHECK(!a.dirty());
}

static void test_persistence() {
  fk::Access a(counter_rng);
  const uint8_t phone[6] = {7, 7, 7, 7, 7, 7};
  const fk::WifiKey *app = a.issue_app_key(phone);
  uint8_t app_id[16], app_secret[32];
  std::memcpy(app_id, app->id, 16);
  std::memcpy(app_secret, app->secret, 32);

  uint8_t buf[fk::Access::SERIALIZED_MAX];
  size_t n = a.serialize(buf, sizeof(buf));
  CHECK_EQ(n, 2 + fk::Access::ENTRY_SIZE);
  fk::Access b(counter_rng);
  CHECK(b.deserialize(buf, n));
  const fk::WifiKey *back = b.find_key(app_id);
  CHECK(back != nullptr && back->kind == fk::KeyKind::APP);
  CHECK(back != nullptr && std::memcmp(back->secret, app_secret, 32) == 0);
  CHECK(back != nullptr && std::memcmp(back->owner, phone, 6) == 0);
  CHECK(!b.dirty());
  // deserialize refuses damaged data and an older format. deserialize_old reads the older format.
  CHECK(!b.deserialize(buf, n - 1));
  CHECK(!b.deserialize(buf, 1));
  buf[0] = 2;
  CHECK(!b.deserialize(buf, n));
  // Factory reset
  b.clear();
  CHECK_EQ(b.count(fk::KeyKind::APP), 0);
}

// Phone keys keep their slots over a restart. The slot is the phone's place in the relay roster,
// and the phone's push preferences use it.
static void test_slots_kept() {
  fk::Access a(counter_rng);
  const uint8_t p0[6] = {1, 1, 1, 1, 1, 1}, p1[6] = {2, 2, 2, 2, 2, 2}, p2[6] = {3, 3, 3, 3, 3, 3};
  const fk::WifiKey *k0 = a.issue_app_key(p0);
  a.issue_app_key(p1);
  a.issue_app_key(p2);
  uint8_t id1[16], id2[16];
  std::memcpy(id1, a.app_key(1)->id, 16);
  std::memcpy(id2, a.app_key(2)->id, 16);
  CHECK(a.revoke(k0->id));  // remove the first phone: slot 0 becomes free
  uint8_t buf[fk::Access::SERIALIZED_MAX];
  size_t n = a.serialize(buf, sizeof(buf));
  fk::Access b(counter_rng);
  CHECK(b.deserialize(buf, n));
  CHECK(b.app_key(0) == nullptr);
  CHECK(b.app_key(1) != nullptr && std::memcmp(b.app_key(1)->id, id1, 16) == 0);
  CHECK(b.app_key(2) != nullptr && std::memcmp(b.app_key(2)->id, id2, 16) == 0);
  // A new phone takes the free slot 0.
  const uint8_t p3[6] = {4, 4, 4, 4, 4, 4};
  CHECK(b.issue_app_key(p3) == b.app_key(0));
}

// The older record format, written by hand: OLD_SERIALIZED_SIZE bytes, 16 slots (8 phone apps,
// then 8 browsers). Each key is u8 kind | slot << 4 (format 2; format 1 has no slot), id, secret,
// owner, u32 use counter. The phones keep their keys and slots. The board drops browser keys.
static std::vector<uint8_t> old_record(uint8_t version, const std::vector<std::pair<uint8_t, uint8_t>> &keys) {
  std::vector<uint8_t> r(fk::Access::OLD_SERIALIZED_SIZE, 0);
  CHECK_EQ(r.size(), 946);  // 2 + 16 * 59, the size of the older record
  r[0] = version;
  r[1] = uint8_t(keys.size());
  size_t at = 2;
  for (const auto &k : keys) {  // (kind, slot); the id, secret and owner bytes come from the slot
    r[at] = uint8_t(k.first | (version == 2 ? k.second << 4 : 0));
    for (size_t i = 0; i < 16 + 32 + 6; i++)
      r[at + 1 + i] = uint8_t(k.second * 16 + i);
    r[at + 55] = 7;  // the use counter, not kept
    at += 59;
  }
  return r;
}

static bool is_old_key(const fk::WifiKey *k, uint8_t slot) {
  if (k == nullptr || k->kind != fk::KeyKind::APP)
    return false;
  for (size_t i = 0; i < 16 + 32 + 6; i++) {
    const uint8_t want = uint8_t(slot * 16 + i);
    const uint8_t got = i < 16 ? k->id[i] : i < 48 ? k->secret[i - 16] : k->owner[i - 48];
    if (got != want)
      return false;
  }
  return true;
}

static void test_old_format() {
  // Format 2: phones in slots 1 and 3, and browsers in slots 8 and 9 (the board drops them). Also a
  // phone key with a damaged slot (9) and a key that repeats slot 1 (the board skips them).
  std::vector<uint8_t> r = old_record(2, {{1, 1}, {2, 8}, {1, 3}, {2, 9}, {1, 9}, {1, 1}});
  r[2 + 5 * 59 + 1] ^= 0xFF;  // the repeat differs from the first slot-1 key
  fk::Access a(counter_rng);
  CHECK(!a.deserialize(r.data(), r.size()));  // not the current format
  CHECK(a.deserialize_old(r.data(), r.size()));
  CHECK_EQ(a.count(fk::KeyKind::APP), 2);
  CHECK(is_old_key(a.app_key(1), 1));
  CHECK(is_old_key(a.app_key(3), 3));
  CHECK(a.app_key(0) == nullptr && a.app_key(2) == nullptr);
  CHECK(a.dirty());  // the board then saves it in the current format
  // The saved record loads back the same.
  uint8_t buf[fk::Access::SERIALIZED_MAX];
  size_t n = a.serialize(buf, sizeof(buf));
  CHECK_EQ(n, 2 + 2 * fk::Access::ENTRY_SIZE);
  fk::Access b(counter_rng);
  CHECK(b.deserialize(buf, n));
  CHECK(is_old_key(b.app_key(1), 1) && is_old_key(b.app_key(3), 3));
  CHECK(!b.deserialize_old(buf, n));  // deserialize_old refuses the current format

  // Format 1: phone keys packed from slot 0, browsers after them.
  std::vector<uint8_t> r1 = old_record(1, {{2, 0}, {1, 0}, {1, 1}});
  fk::Access c(counter_rng);
  CHECK(c.deserialize_old(r1.data(), r1.size()));
  CHECK_EQ(c.count(fk::KeyKind::APP), 2);
  CHECK(is_old_key(c.app_key(0), 0) && is_old_key(c.app_key(1), 1));

  // An empty old record loads as no keys; a damaged one is refused.
  std::vector<uint8_t> none = old_record(2, {});
  CHECK(c.deserialize_old(none.data(), none.size()));
  CHECK_EQ(c.count(fk::KeyKind::APP), 0);
  r[1] = 17;
  CHECK(!c.deserialize_old(r.data(), r.size()));
  r[1] = 6;
  CHECK(!c.deserialize_old(r.data(), 2 + 5 * 59));
  r[0] = 3;
  CHECK(!c.deserialize_old(r.data(), r.size()));
}

static void test_equal_ct() {
  const uint8_t a[] = {1, 2, 3}, b[] = {1, 2, 4};
  CHECK(fk::equal_ct(a, 3, a, 3));
  CHECK(!fk::equal_ct(a, 3, b, 3));
  CHECK(!fk::equal_ct(a, 3, a, 2));
  CHECK(fk::equal_ct(a, 0, b, 0));
}

int main() {
  test_app_keys();
  test_persistence();
  test_slots_kept();
  test_old_format();
  test_equal_ct();
  return report("access");
}
