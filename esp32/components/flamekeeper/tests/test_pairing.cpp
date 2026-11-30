// Pairing rate limit and passkey.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../pairing.h"
#include "fake_heater.h"

// The limits: 2 s between attempts; three free failures, then 10 s doubling to 5 minutes.
static void test_limiter() {
  fk::PairingLimiter l;
  CHECK_EQ(l.delay_after(1), 2000);
  CHECK_EQ(l.delay_after(3), 2000);
  CHECK_EQ(l.delay_after(4), 10000);
  CHECK_EQ(l.delay_after(5), 20000);
  CHECK_EQ(l.delay_after(8), 160000);
  CHECK_EQ(l.delay_after(9), 300000);
  CHECK_EQ(l.delay_after(255), 300000);

  uint32_t t = 1000;
  CHECK_EQ(l.wait_ms(t), 0);
  CHECK(l.accept(t));
  CHECK(!l.accept(t + 1999));  // a second phone, or a second attempt, waits
  CHECK_EQ(l.wait_ms(t + 1500), 500);
  CHECK_EQ(l.locked_ms(t + 1500), 0);  // the gap is not a lock
  CHECK(l.accept(t + 2000));
  // Three wrong PINs cost 2 s each.
  for (int i = 0; i < 3; i++) {
    t += 5000;
    CHECK(l.accept(t));
    l.failed(t + 100);
    CHECK_EQ(l.locked_ms(t + 100), 0);
    CHECK_EQ(l.wait_ms(t + 100), 2000);
  }
  // The fourth: 10 s, and locked_ms reports a lock. The fifth: 20 s.
  t += 5000;
  CHECK(l.accept(t));
  l.failed(t);
  CHECK_EQ(l.failures(t), 4);
  CHECK_EQ(l.locked_ms(t + 1), 9999);
  CHECK(!l.accept(t + 9999));
  CHECK(l.accept(t + 10000));
  l.failed(t + 10000);
  CHECK_EQ(l.wait_ms(t + 10000), 20000);
  // A good pairing clears the count: the next failure is free again.
  CHECK(l.accept(t + 30000));
  l.paired();
  CHECK_EQ(l.failures(t + 30000), 0);
  CHECK(l.accept(t + 32000));
  l.failed(t + 32000);
  CHECK_EQ(l.locked_ms(t + 32000), 0);
  CHECK_EQ(l.wait_ms(t + 32000), 2000);
  // The limiter works across the millis() wrap.
  fk::PairingLimiter w;
  uint32_t u = UINT32_MAX - 500;
  CHECK(w.accept(u));
  CHECK(!w.accept(u + 1000));
  CHECK(w.accept(u + 2000));
}

// An hour without a failure clears the count. The cap holds for any number of failures.
static void test_quiet_hour() {
  fk::PairingLimiter l;
  uint32_t t = 0;
  for (int i = 0; i < 12; i++) {
    t += l.wait_ms(t);
    CHECK(l.accept(t));
    l.failed(t);
  }
  CHECK_EQ(l.failures(t), 12);
  CHECK_EQ(l.locked_ms(t), 300000);
  CHECK_EQ(l.failures(t + 3599999), 12);
  CHECK_EQ(l.failures(t + 3600000), 0);
  CHECK_EQ(l.locked_ms(t + 3600000), 0);
  CHECK(l.accept(t + 3600000));
  l.failed(t + 3600000);
  CHECK_EQ(l.failures(t + 3600000), 1);
  CHECK_EQ(l.wait_ms(t + 3600000), 2000);
}

// Which stored bonds a forget removes: by the bond's own address or its identity, each once.
static void test_bonds_of() {
  const std::vector<fk::BondAddrs> list = {
      {{0x65, 0xB7, 0x71, 0x64, 0x7D, 0x0C}, {0x38, 0x9C, 0xB2, 0x3B, 0xB1, 0x51}},
      {{0x67, 0x72, 0x3E, 0x5B, 0x37, 0x9F}, {0x00, 0xB8, 0xB6, 0x48, 0xD6, 0x27}},
      {{0x4B, 0xC3, 0x6F, 0x6A, 0xE0, 0x46}, {0x38, 0x9C, 0xB2, 0x3B, 0xB1, 0x51}},  // same phone, paired again
      {{0x11, 0x22, 0x33, 0x44, 0x55, 0x66}, {0, 0, 0, 0, 0, 0}},                    // no identity key
  };
  const uint8_t by_addr[6] = {0x67, 0x72, 0x3E, 0x5B, 0x37, 0x9F};
  const uint8_t identity[6] = {0x38, 0x9C, 0xB2, 0x3B, 0xB1, 0x51};
  const uint8_t unknown[6] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
  const uint8_t zero[6] = {};
  auto got = fk::bonds_of(list, {by_addr});
  CHECK(got.size() == 1 && got[0] == 1);
  got = fk::bonds_of(list, {identity});  // every bond of that phone
  CHECK(got.size() == 2 && got[0] == 0 && got[1] == 2);
  got = fk::bonds_of(list, {list[0].addr, list[0].addr, identity});  // each once
  CHECK(got.size() == 2);
  CHECK(fk::bonds_of(list, {unknown}).empty());
  CHECK(fk::bonds_of(list, {zero, nullptr}).empty());  // a zero address never matches a missing identity
  got = fk::bonds_of(list, {list[3].addr});
  CHECK(got.size() == 1 && got[0] == 3);
}

// The phone that connected longest ago is the one a full table drops.
static void test_recency() {
  using A = fk::BondAddrs;
  auto addr = [](uint8_t x) {
    A a{};
    for (int i = 0; i < 6; i++)
      a.addr[i] = uint8_t(x + i);
    return a;
  };
  std::vector<A> bonds = {addr(10), addr(20), addr(30), addr(40)};
  fk::BondRecency r;
  // Nothing known: the first bond in the stack's list is "oldest".
  CHECK_EQ(r.oldest(bonds, nullptr), 0);
  CHECK(r.touch(bonds[0].addr));
  CHECK(!r.touch(bonds[0].addr));  // already the most recent: nothing to save
  CHECK(r.touch(bonds[2].addr));
  CHECK(r.touch(bonds[1].addr));
  // The order is 20, 30, 10. 40 did not connect after the list started, so it goes first.
  CHECK_EQ(r.oldest(bonds, nullptr), 3);
  CHECK(r.touch(bonds[3].addr));  // 40, 20, 30, 10
  CHECK_EQ(r.oldest(bonds, nullptr), 0);
  CHECK_EQ(r.oldest(bonds, bonds[0].addr), 2);  // oldest() never picks the phone that just paired
  CHECK(r.touch(bonds[0].addr));                 // 10, 40, 20, 30
  CHECK_EQ(r.oldest(bonds, nullptr), 2);
  // A forgotten bond leaves the list. A full list drops its last entry.
  CHECK(r.forget(bonds[2].addr));
  CHECK(!r.forget(bonds[2].addr));
  CHECK_EQ(r.size(), 3);
  fk::BondRecency big;
  for (uint8_t i = 0; i < 20; i++)
    big.touch(addr(uint8_t(i * 7)).addr);
  CHECK_EQ(big.size(), fk::BondRecency::MAX);
  std::vector<A> two = {addr(0), addr(19 * 7)};
  CHECK_EQ(big.oldest(two, nullptr), 0);  // this bond left the full list: unknown, so oldest
  // The list stays over restarts.
  uint8_t buf[fk::BondRecency::SERIALIZED_MAX];
  size_t n = r.serialize(buf, sizeof(buf));
  CHECK_EQ(n, 1 + 3 * 6);
  fk::BondRecency back;
  CHECK(back.deserialize(buf, n));
  CHECK_EQ(back.oldest(bonds, nullptr), r.oldest(bonds, nullptr));
  CHECK(!back.deserialize(buf, n - 1));
  buf[0] = 17;
  CHECK(!back.deserialize(buf, sizeof(buf)));
}

static void test_passkey() {
  char s[7];
  fk::format_passkey(42, s);
  CHECK(std::strcmp(s, "000042") == 0);
  fk::format_passkey(999999, s);
  CHECK(std::strcmp(s, "999999") == 0);
  CHECK(fk::passkey_valid(0));
  CHECK(fk::passkey_valid(999999));
  CHECK(!fk::passkey_valid(1000000));

  // The function rejects the top of the 32-bit range (that part favours low passkeys).
  std::vector<uint32_t> seq = {UINT32_MAX, 4294000000u, 4293999999u};
  size_t i = 0;
  uint32_t k = fk::passkey_from_random([&] { return seq[i++]; });
  CHECK_EQ(i, 3);
  CHECK_EQ(k, 999999);
  // Spread: a simple LCG gives every leading digit.
  uint32_t x = 12345;
  int digit[10] = {};
  for (int n = 0; n < 10000; n++) {
    uint32_t key = fk::passkey_from_random([&] { return x = x * 1664525u + 1013904223u; });
    CHECK(fk::passkey_valid(key));
    digit[key / 100000]++;
  }
  for (int d = 0; d < 10; d++)
    CHECK(digit[d] > 800 && digit[d] < 1200);
}

static void test_label_pin() {
  // Rejection: the first counter's value is in the top of the range, the second is not.
  std::vector<uint8_t> counters;
  fk::PinHmac hmac = [&](const uint8_t *msg, size_t len, uint8_t out[32]) {
    CHECK_EQ(len, 8);
    CHECK(std::memcmp(msg, "fk1 pin", 7) == 0);
    counters.push_back(msg[7]);
    std::memset(out, 0, 32);
    if (msg[7] == 0) {
      out[0] = out[1] = out[2] = out[3] = 0xFF;  // 4294967295: rejected
    } else {
      uint32_t v = 4293999999u;  // the last accepted value: 999999
      out[0] = uint8_t(v >> 24), out[1] = uint8_t(v >> 16), out[2] = uint8_t(v >> 8), out[3] = uint8_t(v);
    }
    return true;
  };
  uint32_t pin = 0;
  CHECK(fk::label_pin(hmac, &pin));
  CHECK_EQ(pin, 999999);
  CHECK(counters.size() == 2 && counters[0] == 0 && counters[1] == 1);
  // An HMAC peripheral that fails gives no PIN.
  CHECK(!fk::label_pin([](const uint8_t *, size_t, uint8_t *) { return false; }, &pin));
  // Deterministic: the same key gives the same PIN.
  uint32_t a = 0, b = 0;
  fk::PinHmac h2 = [](const uint8_t *msg, size_t, uint8_t out[32]) {
    for (int i = 0; i < 32; i++)
      out[i] = uint8_t(msg[7] * 31 + i * 7 + 5);
    return true;
  };
  CHECK(fk::label_pin(h2, &a) && fk::label_pin(h2, &b) && a == b && fk::passkey_valid(a));
}

int main() {
  test_limiter();
  test_quiet_hour();
  test_bonds_of();
  test_recency();
  test_label_pin();
  test_passkey();
  return report("pairing");
}
