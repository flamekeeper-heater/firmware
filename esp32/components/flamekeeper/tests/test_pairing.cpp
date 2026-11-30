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
  CHECK(l.accept(t, 0, 8));
  CHECK(!l.accept(t + 1999, 0, 8));  // a second phone, or a second attempt, waits
  CHECK_EQ(l.wait_ms(t + 1500), 500);
  CHECK_EQ(l.locked_ms(t + 1500), 0);  // the gap is not a lock
  CHECK(l.accept(t + 2000, 0, 8));
  CHECK(!l.accept(t + 9000, 8, 8));  // table full
  // Three wrong PINs cost 2 s each.
  for (int i = 0; i < 3; i++) {
    t += 5000;
    CHECK(l.accept(t, 0, 8));
    l.failed(t + 100);
    CHECK_EQ(l.locked_ms(t + 100), 0);
    CHECK_EQ(l.wait_ms(t + 100), 2000);
  }
  // The fourth: 10 s, and locked_ms reports a lock. The fifth: 20 s.
  t += 5000;
  CHECK(l.accept(t, 0, 8));
  l.failed(t);
  CHECK_EQ(l.failures(t), 4);
  CHECK_EQ(l.locked_ms(t + 1), 9999);
  CHECK(!l.accept(t + 9999, 0, 8));
  CHECK(l.accept(t + 10000, 0, 8));
  l.failed(t + 10000);
  CHECK_EQ(l.wait_ms(t + 10000), 20000);
  // A good pairing clears the count: the next failure is free again.
  CHECK(l.accept(t + 30000, 0, 8));
  l.paired();
  CHECK_EQ(l.failures(t + 30000), 0);
  CHECK(l.accept(t + 32000, 0, 8));
  l.failed(t + 32000);
  CHECK_EQ(l.locked_ms(t + 32000), 0);
  CHECK_EQ(l.wait_ms(t + 32000), 2000);
  // The limiter works across the millis() wrap.
  fk::PairingLimiter w;
  uint32_t u = UINT32_MAX - 500;
  CHECK(w.accept(u, 0, 8));
  CHECK(!w.accept(u + 1000, 0, 8));
  CHECK(w.accept(u + 2000, 0, 8));
}

// An hour without a failure clears the count. The cap holds for any number of failures.
static void test_quiet_hour() {
  fk::PairingLimiter l;
  uint32_t t = 0;
  for (int i = 0; i < 12; i++) {
    t += l.wait_ms(t);
    CHECK(l.accept(t, 0, 8));
    l.failed(t);
  }
  CHECK_EQ(l.failures(t), 12);
  CHECK_EQ(l.locked_ms(t), 300000);
  CHECK_EQ(l.failures(t + 3599999), 12);
  CHECK_EQ(l.failures(t + 3600000), 0);
  CHECK_EQ(l.locked_ms(t + 3600000), 0);
  CHECK(l.accept(t + 3600000, 0, 8));
  l.failed(t + 3600000);
  CHECK_EQ(l.failures(t + 3600000), 1);
  CHECK_EQ(l.wait_ms(t + 3600000), 2000);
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
  test_label_pin();
  test_passkey();
  return report("pairing");
}
