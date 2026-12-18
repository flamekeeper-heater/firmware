// Remote support access (PROTOCOL.md): the code, the key, the countdown over restarts, and the
// drop of a support session at the end.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "check.h"
#include "../crypto.h"
#include "../relay.h"
#include "../relay_client.h"
#include "../support.h"

namespace fk = esphome::flamekeeper;
using fk::SupportAccess;

static uint32_t g_x = 7;
static void rng(uint8_t *out, size_t n) {
  for (size_t i = 0; i < n; i++) {
    g_x = g_x * 1103515245u + 12345u;
    out[i] = uint8_t(g_x >> 16);
  }
}

static const uint32_t H = 3600u;  // seconds in an hour
static const uint8_t PHONE[6] = {1, 2, 3, 4, 5, 6};

// The code: 56 characters in groups of 4, read back as a person may type it; a typo fails its check.
static void test_code() {
  uint8_t id[16], seed[16];
  for (int i = 0; i < 16; i++)
    id[i] = uint8_t(i), seed[i] = uint8_t(0xA0 + i);
  char text[SupportAccess::CODE_TEXT + 1];
  CHECK(SupportAccess::encode_code(id, seed, text));
  CHECK_EQ(std::strlen(text), 69);
  CHECK(text[4] == '-' && text[64] == '-');
  uint8_t id2[16], seed2[16];
  CHECK(SupportAccess::decode_code(text, id2, seed2) && std::memcmp(id, id2, 16) == 0 &&
        std::memcmp(seed, seed2, 16) == 0);
  // Lower case, spaces for dashes, O for 0 and l for 1.
  std::string typed;
  for (char ch : std::string(text)) {
    char t = ch == '-' ? ' ' : char(ch >= 'A' && ch <= 'Z' ? ch - 'A' + 'a' : ch);
    typed += t == '0' ? 'O' : t == '1' ? 'l' : t;
  }
  CHECK(SupportAccess::decode_code(typed.c_str(), id2, seed2) && std::memcmp(seed, seed2, 16) == 0);
  std::string typo = text;
  typo[10] = typo[10] == 'A' ? 'B' : 'A';
  CHECK(!SupportAccess::decode_code(typo.c_str(), id2, seed2));
  CHECK(!SupportAccess::decode_code(std::string(text).substr(0, 60).c_str(), id2, seed2));
  CHECK(!SupportAccess::decode_code((std::string(text) + "0").c_str(), id2, seed2));
}

// On: a key in a free slot that the code gives (the support tool derives the same key). One at a
// time, 24 or 168 hours only, and no room when 8 phones have keys.
static void test_turn_on() {
  fk::Access access(rng);
  SupportAccess s(access, rng);
  CHECK(s.turn_on(12, 0, 0).result == fk::Result::OUT_OF_RANGE && !s.on());
  access.issue_app_key(PHONE);
  CHECK(s.turn_on(24, 0, 0).accepted() && s.on() && s.left_s() == 24 * H && s.dirty());
  CHECK(s.turn_on(168, 0, 0).result == fk::Result::BUSY && s.hours() == 24);
  CHECK_EQ(access.support_slot(), 1);
  CHECK(access.app_key(1) == nullptr && access.relay_key(1) != nullptr);  // not a phone key
  CHECK_EQ(access.count(fk::KeyKind::APP), 1);
  const uint8_t board_id[16] = {9, 9, 9};
  char text[SupportAccess::CODE_TEXT + 1];
  CHECK(s.code(board_id, text));
  uint8_t id[16], seed[16], kid[16], secret[32];
  CHECK(SupportAccess::decode_code(text, id, seed) && std::memcmp(id, board_id, 16) == 0);
  CHECK(SupportAccess::derive(seed, kid, secret));
  const fk::WifiKey *k = access.find_key(kid);
  CHECK(k != nullptr && k->kind == fk::KeyKind::SUPPORT && std::memcmp(k->secret, secret, 32) == 0);
  CHECK(access.is_support(kid));
  // The key table's record never holds it.
  uint8_t rec[fk::Access::SERIALIZED_MAX];
  CHECK_EQ(access.serialize(rec, sizeof(rec)), 2 + fk::Access::ENTRY_SIZE);
  // Off deletes it at once; off again changes nothing.
  CHECK(s.turn_off() && !s.on() && access.support_slot() < 0 && access.find_key(kid) == nullptr);
  CHECK(!s.turn_off());
  CHECK(!s.code(board_id, text));
  // Eight phones: no room.
  for (uint8_t i = 0; i < 8; i++) {
    const uint8_t p[6] = {i, 0, 0, 0, 0, 1};
    access.issue_app_key(p);
  }
  CHECK(s.turn_on(24, 0, 0).result == fk::Result::TABLE_FULL && !s.on());
}

// The countdown: the time over ends it and deletes the key, once.
static void test_time_over() {
  fk::Access access(rng);
  SupportAccess s(access, rng);
  uint32_t now = 5000;
  CHECK(s.turn_on(24, 0, now).accepted());
  for (int i = 0; i < 23; i++)
    CHECK(s.loop(now += H * 1000u, 0) == 0);
  CHECK(s.on() && s.left_s() == H);
  CHECK(s.loop(now += H * 1000u - 1, 0) == 0);
  CHECK(s.loop(now += 1, 0) == uint8_t(SupportAccess::End::TIME_OVER));
  CHECK(!s.on() && access.support_slot() < 0);
  CHECK(s.loop(now += 1000, 0) == 0);
  // A key table cleared under it (factory reset): it ends as turned off.
  CHECK(s.turn_on(168, 0, now).accepted());
  access.clear();
  CHECK(s.loop(now += 10, 0) == uint8_t(SupportAccess::End::TURNED_OFF) && !s.on());
}

// Over a restart: the saved time is below the true time left, so a restart never gives time back,
// and the board writes once in SAVE_STEP_S. The same seed, so the same code after the restart.
static void test_restart() {
  fk::Access access(rng);
  SupportAccess s(access, rng);
  uint32_t now = 0;
  CHECK(s.turn_on(24, 0, now).accepted());
  CHECK_EQ(s.saved().left_s, 24 * H - SupportAccess::SAVE_STEP_S);
  s.clean();
  int writes = 0;
  for (int i = 0; i < 6 * 60; i++) {  // 6 hours, a pass each minute
    s.loop(now += 60000, 0);
    if (s.dirty()) {
      writes++;
      s.clean();
    }
    CHECK(s.saved().left_s <= s.left_s());
  }
  CHECK_EQ(writes, 36);  // one each 10 minutes
  const uint32_t left = s.left_s();
  const SupportAccess::Saved rec = s.saved();
  const uint8_t board_id[16] = {1};
  char before[SupportAccess::CODE_TEXT + 1], after[SupportAccess::CODE_TEXT + 1];
  s.code(board_id, before);

  // The power cut: a new board, its phone keys loaded from flash, then the support record.
  fk::Access access2(rng);
  SupportAccess s2(access2, rng);
  s2.load(rec, 77);
  CHECK(s2.on() && s2.left_s() <= left && s2.left_s() + SupportAccess::SAVE_STEP_S >= left);
  CHECK(access2.support_slot() >= 0 && s2.code(board_id, after) && std::strcmp(before, after) == 0);
  CHECK(s2.loop(78, 0) == 0);
  // A bad record: off.
  SupportAccess::Saved bad = rec;
  bad.check ^= 1;
  fk::Access access3(rng);
  SupportAccess s3(access3, rng);
  s3.load(bad, 0);
  CHECK(!s3.on() && access3.support_slot() < 0);
  // A record with no time left (the last save before the end): it ends at the first pass.
  SupportAccess::Saved last = rec;
  last.left_s = 0;
  fk::Access access4(rng);
  SupportAccess s4(access4, rng);
  s4.load(last, 0);
  CHECK(s4.loop(1, 0) == uint8_t(SupportAccess::End::TIME_OVER) && access4.support_slot() < 0);
}

// A trusted clock counts the time that the board was off, and never adds time: a clock set back
// leaves the countdown as it is. A clock that was not trusted at the start gives the end when it is.
static void test_clock() {
  const uint32_t T0 = 1800000000u;
  fk::Access access(rng);
  SupportAccess s(access, rng);
  CHECK(s.turn_on(24, T0, 0).accepted() && s.end_utc() == T0 + 24 * H);
  s.loop(60000, T0 + 60);
  // Off for 5 hours: after the restart the clock says 5 hours went by.
  fk::Access a2(rng);
  SupportAccess s2(a2, rng);
  s2.load(s.saved(), 0);
  CHECK(s2.left_s() > 23 * H);
  CHECK(s2.loop(1000, T0 + 5 * H) == 0 && s2.left_s() == 19 * H);
  // The clock goes back 3 hours: no time added.
  CHECK(s2.loop(2000, T0 + 2 * H) == 0 && s2.left_s() <= 19 * H);
  // The clock passes the end: over.
  CHECK(s2.loop(3000, T0 + 24 * H) == uint8_t(SupportAccess::End::TIME_OVER));
  // Not trusted at the start: the end comes with the first trusted time.
  fk::Access a3(rng);
  SupportAccess s3(a3, rng);
  CHECK(s3.turn_on(168, 0, 0).accepted() && s3.end_utc() == 0);
  s3.clean();
  s3.loop(H * 1000u, 0);
  s3.loop(H * 1000u + 1, T0);
  CHECK(s3.end_utc() == T0 + 167 * H && s3.dirty());
}

// The end drops an open support session: the roster leaves the key out and the relay channel
// closes with 4100, as for a removed phone key.
static void test_drop() {
  fk::Access access(rng);
  fk::RelayClient rc(access, rng);
  std::vector<std::vector<uint8_t>> sent;
  std::vector<std::string> events;
  rc.set_io({[](const char *, const char *) {}, []() {},
             [&](const uint8_t *d, size_t n) {
               sent.emplace_back(d, d + n);
               return true;
             },
             []() {}});
  rc.set_channels({[&](uint8_t ch, int slot) { events.push_back("open " + std::to_string(ch) + " " + std::to_string(slot)); },
                   [&](uint8_t ch, uint16_t code) { events.push_back("close " + std::to_string(ch) + " " + std::to_string(code)); },
                   [](uint8_t, const uint8_t *, size_t) {}});
  CHECK(rc.set(true, nullptr, 0));
  uint32_t now = 1000;
  rc.loop(now, true);
  rc.connected(now);
  std::vector<uint8_t> c = {0, 1};
  c.resize(34, 0x01);
  rc.message(c.data(), c.size(), now);
  SupportAccess s(access, rng);
  CHECK(s.turn_on(24, 0, now).accepted());
  rc.loop(now += 10, true);
  CHECK(sent.back().size() == 2 + 33 && sent.back()[2] == 0);  // the roster: the support key in slot 0
  const std::vector<uint8_t> open = {0, 4, 1, 0};
  rc.message(open.data(), open.size(), now);
  CHECK(events.back() == "open 1 0" && rc.open_channels() == 1);
  s.turn_off();
  rc.loop(now += 10, true);
  CHECK(sent.back().size() == 2 && events.back() == "close 1 4100" && rc.open_channels() == 0);
}

int main() {
  test_code();
  test_turn_on();
  test_time_over();
  test_restart();
  test_clock();
  test_drop();
  return report("support");
}
