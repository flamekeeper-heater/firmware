// The Wi-Fi sign-in and frames (PROTOCOL.md). The board side runs against an app-side client
// written from the protocol text. The tests cover key sign-in, encrypted frames, and the attacks
// that the design stops.
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

#include "../crypto.h"
#include "../wifi_session.h"
#include "fake_heater.h"

namespace w = fk::wire;
namespace cr = fk::crypto;
using Bytes = std::vector<uint8_t>;

static uint32_t g_x = 0x12345678;
static void test_rng(uint8_t *out, size_t len) {
  for (size_t i = 0; i < len; i++) {
    g_x = g_x * 1664525u + 1013904223u;
    out[i] = uint8_t(g_x >> 24);
  }
}

// The app's side, as an app would implement it.
struct Client {
  Bytes board_nonce;
  Bytes app_nonce = Bytes(16);
  uint8_t k_out[16]{}, k_in[16]{}, s_out[4]{}, s_in[4]{};
  uint64_t c_out = 0, c_in = 0;
  Bytes key_id, key_secret;
  int slot = -1;  // the key slot from the sign-in reply

  void hello(const Bytes &f) {
    CHECK(f.size() == 17 && f[0] == w::HELLO);
    board_nonce.assign(f.begin() + 1, f.end());
  }
  Bytes sign_in_key(const Bytes &id, const Bytes &secret) {
    test_rng(app_nonce.data(), 16);
    Bytes f = {w::SIGN_IN, 0};
    f.insert(f.end(), id.begin(), id.end());
    f.insert(f.end(), app_nonce.begin(), app_nonce.end());
    uint8_t mac[32];
    const uint8_t label[] = {'f', 'k', '1', ' ', 'a', 'p', 'p'};
    cr::hmac_sha256(secret.data(), 32, {{label, 7}, {board_nonce.data(), 16}, {app_nonce.data(), 16}}, mac);
    f.insert(f.end(), mac, mac + 32);
    key_id = id;
    key_secret = secret;
    return f;
  }
  bool signed_in(const Bytes &f) {
    if (f.size() != 35 || f[0] != w::SIGNED_IN || f[1] != 0)
      return false;
    slot = f[34];
    uint8_t mac[32];
    const uint8_t label[] = {'f', 'k', '1', ' ', 'b', 'o', 'a', 'r', 'd'};
    cr::hmac_sha256(key_secret.data(), 32, {{label, 9}, {board_nonce.data(), 16}, {app_nonce.data(), 16}}, mac);
    if (std::memcmp(mac, f.data() + 2, 32) != 0)
      return false;  // not the board that issued the key
    Bytes salt = board_nonce;
    salt.insert(salt.end(), app_nonce.begin(), app_nonce.end());
    uint8_t okm[40];
    cr::hkdf_sha256(salt.data(), 32, key_secret.data(), 32, "fk1 session", okm, 40);
    std::memcpy(k_out, okm, 16);
    std::memcpy(k_in, okm + 16, 16);
    std::memcpy(s_out, okm + 32, 4);
    std::memcpy(s_in, okm + 36, 4);
    c_out = c_in = 0;
    return true;
  }
  static void nonce(const uint8_t salt[4], uint64_t c, uint8_t out[12]) {
    std::memcpy(out, salt, 4);
    for (int i = 0; i < 8; i++)
      out[4 + i] = uint8_t(c >> (8 * i));
  }
  Bytes command(const Bytes &record, uint8_t type = w::COMMAND) {
    Bytes f(1 + record.size() + 16);
    f[0] = type;
    uint8_t n[12];
    nonce(s_out, c_out++, n);
    cr::gcm_seal(k_out, n, f.data(), 1, record.data(), record.size(), f.data() + 1);
    return f;
  }
  bool open(const Bytes &f, Bytes &record) {
    uint8_t n[12];
    nonce(s_in, c_in++, n);
    record.resize(f.size() - 17);
    return cr::gcm_open(k_in, n, f.data(), 1, f.data() + 1, f.size() - 1, record.data());
  }
};

struct Rig {
  fk::Access access{test_rng};
  fk::WifiSession board{access};
  std::deque<Bytes> to_app;
  fk::WifiSession::Send send = [this](const uint8_t *p, size_t n) { to_app.emplace_back(p, p + n); };
  uint8_t cmd[w::FRAME_MAX];
  size_t cmd_len = 0;

  Rig() { board.start(send); }
  explicit Rig(bool) {}  // the caller starts the session
  fk::WifiSession::Step feed(const Bytes &f) {
    return board.receive(f.data(), f.size(), send, cmd, &cmd_len, sizeof(cmd));
  }
  Bytes next() {
    if (to_app.empty())
      return {};
    Bytes f = to_app.front();
    to_app.pop_front();
    return f;
  }
};

// The sign-in deadline: 30 s from the open. An open can have a stamp a few ms after the clock of
// the loop pass (a relay channel that opens inside that pass). That session is new, so its time is
// not expired. The check must not underflow and close every relay phone.
static void test_sign_in_deadline() {
  CHECK(!w::sign_in_expired(1000, 1000));
  CHECK(!w::sign_in_expired(1000, 1005));  // stamped 5 ms "later"
  CHECK(!w::sign_in_expired(0xFFFFFFF0u, 0xFFFFFFF5u));
  CHECK(!w::sign_in_expired(1000 + 30000, 1000));
  CHECK(w::sign_in_expired(1000 + 30001, 1000));
  CHECK(w::sign_in_expired(20000, 0xFFFF0000u));   // 85.5 s, across the wrap
  CHECK(!w::sign_in_expired(20000, 0xFFFFFF00u));  // 20.3 s, across the wrap
}

// A relay channel: Hello first, only the phone key the relay matched.
static void test_relay_channel() {
  const uint8_t phone_a[6] = {1, 1, 1, 1, 1, 1}, phone_b[6] = {2, 2, 2, 2, 2, 2};
  {
    Rig r(true);
    const fk::WifiKey *a = r.access.issue_app_key(phone_a);
    const fk::WifiKey *b = r.access.issue_app_key(phone_b);
    CHECK(r.access.app_slot(a->id) == 0 && r.access.app_slot(b->id) == 1);
    CHECK(r.access.app_slot_of_owner(phone_b) == 1 && r.access.app_key(1) == b && r.access.app_key(2) == nullptr);
    Bytes ida(a->id, a->id + 16), sa(a->secret, a->secret + 32);
    r.board.start_relay(a->id, r.send);
    CHECK(r.board.relay());
    Client c;
    c.hello(r.next());  // Hello comes first: no Info in the clear
    CHECK(r.feed(c.sign_in_key(ida, sa)) == fk::WifiSession::Step::CONTINUE);
    CHECK(c.signed_in(r.next()) && r.board.signed_in());
    CHECK_EQ(c.slot, 0);  // the reply tells the phone its key slot
  }
  {
    // The second phone's key: slot 1, also over Wi-Fi.
    Rig r;
    r.access.issue_app_key(phone_a);
    const fk::WifiKey *b = r.access.issue_app_key(phone_b);
    Bytes idb(b->id, b->id + 16), sb(b->secret, b->secret + 32);
    Client c;
    c.hello(r.next());
    CHECK(r.feed(c.sign_in_key(idb, sb)) == fk::WifiSession::Step::CONTINUE);
    CHECK(c.signed_in(r.next()));
    CHECK_EQ(c.slot, 1);
  }
  {
    // Another phone's valid key on this slot's channel: refused like an unknown key.
    Rig r(true);
    const fk::WifiKey *a = r.access.issue_app_key(phone_a);
    const fk::WifiKey *b = r.access.issue_app_key(phone_b);
    Bytes idb(b->id, b->id + 16), sb(b->secret, b->secret + 32);
    r.board.start_relay(a->id, r.send);
    Client c;
    c.hello(r.next());
    CHECK(r.feed(c.sign_in_key(idb, sb)) == fk::WifiSession::Step::CLOSE);
    Bytes no = r.next();
    CHECK(no.size() == 2 && no[0] == w::SIGNED_IN && no[1] == uint8_t(fk::Result::KEY_UNKNOWN));
  }
  {
    // The support key: over the relay, as a phone key in its slot (the reply's slot 0xFF); refused
    // over the local network.
    Rig r;
    uint8_t sid[16], ssec[32];
    std::memset(sid, 0x5A, 16);
    std::memset(ssec, 0xA5, 32);
    CHECK(r.access.install_support(sid, ssec) == 0);
    Bytes id(sid, sid + 16), sec(ssec, ssec + 32);
    Client lan;
    lan.hello(r.next());
    CHECK(r.feed(lan.sign_in_key(id, sec)) == fk::WifiSession::Step::CLOSE);
    Bytes no = r.next();
    CHECK(no.size() == 2 && no[1] == uint8_t(fk::Result::KEY_UNKNOWN));
    Rig rr(true);
    CHECK(rr.access.install_support(sid, ssec) == 0);
    rr.board.start_relay(sid, rr.send);
    Client c;
    c.hello(rr.next());
    CHECK(rr.feed(c.sign_in_key(id, sec)) == fk::WifiSession::Step::CONTINUE);
    CHECK(c.signed_in(rr.next()) && rr.board.signed_in());
    CHECK_EQ(c.slot, 0xFF);
  }
  {
    // Any sign-in method but a key: closed.
    Rig r(true);
    const fk::WifiKey *a = r.access.issue_app_key(phone_a);
    r.board.start_relay(a->id, r.send);
    r.next();
    CHECK(r.feed(Bytes{w::SIGN_IN, 1, 0}) == fk::WifiSession::Step::CLOSE);
  }
}

static void test_key_sign_in() {
  Rig r;
  const uint8_t phone[6] = {1, 2, 3, 4, 5, 6};
  const fk::WifiKey *k = r.access.issue_app_key(phone);
  Bytes id(k->id, k->id + 16), secret(k->secret, k->secret + 32);

  Client c;
  c.hello(r.next());
  r.access.clean();
  CHECK(r.feed(c.sign_in_key(id, secret)) == fk::WifiSession::Step::CONTINUE);
  CHECK(c.signed_in(r.next()));
  CHECK(r.board.signed_in());
  CHECK(std::memcmp(r.board.key_id(), id.data(), 16) == 0);
  CHECK(!r.access.dirty());  // a sign-in writes nothing to flash

  // Commands in, records out, both encrypted.
  Bytes rec = {7, 0x05, 1};
  CHECK(r.feed(c.command(rec)) == fk::WifiSession::Step::COMMAND);
  CHECK_EQ(r.cmd_len, 3);
  CHECK(std::memcmp(r.cmd, rec.data(), 3) == 0);
  uint8_t state[17] = {1, 2, 3}, out[64];
  size_t n = r.board.seal(w::STATE, state, 17, out, sizeof(out));
  CHECK_EQ(n, 1 + 17 + 16);
  Bytes got;
  CHECK(c.open(Bytes(out, out + n), got));
  CHECK(got.size() == 17 && got[2] == 3);
  // The ciphertext does not carry the record in the clear.
  CHECK(std::memcmp(out + 1, state, 17) != 0);
  // Second frame: the counters move on.
  n = r.board.seal(w::RESULT, state, 5, out, sizeof(out));
  CHECK(c.open(Bytes(out, out + n), got));
  CHECK(r.feed(c.command(rec)) == fk::WifiSession::Step::COMMAND);
}

static void test_key_sign_in_refused() {
  // An unknown key.
  {
    Rig r;
    Client c;
    c.hello(r.next());
    CHECK(r.feed(c.sign_in_key(Bytes(16, 9), Bytes(32, 9))) == fk::WifiSession::Step::CLOSE);
    Bytes f = r.next();
    CHECK(f.size() == 2 && f[1] == uint8_t(fk::Result::KEY_UNKNOWN));
  }
  // A known id with the wrong secret: same answer.
  {
    Rig r;
    const uint8_t phone[6] = {1};
    const fk::WifiKey *k = r.access.issue_app_key(phone);
    Client c;
    c.hello(r.next());
    CHECK(r.feed(c.sign_in_key(Bytes(k->id, k->id + 16), Bytes(32, 0))) == fk::WifiSession::Step::CLOSE);
    CHECK(r.next()[1] == uint8_t(fk::Result::KEY_UNKNOWN));
    CHECK(!r.board.signed_in());
  }
  // A command before the sign-in.
  {
    Rig r;
    r.next();
    CHECK(r.feed(Bytes{w::COMMAND, 1, 2, 3}) == fk::WifiSession::Step::CLOSE);
  }
  // Sign-in methods other than a key (method 1 is not in use) and the unused frames 0x13-0x15: closed,
  // with no answer.
  {
    Rig r;
    r.next();
    CHECK(r.feed(Bytes{w::SIGN_IN, 1, 1, 0x41, 0x04}) == fk::WifiSession::Step::CLOSE);
    CHECK(r.next().empty());
  }
  for (uint8_t type = 0x13; type <= 0x15; type++) {
    Rig r;
    r.next();
    CHECK(r.feed(Bytes{type, 0}) == fk::WifiSession::Step::CLOSE);
  }
}

static void test_tampering() {
  Rig r;
  const uint8_t phone[6] = {1};
  const fk::WifiKey *k = r.access.issue_app_key(phone);
  Client c;
  c.hello(r.next());
  r.feed(c.sign_in_key(Bytes(k->id, k->id + 16), Bytes(k->secret, k->secret + 32)));
  CHECK(c.signed_in(r.next()));
  // A flipped bit is refused and closes the connection.
  Bytes f = c.command({1, 0x01, 0});
  f[2] ^= 0x01;
  CHECK(r.feed(f) == fk::WifiSession::Step::CLOSE);

  // A replayed frame (counter already used) is refused.
  Rig r2;
  const fk::WifiKey *k2 = r2.access.issue_app_key(phone);
  Client c2;
  c2.hello(r2.next());
  r2.feed(c2.sign_in_key(Bytes(k2->id, k2->id + 16), Bytes(k2->secret, k2->secret + 32)));
  CHECK(c2.signed_in(r2.next()));
  Bytes one = c2.command({1, 0x01, 0});
  CHECK(r2.feed(one) == fk::WifiSession::Step::COMMAND);
  CHECK(r2.feed(one) == fk::WifiSession::Step::CLOSE);

  // A board that does not hold the key cannot answer the sign-in (the app refuses it).
  Client c3;
  Rig r3;
  c3.hello(r3.next());
  c3.sign_in_key(Bytes(16, 1), Bytes(32, 1));
  Bytes fake = {w::SIGNED_IN, 0};
  fake.resize(34, 0xAA);
  CHECK(!c3.signed_in(fake));
}

int main() {
  test_sign_in_deadline();
  test_relay_channel();
  test_key_sign_in();
  test_key_sign_in_refused();
  test_tampering();
  return report("wifi_session");
}
