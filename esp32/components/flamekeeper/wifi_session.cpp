#include "wifi_session.h"

#include <cstring>

#include "crypto.h"

namespace esphome {
namespace flamekeeper {

namespace {

const uint8_t APP_LABEL[] = {'f', 'k', '1', ' ', 'a', 'p', 'p'};
const uint8_t BOARD_LABEL[] = {'f', 'k', '1', ' ', 'b', 'o', 'a', 'r', 'd'};

}  // namespace

WifiSession::WifiSession(Access &access) : access_(access) {}

WifiSession::~WifiSession() {
  crypto::wipe(this->key_in_, sizeof(this->key_in_));
  crypto::wipe(this->key_out_, sizeof(this->key_out_));
}

void WifiSession::start(const Send &send) {
  this->access_.random(this->board_nonce_, sizeof(this->board_nonce_));
  uint8_t hello[1 + wire::NONCE_SIZE];
  hello[0] = wire::HELLO;
  memcpy(hello + 1, this->board_nonce_, wire::NONCE_SIZE);
  this->state_ = State::WAIT_SIGN_IN;
  send(hello, sizeof(hello));
}

void WifiSession::start_relay(const uint8_t key_id[KEY_ID_SIZE], const Send &send) {
  this->relay_ = true;
  memcpy(this->relay_key_id_, key_id, KEY_ID_SIZE);
  this->start(send);
}

WifiSession::Step WifiSession::close_(const char *why) {
  this->state_ = State::CLOSED;
  this->close_reason_ = why;
  crypto::wipe(this->key_in_, sizeof(this->key_in_));
  crypto::wipe(this->key_out_, sizeof(this->key_out_));
  return Step::CLOSE;
}

void WifiSession::nonce_(const uint8_t salt[4], uint64_t counter, uint8_t out[12]) {
  memcpy(out, salt, 4);
  for (int i = 0; i < 8; i++)
    out[4 + i] = uint8_t(counter >> (8 * i));
}

WifiSession::Step WifiSession::receive(const uint8_t *frame, size_t len, const Send &send,
                                       uint8_t *command, size_t *command_len, size_t command_cap) {
  if (len == 0)
    return this->close_("empty frame");
  const uint8_t type = frame[0];
  switch (this->state_) {
    case State::WAIT_SIGN_IN:
      if (type != wire::SIGN_IN || len < 2)
        return this->close_("expected a sign-in");
      if (frame[1] == 0)
        return this->sign_in_key_(frame + 2, len - 2, send);
      return this->close_("unknown sign-in method");
    case State::SIGNED_IN: {
      if (type != wire::COMMAND)
        return this->close_("only commands after signing in");
      if (len < 1 + crypto::GCM_TAG_SIZE || command_cap < len)
        return this->close_("command frame too short or too long");
      uint8_t nonce[crypto::GCM_NONCE_SIZE];
      nonce_(this->salt_in_, this->count_in_++, nonce);
      if (!crypto::gcm_open(this->key_in_, nonce, frame, 1, frame + 1, len - 1, command))
        return this->close_("a frame did not verify");
      *command_len = len - 1 - crypto::GCM_TAG_SIZE;
      return Step::COMMAND;
    }
    default:
      return this->close_("frame out of order");
  }
}

WifiSession::Step WifiSession::sign_in_key_(const uint8_t *p, size_t n, const Send &send) {
  if (n != KEY_ID_SIZE + wire::NONCE_SIZE + crypto::SHA256_SIZE)
    return this->close_("sign-in with a key: wrong length");
  const uint8_t *id = p;
  const uint8_t *app_nonce = p + KEY_ID_SIZE;
  const uint8_t *proof = app_nonce + wire::NONCE_SIZE;
  const WifiKey *key = this->access_.find_key(id);
  // Over the relay: only the phone key the relay matched (its slot).
  if (this->relay_ && (key == nullptr || !equal_ct(id, KEY_ID_SIZE, this->relay_key_id_, KEY_ID_SIZE)))
    key = nullptr;
  // The support key works only through the relay.
  if (!this->relay_ && key != nullptr && key->kind == KeyKind::SUPPORT)
    key = nullptr;
  uint8_t secret[KEY_SECRET_SIZE];
  uint8_t mac[crypto::SHA256_SIZE];
  bool good = false;
  if (key != nullptr) {
    memcpy(secret, key->secret, KEY_SECRET_SIZE);
    good = crypto::hmac_sha256(secret, KEY_SECRET_SIZE,
                               {{APP_LABEL, sizeof(APP_LABEL)},
                                {this->board_nonce_, wire::NONCE_SIZE},
                                {app_nonce, wire::NONCE_SIZE}},
                               mac) &&
           equal_ct(mac, sizeof(mac), proof, crypto::SHA256_SIZE);
  }
  if (!good) {
    const uint8_t no[2] = {wire::SIGNED_IN, uint8_t(Result::KEY_UNKNOWN)};
    send(no, sizeof(no));
    crypto::wipe(secret, sizeof(secret));
    return this->close_("unknown Wi-Fi key");
  }

  // The HMAC, then the key's slot (as RELAY_SESSION logs it), so the app knows its own records.
  uint8_t reply[2 + crypto::SHA256_SIZE + 1] = {wire::SIGNED_IN, uint8_t(Result::OK)};
  const int slot = this->access_.app_slot(id);
  reply[2 + crypto::SHA256_SIZE] = slot < 0 ? 0xFF : uint8_t(slot);
  uint8_t salt[2 * wire::NONCE_SIZE];
  memcpy(salt, this->board_nonce_, wire::NONCE_SIZE);
  memcpy(salt + wire::NONCE_SIZE, app_nonce, wire::NONCE_SIZE);
  uint8_t okm[40];
  bool ok = crypto::hmac_sha256(secret, KEY_SECRET_SIZE,
                                {{BOARD_LABEL, sizeof(BOARD_LABEL)},
                                 {this->board_nonce_, wire::NONCE_SIZE},
                                 {app_nonce, wire::NONCE_SIZE}},
                                reply + 2) &&
            crypto::hkdf_sha256(salt, sizeof(salt), secret, KEY_SECRET_SIZE, "fk1 session", okm, sizeof(okm));
  crypto::wipe(secret, sizeof(secret));
  if (!ok)
    return this->close_("crypto failure");
  memcpy(this->key_in_, okm, 16);
  memcpy(this->key_out_, okm + 16, 16);
  memcpy(this->salt_in_, okm + 32, 4);
  memcpy(this->salt_out_, okm + 36, 4);
  crypto::wipe(okm, sizeof(okm));
  memcpy(this->key_id_, id, KEY_ID_SIZE);
  this->count_in_ = this->count_out_ = 0;
  this->state_ = State::SIGNED_IN;
  send(reply, sizeof(reply));
  return Step::CONTINUE;
}

size_t WifiSession::seal(uint8_t type, const uint8_t *record, size_t len, uint8_t *out, size_t out_cap) {
  if (this->state_ != State::SIGNED_IN || out_cap < len + wire::SEAL_OVERHEAD)
    return 0;
  out[0] = type;
  uint8_t nonce[crypto::GCM_NONCE_SIZE];
  nonce_(this->salt_out_, this->count_out_++, nonce);
  if (!crypto::gcm_seal(this->key_out_, nonce, out, 1, record, len, out + 1))
    return 0;
  return len + wire::SEAL_OVERHEAD;
}

}  // namespace flamekeeper
}  // namespace esphome
