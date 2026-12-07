#include "support.h"

#include <cstring>

#include "crypto.h"

namespace esphome {
namespace flamekeeper {

namespace {
const char ALPHABET[] = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";  // Crockford base32

int value_of(char c) {
  if (c >= 'a' && c <= 'z')
    c = char(c - 'a' + 'A');
  if (c == 'O')
    c = '0';
  if (c == 'I' || c == 'L')
    c = '1';
  for (int i = 0; i < 32; i++)
    if (ALPHABET[i] == c)
      return i;
  return -1;
}

bool check_bytes(const uint8_t *bytes, uint8_t out[2]) {
  uint8_t h[crypto::SHA256_SIZE];
  if (!crypto::sha256({{bytes, SupportAccess::CODE_BYTES - 2}}, h))
    return false;
  out[0] = h[0];
  out[1] = h[1];
  return true;
}
}  // namespace

bool SupportAccess::derive(const uint8_t seed[SEED_SIZE], uint8_t id[KEY_ID_SIZE], uint8_t secret[KEY_SECRET_SIZE]) {
  return crypto::hkdf_sha256(nullptr, 0, seed, SEED_SIZE, "fk1 support id", id, KEY_ID_SIZE) &&
         crypto::hkdf_sha256(nullptr, 0, seed, SEED_SIZE, "fk1 support secret", secret, KEY_SECRET_SIZE);
}

bool SupportAccess::encode_code(const uint8_t board_id[BOARD_ID_SIZE], const uint8_t seed[SEED_SIZE],
                                char out[CODE_TEXT + 1]) {
  uint8_t b[CODE_BYTES];
  b[0] = CODE_VERSION;
  memcpy(b + 1, board_id, BOARD_ID_SIZE);
  memcpy(b + 1 + BOARD_ID_SIZE, seed, SEED_SIZE);
  if (!check_bytes(b, b + CODE_BYTES - 2))
    return false;
  // 280 bits, most significant first: 56 characters, a '-' after each 4.
  size_t o = 0;
  for (size_t i = 0; i < CODE_CHARS; i++) {
    unsigned v = 0;
    for (size_t k = 0; k < 5; k++) {
      const size_t bit = i * 5 + k;
      v = (v << 1) | ((b[bit / 8] >> (7 - bit % 8)) & 1u);
    }
    if (i != 0 && i % 4 == 0)
      out[o++] = '-';
    out[o++] = ALPHABET[v];
  }
  out[o] = 0;
  crypto::wipe(b, sizeof(b));
  return true;
}

bool SupportAccess::decode_code(const char *text, uint8_t board_id[BOARD_ID_SIZE], uint8_t seed[SEED_SIZE]) {
  uint8_t b[CODE_BYTES] = {};
  size_t n = 0;
  for (const char *p = text; *p != 0; p++) {
    if (*p == '-' || *p == ' ')
      continue;
    const int v = value_of(*p);
    if (v < 0 || n == CODE_CHARS)
      return false;
    for (size_t k = 0; k < 5; k++) {
      const size_t bit = n * 5 + k;
      if ((v >> (4 - k)) & 1)
        b[bit / 8] |= uint8_t(0x80u >> (bit % 8));
    }
    n++;
  }
  uint8_t check[2];
  if (n != CODE_CHARS || b[0] != CODE_VERSION || !check_bytes(b, check) || check[0] != b[CODE_BYTES - 2] ||
      check[1] != b[CODE_BYTES - 1])
    return false;
  memcpy(board_id, b + 1, BOARD_ID_SIZE);
  memcpy(seed, b + 1 + BOARD_ID_SIZE, SEED_SIZE);
  return true;
}

bool SupportAccess::install_() {
  uint8_t id[KEY_ID_SIZE], secret[KEY_SECRET_SIZE];
  const bool ok = derive(this->seed_, id, secret) && this->access_.install_support(id, secret) >= 0;
  crypto::wipe(secret, sizeof(secret));
  return ok;
}

void SupportAccess::save_() {
  this->saved_ = Saved{};
  this->saved_.check = SAVED_CHECK;
  if (this->on()) {
    const uint32_t left = this->left_s();
    this->saved_.hours = this->hours_;
    this->saved_.left_s = left > SAVE_STEP_S ? left - SAVE_STEP_S : 0;
    this->saved_.end_utc = this->end_utc_;
    memcpy(this->saved_.seed, this->seed_, SEED_SIZE);
  }
  this->dirty_ = true;
}

void SupportAccess::off_() {
  this->access_.remove_support();
  this->hours_ = 0;
  crypto::wipe(this->seed_, sizeof(this->seed_));
  this->left_ms_ = 0;
  this->end_utc_ = 0;
  this->save_();
}

void SupportAccess::load(const Saved &in, uint32_t now_ms) {
  if (in.check != SAVED_CHECK || !hours_ok(in.hours))
    return;
  this->hours_ = in.hours;
  memcpy(this->seed_, in.seed, SEED_SIZE);
  this->left_ms_ = in.left_s > uint32_t(in.hours) * 3600u ? uint32_t(in.hours) * 3600000u : in.left_s * 1000u;
  this->end_utc_ = in.end_utc;
  this->last_ms_ = now_ms;
  this->saved_ = in;
  if (!this->install_())
    this->left_ms_ = 0;  // no room for the key: it ends at the first loop pass
}

Outcome SupportAccess::turn_on(uint8_t hours, uint32_t trusted_utc, uint32_t now_ms) {
  if (!hours_ok(hours))
    return Outcome::refuse(Result::OUT_OF_RANGE, "support access lasts 24 or 168 hours");
  if (this->on())
    return Outcome::refuse(Result::BUSY, "support access is already on: turn it off first");
  this->random_(this->seed_, SEED_SIZE);
  if (!this->install_()) {
    crypto::wipe(this->seed_, sizeof(this->seed_));
    return Outcome::refuse(Result::TABLE_FULL, "all 8 phone key places are in use: remove a phone first");
  }
  this->hours_ = hours;
  this->left_ms_ = uint32_t(hours) * 3600000u;
  this->end_utc_ = trusted_utc != 0 ? trusted_utc + uint32_t(hours) * 3600u : 0;
  this->last_ms_ = now_ms;
  this->save_();
  return Outcome::ok();
}

bool SupportAccess::turn_off() {
  if (!this->on())
    return false;
  this->off_();
  return true;
}

uint8_t SupportAccess::loop(uint32_t now_ms, uint32_t trusted_utc) {
  if (!this->on())
    return 0;
  if (this->access_.support_slot() < 0) {  // the key table was cleared
    this->off_();
    return uint8_t(End::TURNED_OFF);
  }
  const uint32_t dt = now_ms - this->last_ms_;
  this->last_ms_ = now_ms;
  this->left_ms_ = dt >= this->left_ms_ ? 0 : this->left_ms_ - dt;
  // A trusted clock also counts the time the board was off. It never adds time.
  if (trusted_utc != 0 && this->left_ms_ != 0) {
    if (this->end_utc_ == 0) {
      this->end_utc_ = trusted_utc + this->left_s();
      this->save_();
    } else if (trusted_utc >= this->end_utc_) {
      this->left_ms_ = 0;
    } else if (uint64_t(this->end_utc_ - trusted_utc) * 1000u < this->left_ms_) {
      this->left_ms_ = (this->end_utc_ - trusted_utc) * 1000u;
    }
  }
  if (this->left_ms_ == 0) {
    this->off_();
    return uint8_t(End::TIME_OVER);
  }
  if (this->saved_.left_s != 0 && this->left_s() <= this->saved_.left_s)
    this->save_();
  return 0;
}

bool SupportAccess::code(const uint8_t board_id[BOARD_ID_SIZE], char out[CODE_TEXT + 1]) const {
  return this->on() && encode_code(board_id, this->seed_, out);
}

}  // namespace flamekeeper
}  // namespace esphome
