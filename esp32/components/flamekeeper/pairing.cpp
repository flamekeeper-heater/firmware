#include "pairing.h"

#include <cstdio>
#include <cstring>

namespace esphome {
namespace flamekeeper {

uint32_t PairingLimiter::delay_after(uint8_t failures) const {
  const PairingLimits &l = this->limits_;
  if (failures <= l.free_failures)
    return l.attempt_gap_ms;
  uint32_t d = l.first_delay_ms;
  for (uint8_t i = l.free_failures + 1; i < failures && d < l.max_delay_ms; i++)
    d *= 2;
  return d < l.max_delay_ms ? d : l.max_delay_ms;
}

uint8_t PairingLimiter::failures(uint32_t now) const {
  return uint32_t(now - this->failed_ms_) >= this->limits_.quiet_ms ? 0 : this->failures_;
}

uint32_t PairingLimiter::wait_ms(uint32_t now) const {
  uint32_t since = now - this->last_ms_;
  return since >= this->delay_ms_ ? 0 : this->delay_ms_ - since;
}

uint32_t PairingLimiter::locked_ms(uint32_t now) const {
  return this->failures(now) > this->limits_.free_failures ? this->wait_ms(now) : 0;
}

bool PairingLimiter::accept(uint32_t now) {
  if (this->wait_ms(now) != 0)
    return false;
  this->last_ms_ = now;
  this->delay_ms_ = this->limits_.attempt_gap_ms;
  return true;
}

void PairingLimiter::failed(uint32_t now) {
  uint8_t n = this->failures(now);
  this->failures_ = n < 255 ? n + 1 : n;
  this->failed_ms_ = now;
  this->last_ms_ = now;
  this->delay_ms_ = this->delay_after(this->failures_);
}

std::vector<size_t> bonds_of(const std::vector<BondAddrs> &bonds, const std::vector<const uint8_t *> &addrs) {
  static const uint8_t ZERO[6] = {};
  std::vector<size_t> out;
  for (size_t i = 0; i < bonds.size(); i++) {
    const BondAddrs &b = bonds[i];
    const bool has_identity = memcmp(b.identity, ZERO, 6) != 0;
    for (const uint8_t *a : addrs) {
      if (a == nullptr || memcmp(a, ZERO, 6) == 0)
        continue;
      if (memcmp(b.addr, a, 6) == 0 || (has_identity && memcmp(b.identity, a, 6) == 0)) {
        out.push_back(i);
        break;
      }
    }
  }
  return out;
}

int BondRecency::find_(const uint8_t addr[6]) const {
  for (size_t i = 0; i < this->n_; i++)
    if (memcmp(this->list_[i], addr, 6) == 0)
      return int(i);
  return -1;
}

bool BondRecency::touch(const uint8_t addr[6]) {
  int at = this->find_(addr);
  if (at == 0)
    return false;
  size_t from = at < 0 ? (this->n_ < MAX ? this->n_++ : MAX - 1) : size_t(at);  // a new one drops the last
  memmove(this->list_[1], this->list_[0], from * 6);
  memcpy(this->list_[0], addr, 6);
  return true;
}

bool BondRecency::forget(const uint8_t addr[6]) {
  int at = this->find_(addr);
  if (at < 0)
    return false;
  memmove(this->list_[at], this->list_[at + 1], (this->n_ - size_t(at) - 1) * 6);
  this->n_--;
  return true;
}

int BondRecency::oldest(const std::vector<BondAddrs> &bonds, const uint8_t keep[6]) const {
  int best = -1;
  int best_rank = -1;
  for (size_t i = 0; i < bonds.size(); i++) {
    if (keep != nullptr && memcmp(bonds[i].addr, keep, 6) == 0)
      continue;
    int at = this->find_(bonds[i].addr);
    int rank = at < 0 ? int(MAX) : at;  // unknown: older than all listed bonds
    if (rank > best_rank) {
      best = int(i);
      best_rank = rank;
    }
  }
  return best;
}

size_t BondRecency::serialize(uint8_t *out, size_t cap) const {
  size_t len = 1 + this->n_ * 6;
  if (cap < len)
    return 0;
  out[0] = uint8_t(this->n_);
  memcpy(out + 1, this->list_, this->n_ * 6);
  return len;
}

bool BondRecency::deserialize(const uint8_t *in, size_t len) {
  if (len < 1 || in[0] > MAX || len < 1 + size_t(in[0]) * 6)
    return false;
  this->n_ = in[0];
  memcpy(this->list_, in + 1, this->n_ * 6);
  return true;
}

uint32_t passkey_from_random(const std::function<uint32_t()> &rng) {
  // Reject the top of the range, so all passkeys have the same probability.
  const uint32_t limit = UINT32_MAX - (UINT32_MAX % PASSKEY_LIMIT);
  for (;;) {
    uint32_t r = rng();
    if (r < limit)
      return r % PASSKEY_LIMIT;
  }
}

void format_passkey(uint32_t key, char *out) { snprintf(out, 7, "%06u", unsigned(key % PASSKEY_LIMIT)); }

bool label_pin(const PinHmac &hmac, uint32_t *pin) {
  const uint32_t limit = UINT32_MAX - (UINT32_MAX % PASSKEY_LIMIT);
  uint8_t msg[8] = {'f', 'k', '1', ' ', 'p', 'i', 'n', 0};
  for (int counter = 0; counter < 256; counter++) {
    msg[7] = uint8_t(counter);
    uint8_t mac[32];
    if (!hmac(msg, sizeof(msg), mac))
      return false;
    uint32_t r = (uint32_t(mac[0]) << 24) | (uint32_t(mac[1]) << 16) | (uint32_t(mac[2]) << 8) | mac[3];
    if (r < limit) {
      *pin = r % PASSKEY_LIMIT;
      return true;
    }
  }
  return false;  // 256 rejections in a row: practically impossible
}

bool key_check(const PinHmac &hmac, uint32_t *out) {
  static const char MSG[] = "fk1 key check";
  uint8_t mac[32];
  if (!hmac(reinterpret_cast<const uint8_t *>(MSG), sizeof(MSG) - 1, mac))
    return false;
  *out = (uint32_t(mac[0]) << 24) | (uint32_t(mac[1]) << 16) | (uint32_t(mac[2]) << 8) | mac[3];
  return true;
}

}  // namespace flamekeeper
}  // namespace esphome
