#include "panel_listen.h"

#include <cstdio>
#include <cstring>

namespace esphome {
namespace flamekeeper {

uint16_t panel_crc16(const uint8_t *data, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++)
      crc = (crc & 1) ? uint16_t((crc >> 1) ^ 0xA001) : uint16_t(crc >> 1);
  }
  return crc;
}

uint32_t panel_baud(PanelType t) {
  switch (t) {
    case PanelType::A: return 25000;
    case PanelType::B: return 4800;
    default: return 0;
  }
}

size_t PanelFrames::want_() const {
  if (this->type_ == PanelType::A)
    return this->len_ >= 2 ? size_t(this->buf_[1]) + 2 : 0;
  return this->len_ >= 4 ? size_t(this->buf_[3]) + 5 : 0;
}

bool PanelFrames::feed(uint8_t b, uint32_t now_ms) {
  if (this->len_ > 0 && now_ms - this->last_ms_ >= PanelListener::GAP_MS)
    this->len_ = 0;
  this->last_ms_ = now_ms;
  // The first bytes must look like a frame's start, else the byte is dropped.
  if (this->type_ == PanelType::A) {
    if (this->len_ == 0 && b != 0x76 && b != 0x78)
      return false;
    if (this->len_ == 1 && (b < 3 || b > 24)) {  // frames of 5 to 26 bytes
      this->len_ = 0;
      return false;
    }
  } else {
    if ((this->len_ == 0 && b != 0xAA) || (this->len_ == 1 && b != 0x66)) {
      this->len_ = 0;
      return false;
    }
    if (this->len_ == 3 && b > MAX - 5) {
      this->len_ = 0;
      return false;
    }
  }
  this->buf_[this->len_++] = b;
  const size_t want = this->want_();
  if (want == 0 || this->len_ < want)
    return false;
  this->len_ = 0;
  bool good;
  if (this->type_ == PanelType::A) {
    const uint16_t crc = panel_crc16(this->buf_, want - 2);
    good = this->buf_[want - 2] == (crc >> 8) && this->buf_[want - 1] == (crc & 0xFF);
  } else {
    uint8_t sum = 0;
    for (size_t i = 2; i < want - 1; i++)
      sum = uint8_t(sum + this->buf_[i]);
    good = this->buf_[want - 1] == sum;
  }
  if (!good) {
    this->bad_++;
    return false;
  }
  this->size_ = want;
  return true;
}

void PanelListener::set_setting(PanelSetting s, uint32_t now_ms) {
  if (s == this->setting_)
    return;
  this->setting_ = s;
  this->found_ = PanelType::NONE;
  switch (s) {
    case PanelSetting::OFF: this->listen_(PanelType::NONE, now_ms); break;
    case PanelSetting::TYPE_B: this->listen_(PanelType::B, now_ms); break;
    default: this->listen_(PanelType::A, now_ms); break;  // automatic starts with type A
  }
}

void PanelListener::listen_(PanelType t, uint32_t now_ms) {
  this->listening_ = t;
  this->since_ms_ = now_ms;
  this->a_.clear();
  this->b_.clear();
}

void PanelListener::tick(uint32_t now_ms) {
  if (this->found_ != PanelType::NONE && now_ms - this->heard_ms_ >= LOST_MS) {
    this->found_ = PanelType::NONE;
    this->since_ms_ = now_ms;
  }
  if (this->setting_ == PanelSetting::AUTOMATIC && this->found_ == PanelType::NONE &&
      now_ms - this->since_ms_ >= SEARCH_MS)
    this->listen_(this->listening_ == PanelType::A ? PanelType::B : PanelType::A, now_ms);
}

bool PanelListener::feed(uint8_t b, uint32_t now_ms) {
  if (this->listening_ == PanelType::NONE)
    return false;
  PanelFrames &p = this->listening_ == PanelType::A ? this->a_ : this->b_;
  if (!p.feed(b, now_ms))
    return false;
  this->found_ = this->listening_;
  this->heard_ms_ = now_ms;
  return true;
}

void PanelLog::tick(uint32_t now_ms) {
  this->now_ms_ = now_ms;
  this->listener_.tick(now_ms);
}

bool PanelLog::feed(uint8_t b, uint32_t now_ms) {
  this->now_ms_ = now_ms;
  this->bytes_[size_t(this->listener_.listening()) % 3]++;
  if (!this->listener_.feed(b, now_ms))
    return false;
  const uint8_t *f = this->listener_.frame();
  const size_t n = this->listener_.size();
  const bool echo = this->echo_size_ == n && memcmp(this->echo_, f, n) == 0;
  this->echo_size_ = 0;
  if (echo)
    return false;
  this->frames_++;
  const PanelType t = this->listener_.listening();
  if (this->count_ > 0) {
    Entry &e = this->ring_[this->head_];
    if (e.type == t && e.size == n && memcmp(e.frame, f, n) == 0) {
      e.count++;
      e.last_ms = now_ms;
      this->fresh_ = false;
      return true;
    }
    this->head_ = (this->head_ + 1) % RING;
  }
  if (this->count_ < RING)
    this->count_++;
  Entry &e = this->ring_[this->head_];
  e.type = t;
  e.size = uint8_t(n);
  memcpy(e.frame, f, n);
  e.last_ms = now_ms;
  e.count = 1;
  this->fresh_ = true;
  return true;
}

const PanelLog::Entry *PanelLog::recent(size_t i) const {
  if (i >= this->count_)
    return nullptr;
  return &this->ring_[(this->head_ + RING - i) % RING];
}

bool panel_a_room(const uint8_t *f, size_t n, int8_t *celsius) {
  if (n != 24 || f[0] != 0x76 || f[3] == 0)
    return false;
  *celsius = int8_t(f[3]);
  return true;
}

void panel_describe(PanelType t, const uint8_t *f, size_t n, char *out, size_t cap) {
  if (t == PanelType::A && n == 24 && f[0] == 0x76) {
    const char *cmd = f[2] == 0xA0 ? "start" : f[2] == 0x05 ? "stop" : f[2] == 0x00 ? "none" : "other";
    const char *mode = f[13] == 0x32 ? "thermostat" : f[13] == 0xCD ? "fixed rate" : "other";
    snprintf(out, cap,
             "type A: command %s (%02X), room %d C, target %u C, mode %s, pump %u.%u-%u.%u Hz, "
                 "fan %u-%u rpm, %u.%u V, glow %u%s",
                 cmd, f[2], int(int8_t(f[3])), f[4], mode, f[5] / 10, f[5] % 10, f[6] / 10, f[6] % 10,
                 unsigned(f[7] << 8 | f[8]), unsigned(f[9] << 8 | f[10]), f[11] / 10, f[11] % 10, f[16],
                 f[17] == 0x5A ? ", prime" : "");
  } else if (t == PanelType::B && n == 16) {
    const uint8_t m = f[9];
    const char *mode = m == 0x06 ? "heat" : m == 0x14 ? "fan" : m == 0x05 ? "stop" : m == 0x03 ? "prime" : "other";
    snprintf(out, cap, "type B: command %02X, level %u, mode %s (%02X), byte 6 %02X, target %u C, room %d C", f[2], f[8],
             mode, m, f[10], f[11], int(int8_t(f[12])));
  } else {
    snprintf(out, cap, "type %c: a %u-byte frame, header %02X", t == PanelType::A ? 'A' : 'B', unsigned(n),
                 n > 0 ? f[0] : 0);
  }
}

}  // namespace flamekeeper
}  // namespace esphome
