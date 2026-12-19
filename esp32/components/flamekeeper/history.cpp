#include "history.h"

#include <cmath>
#include <cstring>

#include "bytes.h"

namespace esphome {
namespace flamekeeper {
namespace history {

namespace {
// v in steps of `step`, held to 0..254; 255 when unknown.
uint8_t u8_of(float v, float step) {
  if (std::isnan(v))
    return 0xFF;
  float x = std::round(v / step);
  return uint8_t(x < 0 ? 0 : (x > 254 ? 254 : x));
}
// The same, signed: -127..127, -128 when unknown.
uint8_t i8_of(float v, float step) {
  if (std::isnan(v))
    return 0x80;
  float x = std::round(v / step);
  return uint8_t(int8_t(x < -127 ? -127 : (x > 127 ? 127 : x)));
}
const uint32_t MAGIC = 0x33484B46;  // "FKH3": the RAM ring's header and the flash pages' layout mark
const uint32_t SALT = 0xA5C3E1F7;
}  // namespace

bool recording_state(HeaterState state) {
  switch (state) {
    case HeaterState::STARTING:
    case HeaterState::HEATING:
    case HeaterState::FAN_ONLY:
    case HeaterState::STOPPING:
    case HeaterState::COOLING:
    case HeaterState::PRIMING:
    case HeaterState::PAUSED:  // a run the thermostat holds off: the same run, sampled at 15 s
      return true;
    default:
      return false;
  }
}

void encode_sample(const Status &s, uint8_t out[RECORD]) {
  // The heat exchanger in 12 bits (0.1 C from -40.0 C; 4095 unknown), the run state in the top 4.
  uint16_t hx = 4095;
  if (!std::isnan(s.heat_exchanger_c)) {
    float x = std::round(s.heat_exchanger_c * 10.0f) + 400.0f;
    hx = uint16_t(x < 0 ? 0 : (x > 4094 ? 4094 : x));
  }
  put_u16(out, uint16_t((uint16_t(s.state) & 0x0F) << 12 | hx));
  out[2] = u8_of(s.fan_rpm, 25.0f);
  out[3] = u8_of(s.pump_hz, 0.05f);
  out[4] = u8_of(s.glow_w, 1.0f);
  out[5] = u8_of(s.glow_a, 0.1f);
  out[6] = i8_of(s.intake_c, 1.0f);
  out[7] = i8_of(s.room_c, 0.5f);
  out[8] = u8_of(s.supply_v, 0.125f);
  out[9] = u8_of(s.power_pct, 1.0f);
  out[10] = u8_of(s.glow_target_w, 1.0f);
  // CO in 5 ppm steps (254: 1270 ppm or more), known only while the sensor reads (OK or alarm).
  const bool co_reads = s.co_state == uint8_t(CoState::OK) || s.co_state == uint8_t(CoState::ALARM);
  out[11] = co_reads ? u8_of(s.co_ppm, 5.0f) : 0xFF;
}

void encode_marker(uint32_t utc, Mark why, bool estimated, uint32_t interval_s, uint8_t out[RECORD]) {
  memset(out, 0, RECORD);
  put_u16(out, uint16_t(MARKER) << 12);
  put_u32(out + 2, utc);
  out[6] = uint8_t(why);
  out[7] = estimated && utc != 0 ? 0x01 : 0x00;
  put_u16(out + 8, interval_s == INTERVAL_S ? 0 : uint16_t(interval_s));
}

// ---------------------------------------------------------------- RamRing

// Header words: magic, capacity, next sequence number, first sequence number, check.
RamRing::RamRing(uint32_t *words, size_t word_count, uint32_t start_seq) : w_(words) {
  this->cap_ = word_count > HEADER_WORDS ? (word_count - HEADER_WORDS) * 4 / RECORD : 0;
  this->kept_ = this->w_[0] == MAGIC && this->w_[1] == this->cap_ && this->w_[3] <= this->w_[2] &&
                this->w_[4] == (MAGIC ^ this->w_[1] ^ this->w_[2] ^ this->w_[3] ^ SALT);
  if (!this->kept_)
    this->clear(start_seq);
}

void RamRing::clear(uint32_t start_seq) {
  this->w_[0] = MAGIC;
  this->w_[1] = this->cap_;
  this->w_[2] = start_seq;
  this->w_[3] = start_seq;
  this->w_[4] = MAGIC ^ this->w_[1] ^ start_seq ^ start_seq ^ SALT;
}

uint8_t RamRing::get_(size_t byte) const {
  return uint8_t(this->w_[HEADER_WORDS + byte / 4] >> ((byte % 4) * 8));
}

void RamRing::put_(size_t byte, uint8_t v) {
  uint32_t &w = this->w_[HEADER_WORDS + byte / 4];
  const unsigned shift = (byte % 4) * 8;
  w = (w & ~(uint32_t(0xFF) << shift)) | (uint32_t(v) << shift);
}

uint32_t RamRing::oldest_seq() const {
  const uint32_t next = this->w_[2], first = this->w_[3];
  return next - first > this->cap_ ? next - uint32_t(this->cap_) : first;
}

void RamRing::append(const uint8_t rec[RECORD]) {
  if (this->cap_ == 0)
    return;
  const uint32_t seq = this->w_[2];
  const size_t at = (seq % this->cap_) * RECORD;
  for (size_t i = 0; i < RECORD; i++)
    this->put_(at + i, rec[i]);
  this->w_[2] = seq + 1;
  this->w_[4] = MAGIC ^ this->w_[1] ^ this->w_[2] ^ this->w_[3] ^ SALT;
}

bool RamRing::read(uint32_t seq, uint8_t out[RECORD]) const {
  if (seq < this->oldest_seq() || seq >= this->next_seq())
    return false;
  const size_t at = (seq % this->cap_) * RECORD;
  for (size_t i = 0; i < RECORD; i++)
    out[i] = this->get_(at + i);
  return true;
}

// ---------------------------------------------------------------- FlashRing

FlashRing::FlashRing(Flash &flash) : f_(flash) {}

bool FlashRing::page_seq_(size_t page, uint32_t *seq, bool *marked) const {
  uint8_t b[PAGE_HEAD];
  if (!this->f_.read(page * PAGE, b, PAGE_HEAD))
    return false;
  *seq = get_u32(b);
  if (marked != nullptr)
    *marked = get_u32(b + 4) == MAGIC;
  return *seq != 0xFFFFFFFFu;
}

bool FlashRing::begin() {
  this->sectors_ = this->f_.size() / SECTOR;
  if (this->sectors_ < 2)
    return false;
  this->pages_ = this->sectors_ * PAGES_PER_SECTOR;
  this->any_ = false;
  size_t newest = 0, oldest = 0;
  uint32_t hi = 0, lo = 0;
  for (size_t p = 0; p < this->pages_; p++) {
    uint32_t s;
    bool marked;
    if (!this->page_seq_(p, &s, &marked))
      continue;
    if (!marked) {  // written with another record layout
      this->reset(0);
      return true;
    }
    if (!this->any_ || s > hi)
      hi = s, newest = p;
    if (!this->any_ || s < lo)
      lo = s, oldest = p;
    this->any_ = true;
  }
  if (!this->any_) {
    this->write_page_ = 0;
    this->write_slot_ = 0;
    this->next_ = this->oldest_ = 0;
    this->oldest_page_ = 0;
    return true;
  }
  // The written slots of the newest page: up to the first slot that reads all 0xFF.
  size_t used = 0;
  for (; used < PER_PAGE; used++) {
    uint8_t r[RECORD];
    if (!this->f_.read(newest * PAGE + PAGE_HEAD + used * RECORD, r, RECORD))
      break;
    bool blank = true;
    for (uint8_t b : r)
      blank = blank && b == 0xFF;
    if (blank)
      break;
  }
  this->next_ = hi + uint32_t(used);
  this->write_page_ = used == PER_PAGE ? (newest + 1) % this->pages_ : newest;
  this->write_slot_ = used == PER_PAGE ? 0 : used;
  this->oldest_ = lo;
  this->oldest_page_ = oldest;
  // The pages must be in order from the oldest to the newest. If not, the ring resets.
  if ((hi - lo) / PER_PAGE != (newest + this->pages_ - oldest) % this->pages_ || (hi - lo) % PER_PAGE != 0)
    this->reset(this->next_);
  return true;
}

void FlashRing::reset(uint32_t start_seq) {
  for (size_t s = 0; s < this->sectors_; s++)
    this->f_.erase_sector(s);
  this->write_page_ = 0;
  this->write_slot_ = 0;
  this->next_ = this->oldest_ = start_seq;
  this->oldest_page_ = 0;
  this->any_ = false;
}

void FlashRing::flush_from(const Store &ram) {
  if (this->sectors_ < 2)
    return;
  while (ram.next_seq() > this->next_) {
    if (ram.oldest_seq() > this->next_) {  // the RAM ring lost records not in flash: start again
      this->reset(ram.oldest_seq());
      continue;
    }
    uint8_t rec[RECORD];
    if (!ram.read(this->next_, rec))
      return;
    if (this->write_slot_ == 0) {
      // A new page: if it is the first page of its sector, erase the sector first.
      if (this->write_page_ % PAGES_PER_SECTOR == 0) {
        const size_t sector = this->write_page_ / PAGES_PER_SECTOR;
        // After the ring wraps, the sector to erase holds the oldest pages.
        const bool holds_oldest = this->any_ && this->oldest_page_ / PAGES_PER_SECTOR == sector &&
                                  this->next_ - this->oldest_ >= PER_PAGE;
        this->f_.erase_sector(sector);
        if (holds_oldest) {
          const size_t gone = PAGES_PER_SECTOR - this->oldest_page_ % PAGES_PER_SECTOR;
          this->oldest_page_ = (this->oldest_page_ + gone) % this->pages_;
          this->oldest_ += uint32_t(gone * PER_PAGE);
        }
      }
      uint8_t head[PAGE_HEAD];
      put_u32(head, this->next_);
      put_u32(head + 4, MAGIC);
      if (!this->f_.write(this->write_page_ * PAGE, head, PAGE_HEAD))
        return;  // the next flush tries again
      if (!this->any_) {
        this->oldest_ = this->next_;
        this->oldest_page_ = this->write_page_;
        this->any_ = true;
      }
    }
    // Bytes 2 on first, then byte 0, then byte 1 (its high nibble is the kind): a record that a power
    // cut cuts short has byte 1 erased, and kind 15 with bits 0-11 not 0 is no valid head.
    const size_t at = this->write_page_ * PAGE + PAGE_HEAD + this->write_slot_ * RECORD;
    if (!this->f_.write(at + 2, rec + 2, RECORD - 2) || !this->f_.write(at, rec, 1) || !this->f_.write(at + 1, rec + 1, 1))
      return;
    this->next_++;
    if (++this->write_slot_ == PER_PAGE) {
      this->write_slot_ = 0;
      this->write_page_ = (this->write_page_ + 1) % this->pages_;
    }
  }
}

bool FlashRing::read(uint32_t seq, uint8_t out[RECORD]) const {
  if (!this->any_ || seq < this->oldest_ || seq >= this->next_)
    return false;
  const uint32_t k = (seq - this->oldest_) / PER_PAGE;
  const size_t page = (this->oldest_page_ + k) % this->pages_;
  uint32_t first;
  if (!this->page_seq_(page, &first) || first != this->oldest_ + k * PER_PAGE)
    return false;
  if (!this->f_.read(page * PAGE + PAGE_HEAD + ((seq - this->oldest_) % PER_PAGE) * RECORD, out, RECORD))
    return false;
  // The head (bytes 0-1) is written last. A head that is not a sample's or a marker's is a record that
  // a power cut cut short: it is lost, and the read answer skips it.
  const uint16_t head = get_u16(out);
  const uint8_t kind = uint8_t(head >> 12);
  return kind == MARKER ? (head & 0x0FFF) == 0 : kind <= uint8_t(HeaterState::PAUSED);
}

// ---------------------------------------------------------------- Combined

Combined::Combined(RamRing &ram, FlashRing *flash) : ram_(ram), flash_(flash) {
  if (this->flash_ == nullptr)
    return;
  if (!this->ram_.kept() && !this->flash_->empty())
    this->ram_.clear(this->flash_->next_seq());  // after a power cut: continue the flash numbers
  else if (this->flash_->empty() || this->flash_->next_seq() > this->ram_.next_seq())
    this->flash_->reset(this->ram_.oldest_seq());
}

uint32_t Combined::oldest_seq() const {
  if (this->flash_ != nullptr && !this->flash_->empty() && this->flash_->oldest_seq() < this->ram_.oldest_seq())
    return this->flash_->oldest_seq();
  return this->ram_.oldest_seq();
}

bool Combined::read(uint32_t seq, uint8_t out[RECORD]) const {
  if (this->ram_.read(seq, out))
    return true;
  return this->flash_ != nullptr && this->flash_->read(seq, out);
}

void Combined::flush() {
  if (this->flash_ != nullptr)
    this->flash_->flush_from(this->ram_);
}

// ---------------------------------------------------------------- Recorder

Recorder::Recorder(Store &store, uint32_t *keep) : store_(store), keep_words_(keep) {}

void Recorder::keep_(uint32_t end_utc) {
  if (this->keep_words_ == nullptr)
    return;
  this->keep_words_[0] = end_utc;
  this->keep_words_[1] = end_utc ^ SALT;
}

uint32_t Recorder::kept_end_() const {
  if (this->keep_words_ == nullptr || this->keep_words_[1] != (this->keep_words_[0] ^ SALT))
    return 0;
  return this->keep_words_[0];
}

void Recorder::mark_(uint32_t now_ms, uint32_t utc, bool trusted, Mark why, uint32_t interval_s, const Status &s) {
  uint8_t rec[RECORD];
  encode_marker(utc, why, !trusted, interval_s, rec);
  this->store_.append(rec);
  encode_sample(s, rec);
  this->store_.append(rec);
  this->in_segment_ = true;
  this->interval_s_ = interval_s;
  this->utc_known_ = utc != 0 && trusted;
  this->last_ms_ = now_ms;
  this->since_mark_ = 1;
  if (why == Mark::RUN)
    this->new_run_ = false;
}

void Recorder::tick(uint32_t now_ms, uint32_t utc, bool trusted, const Status &s) {
  const bool first = !this->started_ && s.answering;
  this->started_ = this->started_ || s.answering;
  // A run gets a marker where the State run id changes to a new one, also in a segment (a run
  // started in the hour after the last run, or while the heater stops). A run without a record
  // gets no marker.
  if (s.run_id != 0 && s.run_id != this->run_id_) {
    this->run_id_ = s.run_id;
    this->new_run_ = true;
  } else if (s.run_id == 0) {
    this->new_run_ = false;
  }
  const bool running = s.answering && recording_state(s.state);
  const bool off = s.answering && s.state == HeaterState::OFF;
  if (off) {
    if (this->was_running_) {  // a run ended: an hour of its cool-off at the rate of the run
      this->after_run_ = true;
      this->after_end_ms_ = now_ms + AFTER_RUN_S * 1000;
      this->keep_(utc != 0 && trusted ? utc + AFTER_RUN_S : 0);
    } else if (first && utc != 0 && trusted) {  // restart in that hour: continue until its end
      const uint32_t end = this->kept_end_();
      if (end > utc && end - utc <= AFTER_RUN_S) {
        this->after_run_ = true;
        this->after_end_ms_ = now_ms + (end - utc) * 1000;
      }
    }
  }
  if (this->after_run_ && !(off && int32_t(now_ms - this->after_end_ms_) < 0)) {  // the hour is over, or a run
    this->after_run_ = false;
    this->keep_(0);
  }
  this->was_running_ = running;
  if (!running && !off) {  // not answering, or updating: a gap
    this->in_segment_ = false;
    return;
  }
  const uint32_t interval = running || this->after_run_ ? INTERVAL_S : IDLE_INTERVAL_S;
  // A new run gets a marker when the heater leaves off (or in the hour after a run), and not before
  // it leaves fan only or priming: a run's first sample is never one of those. A start that the
  // heater did not act on gets no marker.
  const bool fan = s.state == HeaterState::FAN_ONLY || s.state == HeaterState::PRIMING;
  const bool mark_run = this->new_run_ && interval == INTERVAL_S && !fan;
  if (!this->in_segment_ || mark_run) {
    // When records start again without a new run (the heater answers again), it is not a new run.
    const Mark why = mark_run ? Mark::RUN
                     : first        ? Mark::BOARD_RESTART
                     : interval == IDLE_INTERVAL_S ? Mark::IDLE
                                                   : Mark::RESUMED;
    this->mark_(now_ms, utc, trusted, why, interval, s);
    return;
  }
  if (interval != this->interval_s_) {  // the rate changes
    this->mark_(now_ms, utc, trusted, interval == IDLE_INTERVAL_S ? Mark::IDLE : Mark::RESUMED, interval, s);
    return;
  }
  if (!this->utc_known_ && utc != 0 && trusted) {  // the clock is set: give a time to the next records
    this->mark_(now_ms, utc, trusted, Mark::CLOCK_SET, interval, s);
    return;
  }
  const uint32_t step = interval * 1000;
  if (now_ms - this->last_ms_ < step)
    return;
  if (now_ms - this->last_ms_ >= 2 * step) {  // a sample was missed: a new segment
    this->mark_(now_ms, utc, trusted, Mark::RESUMED, interval, s);
    return;
  }
  this->last_ms_ += step;
  uint8_t rec[RECORD];
  if (this->since_mark_ >= CHECKPOINT_EVERY) {  // the segment continues; the marker has this sample's time
    encode_marker(utc, Mark::CHECKPOINT, !trusted, interval, rec);
    this->store_.append(rec);
    this->since_mark_ = 0;
  }
  encode_sample(s, rec);
  this->store_.append(rec);
  this->since_mark_++;
}

// ---------------------------------------------------------------- HISTORY_READ

size_t encode_read(const Store &store, uint32_t from, uint8_t max, uint8_t *out, size_t cap) {
  const size_t head = 10;
  if (cap < head)
    return 0;
  if (max > READ_MAX)
    max = READ_MAX;
  const uint32_t next = store.next_seq();
  uint32_t first = from < store.oldest_seq() ? store.oldest_seq() : from;
  if (first > next)
    first = next;
  uint8_t n = 0;
  // At the start of an answer, skip a record that cannot be read (a hole after a failure).
  for (uint32_t seq = first; seq < next && n < max && head + (n + 1) * RECORD <= cap; seq++) {
    if (store.read(seq, out + head + n * RECORD)) {
      n++;
    } else if (n == 0) {
      first = seq + 1;
    } else {
      break;
    }
  }
  put_u32(out, first);
  put_u32(out + 4, next);
  out[8] = uint8_t(INTERVAL_S);
  out[9] = n;
  return head + n * RECORD;
}

}  // namespace history
}  // namespace flamekeeper
}  // namespace esphome
