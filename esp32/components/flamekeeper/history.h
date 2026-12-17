// History of readings (PROTOCOL.md, HISTORY_READ). The board writes one 11-byte record every 15 s
// while the heater is not off, and for an hour after each run. At other times with the heater off,
// it writes one record every 5 minutes. The records go into a ring that a board restart does not
// clear (RTC or LP memory). On boards with a history partition, they also go into a flash ring.
// Phones fetch the records that they do not have and keep the long copy. Plain C++. Host tests are
// in tests/test_history.cpp.
//
// A record is a sample or, with state nibble 0xF, a marker. A marker starts a new segment. From the
// UTC time of the marker, the samples after it are one interval apart (15 s, or 300 s while off).
#pragma once

#include <cstddef>
#include <cstdint>

#include "controller.h"

namespace esphome {
namespace flamekeeper {
namespace history {

static const size_t RECORD = 11;
static const uint32_t INTERVAL_S = 15;
// While the heater is off, outside the hour after a run. These samples belong to no run.
static const uint32_t IDLE_INTERVAL_S = 300;
// The sample time after a run ends (the heater is off): the cool-off on the chart.
static const uint32_t AFTER_RUN_S = 3600;
static const uint8_t MARKER = 0xF;  // the state nibble of a marker record
// Why a segment starts (marker byte 6). RESUMED: the board loop stalled past a sample. Thus the
// sample times in a segment stay exactly one interval apart. IDLE: the slow rate starts.
enum class Mark : uint8_t { RUN = 0, CLOCK_SET = 1, BOARD_RESTART = 2, RESUMED = 3, CHECKPOINT = 4, IDLE = 5 };
// After this number of samples since the last marker, the board writes a checkpoint marker. Thus
// the ring always holds a time for its records.
static const uint32_t CHECKPOINT_EVERY = 200;
// The most records one HISTORY_READ answer carries (a result record holds 132 bytes).
static const uint8_t READ_MAX = 11;

// A packed sample of the status (PROTOCOL.md). An unknown reading gets the top value of its field.
void encode_sample(const Status &s, uint8_t out[RECORD]);
// estimated (byte 7 bit 0): the board's clock is not trusted (restored after a power cut).
// Bytes 8-9: the interval of the samples after the marker, 0 for INTERVAL_S.
void encode_marker(uint32_t utc, Mark why, bool estimated, uint32_t interval_s, uint8_t out[RECORD]);
// Whether the board records the heater's state: all states except off, unknown or updating.
bool recording_state(HeaterState state);

// The storage of the records, read back by sequence number. Each record written gets the next
// number. The oldest records drop out of the ring.
class Store {
 public:
  virtual ~Store() = default;
  virtual void append(const uint8_t rec[RECORD]) = 0;
  virtual bool read(uint32_t seq, uint8_t out[RECORD]) const = 0;
  virtual uint32_t next_seq() const = 0;    // the number the next record gets
  virtual uint32_t oldest_seq() const = 0;  // the oldest one in the store (== next_seq when empty)
};

// The ring in memory that a restart keeps (RTC slow memory, LP SRAM). It uses only words, because
// some chips need 32-bit access to that memory. A header tells a kept ring from random data that
// a power cut leaves.
class RamRing : public Store {
 public:
  static const size_t HEADER_WORDS = 5;
  // words: the full area. Its size sets the capacity. The ring is kept if the area holds a valid
  // ring of the same capacity, else it is cleared. A cleared ring starts its numbers at start_seq.
  RamRing(uint32_t *words, size_t word_count, uint32_t start_seq = 0);
  bool kept() const { return this->kept_; }  // the ring is from before this start
  size_t capacity() const { return this->cap_; }
  void clear(uint32_t start_seq);

  void append(const uint8_t rec[RECORD]) override;
  bool read(uint32_t seq, uint8_t out[RECORD]) const override;
  uint32_t next_seq() const override { return this->w_[2]; }
  uint32_t oldest_seq() const override;

 protected:
  uint8_t get_(size_t byte) const;
  void put_(size_t byte, uint8_t v);
  uint32_t *w_;
  size_t cap_;
  bool kept_{false};
};

// Flash as the flash ring sees it: a partition of whole 4 KB sectors.
class Flash {
 public:
  virtual ~Flash() = default;
  virtual size_t size() const = 0;
  virtual bool read(size_t offset, uint8_t *out, size_t len) const = 0;
  virtual bool write(size_t offset, const uint8_t *data, size_t len) = 0;
  virtual bool erase_sector(size_t sector) = 0;
};

// The long ring in flash: pages of 256 bytes. Each page holds a u32 sequence number, the u32 layout
// mark and up to 22 records in order. A written page with another mark (a different record
// layout) erases the ring at the start. The ring writes each record when it comes from the RAM
// ring, its head (bytes 0-1) last. Thus a power cut loses only the record in progress (a read of
// it fails), and the numbers continue exactly. The ring erases a sector just before it starts the
// first page of the sector. This drops the oldest 352 records. An unwritten record slot reads all
// 0xFF, and no record has that value.
class FlashRing {
 public:
  static const size_t SECTOR = 4096;
  static const size_t PAGE = 256;
  static const size_t PAGE_HEAD = 8;  // the sequence number and the layout mark
  static const size_t PER_PAGE = (PAGE - PAGE_HEAD) / RECORD;
  static const size_t PAGES_PER_SECTOR = SECTOR / PAGE;
  explicit FlashRing(Flash &flash);
  // Finds the written pages (after a restart). False if the partition is too small.
  bool begin();
  uint32_t next_seq() const { return this->next_; }  // the first record that is not in flash
  uint32_t oldest_seq() const { return this->oldest_; }
  bool empty() const { return this->next_ == this->oldest_ && !this->any_; }
  // Writes the records of the RAM ring that are not in flash.
  void flush_from(const Store &ram);
  bool read(uint32_t seq, uint8_t out[RECORD]) const;
  // The maximum number of records in flash.
  size_t capacity() const { return (this->sectors_ - 1) * PAGES_PER_SECTOR * PER_PAGE; }
  void reset(uint32_t start_seq);  // empty, numbers from start_seq (erases the flash)

 protected:
  // False for an unwritten page. *marked: the page has this layout's mark.
  bool page_seq_(size_t page, uint32_t *seq, bool *marked = nullptr) const;
  Flash &f_;
  size_t sectors_{0};
  size_t pages_{0};
  size_t write_page_{0};  // the page the next write goes to
  size_t write_slot_{0};  // ...and its slot (0: the page is not started)
  uint32_t next_{0}, oldest_{0};
  size_t oldest_page_{0};
  bool any_{false};
};

// RAM ring plus flash ring as one store. A read uses RAM if RAM holds the record, else flash.
// Appends go to RAM. flush() writes to flash each record that flash does not hold yet.
class Combined : public Store {
 public:
  Combined(RamRing &ram, FlashRing *flash);  // flash may be nullptr
  void append(const uint8_t rec[RECORD]) override { this->ram_.append(rec); }
  bool read(uint32_t seq, uint8_t out[RECORD]) const override;
  uint32_t next_seq() const override { return this->ram_.next_seq(); }
  uint32_t oldest_seq() const override;
  void flush();

 protected:
  RamRing &ram_;
  FlashRing *flash_;
};

// Takes a sample every 15 s while the heater is in a recording state, with a marker at each start.
// It continues for an hour after the heater is off. A new run in that hour continues the same
// segment. At other times with the heater off, it takes a sample every 5 minutes, after an IDLE
// marker.
class Recorder {
 public:
  // keep: two words that a restart does not change (RTC memory), or nullptr. They hold the UTC end
  // of the hour after a run. Thus after a restart in that hour (an update), sampling continues.
  explicit Recorder(Store &store, uint32_t *keep = nullptr);
  // Call about once a second (any rate works). utc is 0 while the board does not know the time.
  // trusted is false while the time is an estimate.
  void tick(uint32_t now_ms, uint32_t utc, bool trusted, const Status &s);

 protected:
  void mark_(uint32_t now_ms, uint32_t utc, bool trusted, Mark why, uint32_t interval_s, const Status &s);
  void keep_(uint32_t end_utc);
  uint32_t kept_end_() const;
  Store &store_;
  uint32_t *keep_words_;
  bool in_segment_{false};
  bool utc_known_{false};  // the segment's marker has a trusted time
  bool started_{false};    // the heater answered since the board started
  bool after_run_{false};  // in the hour after a run
  bool was_running_{false};  // the last tick was in a recording state
  uint32_t interval_s_{INTERVAL_S};  // the interval of the segment
  uint32_t after_end_ms_{0};
  uint32_t last_ms_{0};
  uint32_t run_id_{0};      // the last run id seen (in State)
  bool new_run_{false};     // a new run id without a marker
  uint32_t since_mark_{0};  // samples since the last marker
};

// The HISTORY_READ answer after the result header: u32 first, u32 next, u8 interval s, u8 n, n
// records. Returns its length.
size_t encode_read(const Store &store, uint32_t from, uint8_t max, uint8_t *out, size_t cap);

}  // namespace history
}  // namespace flamekeeper
}  // namespace esphome
