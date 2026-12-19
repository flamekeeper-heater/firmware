// Host test for the history of readings: the record, the ring a restart keeps, the flash ring
// across a power cut, the recorder's 15 s cadence, markers and hour after a run, and the HISTORY_READ answer.
#include <cmath>
#include <cstring>
#include <vector>

#include "../bytes.h"
#include "../history.h"
#include "check.h"

namespace fk = esphome::flamekeeper;
namespace h = fk::history;

struct FakeFlash : h::Flash {
  std::vector<uint8_t> mem;
  int erases = 0;
  explicit FakeFlash(size_t n) : mem(n, 0xFF) {}
  size_t size() const override { return mem.size(); }
  bool read(size_t o, uint8_t *out, size_t n) const override {
    std::memcpy(out, mem.data() + o, n);
    return true;
  }
  size_t budget = SIZE_MAX;  // the bytes written before a power cut
  bool write(size_t o, const uint8_t *d, size_t n) override {
    for (size_t i = 0; i < n; i++) {
      if (budget == 0)
        return false;
      budget--;
      mem[o + i] &= d[i];  // flash only clears bits
    }
    return true;
  }
  bool erase_sector(size_t s) override {
    std::memset(mem.data() + s * 4096, 0xFF, 4096);
    erases++;
    return true;
  }
};

static void rec_of(uint32_t v, uint8_t out[h::RECORD]) {
  std::memset(out, 0, h::RECORD);
  fk::put_u32(out + 2, v);
}
static uint32_t val(const uint8_t r[h::RECORD]) { return fk::get_u32(r + 2); }

static fk::Status heating() {
  fk::Status s;
  s.answering = true;
  s.state = fk::HeaterState::HEATING;
  s.heat_exchanger_c = 142.5f;
  s.fan_rpm = 3150;
  s.pump_hz = 2.5f;
  s.glow_w = 0;
  s.glow_a = 0;
  s.room_c = 19.5f;
  s.supply_v = 12.625f;
  s.power_pct = 60;
  s.run_id = 0x00010001;  // boot 1, run 1
  return s;
}

static void test_record() {
  uint8_t r[h::RECORD];
  fk::Status s = heating();
  h::encode_sample(s, r);
  CHECK_EQ(fk::get_u16(r) & 0x0FFF, 1425 + 400);  // 0.1 C from -40.0 C
  CHECK_EQ(fk::get_u16(r) >> 12, int(fk::HeaterState::HEATING));
  CHECK(r[2] == 126 && r[3] == 50 && r[4] == 0 && r[5] == 0);  // 3150 rpm / 25, 2.5 Hz / 0.05
  CHECK_EQ(r[10], 0xFF);                                        // no glow target known
  s.glow_w = 87.4f;
  s.glow_target_w = 90;
  h::encode_sample(s, r);
  CHECK(r[4] == 87 && r[10] == 90);  // the glow plug: measured, then asked
  CHECK_EQ(r[6], 0x80);                                         // no intake sensor: unknown
  CHECK(int8_t(r[7]) == 39 && r[8] == 101 && r[9] == 60);       // 19.5 C x2, 12.625 V x8, 60 %
  // CO in 5 ppm steps while the sensor reads; unknown while it warms up.
  s.co_ppm = 37;
  s.co_state = uint8_t(fk::CoState::WARMING_UP);
  h::encode_sample(s, r);
  CHECK_EQ(r[11], 0xFF);
  s.co_state = uint8_t(fk::CoState::OK);
  h::encode_sample(s, r);
  CHECK_EQ(r[11], 7);
  s.co_ppm = 2000;
  s.co_state = uint8_t(fk::CoState::ALARM);
  h::encode_sample(s, r);
  CHECK_EQ(r[11], 254);
  s.heat_exchanger_c = NAN;
  s.state = fk::HeaterState::COOLING;
  h::encode_sample(s, r);
  CHECK_EQ(fk::get_u16(r), (int(fk::HeaterState::COOLING) << 12) | 0x0FFF);
  h::encode_marker(1768194000u, h::Mark::CLOCK_SET, false, h::INTERVAL_S, r);
  CHECK(fk::get_u16(r) == 0xF000 && fk::get_u32(r + 2) == 1768194000u && r[6] == 1 && fk::get_u16(r + 8) == 0 &&
        r[10] == 0 && r[11] == 0);
  h::encode_marker(1768194000u, h::Mark::IDLE, false, h::IDLE_INTERVAL_S, r);
  CHECK(r[6] == 5 && fk::get_u16(r + 8) == 300);
}

static void test_ram_ring() {
  std::vector<uint32_t> words(h::RamRing::HEADER_WORDS + 30, 0xDEADBEEF);  // 120 bytes: 10 records
  h::RamRing ring(words.data(), words.size(), 500);
  CHECK(!ring.kept() && ring.capacity() == 10 && ring.next_seq() == 500 && ring.oldest_seq() == 500);
  uint8_t r[h::RECORD];
  for (uint32_t i = 0; i < 14; i++) {
    rec_of(1000 + i, r);
    ring.append(r);
  }
  CHECK(ring.next_seq() == 514 && ring.oldest_seq() == 504);
  CHECK(!ring.read(503, r) && ring.read(504, r) && val(r) == 1004 && ring.read(513, r) && val(r) == 1013);
  // A restart keeps the ring: it finds the same words again.
  h::RamRing again(words.data(), words.size(), 0);
  CHECK(again.kept() && again.next_seq() == 514 && again.read(510, r) && val(r) == 1010);
  // The ring does not take what a power cut leaves (any content) for a ring.
  words[2] ^= 0x40;
  h::RamRing cut(words.data(), words.size(), 77);
  CHECK(!cut.kept() && cut.next_seq() == 77 && cut.oldest_seq() == 77);
}

static void test_recorder() {
  std::vector<uint32_t> words(h::RamRing::HEADER_WORDS + 250, 0);
  h::RamRing ring(words.data(), words.size(), 0);
  h::Recorder rec(ring);
  fk::Status off;
  off.answering = true;
  off.state = fk::HeaterState::OFF;
  rec.tick(0, 1768194000u, true, off);
  rec.tick(30000, 1768194030u, true, off);
  CHECK_EQ(ring.next_seq(), 2);  // off: a marker for the slow rate and its sample, the next 300 s on
  uint8_t r[h::RECORD];
  ring.read(0, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::BOARD_RESTART) && fk::get_u16(r + 8) == 300);
  fk::Status s = heating();
  rec.tick(60000, 1768194060u, true, s);  // a run starts: marker, then the first sample
  CHECK_EQ(ring.next_seq(), 4);
  ring.read(2, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && fk::get_u32(r + 2) == 1768194060u && r[6] == uint8_t(h::Mark::RUN));
  CHECK_EQ(fk::get_u16(r + 8), 0);  // 15 s
  for (uint32_t t = 61000; t <= 120000; t += 1000)
    rec.tick(t, 0, true, s);
  CHECK_EQ(ring.next_seq(), 4 + 4);  // one every 15 s: 75, 90, 105, 120 s

  // The heater heats already when the board starts (a run the board did not start: run id 0). The
  // clock is unknown at first, then set.
  std::vector<uint32_t> w2(h::RamRing::HEADER_WORDS + 250, 0);
  h::RamRing ring2(w2.data(), w2.size(), 0);
  h::Recorder rec2(ring2);
  fk::Status adopted = s;
  adopted.run_id = 0;
  rec2.tick(5000, 0, true, adopted);
  ring2.read(0, r);
  CHECK(fk::get_u32(r + 2) == 0 && r[6] == uint8_t(h::Mark::BOARD_RESTART));
  rec2.tick(9000, 1768194000u, true, adopted);
  ring2.read(2, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && fk::get_u32(r + 2) == 1768194000u && r[6] == uint8_t(h::Mark::CLOCK_SET));

  // The loop stalled past a sample: a new segment (RESUMED), so times stay 15 s apart.
  std::vector<uint32_t> w4(h::RamRing::HEADER_WORDS + 250, 0);
  h::RamRing ring4(w4.data(), w4.size(), 0);
  h::Recorder rec4(ring4);
  rec4.tick(1000, 1768194000u, true, s);   // marker, sample
  rec4.tick(16000, 1768194015u, true, s);  // sample
  rec4.tick(60000, 1768194059u, true, s);  // 44 s later: marker, sample
  CHECK_EQ(ring4.next_seq(), 5);
  ring4.read(3, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::RESUMED) && fk::get_u32(r + 2) == 1768194059u);

  // On an estimated clock (after a power cut) the marker says so; the real time starts a new one.
  std::vector<uint32_t> w3(h::RamRing::HEADER_WORDS + 250, 0);
  h::RamRing ring3(w3.data(), w3.size(), 0);
  h::Recorder rec3(ring3);
  rec3.tick(1000, 1700000000u, false, s);
  ring3.read(0, r);
  CHECK(r[7] == 0x01 && fk::get_u32(r + 2) == 1700000000u);
  rec3.tick(2000, 1768194000u, true, s);
  ring3.read(2, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[7] == 0x00 && r[6] == uint8_t(h::Mark::CLOCK_SET));
}

// Ticks once a second from `from` to before `to` (ms). The clock follows the ticks.
static void run(h::Recorder &rec, uint32_t from, uint32_t to, uint32_t utc0, const fk::Status &s) {
  for (uint32_t t = from; t < to; t += 1000)
    rec.tick(t, utc0 + t / 1000, true, s);
}

static void test_after_run() {
  const uint32_t U = 1768194000u;
  fk::Status s = heating(), off;
  off.answering = true;
  off.state = fk::HeaterState::OFF;
  uint8_t r[h::RECORD];

  // A run, then an hour of samples (state off) at the same 15 s, then one every 300 s.
  std::vector<uint32_t> w(h::RamRing::HEADER_WORDS + 840, 0);  // 280 records
  h::RamRing ring(w.data(), w.size(), 0);
  uint32_t keep[2] = {0, 0};
  h::Recorder rec(ring, keep);
  run(rec, 0, 30000, U, s);         // marker, samples at 0 and 15 s
  run(rec, 30000, 4000000, U, off);  // off from 30 s
  // A checkpoint after the 200th sample; at 3630 s the slow rate: a marker, samples at 3630 and 3930 s.
  CHECK_EQ(ring.next_seq(), 3 + 240 + 1 + 3);
  ring.read(3, r);
  CHECK_EQ(fk::get_u16(r) >> 12, int(fk::HeaterState::OFF));
  ring.read(244, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::IDLE) && fk::get_u32(r + 2) == U + 3630);
  CHECK(keep[0] == 0 && keep[1] != 0);  // the hour is over: nothing to carry on
  fk::Status s2 = s;
  s2.run_id = 0x00010002;
  run(rec, 4000000, 4001000, U, s2);  // the next run: a new segment
  ring.read(247, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::RUN) && fk::get_u16(r + 8) == 0);

  // When the same run heats again within the hour (a thermostat cycle), the records continue with
  // no marker.
  std::vector<uint32_t> w2(h::RamRing::HEADER_WORDS + 250, 0);
  h::RamRing ring2(w2.data(), w2.size(), 0);
  h::Recorder rec2(ring2);
  run(rec2, 0, 30000, U, s);
  run(rec2, 30000, 630000, U, off);
  run(rec2, 630000, 660000, U, s);
  CHECK_EQ(ring2.next_seq(), 1 + 44);  // one marker, a sample every 15 s for 660 s

  // An update restart 30 minutes in: the samples continue to the end of the hour.
  std::vector<uint32_t> w3(h::RamRing::HEADER_WORDS + 400, 0);
  h::RamRing ring3(w3.data(), w3.size(), 0);
  uint32_t keep3[2] = {0, 0};
  {
    h::Recorder before(ring3, keep3);
    run(before, 0, 30000, U, s);
    run(before, 30000, 1830000, U, off);  // 1800 s of the hour: 120 samples
  }
  CHECK_EQ(ring3.next_seq(), 3 + 120);
  h::RamRing again(w3.data(), w3.size(), 0);
  h::Recorder after(again, keep3);
  // The board is back 10 s later, its clock 1840 s after the start; the hour ends at U + 3630.
  for (uint32_t t = 2000; t < 2000000; t += 1000)
    after.tick(t, U + 1838 + t / 1000, true, off);
  again.read(123, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::BOARD_RESTART));
  CHECK_EQ(again.next_seq(), 123 + 1 + 120 + 2);  // the marker, samples 1840 s to 3625 s, then the slow rate
}

// Off, outside the hour after a run: a sample every 300 s, in segments with no run. A start that the
// heater did not act on leaves no marker. A restart while off keeps the slow rate.
static void test_idle() {
  const uint32_t U = 1768194000u;
  fk::Status off, s = heating();
  off.answering = true;
  off.state = fk::HeaterState::OFF;
  uint8_t r[h::RECORD];
  std::vector<uint32_t> w(h::RamRing::HEADER_WORDS + 250, 0);  // 100 records
  h::RamRing ring(w.data(), w.size(), 0);
  h::Recorder rec(ring);
  run(rec, 0, 3600000, U, off);  // an hour off: 12 samples after the marker
  CHECK_EQ(ring.next_seq(), 1 + 12);
  ring.read(0, r);
  CHECK(r[6] == uint8_t(h::Mark::BOARD_RESTART) && fk::get_u16(r + 8) == 300);  // off from the start
  fk::Status asked = off;
  asked.run_id = s.run_id;  // a start accepted, the heater still off
  run(rec, 3600000, 3610000, U, asked);
  CHECK_EQ(ring.next_seq(), 13 + 1);  // its 300 s sample, no marker
  run(rec, 3610000, 3620000, U, s);
  ring.read(14, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::RUN) && fk::get_u32(r + 2) == U + 3610);
  // The heater stops answering while off, then answers again: why 5, the slow rate.
  std::vector<uint32_t> w2(h::RamRing::HEADER_WORDS + 250, 0);
  h::RamRing ring2(w2.data(), w2.size(), 0);
  h::Recorder rec2(ring2);
  fk::Status lost = off;
  lost.answering = false;
  run(rec2, 0, 1000, U, off);
  run(rec2, 1000, 900000, U, lost);
  run(rec2, 900000, 901000, U, off);
  ring2.read(2, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::IDLE) && fk::get_u32(r + 2) == U + 900);
  // A loop stalled for 10 minutes while off: a new segment.
  run(rec2, 1600000, 1601000, U, off);
  ring2.read(4, r);
  CHECK(fk::get_u16(r) >> 12 == h::MARKER && r[6] == uint8_t(h::Mark::RESUMED) && fk::get_u16(r + 8) == 300);
}

// The apps split runs only on why 0. It comes at every new run id, at any point in the segment, and
// nowhere else. A checkpoint keeps a time in the ring and splits nothing.
static void test_markers() {
  const uint32_t U = 1768194000u;
  fk::Status s = heating(), off, stopping = heating(), fan = heating();
  off.answering = true;
  off.state = fk::HeaterState::OFF;
  stopping.state = fk::HeaterState::STOPPING;
  fan.state = fk::HeaterState::FAN_ONLY;
  uint8_t r[h::RECORD];
  auto why_at = [](h::RamRing &ring, uint32_t seq, uint8_t *r) {
    ring.read(seq, r);
    return fk::get_u16(r) >> 12 == h::MARKER ? int(r[6]) : -1;
  };

  std::vector<uint32_t> w(h::RamRing::HEADER_WORDS + 400, 0);  // 145 records
  h::RamRing ring(w.data(), w.size(), 0);
  h::Recorder rec(ring);
  run(rec, 0, 30000, U, s);            // run 1: marker, 2 samples
  run(rec, 30000, 60000, U, fan);      // heat -> fan, the same run: samples only
  run(rec, 60000, 90000, U, stopping);  // stopping, the same run
  CHECK_EQ(ring.next_seq(), 1 + 6);
  fk::Status again = fan;
  again.run_id = 0x00010002;           // heat asked in fan only: no marker while still in fan only
  run(rec, 90000, 105000, U, again);
  CHECK_EQ(ring.next_seq(), 1 + 7);
  again.state = fk::HeaterState::STARTING;  // the heater leaves fan only: the new run's marker
  run(rec, 105000, 120000, U, again);
  CHECK_EQ(why_at(ring, 8, r), int(h::Mark::RUN));
  CHECK_EQ(fk::get_u32(r + 2), U + 105);
  run(rec, 120000, 240000, U, off);    // off: the hour after the run, the same segment
  fk::Status third = s;
  third.run_id = 0x00010003;           // a new run within that hour
  const uint32_t before = ring.next_seq();
  run(rec, 240000, 250000, U, third);
  CHECK_EQ(why_at(ring, before, r), int(h::Mark::RUN));
  // The heater stops answering for a minute mid-run: the records start again, not a new run.
  fk::Status lost = third;
  lost.answering = false;
  run(rec, 250000, 310000, U, lost);
  const uint32_t back = ring.next_seq();
  run(rec, 310000, 320000, U, third);
  CHECK_EQ(why_at(ring, back, r), int(h::Mark::RESUMED));

  // A thermostat pause (state 9) is the same run: 15 s samples through it, with the state in the
  // head, no marker at the stop or at the restart.
  fk::Status paused = third;
  paused.state = fk::HeaterState::PAUSED;
  const uint32_t pause_from = ring.next_seq();
  run(rec, 320000, 350000, U, paused);
  run(rec, 350000, 380000, U, third);
  run(rec, 380000, 410000, U, paused);
  CHECK_EQ(ring.next_seq(), pause_from + 6);
  for (uint32_t q = pause_from; q < pause_from + 6; q++)
    CHECK_EQ(why_at(ring, q, r), -1);
  ring.read(pause_from, r);
  CHECK_EQ(fk::get_u16(r) >> 12, uint8_t(fk::HeaterState::PAUSED));

  // A long run: a checkpoint after every 200 samples, at the time of the sample that follows it,
  // the samples still 15 s apart; on an estimated clock it says so.
  std::vector<uint32_t> w2(h::RamRing::HEADER_WORDS + 2000, 0);  // 800 records
  h::RamRing ring2(w2.data(), w2.size(), 0);
  h::Recorder rec2(ring2);
  for (uint32_t t = 0; t < 450 * 15000; t += 1000)
    rec2.tick(t, U + t / 1000, t < 6000000, s);  // the clock an estimate after 6000 s
  CHECK_EQ(why_at(ring2, 0, r), int(h::Mark::RUN));
  CHECK_EQ(why_at(ring2, 201, r), int(h::Mark::CHECKPOINT));
  CHECK_EQ(fk::get_u32(r + 2), U + 200 * 15);
  CHECK_EQ(r[7], 0);
  CHECK_EQ(why_at(ring2, 202, r), -1);
  CHECK_EQ(why_at(ring2, 402, r), int(h::Mark::CHECKPOINT));
  CHECK_EQ(fk::get_u32(r + 2), U + 400 * 15);
  CHECK_EQ(r[7], 1);
  CHECK_EQ(ring2.next_seq(), 1 + 450 + 2);  // 450 samples, a marker and two checkpoints
}

static void test_flash_ring() {
  // A ring written with another record layout (no layout mark in its pages) is erased at the start.
  FakeFlash old(2 * 4096);
  std::memset(old.mem.data(), 0, 4 + 25 * 10);  // the first page of a ring of 10-byte records
  h::FlashRing fr_old(old);
  CHECK(fr_old.begin() && fr_old.empty() && old.mem[0] == 0xFF && old.mem[4] == 0xFF);

  FakeFlash flash(4 * 4096);  // 4 sectors: 3 x 352 records kept at most
  const uint32_t per_sector = h::FlashRing::PAGES_PER_SECTOR * h::FlashRing::PER_PAGE;
  std::vector<uint32_t> words(h::RamRing::HEADER_WORDS + 400, 0);  // 145 records in RAM
  h::RamRing ram(words.data(), words.size(), 0);
  h::FlashRing fr(flash);
  CHECK(fr.begin() && fr.empty());
  h::Combined store(ram, &fr);
  uint8_t r[h::RECORD];
  for (uint32_t i = 0; i < 2000; i++) {
    rec_of(i, r);
    store.append(r);
    store.flush();
  }
  CHECK_EQ(store.next_seq(), 2000);
  CHECK_EQ(fr.next_seq(), 2000);
  // Flash holds from the start of its oldest kept sector; RAM the last 145.
  CHECK(store.oldest_seq() >= 2000 - 4 * per_sector && store.oldest_seq() <= 2000 - 3 * per_sector);
  CHECK(store.read(store.oldest_seq(), r) && val(r) == store.oldest_seq());
  CHECK(store.read(1700, r) && val(r) == 1700 && store.read(1999, r) && val(r) == 1999);

  // A power cut: the RAM ring holds garbage, and the board reads the flash again. The store writes
  // each record when it comes, so no record is lost. The numbers continue exactly: one number never
  // means two records.
  for (uint32_t i = 2000; i < 2010; i++) {
    rec_of(i, r);
    store.append(r);
    store.flush();
  }
  std::fill(words.begin(), words.end(), 0x12345678u);
  h::RamRing ram2(words.data(), words.size(), 0);
  h::FlashRing fr2(flash);
  CHECK(fr2.begin() && !fr2.empty() && fr2.next_seq() == 2010);
  h::Combined store2(ram2, &fr2);
  CHECK(store2.next_seq() == 2010 && store2.read(2009, r) && val(r) == 2009 && store2.read(1600, r));
  // On from there, into the half-written page.
  rec_of(2010, r);
  store2.append(r);
  store2.flush();
  CHECK(store2.read(2010, r) && val(r) == 2010 && fr2.next_seq() == 2011);
  // An update restart keeps both: nothing lost.
  rec_of(2011, r);
  store2.append(r);
  h::RamRing ram3(words.data(), words.size(), 0);
  h::FlashRing fr3(flash);
  CHECK(fr3.begin() && fr3.next_seq() == 2011);
  h::Combined store3(ram3, &fr3);
  store3.flush();
  CHECK(ram3.kept() && store3.next_seq() == 2012 && store3.read(2011, r) && val(r) == 2011 && fr3.next_seq() == 2012);

  // A power cut in the write of a record, at each byte: the record is lost and the read answer skips
  // it, the numbers continue exactly, and no part of it is served.
  const std::vector<uint8_t> before = flash.mem;
  const std::vector<uint32_t> kept = words;
  for (size_t cut = 0; cut < h::RECORD; cut++) {
    flash.mem = before;
    words = kept;
    flash.budget = cut;
    h::RamRing ram4(words.data(), words.size(), 0);
    h::FlashRing fr4(flash);
    CHECK(fr4.begin());
    h::Combined store4(ram4, &fr4);
    rec_of(2012, r);
    r[0] = 0x2A, r[1] = 0x31;  // a sample's head: heating, 25.8 C
    store4.append(r);
    store4.flush();
    flash.budget = SIZE_MAX;
    std::fill(words.begin(), words.end(), 0x12345678u);
    h::RamRing ram5(words.data(), words.size(), 0);
    h::FlashRing fr5(flash);
    CHECK(fr5.begin());
    h::Combined store5(ram5, &fr5);
    CHECK_EQ(store5.next_seq(), (cut == 0 ? 2012u : 2013u));
    CHECK(!store5.read(2012, r));
    rec_of(2013, r);
    store5.append(r);
    store5.flush();
    uint8_t out[132];
    h::encode_read(store5, 2012, 11, out, sizeof(out));
    CHECK(fk::get_u32(out) == (cut == 0 ? 2012u : 2013u) && out[9] == 1 && val(out + 10) == 2013);
  }
  // A sample of a paused run (state 9) reads back from the flash after a restart.
  {
    std::fill(words.begin(), words.end(), 0x12345678u);
    h::RamRing ram6(words.data(), words.size(), 0);
    h::FlashRing fr6(flash);
    CHECK(fr6.begin());
    h::Combined store6(ram6, &fr6);
    const uint32_t seq = store6.next_seq();
    rec_of(seq, r);
    r[0] = 0x2A, r[1] = 0x91;  // paused, 25.8 C
    store6.append(r);
    store6.flush();
    std::fill(words.begin(), words.end(), 0x12345678u);
    h::RamRing ram7(words.data(), words.size(), 0);
    h::FlashRing fr7(flash);
    CHECK(fr7.begin());
    h::Combined store7(ram7, &fr7);
    CHECK(store7.read(seq, r) && r[1] == 0x91 && val(r) == seq);
  }
}

static void test_read_answer() {
  std::vector<uint32_t> words(h::RamRing::HEADER_WORDS + 300, 0);  // 100 records
  h::RamRing ring(words.data(), words.size(), 0);
  uint8_t r[h::RECORD];
  for (uint32_t i = 0; i < 130; i++) {
    rec_of(i, r);
    ring.append(r);
  }
  uint8_t out[132];
  size_t n = h::encode_read(ring, 0, 255, out, sizeof(out));  // too old: from the oldest; at most 10
  CHECK(n == 10 + 10 * h::RECORD && fk::get_u32(out) == 30 && fk::get_u32(out + 4) == 130);
  CHECK(out[8] == 15 && out[9] == 10 && val(out + 10) == 30 && val(out + 10 + 9 * h::RECORD) == 39);
  n = h::encode_read(ring, 125, 11, out, sizeof(out));  // the last five
  CHECK(n == 10 + 5 * h::RECORD && out[9] == 5 && val(out + 10) == 125);
  n = h::encode_read(ring, 500, 11, out, 129);  // nothing newer
  CHECK(n == 10 && fk::get_u32(out) == 130 && out[9] == 0);
}

int main() {
  test_record();
  test_ram_ring();
  test_recorder();
  test_after_run();
  test_idle();
  test_markers();
  test_flash_ring();
  test_read_answer();
  return report("history");
}
