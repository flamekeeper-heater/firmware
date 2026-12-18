#include "automation.h"
#include "ble_protocol.h"
#include "bytes.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <utility>

namespace esphome {
namespace flamekeeper {

namespace {

// An alert's text goes out in one Bluetooth result (PROTOCOL.md): RESULT_MAX minus the
// header, the alert bit and the log sequence number.
const size_t ALERT_TEXT_MAX = 124;
// A supply below the low battery cut-off for this long stops the heater: a short dip does not.
const uint32_t BATTERY_LOW_DELAY_MS = 30 * 1000;
// A refused automatic start's reason, as the disarm alert quotes it.
const size_t WHY_MAX = 96;

// Days since 1970-01-01 of a civil date (Howard Hinnant's days_from_civil).
int32_t days_from_civil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = unsigned(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + int32_t(doe) - 719468;
}

// A POSIX TZ string the C library can read: printable, from the characters such strings use.
bool tz_ok(const char *tz) {
  size_t n = std::strlen(tz);
  if (n == 0 || n > Automation::TZ_MAX)
    return false;
  if (!((tz[0] >= 'A' && tz[0] <= 'Z') || (tz[0] >= 'a' && tz[0] <= 'z') || tz[0] == '<'))
    return false;
  for (size_t i = 0; i < n; i++) {
    char ch = tz[i];
    bool ok = (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') ||
              std::strchr("<>+-,./:", ch) != nullptr;
    if (!ok)
      return false;
  }
  return true;
}

bool burning(HeaterState s) { return s == HeaterState::STARTING || s == HeaterState::HEATING; }

// A fault's name inside a sentence: its first letter in lower case.
struct FaultLower {
  char c[48];
  explicit FaultLower(Fault f) {
    std::snprintf(this->c, sizeof(this->c), "%s", fault_name(f));
    this->c[0] = char(std::tolower(uint8_t(this->c[0])));
  }
};

}  // namespace

const char *alert_name(uint8_t bit) {
  static const char *const NAMES[] = {"Fuel low",
                                      "Fuel too low to run",
                                      "Burn problem",
                                      "Automatic starts off",
                                      "No reading from the room sensor",
                                      "Clock not set",
                                      "Frost protection has no room temperature",
                                      "Battery low",
                                      "Glow plug wearing out",
                                      "Carbon buildup is high",
                                      "CO alarm",
                                      "CO sensor fault",
                                      "Glow plug may be the wrong type",
                                      "Fan-only or priming fault",
                                      "Safety chip update failed"};
  return bit < sizeof(NAMES) / sizeof(NAMES[0]) ? NAMES[bit] : nullptr;
}

Automation::Automation(Controller &controller) : c_(controller), checkup_(controller) {
  this->c_.set_automation(this);
  this->checkup_.on_step([this](uint8_t step) { this->c_.emit_event(Event::CHECKUP_STEP, Result::OK, step, ""); });
  this->checkup_.on_end([this](uint8_t step, uint8_t why, uint8_t looks) {
    this->log_(LogKind::CHECKUP, Source::PHONE, step, uint32_t(why) << 8 | looks);
  });
  // Low fuel refuses every start, from every source.
  this->c_.add_start_check([this](Source, Mode) { return this->start_check_(); });
  // Tank tracking turned on (the tank size from 0 to a value): the tank counts as full then, not as
  // the size less all the fuel burned before. The log entry gives the apps the fill time.
  this->c_.on_tuning_changed([this](const Tuning &t) {
    const float tank = t.tank_ml();
    if (this->tank_seen_ml_ == 0.0f && tank > 0.0f) {
      this->meter_.set_tank(0.0f);
      this->save_meter_();
      this->log_(LogKind::TANK_SET, Source::BOARD, 100, 0);
    }
    this->tank_seen_ml_ = tank;
  });
  this->c_.on_stop_asked([this](Source source, Mode was) {
    this->stop_asked_ = true;
    if (!is_automatic(source) && !this->own_stop_)
      this->person_off_ = true;
    // a: the mode it stops. The board's own stops carry their source (timer, frost, board).
    this->log_(LogKind::STOP_ASKED, source, uint16_t(was), 0);
  });
  // Each change of mode has one log entry: a heat start is RUN_STARTED, the other changes are
  // MODE_CHANGED (a stop is STOP_ASKED or STOPPED_BY_ITSELF).
  this->c_.on_mode_changed([this](Source source, Mode from, Mode to, HeatMode heat) {
    const uint32_t b = to == Mode::HEAT ? uint32_t(heat) : 0;
    this->log_(to == Mode::HEAT && from != Mode::HEAT ? LogKind::RUN_STARTED : LogKind::MODE_CHANGED, source,
               uint16_t(to), b);
  });
  this->c_.on_event([this](Event e, Result, uint16_t id, const char *text) {
    if (e == Event::FAILSAFE_STOP)
      this->stop_asked_ = true;
    if (e == Event::START_REFUSED) {
      this->log_(LogKind::START_REFUSED, this->c_.status().run_source, id, 0);
      this->start_refused_ = true;
      this->start_refused_text_ = text;  // a fixed text (the reason table's)
    }
  });
  this->c_.on_refresh([this](Status &s) {
    s.alerts = this->alerts_;
    uint8_t a = 0;
    if (this->c_.tuning().extra(FR_ENABLED) != 0)
      a |= automatic::FROST_ON;
    if (this->disarmed_)
      a |= automatic::DISARMED;
    if (this->trusted_)
      a |= automatic::CLOCK_KNOWN;  // trusted: timers can run
    for (const TimerSpec &t : this->timers_)
      if (t.enabled())
        a |= automatic::TIMER_ENABLED;
    s.automatic = a;
    s.fuel_left = this->fuel_left_();
    s.soot_pct = this->soot_percent();
    s.soot_draining = this->soot_draining_;
    const bool timer = this->auto_run_ == Source::TIMER && this->timer_slot_ >= 0;
    s.timer_slot = timer ? uint8_t(this->timer_slot_) : 0xFF;
    s.run_end_utc = this->run_end_utc_;
    s.start_at_utc = this->start_at_utc_;
    s.start_at_min = this->start_at_.minutes;
  });
}

Outcome Automation::start_check_() const {
  HeaterStatus s;  // the heater's own, now (the controller's copy is from the last tick)
  this->c_.heater()->read_status(s);
  const int stop = this->c_.tuning().extra(F_STOP_AT);
  const uint8_t left = this->fuel_left_();
  if (stop > 0 && left != 0xFF && left <= stop)
    return Outcome::refuse(Result::REFUSED, "fuel too low to run: fill the tank, then tap Tank filled");
  if (s.fault == Fault::CO || s.co_state == uint8_t(CoState::ALARM))
    return Outcome::refuse(Result::REFUSED, "CO alarm: ventilate the space. Reset the heater fault only once the air is clean");
  const float cutoff = this->c_.tuning().extra(B_CUTOFF) / 10.0f;
  if (cutoff > 0.0f && s.answering && std::isfinite(s.supply_v) && s.supply_v < cutoff + CUTOFF_START_V) {
    std::snprintf(this->start_text_, sizeof(this->start_text_), "battery low (%.1f V): charge it first", s.supply_v);
    return Outcome::refuse(Result::REFUSED, this->start_text_);
  }
  return Outcome::ok();
}

void Automation::log_(LogKind kind, Source source, uint16_t a, uint32_t b) {
  this->log_book_.add(kind, uint8_t(source), a, b, this->utc(this->c_.now()));
  if (kind == LogKind::ALERT)
    this->snapshot_(this->log_book_.newest(), uint8_t(b));
  else if (kind == LogKind::FAULT)
    this->snapshot_(this->log_book_.newest(), snap::HEATER_FAULT);
  else if (kind == LogKind::STOPPED_BY_ITSELF)
    this->snapshot_(this->log_book_.newest(), this->stop_snap_);
  else if (kind == LogKind::SELF_TEST_FAILED)
    this->snapshot_(this->log_book_.newest(), snap::SELF_TEST);
}

// LNK-14: a failed power-up test makes one event. The safety MCU's records join the snapshot of
// the event they belong to: a run fault the newest snapshot of a fault or a stop, the power-up test
// the newest of a failed test, each written in the last MCU_REC_WAIT_MS and holding none yet.
void Automation::step_mcu_(uint32_t now, const Status &s) {
  if (s.self_test_failed == 0)
    this->self_test_logged_ = 0;
  else if (s.self_test_failed != this->self_test_logged_) {
    this->self_test_logged_ = s.self_test_failed;
    this->log_(LogKind::SELF_TEST_FAILED, Source::NONE, s.self_test_failed, 0);
  }
  Heater *h = this->c_.heater();
  for (uint8_t which = 0; which < 2; which++) {
    if (h != nullptr && h->take_mcu_snapshot(which, this->mcu_rec_[which])) {
      this->mcu_rec_held_[which] = true;
      this->mcu_rec_ms_[which] = now;
    }
    if (!this->mcu_rec_held_[which])
      continue;
    if (uint32_t(now - this->mcu_rec_ms_[which]) >= MCU_REC_WAIT_MS) {
      this->mcu_rec_held_[which] = false;
      continue;
    }
    const int slot = this->snap_last_;
    Snapshot snap;
    if (slot < 0 || !this->snap_load_ || uint32_t(now - this->snap_last_ms_) >= MCU_REC_WAIT_MS ||
        !this->snap_load_(size_t(slot), snap) || snap.check != SNAPSHOT_CHECK || snap.mcu)
      continue;
    const bool fits = which == 0 ? (snap.reason == snap::HEATER_FAULT || snap.reason == snap::STOPPED_BY_ITSELF ||
                                    snap.reason == snap::HEATER_STOPPED)
                                 : snap.reason == snap::SELF_TEST;
    if (!fits)
      continue;
    snap.mcu = 1;
    std::memcpy(snap.mcu_rec, this->mcu_rec_[which], MCU_SNAPSHOT_SIZE);
    this->snap_save_(size_t(slot), snap);
    this->mcu_rec_held_[which] = false;
  }
}

// ---------------------------------------------------------------- snapshots

static_assert(sizeof(Automation::Snapshot::state) == ble::STATE_SIZE, "State's size");
static_assert(sizeof(Automation::Snapshot::telemetry) == ble::TELEMETRY_SIZE, "Telemetry's size");

void Automation::use_snapshots(SnapshotLoad &&load, SnapshotSave &&save) {
  this->snap_load_ = std::move(load);
  this->snap_save_ = std::move(save);
  Snapshot s;
  for (size_t i = 0; i < SNAPSHOTS; i++) {
    const bool ok = this->snap_load_ && this->snap_load_(i, s) && s.check == SNAPSHOT_CHECK && s.seq != 0;
    this->snap_seq_[i] = ok ? s.seq : 0;
    this->snap_n_[i] = ok ? s.n : 0;
  }
}

bool Automation::snapshot(uint32_t seq, Snapshot &out) const {
  if (seq == 0 || !this->snap_load_)
    return false;
  for (size_t i = 0; i < SNAPSHOTS; i++)
    if (this->snap_seq_[i] != 0 && seq >= this->snap_seq_[i] && seq - this->snap_seq_[i] < this->snap_n_[i])
      return this->snap_load_(i, out) && out.check == SNAPSHOT_CHECK && out.seq == this->snap_seq_[i];
  return false;
}

void Automation::snapshot_(uint32_t seq, uint8_t reason) {
  if (!this->snap_save_)
    return;
  const uint32_t now = this->c_.now();
  Snapshot s{};
  int slot = this->snap_last_;
  // Logged in the same step right after the last one: the same snapshot covers it.
  const bool more = slot >= 0 && now == this->snap_last_ms_ && this->snap_seq_[slot] != 0 &&
                    seq == this->snap_seq_[slot] + this->snap_n_[slot] && this->snap_n_[slot] < 255 &&
                    this->snap_load_ && this->snap_load_(size_t(slot), s) && s.seq == this->snap_seq_[slot];
  if (more) {
    s.n++;
    put_u16(s.state + 18, this->alerts_);  // State's alerts: with the one this entry raised
  } else {
    slot = 0;  // an empty slot, else the oldest
    for (size_t i = 1; i < SNAPSHOTS && this->snap_seq_[slot] != 0; i++)
      if (this->snap_seq_[i] == 0 || this->snap_seq_[i] < this->snap_seq_[slot])
        slot = int(i);
    s = Snapshot{};
    s.check = SNAPSHOT_CHECK;
    s.seq = seq;
    s.n = 1;
    s.reason = reason;
    // A stop shows the run's last readings, not the stopped heater's.
    Status st = this->snap_last_run_ ? this->last_run_ : this->c_.status();
    st.alerts = this->alerts_;  // the bit just raised, before the next refresh
    ble::encode_state(st, s.state);
    ble::encode_telemetry(st, s.telemetry);
  }
  if (!s.burn && reason >= snap::FAST_FALL && reason <= snap::FADE_STOP) {
    // The window the burn check judged: its top, then each sample as whole degrees below it.
    s.burn = 1;
    uint8_t *w = s.window;
    float top = -1000.0f;
    for (size_t i = 0; i < this->hx_count_; i++)
      top = std::max(top, this->hx_window_[i]);
    const long top_c = this->hx_count_ != 0 ? std::lround(top) : 0x8000;
    put_u16(w, uint16_t(int16_t(top_c)));
    w[2] = uint8_t(this->hx_count_);
    for (size_t i = 0; i < this->hx_count_ && i < 30; i++) {
      const long below = std::lround(top - this->hx_window_[i]);
      w[3 + i] = uint8_t(below < 0 ? 0 : (below > 255 ? 255 : below));
    }
    w[33] = uint8_t(this->hx_since_cut_);
    w[34] = std::isfinite(this->fuel_ref_hz_) ? uint8_t(std::min(254L, std::lround(this->fuel_ref_hz_ * 10.0f))) : 0xFF;
    put_u16(w + 35, std::isfinite(this->air_ref_rpm_) ? uint16_t(std::min(65534L, std::lround(this->air_ref_rpm_)))
                                                       : uint16_t(0xFFFF));
    const uint32_t steady_s = this->heating_since_ms_ != 0 ? (now - this->steady_since_ms_) / 1000 : 0;
    put_u16(w + 37, uint16_t(std::min<uint32_t>(steady_s, 65535)));
  }
  this->snap_seq_[slot] = s.seq;
  this->snap_n_[slot] = s.n;
  this->snap_last_ = slot;
  this->snap_last_ms_ = now;
  this->snap_save_(size_t(slot), s);
}

// ---------------------------------------------------------------- clock

namespace {
int rank(ClockSource s) {
  switch (s) {
    case ClockSource::NTP: return 3;
    case ClockSource::HOME_ASSISTANT: return 2;
    case ClockSource::APP: return 1;
    default: return 0;
  }
}
}  // namespace

Outcome Automation::set_clock(uint32_t utc, ClockSource source, uint32_t now) {
  if (utc < EARLIEST_UTC)
    return Outcome::refuse(Result::OUT_OF_RANGE, "the time is before 2025");
  if (rank(source) == 0)
    return Outcome::refuse(Result::OUT_OF_RANGE, "not a source of the time");
  // A higher-ranked source that set the clock recently wins: a phone or Home Assistant cannot move
  // a good NTP time (two phones in two zones agree on UTC in any case).
  if (this->trusted_ && rank(source) < rank(this->best_source_) && uint32_t(now - this->best_ms_) / 1000 < RANK_HOLD_S)
    return Outcome::ok();
  const uint32_t was = this->utc(now);
  const bool was_trusted = this->trusted_;
  const int32_t delta = was != 0 ? int32_t(int64_t(utc) - int64_t(was)) : 0;
  const uint32_t off = uint32_t(delta < 0 ? -int64_t(delta) : delta);
  const bool source_changed = source != this->clock_source_;
  this->clock_source_ = source;  // CLOCK_GET names whoever set it last
  this->best_source_ = source;
  this->best_ms_ = now;
  this->utc_base_ = utc;
  this->utc_base_ms_ = now;
  this->trusted_ = true;
  if (!was_trusted) {
    // From this point, the clock is trusted. The board skipped the timer starts in the untrusted
    // period (since the board started). It logs them and starts none of them late.
    const uint32_t up_s = now / 1000;
    this->log_skipped_(utc > up_s ? utc - up_s : 0, utc);
    this->sched_from_utc_ = utc;
  } else if (this->run_end_utc_ != 0 && off > CLOCK_LOG_S) {
    // A correction keeps the minutes left of the current run as they were set.
    this->run_end_utc_ = uint32_t(int64_t(this->run_end_utc_) + delta);
  }
  this->apply_tz_();
  if (this->clock_cb_)
    this->clock_cb_(utc, true, source);
  if (source_changed)
    this->save_();
  if (was == 0 || !was_trusted || off > CLOCK_LOG_S)
    this->log_(LogKind::CLOCK_SET, Source::NONE, uint16_t(source), uint32_t(delta));
  if (!was_trusted || !this->time_saved_) {
    this->time_saved_ = true;
    this->time_saved_ms_ = now;
    if (this->time_save_cb_)
      this->time_save_cb_(utc);
  }
  return Outcome::ok();
}

void Automation::log_skipped_(uint32_t from, uint32_t to) {
  for (size_t i = 0; i < TIMERS; i++) {
    TimerSpec &t = this->timers_[i];
    if (!t.enabled())
      continue;
    uint32_t start = 0;
    if (t.one_off()) {
      if (t.once_utc >= from && t.once_utc < to)
        start = t.once_utc;
    } else {
      for (int days_ago = 0; days_ago <= 7 && start == 0; days_ago++) {
        const uint32_t st = this->weekly_start_(t, to, days_ago);
        if (st != 0 && st >= from && st < to)
          start = st;
      }
    }
    if (start == 0)
      continue;
    this->fired_[i] = start;  // not started late
    this->log_(LogKind::TIMER_SKIPPED, Source::NONE, uint16_t(i), start);
  }
}

Outcome Automation::set_time_zone(const char *posix, const char *name) {
  if (posix == nullptr || posix[0] == '\0' || std::strlen(posix) > TZ_MAX || !tz_ok(posix))
    return Outcome::refuse(Result::OUT_OF_RANGE, "the time zone is not a POSIX TZ string");
  if (name == nullptr || std::strlen(name) > ZONE_NAME_MAX)
    return Outcome::refuse(Result::OUT_OF_RANGE, "the zone name has at most 40 characters");
  for (const char *c = name; *c != '\0'; c++)
    if (*c < 0x21 || *c > 0x7E)
      return Outcome::refuse(Result::OUT_OF_RANGE, "the zone name is an IANA name");
  if (this->tz_ == posix && this->zone_name_ == name)
    return Outcome::ok();
  this->tz_ = posix;
  this->apply_tz_();
  this->save_();
  if (this->zone_name_ != name) {
    this->zone_name_ = name;
    if (this->zone_name_cb_)
      this->zone_name_cb_(this->zone_name_);
  }
  this->c_.refresh();
  return Outcome::ok();
}

void Automation::load_zone_name(const char *name) {
  if (name != nullptr && std::strlen(name) <= ZONE_NAME_MAX)
    this->zone_name_ = name;
}

void Automation::restore_clock(uint32_t utc, uint32_t now, bool trusted, ClockSource source) {
  this->utc_base_ = utc;
  this->utc_base_ms_ = now;
  this->trusted_ = trusted;
  this->clock_source_ = trusted ? source : ClockSource::SAVED;
  if (trusted) {
    // The kept time holds no rank: the board's own clock drifts over a restart, so any source of
    // the time corrects it at once, also a phone where the kept time came from NTP.
    this->best_source_ = ClockSource::NONE;
    // The board does not resume an occurrence that began before the restart.
    this->sched_from_utc_ = utc - now / 1000;
  }
  this->apply_tz_();
}

void Automation::restore_estimated(uint32_t utc, uint32_t now) {
  this->utc_base_ = utc;
  this->utc_base_ms_ = now;
  this->trusted_ = false;
  this->clock_source_ = ClockSource::SAVED;
  if (this->clock_cb_)
    this->clock_cb_(utc, false, ClockSource::SAVED);
  this->apply_tz_();
}

uint32_t Automation::utc(uint32_t now) const {
  if (this->utc_base_ == 0)
    return 0;
  // A time before the base (a record stamped with a tick older than a restored clock) counts back.
  // step_() moves the base forward each hour, so the difference stays well inside the int32 range.
  const int32_t d = int32_t(now - this->utc_base_ms_);
  if (d >= 0)
    return this->utc_base_ + uint32_t(d) / 1000;
  return this->utc_base_ - uint32_t(-int64_t(d) / 1000);
}

void Automation::apply_tz_() const {
  // The board's own zone, over whatever a time platform set (Home Assistant's pushes its zone); UTC
  // until one is set.
  const char *want = this->tz_.empty() ? "UTC0" : this->tz_.c_str();
  const char *cur = std::getenv("TZ");
  if (cur != nullptr && std::strcmp(cur, want) == 0)
    return;
  setenv("TZ", want, 1);
  tzset();
}

namespace {
// The local offset from UTC at t, s (the C library's zone).
int32_t offset_at(uint32_t t) {
  time_t tt = time_t(t);
  struct tm tm {};
  localtime_r(&tt, &tm);
  const int64_t local = int64_t(days_from_civil(tm.tm_year + 1900, unsigned(tm.tm_mon + 1), unsigned(tm.tm_mday))) * 86400 +
                        tm.tm_hour * 3600 + tm.tm_min * 60 + tm.tm_sec;
  return int32_t(local - int64_t(t));
}
}  // namespace

void Automation::zone_info(uint32_t utc, int32_t *offset_now, uint32_t *next, int32_t *offset_after) const {
  this->apply_tz_();
  *next = 0;
  *offset_now = utc != 0 ? offset_at(utc) : 0;
  *offset_after = *offset_now;
  if (utc == 0)
    return;
  // The next change of offset within a year: by days, then to the second.
  uint32_t lo = utc;
  for (int d = 1; d <= 370; d++) {
    const uint32_t hi = utc + uint32_t(d) * 86400;
    if (offset_at(hi) == *offset_now) {
      lo = hi;
      continue;
    }
    uint32_t a = lo, b = hi;  // offset(a) == now, offset(b) != now
    while (b - a > 1) {
      const uint32_t m = a + (b - a) / 2;
      (offset_at(m) == *offset_now ? a : b) = m;
    }
    *next = b;
    *offset_after = offset_at(b);
    return;
  }
}

int32_t Automation::local_day_(uint32_t utc) const {
  if (utc == 0)
    return 0;
  this->apply_tz_();
  time_t t = time_t(utc);
  struct tm tm {};
  localtime_r(&t, &tm);
  return days_from_civil(tm.tm_year + 1900, unsigned(tm.tm_mon + 1), unsigned(tm.tm_mday));
}

uint32_t Automation::weekly_start_(const TimerSpec &t, uint32_t utc, int days_ago) const {
  time_t at = time_t(utc) - time_t(days_ago) * 86400;
  struct tm tm {};
  localtime_r(&at, &tm);
  const int bit = (tm.tm_wday + 6) % 7;  // Monday = bit 0
  if (!(t.days & (1u << bit)))
    return 0;
  tm.tm_hour = t.start_min / 60;
  tm.tm_min = t.start_min % 60;
  tm.tm_sec = 0;
  tm.tm_isdst = -1;
  time_t start = mktime(&tm);
  return start <= 0 ? 0 : uint32_t(start);
}

// ---------------------------------------------------------------- fuel

uint8_t Automation::fuel_left_() const {
  const float tank = this->c_.tuning().tank_ml();
  if (!(tank > 0.0f))
    return 0xFF;
  float pct = 100.0f * (1.0f - this->meter_.tank_used_ml() / tank);
  if (pct <= 0.0f)
    return 0;
  if (pct >= 100.0f)
    return 100;
  return uint8_t(std::floor(pct + 0.001f));  // 40 % set is 40 %, not 39.99
}

FuelMeter::Totals Automation::meters(uint32_t now) const {
  const uint32_t utc = this->utc(now);
  return this->meter_.totals(utc, this->local_day_(utc));
}

Outcome Automation::tank_set(uint8_t percent, Source source) {
  const float tank = this->c_.tuning().tank_ml();
  if (!(tank > 0.0f))
    return Outcome::refuse(Result::REFUSED, "set the fuel tank size first");
  if (percent > 100)
    return Outcome::refuse(Result::OUT_OF_RANGE, "0 to 100 %");
  this->meter_.set_tank(tank * float(100 - percent) / 100.0f);
  this->save_meter_();
  this->log_(LogKind::TANK_SET, source, percent, 0);
  if (this->started_)
    this->step_fuel_(this->last_ms_, this->c_.status(), 0);  // the alerts follow at once
  this->c_.refresh();
  return Outcome::ok();
}

void Automation::step_fuel_(uint32_t now, const Status &s, uint32_t utc) {
  const float dt = float(uint32_t(now - this->last_ms_)) / 1000.0f;
  const float pump = s.answering ? s.pump_hz : 0.0f;
  const bool burn = s.answering && burning(s.state);
  const bool glow = s.answering && std::isfinite(s.glow_target_w) && s.glow_target_w > 1.0f;
  this->meter_.add(dt, pump, this->c_.tuning().pump_ml_per_stroke(), burn, glow, utc, this->local_day_(utc));
  const bool moving = (std::isfinite(pump) && pump > 0.0f) || burn;
  if (moving && uint32_t(now - this->meter_saved_ms_) >= METER_SAVE_MS)
    this->save_meter_();

  const uint8_t left = this->fuel_left_();
  if (left == 0xFF) {
    this->set_alert_(alert::FUEL_LOW | alert::FUEL_STOP, false, "");
    return;
  }
  const int low = this->c_.tuning().extra(F_LOW_ALERT);
  const int stop = this->c_.tuning().extra(F_STOP_AT);
  char text[64];
  std::snprintf(text, sizeof(text), "fuel low: about %u %% left", unsigned(left));
  this->set_alert_(alert::FUEL_LOW, low > 0 && left <= low, text);
  const bool too_low = stop > 0 && left <= stop;
  this->set_alert_(alert::FUEL_STOP, too_low, "fuel too low to run: fill the tank, then tap Tank filled");
  if (too_low && s.mode != Mode::OFF && !this->stop_asked_)
    this->stop_(Source::BOARD);
}

// ---------------------------------------------------------------- alerts

void Automation::set_alert_(uint16_t bits, bool on, const char *text) {
  if (!on) {
    this->alerts_ &= uint16_t(~bits);
    return;
  }
  if ((this->alerts_ & bits) == bits)
    return;
  this->raise_(bits, text);
}

void Automation::raise_(uint16_t bit, const char *text, uint8_t reason) {
  this->alerts_ |= bit;
  uint16_t index = 0;
  while (index < 15 && !(bit & (1u << index)))
    index++;
  this->log_(LogKind::ALERT, Source::NONE, index, reason != 0 ? reason : snap::of_alert(uint8_t(index)));
  this->c_.emit_event(Event::ALERT, Result::OK, index, text);
}

Outcome Automation::clear_alerts(uint16_t mask) {
  // The others follow their cause.
  this->alerts_ &= uint16_t(~(mask & (alert::BURN | alert::GLOW_DRIFT | alert::HEATER_STOPPED)));
  this->c_.refresh();
  return Outcome::ok();
}

Outcome Automation::rearm(Source source, bool by_run) {
  if (this->disarmed_)
    this->log_(LogKind::REARMED, source, by_run ? 1 : 0, 0);
  this->disarmed_ = false;
  this->alerts_ &= uint16_t(~alert::AUTO_OFF);
  this->save_();
  this->c_.refresh();
  return Outcome::ok();
}

void Automation::disarm_(const char *why) {
  if (this->disarmed_)
    return;
  this->disarmed_ = true;
  this->save_();
  this->log_(LogKind::DISARMED, Source::NONE, 0, 0);
  // The whole reason fits, brackets closed: the app shows it only when they balance. The app and
  // Home Assistant offer the re-arm themselves.
  static const char TEMPLATE[] = "automatic starts are off (%s)";
  char text[sizeof(TEMPLATE) - 2 + WHY_MAX];
  static_assert(sizeof(text) <= ALERT_TEXT_MAX + 1, "an alert text goes over Bluetooth in one result");
  std::snprintf(text, sizeof(text), TEMPLATE, why);
  this->raise_(alert::AUTO_OFF, text);
}

// ---------------------------------------------------------------- runs

bool Automation::start_(Source source, Mode mode, HeatMode heat_mode, uint8_t power, float target_c, bool *wait) {
  *wait = false;
  const Status &s = this->c_.status();
  // Heat also starts out of fan only (the fan stops, then heat starts as from off).
  if (s.state != HeaterState::OFF && s.state != HeaterState::UNKNOWN && !(s.mode == Mode::FAN && mode == Mode::HEAT)) {
    *wait = true;  // the heater cools down after an earlier run
    return false;
  }
  if (!this->saved_settings_.set)  // out of a timer's fan only: the user's own settings stay kept
    this->saved_settings_ = Restore{true, s.heat_mode, s.target_c, s.power};
  Heater *h = this->c_.heater();
  float t = std::max(h->min_target(), std::min(h->max_target(), target_c));
  if (mode == Mode::HEAT) {
    this->c_.set_heat_mode(heat_mode, source);
    if (heat_mode == HeatMode::TEMPERATURE)
      this->c_.set_target(t, source);
  }
  if (mode == Mode::FAN || heat_mode == HeatMode::POWER)
    this->c_.set_power(power, source);
  this->stop_asked_ = false;
  this->person_off_ = false;
  this->auto_run_ = source;
  Outcome o = this->c_.set_mode(mode, source);
  if (o.accepted()) {
    this->no_reply_starts_ = 0;
    return true;
  }
  this->auto_run_ = Source::NONE;
  this->restore_();
  // The heater cools down, or an update runs. A missed link reply waits a few steps.
  if (o.result == Result::NOT_OFF || o.result == Result::BUSY ||
      (o.result == Result::NO_REPLY && ++this->no_reply_starts_ < NO_REPLY_TRIES)) {
    *wait = true;
    return false;
  }
  this->no_reply_starts_ = 0;
  char why[WHY_MAX];
  std::snprintf(why, sizeof(why), "%s could not start the heater: %s", source_name(source), o.reason);
  this->disarm_(why);
  return false;
}

void Automation::stop_(Source source) {
  this->own_stop_ = true;
  this->c_.set_mode(Mode::OFF, source);
  this->own_stop_ = false;
}

void Automation::restore_() {
  if (!this->saved_settings_.set)
    return;
  Restore r = this->saved_settings_;
  this->saved_settings_.set = false;
  this->c_.set_heat_mode(r.heat_mode, Source::BOARD);
  this->c_.set_target(r.target_c, Source::BOARD);
  this->c_.set_power(r.power, Source::BOARD);
}

void Automation::step_runs_(uint32_t now, const Status &s) {
  const Source run = s.run_source;
  // The run's meters start again with each heat run (fan only and priming are not runs).
  if (s.run_id != 0 && s.run_id != this->prev_run_id_)
    this->meter_.new_run();
  this->prev_run_id_ = s.run_id;
  // A start that the safety MCU refused (event 0A) ends with no "stopped by itself": the event and its
  // log entry tell why. An automatic start disarms, as for a refusal by the board.
  const bool refused = this->start_refused_ && run == Source::NONE;
  if (refused) {
    this->start_refused_ = false;
    if (this->auto_run_ != Source::NONE) {
      char why[WHY_MAX];
      std::snprintf(why, sizeof(why), "%s could not start the heater: %s", source_name(this->auto_run_),
                    this->start_refused_text_);
      this->disarm_(why);
      if (this->prev_run_ == Source::NONE) {  // the run ended before a step saw it
        this->restore_();
        this->auto_run_ = Source::NONE;
        this->timer_slot_ = -1;
        this->run_end_utc_ = 0;
      }
    }
  }
  if (this->prev_run_ == Source::NONE && run != Source::NONE) {
    this->glow_read_this_run_ = false;
    this->glow_on_since_ms_ = 0;
    this->glow_window_n_ = 0;
    this->set_start_at_(0, RunSpec{});  // a run started before the start to come
    if (!is_automatic(run)) {
      this->auto_run_ = Source::NONE;
      this->stop_asked_ = false;
      this->person_off_ = false;
    }
    this->burn_warned_ = false;
    this->heating_since_ms_ = 0;
    this->hx_count_ = 0;
    this->fading_from_c_ = NAN;
    this->priming_run_ = s.mode == Mode::PRIME;
    this->run_mode_ = s.mode;
  } else if (this->prev_run_ != Source::NONE && run == Source::NONE) {
    this->save_meter_();
    // Priming ends on its own when its time is up: only a fault makes that a problem.
    if (!refused && !this->stop_asked_ && !(this->priming_run_ && s.fault == Fault::NONE)) {
      // Nothing burns in fan only, priming or a check up: a stop there with a fault or a reason (a lost
      // link) is "Fan-only or priming fault", not a burn problem. A plain stop there raises no alert.
      const bool no_burn = this->no_burn_run_(s);
      const char *what = !no_burn                          ? "the heater"
                         : this->run_mode_ == Mode::PRIME   ? "priming"
                         : this->run_mode_ == Mode::CHECKUP ? "the check up"
                                                            : "fan only";
      char text[ALERT_TEXT_MAX + 1];
      const char *why = reason_text(s.fault_reason);
      if (s.fault != Fault::NONE)
        std::snprintf(text, sizeof(text), "%s stopped by itself (%s)", what, FaultLower(s.fault).c);
      else if (why != nullptr && why[0] != '\0')
        std::snprintf(text, sizeof(text), "%s stopped by itself (%s)", what, why);
      else
        std::snprintf(text, sizeof(text), "%s stopped by itself", what);
      this->stop_snap_ = no_burn ? snap::HEATER_STOPPED : snap::STOPPED_BY_ITSELF;
      this->snap_last_run_ = true;
      this->log_(LogKind::STOPPED_BY_ITSELF, Source::NONE, uint16_t(s.fault), 0);
      // A fault that already raised its own alert (step_fault_) does not raise a second one.
      const bool plain = s.fault == Fault::NONE && why != nullptr && why[0] == '\0';
      if ((s.fault == Fault::NONE || !this->fault_alerted_) && !(no_burn && plain))
        this->raise_(no_burn ? alert::HEATER_STOPPED : alert::BURN, text, this->stop_snap_);
      this->snap_last_run_ = false;
      if (this->auto_run_ != Source::NONE)
        this->disarm_("the heater stopped by itself during an automatic run");
    } else if (this->auto_run_ == Source::FROST && this->person_off_ &&
               this->c_.tuning().extra(FR_ENABLED) != 0) {
      // Someone stopped a frost run in the cold: it must not start again at once.
      this->c_.param_set(FR_ENABLED, 0, Source::BOARD);
    }
    if (this->auto_run_ != Source::NONE)
      this->restore_();
    if (this->log_cb_) {
      this->log_cb_(this->log_book_.saved());
      this->log_book_.saved_now();
      this->log_saved_ms_ = now;
    }
    this->auto_run_ = Source::NONE;
    this->timer_slot_ = -1;
    this->run_end_utc_ = 0;
  }
  if (run != Source::NONE) {
    if (s.mode != Mode::OFF)
      this->run_mode_ = s.mode;  // a heat <-> fan switch changes it
    this->last_run_ = s;
  }
  this->prev_run_ = run;
}

bool Automation::no_burn_run_(const Status &s) const {
  // The run on now, or (in the step that sees it end) the one before.
  const bool in_run = s.run_source != Source::NONE || this->prev_run_ != Source::NONE;
  const Mode m = s.run_source != Source::NONE && s.mode != Mode::OFF ? s.mode : this->run_mode_;
  return in_run && (m == Mode::FAN || m == Mode::PRIME || m == Mode::CHECKUP);
}

// A heater fault goes in the log each time its code or reason changes, and raises one alert
// (fault_alert selects the alert). A fault that the heater still retries (a fan stall while it
// starts or runs fan only) raises no alert. It clears if the retry works. If not, the run ends and
// the alert comes then (a lockout, or a cooldown). A stop by a person during the retry ends it with
// no alert.
void Automation::step_fault_(const Status &s) {
  if (!s.answering)
    return;  // a link that drops and comes back is not a new fault
  if (s.fault == Fault::NONE) {
    this->prev_fault_ = Fault::NONE;
    this->prev_reason_ = 0;
    this->fault_alerted_ = false;
    this->fault_retried_ = false;
    return;
  }
  const bool changed = s.fault != this->prev_fault_;
  if (changed || s.fault_reason != this->prev_reason_)
    this->log_(LogKind::FAULT, Source::NONE, uint16_t(s.fault), s.fault_reason);
  const bool retrying = fault_retrying(s);
  const bool gave_up = this->fault_retried_ && !retrying && !this->stop_asked_ && s.state != HeaterState::OFF;
  if (changed)
    this->fault_alerted_ = false;
  if (!this->fault_alerted_ && !retrying && (changed || gave_up)) {
    const FaultAlert route = fault_alert(s.fault, s.fault_reason);
    if (route == FaultAlert::BURN) {
      char text[ALERT_TEXT_MAX + 1];
      const char *why = reason_text(s.fault_reason);
      // A retried fault that appears with the heater off is the one past the retries: the lockout.
      const bool locked_out = changed && s.state == HeaterState::OFF && reason_retried(s.fault_reason);
      if (why == nullptr || why[0] == '\0')
        std::snprintf(text, sizeof(text), "heater fault: %s", FaultLower(s.fault).c);
      else if (locked_out)
        std::snprintf(text, sizeof(text), "heater fault: %s (%s again; locked out until the heater fault is reset)",
                      FaultLower(s.fault).c, why);
      else
        std::snprintf(text, sizeof(text), "heater fault: %s (%s)", FaultLower(s.fault).c, why);
      // Nothing burns in fan only or priming: the run stopped, it is no burn problem.
      if (this->no_burn_run_(s))
        this->raise_(alert::HEATER_STOPPED, text, snap::HEATER_STOPPED);
      else
        this->raise_(alert::BURN, text, snap::HEATER_FAULT);
    }
    // CO_ALARM: step_co_ raises it. NONE: shown only.
    this->fault_alerted_ = route != FaultAlert::NONE;
  }
  this->fault_retried_ = retrying || (this->fault_retried_ && !changed);
  this->prev_fault_ = s.fault;
  this->prev_reason_ = s.fault_reason;
}

// The burn check. A flame that goes out cools the heat exchanger fast: a fall of 30 C in 2 minutes
// raises an alert at once. A flame that fades (a blocked exhaust or air intake, the fuel runs out,
// coking) cools it slowly while the fuel and the air stay the same, and the heater smokes. A fall
// of FADE_WARN_C below the highest value of the last 5 minutes raises an alert, when the pump and
// the fan are steady for STEADY_MS. A fall of FADE_STOP_C below the start of the fade stops the run
// and turns the automatic starts off. Thus frost protection or a timer does not start the heater
// again into the same fault. A pump cut (more than FUEL_CUT_HZ below its level) or a fan rise (more
// than AIR_RISE of its level) also cools the heat exchanger, so it starts the wait again.
namespace {
const uint32_t BURN_SAMPLE_MS = 10000;
const size_t FAST_SAMPLES = 12;           // 2 minutes
const float FAST_FALL_C = 30.0f;
static_assert(BURN_SAMPLE_MS * Automation::HX_WINDOW == 5 * 60 * 1000, "OVH-12: a 5 min window");
const uint32_t BURN_SETTLE_MS = 5 * 60 * 1000;  // heating this long before either check
const uint32_t STEADY_MS = 10 * 60 * 1000;
const float FUEL_CUT_HZ = 0.15f;
const float AIR_RISE = 0.10f;
const float FADE_WARN_C = 15.0f;
const float FADE_STOP_C = 25.0f;
const uint32_t FLAME_SAMPLE_MS = 1000;
const float SOOT_DRAIN_MIN_S = 5 * 60;
const float SOOT_STEP_C = 15.0f;  // each step above the burn-off temperature halves the time
}  // namespace

void Automation::step_burn_(uint32_t now, const Status &s) {
  if (s.state != HeaterState::HEATING || !std::isfinite(s.heat_exchanger_c)) {
    this->heating_since_ms_ = 0;
    this->hx_count_ = 0;
    this->hx_since_cut_ = 0;
    this->fast_low_ = this->fade_low_ = 0;
    this->fading_from_c_ = NAN;
    return;
  }
  if (this->heating_since_ms_ == 0) {
    this->heating_since_ms_ = now == 0 ? 1 : now;
    this->steady_since_ms_ = this->heating_since_ms_;
    this->fuel_ref_hz_ = s.pump_hz;
    this->air_ref_rpm_ = s.fan_rpm;
  }
  // OVH-13: a run a person started that heats for BURN_SETTLE_MS without a break turns the automatic
  // starts on again (timers, frost protection and START_AT runs do not).
  if (this->disarmed_ && s.run_source != Source::NONE && !is_automatic(s.run_source) &&
      uint32_t(now - this->heating_since_ms_) >= BURN_SETTLE_MS)
    this->rearm(s.run_source, true);
  // Fuel and air: a cut of the fuel or a rise of the air starts the wait for a steady burn again.
  bool cut = false;
  if (std::isfinite(s.pump_hz)) {
    if (!std::isfinite(this->fuel_ref_hz_) || s.pump_hz > this->fuel_ref_hz_)
      this->fuel_ref_hz_ = s.pump_hz;
    else if (s.pump_hz < this->fuel_ref_hz_ - FUEL_CUT_HZ)
      this->fuel_ref_hz_ = s.pump_hz, cut = true;
  }
  if (std::isfinite(s.fan_rpm)) {
    if (!std::isfinite(this->air_ref_rpm_) || s.fan_rpm < this->air_ref_rpm_)
      this->air_ref_rpm_ = s.fan_rpm;
    else if (s.fan_rpm > this->air_ref_rpm_ * (1.0f + AIR_RISE))
      this->air_ref_rpm_ = s.fan_rpm, cut = true;
  }
  if (cut) {
    this->steady_since_ms_ = now;
    this->fading_from_c_ = NAN;
    this->hx_since_cut_ = 0;
    this->fast_low_ = this->fade_low_ = 0;
  }

  if (this->hx_count_ != 0 && uint32_t(now - this->hx_last_ms_) < BURN_SAMPLE_MS)
    return;
  this->hx_last_ms_ = now;
  const size_t N = sizeof(this->hx_window_) / sizeof(this->hx_window_[0]);
  if (this->hx_count_ == N) {
    for (size_t i = 1; i < N; i++)
      this->hx_window_[i - 1] = this->hx_window_[i];
    this->hx_count_--;
  }
  const float hx = s.heat_exchanger_c;
  this->hx_window_[this->hx_count_++] = hx;
  if (this->hx_since_cut_ < N)
    this->hx_since_cut_++;
  if (uint32_t(now - this->heating_since_ms_) < BURN_SETTLE_MS)
    return;

  // The flame went out: a fast fall. Less fuel or more air also cools the heat exchanger for some
  // minutes. So after a cut or a rise, the window starts only 2 minutes later. The top is then the
  // highest sample of the last 2 minutes after that start. Two samples in a row 30 C under it (not
  // one odd reading) raise the alert.
  const size_t fast =
      this->hx_since_cut_ > FAST_SAMPLES ? std::min(FAST_SAMPLES, this->hx_since_cut_ - FAST_SAMPLES) : 0;
  if (fast >= 2) {
    float top = hx;
    for (size_t i = this->hx_count_ - fast; i < this->hx_count_; i++)
      top = std::max(top, this->hx_window_[i]);
    this->fast_low_ = top - hx >= FAST_FALL_C ? uint8_t(this->fast_low_ + 1) : 0;
    if (!this->burn_warned_ && this->fast_low_ >= 2) {
      this->burn_warned_ = true;
      this->raise_(alert::BURN, "the heat exchanger is cooling while the heater burns: the flame may be failing",
                   snap::FAST_FALL);
    }
  }

  // The flame fades: slowly, with the fuel and the air steady. Needs the pump rate. Each line (the
  // warning FADE_WARN_C under the top, the stop FADE_STOP_C under where the fading began) needs two
  // readings in a row past it: one odd reading neither warns nor stops the heater.
  if (!std::isfinite(s.pump_hz) || s.pump_hz <= 0.0f || uint32_t(now - this->steady_since_ms_) < STEADY_MS ||
      this->hx_count_ < N) {
    this->fade_low_ = 0;
    return;
  }
  float top = hx;
  for (size_t i = 0; i < this->hx_count_; i++)
    top = std::max(top, this->hx_window_[i]);
  if (!std::isfinite(this->fading_from_c_)) {
    this->fade_low_ = top - hx >= FADE_WARN_C ? uint8_t(this->fade_low_ + 1) : 0;
    if (this->fade_low_ < 2)
      return;
    this->fade_low_ = 0;
    this->fading_from_c_ = top;
    if (!this->burn_warned_) {
      this->burn_warned_ = true;
      this->raise_(alert::BURN,
                   "the heat exchanger is cooling while the fuel is steady: the flame may be failing. Check the "
                   "exhaust, fuel and air intake",
                   snap::FADE_WARNING);
    }
    return;
  }
  if (hx > this->fading_from_c_ - FADE_WARN_C / 2.0f) {  // it recovered
    this->fading_from_c_ = NAN;
    this->fade_low_ = 0;
    return;
  }
  this->fade_low_ = this->fading_from_c_ - hx >= FADE_STOP_C ? uint8_t(this->fade_low_ + 1) : 0;
  if (this->fade_low_ < 2 || this->stop_asked_)
    return;
  this->fade_low_ = 0;
  this->fading_from_c_ = NAN;
  this->stop_(Source::BOARD);
  this->raise_(alert::BURN,
               "the heater was stopped: its flame was failing. Check the fuel, exhaust and air intake before the "
               "next start",
               snap::FADE_STOP);
  this->disarm_("the heater was stopped because its flame was failing");
}

// The low flame stop: when this heating went past "Low flame stop temperature",
// two readings in a row (a second apart) under it stop the heater as a flame-out. This check never
// stops a start from cold, because the start is not past the temperature yet. The ignition check of
// the heater covers a start that never gets there. Each time the heater leaves heating, it must go
// past the temperature again.
void Automation::step_flame_out_(uint32_t now, const Status &s) {
  const int limit = this->c_.tuning().extra(M_FLAME_OUT);
  const float hx = s.heat_exchanger_c;
  if (limit <= 0 || !s.answering || s.state != HeaterState::HEATING) {
    this->flame_armed_ = false;
    this->flame_low_ = 0;
    return;
  }
  if (!std::isfinite(hx) || uint32_t(now - this->flame_last_ms_) < FLAME_SAMPLE_MS)
    return;
  this->flame_last_ms_ = now;
  if (hx >= float(limit)) {
    this->flame_armed_ = true;
    this->flame_low_ = 0;
    return;
  }
  if (!this->flame_armed_ || ++this->flame_low_ < 2 || this->stop_asked_)
    return;
  this->flame_armed_ = false;
  this->flame_low_ = 0;
  this->stop_(Source::BOARD);
  this->log_(LogKind::FAULT, Source::NONE, uint16_t(Fault::FLAME_OUT), 0);
  this->raise_(alert::BURN,
               "the heater was stopped: the flame went out. Check the fuel, exhaust and air intake before the next "
               "start",
               snap::HEATER_FAULT);
  this->disarm_("the heater was stopped by a flame-out");
}

void Automation::step_frost_(uint32_t now, const Status &s) {
  const Tuning &t = this->c_.tuning();
  if (t.extra(FR_ENABLED) == 0) {
    this->set_alert_(alert::FROST_NO_TEMP, false, "");
    if (this->auto_run_ == Source::FROST && s.mode != Mode::OFF && !this->stop_asked_)
      this->stop_(Source::FROST);
    return;
  }
  const float room = s.room_c;
  this->set_alert_(alert::FROST_NO_TEMP, std::isnan(room), "frost protection is on, but there is no room temperature");
  const float frost = t.extra(FR_TEMP) / 10.0f;
  const float stop_at = frost + t.extra(FR_STOP_ABOVE) / 10.0f;
  if (this->auto_run_ == Source::FROST) {
    // A frost run stops when the room is warm enough, or after FROST_NO_ROOM_MS with no room
    // temperature.
    if (!std::isnan(room))
      this->frost_no_room_ms_ = 0;
    else if (this->frost_no_room_ms_ == 0)
      this->frost_no_room_ms_ = now == 0 ? 1 : now;
    const bool no_room = this->frost_no_room_ms_ != 0 && uint32_t(now - this->frost_no_room_ms_) >= FROST_NO_ROOM_MS;
    if ((no_room || (!std::isnan(room) && room >= stop_at)) && s.mode != Mode::OFF && !this->stop_asked_)
      this->stop_(Source::FROST);
    return;
  }
  this->frost_no_room_ms_ = 0;
  // A run of any kind but fan only keeps frost protection off.
  if (this->disarmed_ || (s.run_source != Source::NONE && s.mode != Mode::FAN) || std::isnan(room) || room > frost)
    return;
  bool wait = false;
  // At its fixed power (not the thermostat): it stops once the room reaches stop_at, above.
  this->start_(Source::FROST, Mode::HEAT, HeatMode::POWER, uint8_t(t.extra(FR_POWER)), stop_at, &wait);
}

void Automation::step_timers_(uint32_t now, const Status &s, uint32_t utc) {
  (void) now;
  if (!this->trusted_)
    utc = 0;  // an estimated time never starts or stops anything
  bool any = false;
  for (const TimerSpec &t : this->timers_)
    any = any || t.enabled();
  this->set_alert_(alert::NO_CLOCK, any && utc == 0, "timers are set, but the heater does not know the time: open the app");
  if (utc == 0)
    return;
  if (this->run_end_utc_ != 0 && utc >= this->run_end_utc_ && s.mode != Mode::OFF && !this->stop_asked_)
    this->stop_(Source::TIMER);

  if (this->start_at_utc_ != 0) {
    const RunSpec &r = this->start_at_;
    // With no end of its own, a start that waits for a cooldown may still come within the hour.
    const bool open = r.minutes == 0;
    const uint32_t end = this->start_at_utc_ + (open ? OPEN_TIMER_START_S : uint32_t(r.minutes) * 60);
    if (utc < this->start_at_utc_) {
      this->start_at_seen_ = true;
    } else if (!this->start_at_seen_ || utc >= end || this->disarmed_) {
      this->set_start_at_(0, RunSpec{});  // its time passed unseen (the board off, no clock), or it cannot run
    } else {
      bool wait = false;
      const Mode mode = r.mode == 2 ? Mode::FAN : Mode::HEAT;
      if (this->start_(Source::TIMER, mode, HeatMode(r.heat_mode), r.power, r.target_x10 / 10.0f, &wait)) {
        this->run_end_utc_ = open ? 0 : end;
        this->set_start_at_(0, RunSpec{});
        return;  // one run at a time
      }
      if (!wait)
        this->set_start_at_(0, RunSpec{});
    }
  }

  for (size_t i = 0; i < TIMERS; i++) {
    TimerSpec &t = this->timers_[i];
    if (!t.enabled())
      continue;
    // How long 0: runs until someone stops it; it may still start within an hour of its time (a
    // cooldown, a moment without the clock).
    const bool open = t.duration_min == 0;
    const uint32_t length = open ? OPEN_TIMER_START_S : uint32_t(t.duration_min) * 60;
    uint32_t occ = 0, end = 0;
    if (t.one_off()) {
      if (utc >= t.once_utc + length) {
        t.flags &= uint8_t(~TimerSpec::ENABLED);  // its time has passed
        this->save_();
        continue;
      }
      if (utc >= t.once_utc) {
        occ = t.once_utc;
        end = open ? 0 : occ + length;
      }
    } else {
      for (int days_ago = 0; days_ago <= 1 && occ == 0; days_ago++) {
        uint32_t st = this->weekly_start_(t, utc, days_ago);
        if (st != 0 && utc >= st && utc < st + length) {
          occ = st;
          end = open ? 0 : st + length;
        }
      }
    }
    if (occ == 0 || this->fired_[i] == occ)
      continue;
    const Mode mode = t.mode == 2 ? Mode::FAN : Mode::HEAT;
    const bool to_heat = s.mode == Mode::FAN && mode == Mode::HEAT;  // a heat timer takes over fan only
    if (occ < this->sched_from_utc_ || (s.run_source != Source::NONE && !to_heat) || this->disarmed_) {
      // The occurrence began before the clock was trusted or before a restart (no late start),
      // another source has a run, or the board is disarmed: this occurrence does nothing.
      this->fired_[i] = occ;
      continue;
    }
    bool wait = false;
    if (this->start_(Source::TIMER, mode, HeatMode(t.heat_mode), t.power, t.target_x10 / 10.0f, &wait)) {
      this->fired_[i] = occ;
      this->timer_slot_ = int(i);
      this->run_end_utc_ = end;
      return;  // one run at a time
    }
    if (!wait)
      this->fired_[i] = occ;
  }
}

// ---------------------------------------------------------------- timers

bool Automation::timer_get(size_t slot, TimerSpec &out) const {
  if (slot >= TIMERS)
    return false;
  out = this->timers_[slot];
  return true;
}

Outcome Automation::timer_set(size_t slot, const TimerSpec &t) {
  if (slot >= TIMERS)
    return Outcome::refuse(Result::OUT_OF_RANGE, "no such timer slot");
  if (!t.empty()) {
    if ((t.flags & ~(TimerSpec::ENABLED | TimerSpec::ONE_OFF)) != 0 || t.duration_min > RUN_MINUTES_MAX)
      return Outcome::refuse(Result::OUT_OF_RANGE, "a timer field is out of range");
    if (const char *why = this->run_fields_ok_(t.mode, t.heat_mode, t.power, t.target_x10))
      return Outcome::refuse(Result::OUT_OF_RANGE, why);
    if (t.one_off() ? t.once_utc < EARLIEST_UTC : (t.days == 0 || t.days > 0x7F || t.start_min > 1439))
      return Outcome::refuse(Result::OUT_OF_RANGE, t.one_off() ? "the start is before 2025" : "days or start time out of range");
  }
  this->timers_[slot] = t;
  this->fired_[slot] = 0;
  this->save_();
  return Outcome::ok();
}

const char *Automation::run_fields_ok_(uint8_t mode, uint8_t heat_mode, uint8_t power, int16_t target_x10) const {
  if (mode < 1 || mode > 2 || heat_mode > 1 || power > 100)
    return "a run field is out of range";
  // A fan-only or power-mode run uses the power, and there the power starts at 1 %.
  if ((mode == 2 || heat_mode == 0) && power < 1)
    return "the power is 1 to 100 %";
  Heater *h = this->c_.heater();
  if (mode == 1 && heat_mode == 1 &&
      (target_x10 < int(std::lround(h->min_target() * 10)) || target_x10 > int(std::lround(h->max_target() * 10))))
    return "target temperature out of range";
  return nullptr;
}

Outcome Automation::timer_delete(size_t slot) { return this->timer_set(slot, TimerSpec{}); }

// ---------------------------------------------------------------- sensors

uint8_t Automation::thermo_listen_percent(uint32_t now) {
  if (this->sensors_.scanning(now))
    return 100;
  if (!this->sensors_.has_chosen())
    return 0;
  const Status &s = this->c_.status();
  const bool steering =
      s.mode == Mode::HEAT && s.heat_mode == HeatMode::TEMPERATURE && s.room_source == RoomSource::BLUETOOTH;
  const uint32_t heard = this->sensors_.chosen().heard_ms != 0 ? this->sensors_.chosen().heard_ms
                                                                 : this->sensor_chosen_ms_;
  const uint32_t silent = now - heard;
  static_assert(THERMO_CATCH_UP_MS < RoomSensors::STALE_MS, "a catch-up comes before the reading goes stale");
  if (silent >= (steering ? THERMO_CATCH_UP_STEERING_MS : THERMO_CATCH_UP_MS) && silent < RoomSensors::STALE_MS)
    return 100;
  return steering ? THERMO_LISTEN_STEERING : THERMO_LISTEN;
}

void Automation::sensor_use(const uint8_t address[6], ThermoKind kind) {
  this->sensors_.use(address, kind);
  this->sensor_chosen_ms_ = this->last_ms_ == 0 ? 1 : this->last_ms_;
  this->save_();
}

// ---------------------------------------------------------------- persistence

void Automation::load(const Saved &in) {
  if (in.check != SAVED_CHECK)
    return;
  for (size_t i = 0; i < TIMERS; i++)
    this->timers_[i] = in.timers[i];
  this->disarmed_ = in.disarmed != 0;
  if (this->disarmed_)
    this->alerts_ |= alert::AUTO_OFF;  // still disarmed after the restart (no event: nothing new)
  this->sensors_.use(in.sensor_address, ThermoKind(in.sensor_kind));
  // The source alone; the time and its trust come from restore_clock / restore_estimated.
  if (in.clock_source <= 4 && this->utc_base_ == 0)
    this->clock_source_ = ClockSource(in.clock_source);
  char tz[TZ_MAX + 1];
  std::memcpy(tz, in.tz, sizeof(tz));
  tz[TZ_MAX] = '\0';
  if (tz_ok(tz)) {
    this->tz_ = tz;
    this->apply_tz_();
  }
}

void Automation::save_() {
  if (!this->save_cb_)
    return;
  Saved out{};
  out.check = SAVED_CHECK;
  for (size_t i = 0; i < TIMERS; i++)
    out.timers[i] = this->timers_[i];
  out.disarmed = this->disarmed_ ? 1 : 0;
  std::memcpy(out.sensor_address, this->sensors_.chosen().address, 6);
  out.sensor_kind = uint8_t(this->sensors_.chosen().kind);
  out.clock_source = uint8_t(this->clock_source_);
  std::strncpy(out.tz, this->tz_.c_str(), TZ_MAX);
  this->save_cb_(out);
}

void Automation::save_meter_() {
  this->meter_saved_ms_ = this->last_ms_;
  if (this->meter_cb_)
    this->meter_cb_(this->meter_.saved());
  this->save_maintenance_now_();
}

void Automation::save_maintenance_now_() {
  if (this->maint_cb_)
    this->maint_cb_(this->maint_);
}

// ---------------------------------------------------------------- tick

void Automation::tick(uint32_t now) {
  if (!this->started_) {
    this->started_ = true;
    this->tank_seen_ml_ = this->c_.tuning().tank_ml();
    this->last_ms_ = now;
    this->meter_saved_ms_ = now;
    if (this->sensor_chosen_ms_ == 0)
      this->sensor_chosen_ms_ = now == 0 ? 1 : now;
    return;
  }
  this->checkup_.tick();
  if (uint32_t(now - this->last_ms_) < 1000)
    return;
  this->step_(now);
}

void Automation::step_(uint32_t now) {
  // Move the clock's base forward in whole seconds, so that utc() never meets the wrap of the
  // millisecond counter (49.7 days) with no clock source.
  if (this->utc_base_ != 0 && int32_t(now - this->utc_base_ms_) >= int32_t(UTC_REBASE_MS)) {
    const uint32_t s = (now - this->utc_base_ms_) / 1000;
    this->utc_base_ += s;
    this->utc_base_ms_ += s * 1000;
  }
  const uint32_t utc = this->utc(now);
  this->apply_tz_();

  // The chosen Bluetooth thermometer into the room temperature (NAN once it is stale).
  const float bt = this->sensors_.temperature(now);
  this->c_.room().bluetooth(bt, std::isnan(bt) ? now : this->sensors_.chosen().heard_ms);
  bool lost = false;
  if (this->sensors_.has_chosen()) {
    const uint16_t age = this->sensors_.age_s(now);
    lost = age == 0xFFFF ? uint32_t(now - this->sensor_chosen_ms_) >= RoomSensors::STALE_MS
                         : uint32_t(age) * 1000 >= RoomSensors::STALE_MS;
  }
  // The wired sensor, chosen as the room source, with no reading for 10 minutes (counted from the
  // choice or the board's start when it never had one; a reading stays valid for 10 minutes).
  const RoomTemperature &room = this->c_.room();
  const bool wired_chosen = room.source() == RoomSource::WIRED;
  if (!wired_chosen)
    this->wired_chosen_ms_ = now;
  const bool wired_lost = wired_chosen && std::isnan(room.reading(RoomSource::WIRED, now)) &&
                          uint32_t(now - this->wired_chosen_ms_) >= RoomSensors::STALE_MS;
  static_assert(RoomSensors::STALE_MS == 10 * 60 * 1000, "the alert text says 10 minutes");
  this->set_alert_(alert::SENSOR_LOST, lost || wired_lost,
                   wired_lost ? "the wired sensor has sent no reading for 10 minutes"
                              : "the Bluetooth thermometer has sent no reading for 10 minutes");

  const Status s = this->c_.status();
  const float dt = float(uint32_t(now - this->last_ms_)) / 1000.0f;
  this->step_fuel_(now, s, utc);
  this->step_fault_(s);
  this->step_runs_(now, s);
  this->step_burn_(now, s);
  this->step_flame_out_(now, s);
  this->step_co_(s);
  this->step_update_(s);
  this->step_mcu_(now, s);
  this->step_battery_(now, s);
  this->step_glow_(now, s);
  this->step_maintenance_(now, s, dt);
  this->step_frost_(now, this->c_.status());
  this->step_timers_(now, this->c_.status(), utc);
  // The time kept over a power cut, every 10 minutes while the clock is trusted.
  if (this->trusted_ && utc != 0 && (!this->time_saved_ || uint32_t(now - this->time_saved_ms_) >= TIME_SAVE_MS)) {
    this->time_saved_ = true;
    this->time_saved_ms_ = now;
    if (this->time_save_cb_)
      this->time_save_cb_(utc);
  }
  this->last_ms_ = now;
  // Save the log each minute when it has new entries (and at every stop, in step_runs_).
  if (this->log_book_.dirty() && this->log_cb_ && uint32_t(now - this->log_saved_ms_) >= 60 * 1000) {
    this->log_cb_(this->log_book_.saved());
    this->log_book_.saved_now();
    this->log_saved_ms_ = now;
  }
}

// ---------------------------------------------------------------- battery

void Automation::step_battery_(uint32_t now, const Status &s) {
  const float cutoff = this->c_.tuning().extra(B_CUTOFF) / 10.0f;
  if (!(cutoff > 0.0f) || !s.answering || !std::isfinite(s.supply_v)) {
    this->battery_low_since_ms_ = 0;
    if (!(cutoff > 0.0f))
      this->set_alert_(alert::BATTERY_LOW, false, "");
    return;
  }
  const float v = s.supply_v;
  if ((this->alerts_ & alert::BATTERY_LOW) && v >= cutoff + CUTOFF_CLEAR_V)
    this->set_alert_(alert::BATTERY_LOW, false, "");
  const bool running = s.state == HeaterState::HEATING || s.state == HeaterState::FAN_ONLY;
  const bool starting = s.state == HeaterState::STARTING;
  // A heat run the thermostat holds off, whose restart the start check refuses (below the cut-off
  // + 0.2 V): it ends as a running heater stops.
  const bool held = this->c_.restart_refused();
  // The glow plug pulls any battery down while the heater starts. Only a failing one goes 1 V lower
  // (2 V on a 24 V system: a cut-off of 18 V or more).
  const float sag = cutoff >= Controller::SUPPLY_24V_ABOVE ? START_SAG_24V : START_SAG_12V;
  const float limit = held ? cutoff + CUTOFF_START_V : starting ? cutoff - sag : cutoff;
  if (!(running || starting || held) || s.mode == Mode::OFF || v >= limit) {
    this->battery_low_since_ms_ = 0;
    return;
  }
  if (this->battery_low_since_ms_ == 0)
    this->battery_low_since_ms_ = now == 0 ? 1 : now;
  if (uint32_t(now - this->battery_low_since_ms_) < BATTERY_LOW_DELAY_MS || this->stop_asked_)
    return;
  char text[96];
  std::snprintf(text, sizeof(text), held ? "battery low (%.1f V): the heater was not started again"
                                         : "battery low (%.1f V): the heater was stopped", v);
  this->log_(LogKind::LOW_BATTERY_STOP, Source::NONE, 0, uint32_t(std::lround(v * 1000.0f)));
  this->stop_(Source::BOARD);
  this->raise_(alert::BATTERY_LOW, text);
  this->battery_low_since_ms_ = 0;
}

// ---------------------------------------------------------------- glow plug

void Automation::step_glow_(uint32_t now, const Status &s) {
  // The heater started with a plug-type warning (a 12 V supply: it could not overheat the plug).
  if (s.answering && s.plug_warning)
    this->set_alert_(alert::GLOW_PLUG_TYPE, true,
                     "glow plug: a 24 V plug on a 12 V supply, or a plug not checked since it was fitted: it may heat "
                     "less; a cold start checks it");
  if (this->c_.tuning().extra(M_GLOW_TRACK) == 0)
    this->set_alert_(alert::GLOW_DRIFT, false, "");  // wear not tracked: no alert
  const bool on = s.answering && s.state == HeaterState::STARTING && std::isfinite(s.glow_v) &&
                  std::isfinite(s.glow_a) && s.glow_v > 4.0f && s.glow_a > 2.0f;
  if (on) {
    if (this->glow_on_since_ms_ == 0)
      this->glow_on_since_ms_ = now == 0 ? 1 : now;
    if (uint32_t(now - this->glow_on_since_ms_) >= 15 * 1000) {
      const float r = s.glow_v / s.glow_a * 1000.0f;
      if (r > 0.0f && r < 60000.0f) {
        const size_t N = sizeof(this->glow_window_) / sizeof(this->glow_window_[0]);
        if (this->glow_window_n_ == N) {
          for (size_t i = 1; i < N; i++)
            this->glow_window_[i - 1] = this->glow_window_[i];
          this->glow_window_n_--;
        }
        this->glow_window_[this->glow_window_n_++] = uint16_t(std::lround(r));
      }
    }
    return;
  }
  // The plug went off: one reading for this start, the median of its last 10 s. Only a preheat that
  // ran to its end counts (the heater still starting or heating): a start stopped or refused earlier
  // reads a cooler plug.
  const bool preheat_done = s.state == HeaterState::STARTING || s.state == HeaterState::HEATING;
  if (this->glow_on_since_ms_ != 0 && !this->glow_read_this_run_ && this->glow_window_n_ >= 5 && preheat_done) {
    uint16_t sorted[10];
    const size_t n = this->glow_window_n_;
    std::memcpy(sorted, this->glow_window_, n * sizeof(uint16_t));
    for (size_t i = 1; i < n; i++)
      for (size_t j = i; j > 0 && sorted[j - 1] > sorted[j]; j--)
        std::swap(sorted[j - 1], sorted[j]);
    this->glow_read_this_run_ = true;
    this->glow_reading_(sorted[n / 2]);
  }
  this->glow_on_since_ms_ = 0;
  this->glow_window_n_ = 0;
}

void Automation::glow_reading_(uint16_t mohm) {
  Maintenance &m = this->maint_;
  if (m.glow_n == GLOW_READINGS) {
    for (size_t i = 1; i < GLOW_READINGS; i++)
      m.glow_readings[i - 1] = m.glow_readings[i];
    m.glow_n--;
  }
  m.glow_readings[m.glow_n++] = mohm;
  if (m.glow_starts < 0xFFFF)
    m.glow_starts++;
  this->log_(LogKind::GLOW_READING, Source::NONE, 0, mohm);
  if (m.glow_starts <= 3) {
    // The baseline: the average of the first 3 starts with this plug.
    uint32_t sum = 0;
    const size_t k = m.glow_starts < m.glow_n ? m.glow_starts : m.glow_n;
    for (size_t i = m.glow_n - k; i < m.glow_n; i++)
      sum += m.glow_readings[i];
    m.glow_baseline_mohm = uint16_t(sum / k);
  } else {
    // The alert comes only while wear tracking is on. The readings and the baseline stay in both cases.
    const int drift = this->c_.tuning().extra(M_GLOW_DRIFT);
    bool all = this->c_.tuning().extra(M_GLOW_TRACK) != 0 && m.glow_n >= 3 && m.glow_baseline_mohm != 0xFFFF && m.glow_baseline_mohm != 0;
    for (size_t i = m.glow_n >= 3 ? m.glow_n - 3 : 0; all && i < m.glow_n; i++) {
      const float off = std::fabs(float(m.glow_readings[i]) - m.glow_baseline_mohm) / m.glow_baseline_mohm * 100.0f;
      all = off > float(drift);
    }
    if (all) {
      this->set_alert_(alert::GLOW_DRIFT, true,
                       "the glow plug's resistance has drifted from when it was new: it may be wearing out");
    }
  }
  this->save_maintenance_now_();
}

Outcome Automation::glow_new_plug() {
  // The heater forgets the old plug's type check too (a safety MCU that has one).
  if (Heater *h = this->c_.heater())
    h->glow_plug_fitted();
  this->set_alert_(alert::GLOW_PLUG_TYPE, false, "");
  this->maint_.glow_baseline_mohm = 0xFFFF;
  this->maint_.glow_starts = 0;
  this->maint_.glow_n = 0;
  this->set_alert_(alert::GLOW_DRIFT, false, "");
  this->save_maintenance_now_();
  this->c_.refresh();
  return Outcome::ok();
}

// ---------------------------------------------------------------- carbon burn-off

void Automation::step_maintenance_(uint32_t now, const Status &s, float dt) {
  (void) now;
  if (!(dt > 0.0f) || dt > FuelMeter::GAP_MAX_S)
    dt = 0.0f;
  const Tuning &t = this->c_.tuning();
  const bool was_draining = this->soot_draining_;
  this->soot_draining_ = false;
  if (t.extra(M_SOOT_TRACK) == 0) {  // off: nothing counts, no alert; the value is kept
    this->set_alert_(alert::CARBON_HIGH, false, "");
    if (was_draining)
      this->c_.refresh();
    return;
  }
  const float full = float(t.extra(M_REMINDER)) * 3600.0f;
  // A steady burn: heating, past the first minutes (the start and the warm-up do not count).
  const float hx = s.heat_exchanger_c;
  const bool steady = s.answering && s.state == HeaterState::HEATING && std::isfinite(hx) &&
                      this->heating_since_ms_ != 0 && uint32_t(now - this->heating_since_ms_) >= BURN_SETTLE_MS;
  const float burnoff_c = float(t.extra(M_BURNOFF_C));
  const float before = this->soot_s_;
  if (steady) {
    if (hx < float(t.extra(M_SOOT_FLOOR))) {
      this->soot_s_ += dt;
    } else if (hx > burnoff_c && this->soot_s_ > 0.0f) {
      // "Carbon clear time" at the burn-off temperature clears it all; each 15 C above halves the
      // time, never under 5 minutes.
      const float drain_s = std::max(SOOT_DRAIN_MIN_S, float(t.extra(M_LENGTH)) * 60.0f /
                                                           std::exp2((hx - burnoff_c) / SOOT_STEP_C));
      this->soot_s_ = std::max(0.0f, this->soot_s_ - full * dt / drain_s);
      this->soot_draining_ = true;
    }
  }
  this->maint_.soot_s = uint32_t(std::lround(this->soot_s_));
  if (before > 0.0f && this->soot_s_ <= 0.0f) {  // burnt clean: log it and save it at once
    this->log_(LogKind::SOOT_CLEARED, Source::NONE, 0, 0);
    this->save_maintenance_now_();
  }
  // Alert bit 9 at 100 %, until the buildup is gone again.
  const bool due = this->soot_s_ >= full || ((this->alerts_ & alert::CARBON_HIGH) && this->soot_s_ > 0.0f);
  char text[ALERT_TEXT_MAX + 1];
  std::snprintf(text, sizeof(text), "carbon buildup is high: run the heater above %d °C for about %d min",
                int(t.extra(M_BURNOFF_C)), int(t.extra(M_LENGTH)));
  this->set_alert_(alert::CARBON_HIGH, due, text);
  if (this->soot_draining_ != was_draining)
    this->c_.refresh();
}

uint8_t Automation::soot_percent() const {
  const Tuning &t = this->c_.tuning();
  if (t.extra(M_SOOT_TRACK) == 0)
    return 0xFF;
  const float pct = this->soot_s_ * 100.0f / (float(t.extra(M_REMINDER)) * 3600.0f);
  return uint8_t(std::min(250.0f, std::floor(pct)));
}

Outcome Automation::soot_reset() {
  this->soot_s_ = 0.0f;
  this->maint_.soot_s = 0;
  this->soot_draining_ = false;
  this->set_alert_(alert::CARBON_HIGH, false, "");
  this->log_(LogKind::SOOT_CLEARED, Source::NONE, 1, 0);
  this->save_maintenance_now_();
  this->c_.refresh();
  return Outcome::ok();
}

Outcome Automation::run_until(uint32_t end_utc, Source source) {
  (void) source;
  const Status &s = this->c_.status();
  if (s.run_source == Source::NONE || s.mode == Mode::OFF)
    return Outcome::refuse(Result::REFUSED, "the heater is not running");
  if (end_utc != 0) {
    const uint32_t utc = this->trusted_ ? this->utc(this->c_.now()) : 0;
    if (utc == 0)
      return Outcome::refuse(Result::REFUSED, "the heater does not know the time: open the app");
    if (end_utc <= utc || end_utc - utc > 24 * 3600)
      return Outcome::refuse(Result::OUT_OF_RANGE, "the end must be within the next 24 hours");
  }
  this->run_end_utc_ = end_utc;
  this->c_.refresh();
  return Outcome::ok();
}

Outcome Automation::start_at(uint32_t start_utc, const RunSpec &run) {
  if (start_utc != 0) {
    if (this->c_.status().mode != Mode::OFF)
      return Outcome::refuse(Result::NOT_OFF, "the heater is not off");
    const uint32_t utc = this->trusted_ ? this->utc(this->c_.now()) : 0;
    if (utc == 0)
      return Outcome::refuse(Result::REFUSED, "the heater does not know the time: open the app");
    if (this->disarmed_)
      return Outcome::refuse(Result::REFUSED, "automatic starts are off after a problem: turn them on again first");
    if (start_utc <= utc || start_utc - utc > 24 * 3600)
      return Outcome::refuse(Result::OUT_OF_RANGE, "the start must be within the next 24 hours");
    if (const char *why = this->run_spec_ok_(run))
      return Outcome::refuse(Result::OUT_OF_RANGE, why);
  }
  this->set_start_at_(start_utc, start_utc == 0 ? RunSpec{} : run);
  this->start_at_seen_ = start_utc != 0;
  return Outcome::ok();
}

void Automation::set_start_at_(uint32_t utc, const RunSpec &run) {
  const RunSpec &o = this->start_at_;
  if (utc == this->start_at_utc_ && run.minutes == o.minutes && run.mode == o.mode && run.heat_mode == o.heat_mode &&
      run.power == o.power && run.target_x10 == o.target_x10)
    return;
  this->start_at_utc_ = utc;
  this->start_at_ = run;
  if (this->start_at_cb_)
    this->start_at_cb_(StartAt{START_AT_CHECK, utc, run});
  this->c_.refresh();
}

// ---------------------------------------------------------------- CO

void Automation::step_update_(const Status &s) {
  this->set_alert_(alert::HEATER_UPDATE, s.update_failed || s.install_unfinished,
                   s.install_unfinished ? "safety chip install did not finish: the heater cannot run. Switch the "
                                          "board off and on (the supply and USB both off, then on)"
                   : s.answering ? "safety chip update failed: the heater runs its previous firmware. Try again from "
                                 "the app with the heater off; the board also tries again when it restarts"
                               : "safety chip update failed: the heater cannot run until it succeeds. Try again from "
                                 "the app with the heater off; the board also tries again when it restarts");
}

void Automation::step_co_(const Status &s) {
  const bool alarm = s.fault == Fault::CO || s.co_state == uint8_t(CoState::ALARM);
  // CO-2: a sensor fault is an alert only; the heater runs on.
  const bool sensor = s.co_state == uint8_t(CoState::SENSOR_FAULT);
  this->set_alert_(alert::CO_ALARM, alarm,
                   "CO alarm: the heater was stopped. Ventilate the space. Reset only once the air is clean");
  this->set_alert_(alert::CO_SENSOR, sensor, "CO sensor fault: the heater runs without CO protection");
  // The safety MCU stops the heater itself; this is the second layer.
  if (alarm && s.mode != Mode::OFF && !this->stop_asked_)
    this->stop_(Source::BOARD);
}

}  // namespace flamekeeper
}  // namespace esphome
