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
                                      "Fault with the burner off",
                                      "Safety chip update failed"};
  return bit < sizeof(NAMES) / sizeof(NAMES[0]) ? NAMES[bit] : nullptr;
}

Automation::Automation(Controller &controller) : c_(controller), checkup_(controller) {
  this->c_.set_automation(this);
  this->checkup_.on_step([this](uint8_t step) { this->c_.emit_event(Event::CHECKUP_STEP, Result::OK, step, ""); });
  this->checkup_.on_end([this](uint8_t step, uint8_t why, uint8_t looks) {
    this->log_(LogKind::CHECKUP, this->checkup_.source(), step, uint32_t(why) << 8 | looks);
    // CHK-1: a check up from the USB port tests a board before it meets its heater: no plug type stays.
    if (this->checkup_.source() == Source::USB)
      this->c_.heater()->glow_plug_fitted();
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
      this->start_refused_why_ = uint8_t(id);
      this->start_refused_text_ = text;  // a fixed text (the reason table's)
    }
  });
  this->c_.on_refresh([this](Status &s) {
    s.alerts = this->alerts_;
    uint8_t a = 0;
    if (this->c_.tuning().extra(FR_ENABLED) != 0)
      a |= automatic::FROST_ON;
    if (this->sched_.disarmed())
      a |= automatic::DISARMED;
    if (this->trusted_)
      a |= automatic::CLOCK_KNOWN;  // trusted: timers can run
    if (this->sched_.any_timer_enabled())
      a |= automatic::TIMER_ENABLED;
    s.automatic = a;
    s.fuel_left = this->fuel_left_();
    s.soot_pct = this->soot_percent();
    s.soot_draining = this->maint_.soot_draining();
    const Scheduler &sc = this->sched_;
    const bool timer = sc.auto_run_ == Source::TIMER && sc.timer_slot_ >= 0;
    s.timer_slot = timer ? uint8_t(sc.timer_slot_) : 0xFF;
    s.run_end_utc = sc.run_end_utc_;
    s.start_at_utc = sc.start_at_utc_;
    s.start_at_min = sc.start_at_.minutes;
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
  if (cutoff > 0.0f && s.answering && std::isfinite(s.supply_v) && s.supply_v < cutoff + BatteryWatch::START_V) {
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
static_assert(sizeof(Automation::Snapshot::telemetry) <= ble::TELEMETRY_SIZE, "Telemetry's start");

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
    uint8_t telemetry[ble::TELEMETRY_SIZE];
    ble::encode_telemetry(st, telemetry);
    std::memcpy(s.telemetry, telemetry, sizeof(s.telemetry));
  }
  if (!s.burn && reason >= snap::FADE_WARNING && reason <= snap::FADE_STOP) {
    // The window the burn check judged.
    s.burn = 1;
    this->burn_.encode_window(s.window, now);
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
    this->sched_.log_skipped(utc > up_s ? utc - up_s : 0, utc);
    this->sched_.schedule_from(utc);
  } else if (off > CLOCK_LOG_S) {
    // A correction keeps the minutes left of the current run as they were set.
    this->sched_.shift_run_end(delta);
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
    this->sched_.schedule_from(utc - now / 1000);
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

// ---------------------------------------------------------------- runs

void Automation::stop_(Source source) {
  this->own_stop_ = true;
  this->c_.set_mode(Mode::OFF, source);
  this->own_stop_ = false;
}

void Automation::step_runs_(uint32_t now, const Status &s) {
  const Source run = s.run_source;
  // The run's meters start again with each heat run (fan only and priming are not runs). A heat run
  // that starts before the START_AT to come clears it.
  if (s.run_id != 0 && s.run_id != this->prev_run_id_) {
    this->meter_.new_run();
    this->sched_.set_start_at_(0, RunSpec{});
  }
  this->prev_run_id_ = s.run_id;
  // A start that the safety MCU refused (event 0A) ends with no "stopped by itself": the event and its
  // log entry tell why. An automatic start disarms, as for a refusal by the board, or waits for a
  // retry (Scheduler::start_refused).
  const bool refused = this->start_refused_ && run == Source::NONE;
  if (refused) {
    this->start_refused_ = false;
    Scheduler &sc = this->sched_;
    if (sc.auto_run_ != Source::NONE) {
      sc.start_refused(this->start_refused_why_, this->start_refused_text_, now);
      if (this->prev_run_ == Source::NONE) {  // the run ended before a step saw it
        sc.restore_();
        sc.auto_run_ = Source::NONE;
        sc.timer_slot_ = -1;
        sc.run_end_utc_ = 0;
      }
    }
  }
  if (this->prev_run_ == Source::NONE && run != Source::NONE) {
    this->maint_.run_started();
    this->sched_.retry_ = Source::NONE;  // a refused start came again, or another run took its place
    if (!is_automatic(run)) {
      this->sched_.auto_run_ = Source::NONE;
      this->stop_asked_ = false;
      this->person_off_ = false;
    }
    this->burn_.run_started();
    this->priming_run_ = s.mode == Mode::PRIME;
    this->run_mode_ = s.mode;
  } else if (this->prev_run_ != Source::NONE && run == Source::NONE) {
    this->save_meter_();
    // Priming ends on its own when its time is up: only a fault makes that a problem.
    if (!refused && !this->stop_asked_ && !(this->priming_run_ && s.fault == Fault::NONE)) {
      // Nothing burns in fan only, priming or a check up: a stop there with a fault or a reason (a lost
      // link) is "Fault with the burner off", not a burn problem. A plain stop there raises no alert.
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
      if (this->sched_.auto_run_ != Source::NONE)
        this->sched_.disarm("the heater stopped by itself during an automatic run");
    } else if (this->sched_.auto_run_ == Source::FROST && this->person_off_ &&
               this->c_.tuning().extra(FR_ENABLED) != 0) {
      // Someone stopped a frost run in the cold: it must not start again at once.
      this->c_.param_set(FR_ENABLED, 0, Source::BOARD);
    }
    if (this->sched_.auto_run_ != Source::NONE)
      this->sched_.restore_();
    if (this->log_cb_) {
      this->log_cb_(this->log_book_.saved());
      this->log_book_.saved_now();
      this->log_saved_ms_ = now;
    }
    this->sched_.auto_run_ = Source::NONE;
    this->sched_.timer_slot_ = -1;
    this->sched_.run_end_utc_ = 0;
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
    this->sched_.timers_[i] = in.timers[i];
  this->sched_.disarmed_ = in.disarmed != 0;
  if (this->sched_.disarmed_)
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
    out.timers[i] = this->sched_.timers_[i];
  out.disarmed = this->sched_.disarmed_ ? 1 : 0;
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
  this->maint_.save_now();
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
  // The wired sensor, the intake sensor or the HTTP API, chosen as the room source, with no reading for 10 minutes
  // (counted from the choice or the board's start when it never had one; a wired or HTTP API
  // reading stays valid for 10 minutes).
  const RoomTemperature &room = this->c_.room();
  const RoomSource own = room.source();
  const bool own_chosen = own == RoomSource::WIRED || own == RoomSource::INTAKE || own == RoomSource::WEB_API;
  if (!own_chosen || own != this->own_source_)
    this->own_chosen_ms_ = now;
  this->own_source_ = own;
  const bool own_lost = own_chosen && std::isnan(room.value(now)) &&
                        uint32_t(now - this->own_chosen_ms_) >= RoomSensors::STALE_MS;
  static_assert(RoomSensors::STALE_MS == 10 * 60 * 1000, "the alert text says 10 minutes");
  this->set_alert_(alert::SENSOR_LOST, lost || own_lost,
                   !own_lost                     ? "the Bluetooth thermometer has sent no reading for 10 minutes"
                   : own == RoomSource::INTAKE ? "the intake air sensor has given no reading for 10 minutes"
                   : own == RoomSource::WEB_API
                       ? this->c_.web_api_on() ? "the web API has sent no room temperature for 10 minutes"
                                               : "the room temperature comes from the web API, and the API is switched off"
                                               : "the wired sensor has sent no reading for 10 minutes");

  const Status s = this->c_.status();
  const float dt = float(uint32_t(now - this->last_ms_)) / 1000.0f;
  this->step_fuel_(now, s, utc);
  this->step_fault_(s);
  this->step_runs_(now, s);
  this->burn_.step(now, s);
  this->step_co_(s);
  this->step_update_(s);
  this->step_mcu_(now, s);
  this->battery_.step(now, s);
  this->maint_.step_glow(now, s);
  this->maint_.step_carbon(now, s, dt);
  this->sched_.step_frost(now, this->c_.status());
  this->sched_.step_timers(now, this->c_.status(), utc);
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
