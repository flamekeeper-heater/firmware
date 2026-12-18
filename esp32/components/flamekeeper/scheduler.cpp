#include "scheduler.h"
#include "automation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

namespace esphome {
namespace flamekeeper {

Outcome Scheduler::rearm(Source source, bool by_run) {
  if (this->disarmed_)
    this->a_.log_(LogKind::REARMED, source, by_run ? 1 : 0, 0);
  this->disarmed_ = false;
  this->a_.alerts_ &= uint16_t(~alert::AUTO_OFF);
  this->a_.save_();
  this->a_.c_.refresh();
  return Outcome::ok();
}

void Scheduler::disarm(const char *why) {
  if (this->disarmed_)
    return;
  this->disarmed_ = true;
  this->a_.save_();
  this->a_.log_(LogKind::DISARMED, Source::NONE, 0, 0);
  // The whole reason fits, brackets closed: the app shows it only when they balance. The app and
  // Home Assistant offer the re-arm themselves.
  static const char TEMPLATE[] = "automatic starts are off (%s)";
  char text[sizeof(TEMPLATE) - 2 + Automation::WHY_MAX];
  static_assert(sizeof(text) <= Automation::ALERT_TEXT_MAX + 1, "an alert text goes over Bluetooth in one result");
  std::snprintf(text, sizeof(text), TEMPLATE, why);
  this->a_.raise_(alert::AUTO_OFF, text);
}

void Scheduler::start_refused(uint8_t why, const char *text, uint32_t now) {
  char msg[Automation::WHY_MAX];
  static_assert(sizeof(msg) == sizeof(this->retry_why_), "the text the disarm alert quotes");
  std::snprintf(msg, sizeof(msg), "%s could not start the heater: %s", source_name(this->auto_run_), text);
  const Reason r = Reason(why);
  if (r != Reason::GLOW_BUDGET && r != Reason::STILL_HOT && r != Reason::GLOW_WINDOW) {
    this->retry_ = Source::NONE;
    this->disarm(msg);
    return;
  }
  // The same occurrence again in RETRY_MS: a timer's occurrence counts as not acted on, a START_AT
  // comes back.
  this->retry_ = this->auto_run_;
  this->retry_slot_ = this->started_slot_;
  this->retry_until_utc_ = this->started_until_utc_;
  this->retry_ms_ = now;
  std::snprintf(this->retry_why_, sizeof(this->retry_why_), "%s", msg);
  if (this->auto_run_ != Source::TIMER)
    return;
  if (this->started_slot_ >= 0) {
    this->fired_[this->started_slot_] = 0;
  } else {
    this->set_start_at_(this->started_start_at_.utc, this->started_start_at_.run);
    this->start_at_seen_ = true;
  }
}

void Scheduler::retry_ended_() {
  this->retry_ = Source::NONE;
  this->disarm(this->retry_why_);
}

bool Scheduler::start_(Source source, Mode mode, HeatMode heat_mode, uint8_t power, float target_c, bool *wait) {
  *wait = false;
  Controller &c = this->a_.c_;
  const Status &s = c.status();
  // Heat also starts out of fan only (the fan stops, then heat starts as from off).
  if (s.state != HeaterState::OFF && s.state != HeaterState::UNKNOWN && !(s.mode == Mode::FAN && mode == Mode::HEAT)) {
    *wait = true;  // the heater cools down after an earlier run
    return false;
  }
  if (!this->saved_settings_.set)  // out of a timer's fan only: the user's own settings stay kept
    this->saved_settings_ = Restore{true, s.heat_mode, s.target_c, s.power};
  Heater *h = c.heater();
  float t = std::max(h->min_target(), std::min(h->max_target(), target_c));
  if (mode == Mode::HEAT) {
    c.set_heat_mode(heat_mode, source);
    if (heat_mode == HeatMode::TEMPERATURE)
      c.set_target(t, source);
  }
  if (mode == Mode::FAN || heat_mode == HeatMode::POWER)
    c.set_power(power, source);
  this->a_.stop_asked_ = false;
  this->a_.person_off_ = false;
  this->auto_run_ = source;
  Outcome o = c.set_mode(mode, source);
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
  char why[Automation::WHY_MAX];
  std::snprintf(why, sizeof(why), "%s could not start the heater: %s", source_name(source), o.reason);
  this->disarm(why);
  return false;
}

void Scheduler::restore_() {
  if (!this->saved_settings_.set)
    return;
  Restore r = this->saved_settings_;
  this->saved_settings_.set = false;
  Controller &c = this->a_.c_;
  c.set_heat_mode(r.heat_mode, Source::BOARD);
  c.set_target(r.target_c, Source::BOARD);
  c.set_power(r.power, Source::BOARD);
}

void Scheduler::step_frost(uint32_t now, const Status &s) {
  const Tuning &t = this->a_.c_.tuning();
  if (t.extra(FR_ENABLED) == 0) {
    if (this->retry_ == Source::FROST)
      this->retry_ = Source::NONE;  // turned off: nothing to start again
    this->a_.set_alert_(alert::FROST_NO_TEMP, false, "");
    if (this->auto_run_ == Source::FROST && s.mode != Mode::OFF && !this->a_.stop_asked_)
      this->a_.stop_(Source::FROST);
    return;
  }
  const float room = s.room_c;
  this->a_.set_alert_(alert::FROST_NO_TEMP, std::isnan(room), "frost protection is on, but there is no room temperature");
  const float frost = t.extra(FR_TEMP) / 10.0f;
  const float stop_at = frost + t.extra(FR_STOP_ABOVE) / 10.0f;
  // A refused frost start is due until the room reaches the line where a frost run stops.
  if (this->retry_ == Source::FROST && !std::isnan(room) && room >= stop_at)
    this->retry_ended_();
  if (this->auto_run_ == Source::FROST) {
    // A frost run stops when the room is warm enough, or after FROST_NO_ROOM_MS with no room
    // temperature.
    if (!std::isnan(room))
      this->frost_no_room_ms_ = 0;
    else if (this->frost_no_room_ms_ == 0)
      this->frost_no_room_ms_ = now == 0 ? 1 : now;
    const bool no_room = this->frost_no_room_ms_ != 0 && uint32_t(now - this->frost_no_room_ms_) >= FROST_NO_ROOM_MS;
    if ((no_room || (!std::isnan(room) && room >= stop_at)) && s.mode != Mode::OFF && !this->a_.stop_asked_)
      this->a_.stop_(Source::FROST);
    return;
  }
  this->frost_no_room_ms_ = 0;
  // A run of any kind but fan only keeps frost protection off.
  if (this->disarmed_ || (s.run_source != Source::NONE && s.mode != Mode::FAN) || std::isnan(room) || room > frost ||
      this->retry_wait_(Source::FROST, -1, now))
    return;
  bool wait = false;
  // At its fixed power (not the thermostat): it stops once the room reaches stop_at, above.
  this->started_slot_ = -1;
  this->started_until_utc_ = 0;
  this->start_(Source::FROST, Mode::HEAT, HeatMode::POWER, uint8_t(t.extra(FR_POWER)), stop_at, &wait);
}

void Scheduler::step_timers(uint32_t now, const Status &s, uint32_t utc) {
  if (!this->a_.trusted_)
    utc = 0;  // an estimated time never starts or stops anything
  this->a_.set_alert_(alert::NO_CLOCK, this->any_timer_enabled() && utc == 0,
                      "timers are set, but the heater does not know the time: open the app");
  if (utc == 0)
    return;
  if (this->run_end_utc_ != 0 && utc >= this->run_end_utc_ && s.mode != Mode::OFF && !this->a_.stop_asked_)
    this->a_.stop_(Source::TIMER);
  if (this->retry_ == Source::TIMER && utc >= this->retry_until_utc_) {
    if (this->retry_slot_ < 0)
      this->set_start_at_(0, RunSpec{});
    this->retry_ended_();
  }

  if (this->start_at_utc_ != 0) {
    const RunSpec &r = this->start_at_;
    // With no end of its own, a start that waits for a cooldown may still come within the hour.
    const bool open = r.minutes == 0;
    const uint32_t end = this->start_at_utc_ + (open ? OPEN_TIMER_START_S : uint32_t(r.minutes) * 60);
    if (utc < this->start_at_utc_) {
      this->start_at_seen_ = true;
    } else if (!this->start_at_seen_ || utc >= end || this->disarmed_) {
      this->set_start_at_(0, RunSpec{});  // its time passed unseen (the board off, no clock), or it cannot run
    } else if (!this->retry_wait_(Source::TIMER, -1, now)) {
      bool wait = false;
      const Mode mode = r.mode == 2 ? Mode::FAN : Mode::HEAT;
      this->started_slot_ = -1;
      this->started_start_at_ = this->start_at_get();
      this->started_until_utc_ = std::min(end, this->start_at_utc_ + START_AT_RETRY_S);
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
        this->a_.save_();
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
    // Priming or a check up is short: the timer starts when it ends, if its window is still open.
    if (s.run_source != Source::NONE && (s.mode == Mode::PRIME || s.mode == Mode::CHECKUP))
      continue;
    if (occ < this->sched_from_utc_ || (s.run_source != Source::NONE && !to_heat) || this->disarmed_) {
      // The occurrence began before the clock was trusted or before a restart (no late start),
      // another source has a run, or the board is disarmed: this occurrence does nothing.
      this->fired_[i] = occ;
      continue;
    }
    if (this->retry_wait_(Source::TIMER, int(i), now))
      continue;
    bool wait = false;
    this->started_slot_ = int(i);
    this->started_until_utc_ = occ + length;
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

bool Scheduler::any_timer_enabled() const {
  for (const TimerSpec &t : this->timers_)
    if (t.enabled())
      return true;
  return false;
}

void Scheduler::log_skipped(uint32_t from, uint32_t to) {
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
    this->a_.log_(LogKind::TIMER_SKIPPED, Source::NONE, uint16_t(i), start);
  }
}

uint32_t Scheduler::weekly_start_(const TimerSpec &t, uint32_t utc, int days_ago) const {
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

bool Scheduler::timer_get(size_t slot, TimerSpec &out) const {
  if (slot >= TIMERS)
    return false;
  out = this->timers_[slot];
  return true;
}

Outcome Scheduler::timer_set(size_t slot, const TimerSpec &t) {
  if (slot >= TIMERS)
    return Outcome::refuse(Result::OUT_OF_RANGE, "no such timer slot");
  if (!t.empty()) {
    if ((t.flags & ~(TimerSpec::ENABLED | TimerSpec::ONE_OFF)) != 0 || t.duration_min > RUN_MINUTES_MAX)
      return Outcome::refuse(Result::OUT_OF_RANGE, "a timer field is out of range");
    if (const char *why = this->run_fields_ok(t.mode, t.heat_mode, t.power, t.target_x10))
      return Outcome::refuse(Result::OUT_OF_RANGE, why);
    if (t.one_off() ? t.once_utc < Automation::EARLIEST_UTC : (t.days == 0 || t.days > 0x7F || t.start_min > 1439))
      return Outcome::refuse(Result::OUT_OF_RANGE, t.one_off() ? "the start is before 2025" : "days or start time out of range");
  }
  this->timers_[slot] = t;
  this->fired_[slot] = 0;
  this->a_.save_();
  return Outcome::ok();
}

const char *Scheduler::run_fields_ok(uint8_t mode, uint8_t heat_mode, uint8_t power, int16_t target_x10) const {
  if (mode < 1 || mode > 2 || heat_mode > 1 || power > 100)
    return "a run field is out of range";
  // A fan-only or power-mode run uses the power, and there the power starts at 1 %.
  if ((mode == 2 || heat_mode == 0) && power < 1)
    return "the power is 1 to 100 %";
  Heater *h = this->a_.c_.heater();
  if (mode == 1 && heat_mode == 1 &&
      (target_x10 < int(std::lround(h->min_target() * 10)) || target_x10 > int(std::lround(h->max_target() * 10))))
    return "target temperature out of range";
  return nullptr;
}

Outcome Scheduler::run_until(uint32_t end_utc) {
  Controller &c = this->a_.c_;
  const Status &s = c.status();
  if (s.run_source == Source::NONE || s.mode == Mode::OFF)
    return Outcome::refuse(Result::REFUSED, "the heater is not running");
  if (end_utc != 0) {
    const uint32_t utc = this->a_.trusted_ ? this->a_.utc(c.now()) : 0;
    if (utc == 0)
      return Outcome::refuse(Result::REFUSED, "the heater does not know the time: open the app");
    if (end_utc <= utc || end_utc - utc > 24 * 3600)
      return Outcome::refuse(Result::OUT_OF_RANGE, "the end must be within the next 24 hours");
  }
  this->run_end_utc_ = end_utc;
  c.refresh();
  return Outcome::ok();
}

Outcome Scheduler::start_at(uint32_t start_utc, const RunSpec &run) {
  Controller &c = this->a_.c_;
  if (start_utc != 0) {
    if (c.status().mode != Mode::OFF)
      return Outcome::refuse(Result::NOT_OFF, "the heater is not off");
    const uint32_t utc = this->a_.trusted_ ? this->a_.utc(c.now()) : 0;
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

void Scheduler::set_start_at_(uint32_t utc, const RunSpec &run) {
  const RunSpec &o = this->start_at_;
  if (utc == this->start_at_utc_ && run.minutes == o.minutes && run.mode == o.mode && run.heat_mode == o.heat_mode &&
      run.power == o.power && run.target_x10 == o.target_x10)
    return;
  this->start_at_utc_ = utc;
  this->start_at_ = run;
  if (this->a_.start_at_cb_)
    this->a_.start_at_cb_(StartAt{START_AT_CHECK, utc, run});
  this->a_.c_.refresh();
}

}  // namespace flamekeeper
}  // namespace esphome
