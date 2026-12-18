// The board's automatic starts (PROTOCOL.md): frost protection, the timers, START_AT and RUN_UNTIL,
// and their arm and disarm. A part of Automation (automation.h), which steps it.
//
// Frost protection and timers stay armed across restarts and start the heater when it is due.
// A refused or failed automatic start disarms both until AUTO_REARM. So does a stop by the heater
// itself in an automatic run. The one exception: a start that the safety MCU refuses for a reason
// that clears by itself (the glow budget, a heater still hot, the glow window) comes again each
// RETRY_MS while its occurrence is due. Only the end of the occurrence then disarms.
#pragma once

#include <cstddef>
#include <cstdint>

#include "controller.h"

namespace esphome {
namespace flamekeeper {

class Automation;

// One timer slot (PROTOCOL.md); all zero = empty.
struct TimerSpec {
  uint8_t flags{0};  // bit 0 enabled, bit 1 one-off
  uint8_t days{0};   // weekly: bit 0 Monday .. bit 6 Sunday
  uint16_t start_min{0};  // weekly: minutes after local midnight
  uint32_t once_utc{0};   // one-off: start
  uint16_t duration_min{0};
  uint8_t mode{0};       // 1 heat, 2 fan only
  uint8_t heat_mode{0};  // 0 power, 1 temperature
  uint8_t power{0};
  int16_t target_x10{0};

  static const uint8_t ENABLED = 0x01;
  static const uint8_t ONE_OFF = 0x02;
  // duration_min 0: until someone stops it (no end of its own)
  bool enabled() const { return (this->flags & ENABLED) != 0; }
  bool one_off() const { return (this->flags & ONE_OFF) != 0; }
  bool empty() const { return this->flags == 0 && this->duration_min == 0 && this->mode == 0; }
};

class Scheduler {
 public:
  // An open-ended timer (how long 0) may still start this long after its time.
  static const uint32_t OPEN_TIMER_START_S = 3600;
  // A frost run with no room temperature stops after this time.
  static const uint32_t FROST_NO_ROOM_MS = 10 * 60 * 1000;
  // An automatic start that the heater does not answer waits this many steps before it disarms.
  static const uint8_t NO_REPLY_TRIES = 3;
  static const size_t TIMERS = 8;
  // A start refused for a reason that clears by itself comes again after this time.
  static const uint32_t RETRY_MS = 60 * 1000;
  // A START_AT run refused that way comes again up to this long after its minute.
  static const uint32_t START_AT_RETRY_S = 10 * 60;

  // START_AT's run: its minutes (0: until someone stops it) and its mode, as a timer record has them
  // (mode 1 heat, 2 fan only; heat_mode 0 power, 1 temperature).
  struct RunSpec {
    uint16_t minutes;
    uint8_t mode;
    uint8_t heat_mode;
    uint8_t power;
    int16_t target_x10;
  };
  struct StartAt {
    uint32_t check;
    uint32_t utc;
    RunSpec run;
  };
  static const uint32_t START_AT_CHECK = 0x53544132UL;  // "STA2"

  explicit Scheduler(Automation &a) : a_(a) {}

  void step_frost(uint32_t now, const Status &s);
  void step_timers(uint32_t now, const Status &s, uint32_t utc);

  // The safety MCU refused the start of the automatic run (event 0A): why is its reason, text the
  // reason's text.
  void start_refused(uint8_t why, const char *text, uint32_t now);
  Outcome rearm(Source source, bool by_run);
  void disarm(const char *why);
  bool disarmed() const { return this->disarmed_; }

  bool timer_get(size_t slot, TimerSpec &out) const;
  Outcome timer_set(size_t slot, const TimerSpec &t);
  bool any_timer_enabled() const;
  // The clock became trusted: the timer starts from `from` to `to` are logged as skipped, and none of
  // them starts late.
  void log_skipped(uint32_t from, uint32_t to);
  // The board does not start timer occurrences that begin before this time.
  void schedule_from(uint32_t utc) { this->sched_from_utc_ = utc; }

  Outcome run_until(uint32_t end_utc);
  // A clock correction by delta seconds keeps the minutes left of the current run.
  void shift_run_end(int32_t delta) {
    if (this->run_end_utc_ != 0)
      this->run_end_utc_ = uint32_t(int64_t(this->run_end_utc_) + delta);
  }
  Outcome start_at(uint32_t start_utc, const RunSpec &run);
  StartAt start_at_get() const { return StartAt{START_AT_CHECK, this->start_at_utc_, this->start_at_}; }
  void load_start_at(const StartAt &in) {
    if (in.check == START_AT_CHECK && run_spec_ok_(in.run) == nullptr) {
      this->start_at_utc_ = in.utc;
      this->start_at_ = in.run;
    }
  }
  // nullptr when a run's mode fields are in range (timers and START_AT), else why not.
  const char *run_fields_ok(uint8_t mode, uint8_t heat_mode, uint8_t power, int16_t target_x10) const;

 protected:
  friend class Automation;

  struct Restore {
    bool set{false};
    HeatMode heat_mode{HeatMode::POWER};
    float target_c{DEFAULT_TARGET_C};
    uint8_t power{0};
  };

  // Starts a run as asked. False when the controller refuses it (then it disarms, unless the run
  // only waits for the cooldown: *wait).
  bool start_(Source source, Mode mode, HeatMode heat_mode, uint8_t power, float target_c, bool *wait);
  void restore_();
  void set_start_at_(uint32_t utc, const RunSpec &run);
  const char *run_spec_ok_(const RunSpec &r) const {
    static_assert(RUN_MINUTES_MAX == 1440, "the text says 1440 minutes");
    return r.minutes > RUN_MINUTES_MAX ? "the run lasts 0 to 1440 minutes" : this->run_fields_ok(r.mode, r.heat_mode, r.power, r.target_x10);
  }
  // The refused start of src (a timer slot, or -1) waits for RETRY_MS.
  bool retry_wait_(Source src, int slot, uint32_t now) const {
    return this->retry_ == src && this->retry_slot_ == slot && uint32_t(now - this->retry_ms_) < RETRY_MS;
  }
  // The refused start's occurrence is over: it disarms with the refusal's text.
  void retry_ended_();
  // The local start (UTC) of a weekly timer on the local date `days_ago` days before utc; 0 if the
  // timer does not run that day.
  uint32_t weekly_start_(const TimerSpec &t, uint32_t utc, int days_ago) const;

  Automation &a_;
  TimerSpec timers_[TIMERS];
  uint32_t fired_[TIMERS] = {};  // the occurrence (its UTC start) each timer last acted on
  // The board does not start timer occurrences that begin before this time (the time the clock
  // became trusted, or the board's start after a restart with a trusted clock).
  uint32_t sched_from_utc_{0};
  Source auto_run_{Source::NONE};
  int timer_slot_{-1};
  uint32_t run_end_utc_{0};  // the current run stops then: its timer's end, or RUN_UNTIL (0 none)
  uint32_t start_at_utc_{0};  // START_AT's start to come (0 none)
  RunSpec start_at_{};
  bool start_at_seen_{false};  // ...seen ahead, the clock known, since the board started
  uint8_t no_reply_starts_{0};  // automatic starts in a row that the heater did not answer
  uint32_t frost_no_room_ms_{0};  // a frost run has had no room temperature since (0: it has one)
  Restore saved_settings_;
  bool disarmed_{false};
  // The occurrence of the automatic run started last: its timer slot (-1 frost or START_AT), its
  // START_AT, and the end of its due time for a retry (0: frost, which ends on the room temperature).
  int started_slot_{-1};
  StartAt started_start_at_{};
  uint32_t started_until_utc_{0};
  // A refused start that comes again (FW-64): its source (NONE: none), slot, due end, refusal time
  // and the text that disarms when the occurrence ends first.
  Source retry_{Source::NONE};
  int retry_slot_{-1};
  uint32_t retry_until_utc_{0};
  uint32_t retry_ms_{0};
  char retry_why_[96]{};
};

}  // namespace flamekeeper
}  // namespace esphome
