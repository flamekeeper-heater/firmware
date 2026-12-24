// What the board does by itself (PROTOCOL.md): the fuel meters and tank, alerts, the clock, the
// event log, and the Bluetooth thermometers' readings into the room temperature. Its parts, each
// stepped in a fixed order: the automatic starts (scheduler.h), the burn check (burn_watch.h), the
// low battery cut-off (battery.h) and maintenance (maintenance.h).
//
// Plain C++ (host-tested in tests/test_automation.cpp). Time: a wrapping uint32_t millisecond count
// as everywhere, plus UTC seconds from the clock (0 = not known) and the local time zone through
// the C library (TZ).
#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "battery.h"
#include "burn_watch.h"
#include "checkup.h"
#include "controller.h"
#include "event_log.h"
#include "fuel_meter.h"
#include "maintenance.h"
#include "room_sensors.h"
#include "scheduler.h"

namespace esphome {
namespace flamekeeper {

// Why an alert, a heater fault or "stopped by itself" was logged (LOG_DETAIL, an alert record's b).
namespace snap {
static const uint8_t HEATER_FAULT = 1, STOPPED_BY_ITSELF = 2, FADE_WARNING = 4, FADE_STOP = 5;  // 3: not used
// 6-19: the other alerts, one rule each: 6 + bit for bits 0-1, 5 + bit for bits 3-14.
constexpr uint8_t of_alert(uint8_t bit) { return bit < 2 ? uint8_t(6 + bit) : uint8_t(5 + bit); }
// Fan only or priming stopped by itself with a fault or a reason (alert bit 13).
static const uint8_t HEATER_STOPPED = of_alert(13);
// The safety MCU's power-up test failed (LogKind::SELF_TEST_FAILED; no alert).
static const uint8_t SELF_TEST = 20;
}  // namespace snap

namespace alert {
static const uint16_t FUEL_LOW = 1u << 0;
static const uint16_t FUEL_STOP = 1u << 1;
static const uint16_t BURN = 1u << 2;
static const uint16_t AUTO_OFF = 1u << 3;
static const uint16_t SENSOR_LOST = 1u << 4;
static const uint16_t NO_CLOCK = 1u << 5;
static const uint16_t FROST_NO_TEMP = 1u << 6;
static const uint16_t BATTERY_LOW = 1u << 7;
static const uint16_t GLOW_DRIFT = 1u << 8;
static const uint16_t CARBON_HIGH = 1u << 9;
static const uint16_t CO_ALARM = 1u << 10;
static const uint16_t CO_SENSOR = 1u << 11;
static const uint16_t GLOW_PLUG_TYPE = 1u << 12;  // a run started with a plug-type warning
static const uint16_t HEATER_STOPPED = 1u << 13;  // fan only or priming stopped with a fault or a reason
static const uint16_t HEATER_UPDATE = 1u << 14;   // the board's own update of the heater's safety chip gave up
}  // namespace alert
// An alert bit's name, as Home Assistant's "Alerts" lists it; nullptr past the last bit.
const char *alert_name(uint8_t bit);

namespace automatic {
static const uint8_t FROST_ON = 1u << 0;
static const uint8_t DISARMED = 1u << 1;
static const uint8_t CLOCK_KNOWN = 1u << 2;
static const uint8_t TIMER_ENABLED = 1u << 3;
}  // namespace automatic

// Who set the clock. NTP, Home Assistant and a phone are real sources (ranked in that order); SAVED is
// the time kept before a power cut, restored as an estimate.
enum class ClockSource : uint8_t { NONE = 0, APP = 1, HOME_ASSISTANT = 2, NTP = 3, SAVED = 4 };

class Automation {
 public:
  static const size_t TIMERS = Scheduler::TIMERS;
  using RunSpec = Scheduler::RunSpec;
  using StartAt = Scheduler::StartAt;
  static const uint32_t START_AT_CHECK = Scheduler::START_AT_CHECK;
  using Maintenance = MaintenanceWatch::Saved;
  static const uint32_t MAINTENANCE_CHECK = MaintenanceWatch::CHECK;
  static const size_t TZ_MAX = 63;
  static const size_t ZONE_NAME_MAX = 40;  // the zone's IANA name, a label
  static const uint32_t SAVED_CHECK = 0x41544F31UL;  // "ATO1"
  static const uint32_t METER_SAVE_MS = 5 * 60 * 1000;
  static const uint32_t EARLIEST_UTC = 1735689600u;  // 2025-01-01

  // Kept over restarts (the board's preferences); the fuel meters are kept apart (FuelMeter::Saved).
  struct Saved {
    uint32_t check;
    TimerSpec timers[TIMERS];
    uint8_t disarmed;
    uint8_t sensor_address[6];
    uint8_t sensor_kind;
    uint8_t clock_source;
    char tz[TZ_MAX + 1];
  };

  explicit Automation(Controller &controller);

  // Call often (every loop is fine); the work happens about once a second.
  void tick(uint32_t now);

  // --- clock (PROTOCOL.md, Clock) ---
  // A real source (a phone, Home Assistant, NTP) sets the time, UTC. The clock takes it, unless the
  // clock is trusted and a higher-ranked source (NTP > Home Assistant > phone) set it in the last
  // 24 hours. The clock is then trusted. Timers and scheduled starts run only on a trusted clock.
  Outcome set_clock(uint32_t utc, ClockSource source, uint32_t now);
  static const uint32_t RANK_HOLD_S = 24 * 3600;
  // The board's own time zone (TIME_ZONE_SET): a POSIX TZ string, and its IANA name as a label.
  Outcome set_time_zone(const char *posix, const char *name);
  void load_zone_name(const char *name);  // kept apart from Saved
  void on_zone_name_save(std::function<void(const std::string &)> &&cb) { this->zone_name_cb_ = std::move(cb); }
  // After a restart: the system clock (it kept counting), trusted as it was before; no log.
  void restore_clock(uint32_t utc, uint32_t now, bool trusted, ClockSource source);
  // After a power cut: the last saved time, an estimate (never trusted to start the heater).
  void restore_estimated(uint32_t utc, uint32_t now);
  // A clock set is logged when the clock was unknown or estimated, or moved by more than this.
  static const uint32_t CLOCK_LOG_S = 60;
  uint32_t utc(uint32_t now) const;  // 0 = not known (an estimate counts as known)
  bool clock_trusted() const { return this->trusted_; }
  ClockSource clock_source() const { return this->clock_source_; }
  const std::string &time_zone() const { return this->tz_; }
  const std::string &zone_name() const { return this->zone_name_; }
  // The zone's offset from UTC at utc, its next transition after utc (0: none within a year) and the
  // offset after it, in seconds (CLOCK_GET). UTC when no zone is set.
  void zone_info(uint32_t utc, int32_t *offset_now, uint32_t *next, int32_t *offset_after) const;
  // The clock was set or restored: the ESPHome side sets the system clock and keeps the trust over a
  // restart. The time to keep over a power cut comes every 10 minutes while trusted.
  void on_clock_set(std::function<void(uint32_t utc, bool trusted, ClockSource source)> &&cb) {
    this->clock_cb_ = std::move(cb);
  }
  static const uint32_t TIME_SAVE_MS = 10 * 60 * 1000;
  void on_time_save(std::function<void(uint32_t utc)> &&cb) { this->time_save_cb_ = std::move(cb); }

  // --- fuel ---
  FuelMeter::Totals meters(uint32_t now) const;
  Outcome tank_set(uint8_t percent, Source source);
  const FuelMeter &meter() const { return this->meter_; }

  // --- alerts and automatic starts ---
  uint16_t alerts() const { return this->alerts_; }
  Outcome clear_alerts(uint16_t mask);
  Outcome rearm(Source source, bool by_run = false) { return this->sched_.rearm(source, by_run); }
  bool disarmed() const { return this->sched_.disarmed(); }
  // Automatic starts off until re-armed, with the "automatic starts are off" alert (an AUX input's
  // "alarm" option).
  void disarm(const char *why) { this->sched_.disarm(why); }

  // --- timers ---
  bool timer_get(size_t slot, TimerSpec &out) const { return this->sched_.timer_get(slot, out); }
  Outcome timer_set(size_t slot, const TimerSpec &t) { return this->sched_.timer_set(slot, t); }
  Outcome timer_delete(size_t slot) { return this->sched_.timer_set(slot, TimerSpec{}); }

  // --- maintenance, battery, CO ---
  // The current run, whoever started it, stops at end_utc (0: no end). Only while it runs, with the
  // clock known, at most 24 hours ahead. The end of the run clears it. A board restart also clears it
  // (the restart stops the heater).
  Outcome run_until(uint32_t end_utc, Source source) {
    (void) source;
    return this->sched_.run_until(end_utc);
  }
  // A run to start at start_utc (START_AT), in its own mode, as a one-off timer's run (no timer slot):
  // it stops after `minutes`, or runs until someone stops it. One per board: a new one replaces it, 0
  // cancels. A heat run that starts first clears it; a heat START_AT takes over fan only. Its time
  // also clears it when the time passes while
  // the board is off or does not know the time (no late start).
  Outcome start_at(uint32_t start_utc, const RunSpec &run) { return this->sched_.start_at(start_utc, run); }
  // START_AT_GET: the start to come (utc 0: none).
  StartAt start_at_get() const { return this->sched_.start_at_get(); }
  Checkup &checkup() { return this->checkup_; }
  // The soot buildup as State byte 39 has it: % of the alert level, 0-250; 0xFF with tracking off.
  uint8_t soot_percent() const { return this->maint_.soot_percent(); }
  // SOOT_RESET: the buildup to 0, alert bit 9 cleared, logged (event log kind 16).
  Outcome soot_reset() { return this->maint_.soot_reset(); }
  const Maintenance &maintenance() const { return this->maint_.saved(); }
  Outcome glow_new_plug() { return this->maint_.glow_new_plug(); }
  // The board's restart, for the event log (ESP-IDF's reset reason).
  void log_board_started(uint16_t reason) { this->log_(LogKind::BOARD_STARTED, Source::NONE, reason, 0); }
  void log_event(LogKind kind, Source source, uint16_t a, uint32_t b) { this->log_(kind, source, a, b); }
  EventLog &log() { return this->log_book_; }

  // --- snapshots (PROTOCOL.md, LOG_DETAIL) ---
  // The readings when an alert, a heater fault or "stopped by itself" was logged; entries logged in
  // the same step share one. The last SNAPSHOTS, one flash slot each, read on demand: only each
  // slot's sequence numbers stay in RAM.
  struct Snapshot {
    uint32_t check;
    uint32_t seq;      // the first log entry it belongs to
    uint8_t n;         // the entries it covers, from seq on
    uint8_t reason;    // snap:: reason code (the first entry's)
    uint8_t burn;      // 1: window holds the burn check's samples (reasons 3-5)
    uint8_t mcu;       // 1: mcu holds the safety MCU's record (LNK-14)
    uint8_t state[40];      // State, as encoded then
    // Telemetry's first 52 bytes, as encoded then. A stored record: its size must not change, or an
    // update loses the kept ones.
    uint8_t telemetry[52];
    uint8_t window[40];     // LOG_DETAIL part 1
    uint8_t mcu_rec[MCU_SNAPSHOT_SIZE];  // LOG_DETAIL part 2
  };
  static const uint32_t SNAPSHOT_CHECK = 0x534E5036UL;  // "SNP6"
  static const size_t SNAPSHOTS = 16;
  using SnapshotLoad = std::function<bool(size_t slot, Snapshot &out)>;
  using SnapshotSave = std::function<void(size_t slot, const Snapshot &in)>;
  // The flash slots: reads each slot's sequence numbers once, then loads one only when asked.
  void use_snapshots(SnapshotLoad &&load, SnapshotSave &&save);
  // The snapshot holding log entry `seq`, from flash; false if none is kept.
  bool snapshot(uint32_t seq, Snapshot &out) const;

  // --- Bluetooth thermometers ---
  RoomSensors &sensors() { return this->sensors_; }
  // How much of each scan interval the board listens for Bluetooth thermometers, %. 0 stops the
  // scan. All of it while an app searches (a person waits, at most 60 s). With a sensor chosen: a
  // share that hears a sensor that sends every few seconds many times a minute. The share is larger
  // while its reading controls a heat run. All of it when the chosen sensor is silent for
  // THERMO_CATCH_UP_MS (THERMO_CATCH_UP_STEERING_MS while it controls a run), until the board hears
  // it again or loses it. Thus the board hears a sensor that sends once a minute at least every 2-3
  // minutes. No sensor chosen and no search: 0.
  static const uint8_t THERMO_LISTEN = 20, THERMO_LISTEN_STEERING = 50;
  static const uint32_t THERMO_CATCH_UP_MS = 2 * 60 * 1000, THERMO_CATCH_UP_STEERING_MS = 60 * 1000;
  uint8_t thermo_listen_percent(uint32_t now);
  void sensor_use(const uint8_t address[6], ThermoKind kind);

  // --- persistence ---
  void load(const Saved &in);
  void load_meter(const FuelMeter::Saved &in) { this->meter_.load(in); }
  void on_save(std::function<void(const Saved &)> &&cb) { this->save_cb_ = std::move(cb); }
  void on_meter_save(std::function<void(const FuelMeter::Saved &)> &&cb) { this->meter_cb_ = std::move(cb); }
  void load_maintenance(const Maintenance &in) { this->maint_.load(in); }
  void on_maintenance_save(std::function<void(const Maintenance &)> &&cb) { this->maint_.on_save(std::move(cb)); }
  void load_log(const EventLog::Saved &in) { this->log_book_.load(in); }
  void on_log_save(std::function<void(const EventLog::Saved &)> &&cb) { this->log_cb_ = std::move(cb); }
  void load_start_at(const StartAt &in) { this->sched_.load_start_at(in); }
  void on_start_at_save(std::function<void(const StartAt &)> &&cb) { this->start_at_cb_ = std::move(cb); }

 protected:
  friend class Scheduler;
  friend class BurnWatch;
  friend class MaintenanceWatch;
  friend class BatteryWatch;

  // An alert's text goes out in one Bluetooth result (PROTOCOL.md): RESULT_MAX minus the header, the
  // alert bit and the log sequence number.
  static const size_t ALERT_TEXT_MAX = 124;
  // A refused automatic start's reason, as the disarm alert quotes it.
  static const size_t WHY_MAX = 96;

  void step_(uint32_t now);
  void step_fuel_(uint32_t now, const Status &s, uint32_t utc);
  void step_runs_(uint32_t now, const Status &s);
  void step_update_(const Status &s);
  void step_co_(const Status &s);
  void step_fault_(const Status &s);
  void log_(LogKind kind, Source source, uint16_t a, uint32_t b);
  // Why a start is refused now (low fuel, low battery, CO), or ok.
  Outcome start_check_() const;
  void set_alert_(uint16_t bit, bool on, const char *text);
  void raise_(uint16_t bit, const char *text, uint8_t reason = 0);  // 0: the bit's own rule
  void snapshot_(uint32_t seq, uint8_t reason);
  // Nothing burns in this run (or the one that just ended): fan only, or a fuel prime.
  bool no_burn_run_(const Status &s) const;
  void stop_(Source source);
  void save_();
  void save_meter_();
  int32_t local_day_(uint32_t utc) const;
  void apply_tz_() const;
  uint8_t fuel_left_() const;

  Controller &c_;
  Checkup checkup_;
  RoomSensors sensors_;
  FuelMeter meter_;
  Scheduler sched_{*this};
  BurnWatch burn_{*this};
  BatteryWatch battery_{*this};
  MaintenanceWatch maint_{*this};

  // clock
  static const uint32_t UTC_REBASE_MS = 60 * 60 * 1000;  // step_() moves the clock's base forward this often
  uint32_t utc_base_{0};
  uint32_t utc_base_ms_{0};
  bool trusted_{false};    // set by a real source (not an estimate)
  ClockSource clock_source_{ClockSource::NONE};
  ClockSource best_source_{ClockSource::NONE};  // the highest-ranked source lately, for the 24 h rule
  uint32_t best_ms_{0};
  uint32_t time_saved_ms_{0};
  bool time_saved_{false};
  std::string tz_;
  std::string zone_name_;

  // runs
  uint32_t last_ms_{0};
  bool started_{false};
  Source prev_run_{Source::NONE};
  uint32_t prev_run_id_{0};  // the heat run seen last (State's run id)
  float tank_seen_ml_{-1.0f};  // the tank size last seen (-1 until the first tick)
  bool stop_asked_{false};    // someone (or this) asked for off during the current run
  bool person_off_{false};    // a person did
  bool own_stop_{false};      // this stops it (low fuel), not a person
  bool start_refused_{false};     // the safety MCU refused the start of this run (event 0A)
  uint8_t start_refused_why_{0};        // ...its reason (Reason)
  const char *start_refused_text_{""};  // ...and its text
  mutable char start_text_[64]{};  // the last refusal text of start_check_
  uint32_t sensor_chosen_ms_{0};
  uint32_t own_chosen_ms_{0};  // the wired or the intake sensor is the chosen room source since (or now, while not)
  RoomSource own_source_{RoomSource::BLUETOOTH};  // the source that own_chosen_ms_ counts for
  uint16_t alerts_{0};
  Fault prev_fault_{Fault::NONE};
  uint8_t prev_reason_{0};
  bool fault_alerted_{false};  // the current fault has raised its alert (or step_co_ raises it)
  bool fault_retried_{false};  // ...it is a retry the heater has not given up yet
  bool priming_run_{false};  // the current run is a fuel prime
  Mode run_mode_{Mode::OFF};  // the current run's mode, or the last run's once it is over
  Status last_run_{};         // the last status while a run was on: a stop's snapshot shows it
  bool snap_last_run_{false};  // snapshot_ takes last_run_'s readings (for a stop log entry)
  uint8_t stop_snap_{snap::STOPPED_BY_ITSELF};  // the snapshot reason of a "stopped by itself"

  // log
  EventLog log_book_;
  uint32_t log_saved_ms_{0};
  SnapshotLoad snap_load_;
  SnapshotSave snap_save_;
  uint32_t snap_seq_[SNAPSHOTS]{};  // each slot's first entry (0: empty)
  uint8_t snap_n_[SNAPSHOTS]{};
  int snap_last_{-1};               // the slot written last, and the step it was written in
  uint32_t snap_last_ms_{0};
  // LNK-14: the safety MCU's records (run fault, power-up test), each until it joins the snapshot
  // of its event or MCU_REC_WAIT_MS passes.
  static const uint32_t MCU_REC_WAIT_MS = 60 * 1000;
  uint8_t mcu_rec_[2][MCU_SNAPSHOT_SIZE]{};
  bool mcu_rec_held_[2]{};
  uint32_t mcu_rec_ms_[2]{};
  uint16_t self_test_logged_{0};  // the power-up test's failed checks already logged
  void step_mcu_(uint32_t now, const Status &s);

  uint32_t meter_saved_ms_{0};
  std::function<void(const EventLog::Saved &)> log_cb_;
  std::function<void(uint32_t, bool, ClockSource)> clock_cb_;
  std::function<void(uint32_t)> time_save_cb_;
  std::function<void(const std::string &)> zone_name_cb_;
  std::function<void(const Saved &)> save_cb_;
  std::function<void(const StartAt &)> start_at_cb_;
  std::function<void(const FuelMeter::Saved &)> meter_cb_;
};

}  // namespace flamekeeper
}  // namespace esphome
