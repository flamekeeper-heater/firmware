// What the board does by itself (PROTOCOL.md): frost
// protection and timers (automatic starts, through the controller like any other source), the fuel
// meters and tank, alerts, the clock, and the Bluetooth thermometers' readings into the room
// temperature.
//
// Frost protection and timers stay armed across restarts and start the heater when it is due.
// A refused or failed automatic start disarms both until AUTO_REARM. So does a stop by the heater
// itself in an automatic run. They never retry by themselves.
//
// Plain C++ (host-tested in tests/test_automation.cpp). Time: a wrapping uint32_t millisecond count
// as everywhere, plus UTC seconds from the clock (0 = not known) and the local time zone through
// the C library (TZ).
#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "checkup.h"
#include "controller.h"
#include "event_log.h"
#include "fuel_meter.h"
#include "room_sensors.h"

namespace esphome {
namespace flamekeeper {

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

// Why an alert, a heater fault or "stopped by itself" was logged (LOG_DETAIL, an alert record's b).
namespace snap {
static const uint8_t HEATER_FAULT = 1, STOPPED_BY_ITSELF = 2, FAST_FALL = 3, FADE_WARNING = 4, FADE_STOP = 5;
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
  // An open-ended timer (how long 0) may still start this long after its time.
  static const uint32_t OPEN_TIMER_START_S = 3600;
  static const size_t HX_WINDOW = 30;  // heat exchanger samples kept, BURN_SAMPLE_MS apart (OVH-12)
  // Battery cut-off: a start (or a held restart) needs the cut-off plus CUTOFF_START_V; the alert
  // clears at the cut-off plus CUTOFF_CLEAR_V, above the start margin.
  static constexpr float CUTOFF_START_V = 0.2f;
  static constexpr float CUTOFF_CLEAR_V = 0.5f;
  static_assert(CUTOFF_CLEAR_V > CUTOFF_START_V, "a cleared alert must allow a start");
  // While the heater starts, the supply may go this far below the cut-off (the glow plug's load).
  static constexpr float START_SAG_12V = 1.0f;
  static constexpr float START_SAG_24V = 2.0f;
  // A frost run with no room temperature stops after this time.
  static const uint32_t FROST_NO_ROOM_MS = 10 * 60 * 1000;
  // An automatic start that the heater does not answer waits this many steps before it disarms.
  static const uint8_t NO_REPLY_TRIES = 3;
  static const size_t TIMERS = 8;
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

  // Glow plug readings and the soot meter, kept with the meters.
  static const size_t GLOW_READINGS = 16;
  struct Maintenance {
    uint32_t check;
    uint16_t glow_baseline_mohm;  // 0xFFFF: none yet
    uint16_t glow_starts;         // readings since the new plug
    uint8_t glow_n;
    uint16_t glow_readings[GLOW_READINGS];  // oldest first
    uint32_t soot_s;  // the soot meter: seconds under the soot floor, minus what hot burns removed
  };
  static const uint32_t MAINTENANCE_CHECK = 0x4D4E5431UL;  // "MNT1"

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
  Outcome rearm(Source source, bool by_run = false);
  bool disarmed() const { return this->disarmed_; }
  // Automatic starts off until re-armed, with the "automatic starts are off" alert (an AUX input's
  // "alarm" option).
  void disarm(const char *why) { this->disarm_(why); }

  // --- timers ---
  bool timer_get(size_t slot, TimerSpec &out) const;
  Outcome timer_set(size_t slot, const TimerSpec &t);
  Outcome timer_delete(size_t slot);

  // --- maintenance, battery, CO ---
  // The current run, whoever started it, stops at end_utc (0: no end). Only while it runs, with the
  // clock known, at most 24 hours ahead. The end of the run clears it. A board restart also clears it
  // (the restart stops the heater).
  Outcome run_until(uint32_t end_utc, Source source);
  // START_AT's run: its minutes (0: until someone stops it) and its mode, as a timer record has them
  // (mode 1 heat, 2 fan only; heat_mode 0 power, 1 temperature).
  struct RunSpec {
    uint16_t minutes;
    uint8_t mode;
    uint8_t heat_mode;
    uint8_t power;
    int16_t target_x10;
  };
  // A run to start at start_utc (START_AT), in its own mode, as a one-off timer's run (no timer slot):
  // it stops after `minutes`, or runs until someone stops it. One per board: a new one replaces it, 0
  // cancels. Any run that starts first clears it. Its time also clears it when the time passes while
  // the board is off or does not know the time (no late start).
  Outcome start_at(uint32_t start_utc, const RunSpec &run);
  struct StartAt {
    uint32_t check;
    uint32_t utc;
    RunSpec run;
  };
  static const uint32_t START_AT_CHECK = 0x53544132UL;  // "STA2"
  // START_AT_GET: the start to come (utc 0: none).
  StartAt start_at_get() const { return StartAt{START_AT_CHECK, this->start_at_utc_, this->start_at_}; }
  Checkup &checkup() { return this->checkup_; }
  // The soot buildup as State byte 39 has it: % of the alert level, 0-250; 0xFF with tracking off.
  uint8_t soot_percent() const;
  // SOOT_RESET: the buildup to 0, alert bit 9 cleared, logged (event log kind 16).
  Outcome soot_reset();
  const Maintenance &maintenance() const { return this->maint_; }
  Outcome glow_new_plug();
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
    uint8_t telemetry[52];  // Telemetry, as encoded then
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
  void load_maintenance(const Maintenance &in) {
    if (in.check == MAINTENANCE_CHECK && in.glow_n <= GLOW_READINGS)
      this->maint_ = in, this->soot_s_ = float(in.soot_s);
  }
  void on_maintenance_save(std::function<void(const Maintenance &)> &&cb) { this->maint_cb_ = std::move(cb); }
  void load_log(const EventLog::Saved &in) { this->log_book_.load(in); }
  void on_log_save(std::function<void(const EventLog::Saved &)> &&cb) { this->log_cb_ = std::move(cb); }
  void load_start_at(const StartAt &in) {
    if (in.check == START_AT_CHECK && run_spec_ok_(in.run) == nullptr) {
      this->start_at_utc_ = in.utc;
      this->start_at_ = in.run;
    }
  }
  void on_start_at_save(std::function<void(const StartAt &)> &&cb) { this->start_at_cb_ = std::move(cb); }


 protected:
  struct Restore {
    bool set{false};
    HeatMode heat_mode{HeatMode::POWER};
    float target_c{DEFAULT_TARGET_C};
    uint8_t power{0};
  };

  void step_(uint32_t now);
  void step_fuel_(uint32_t now, const Status &s, uint32_t utc);
  void step_runs_(uint32_t now, const Status &s);
  void step_burn_(uint32_t now, const Status &s);
  void step_flame_out_(uint32_t now, const Status &s);
  void step_frost_(uint32_t now, const Status &s);
  void step_timers_(uint32_t now, const Status &s, uint32_t utc);
  void step_battery_(uint32_t now, const Status &s);
  void step_glow_(uint32_t now, const Status &s);
  void step_maintenance_(uint32_t now, const Status &s, float dt);
  void step_update_(const Status &s);
  void step_co_(const Status &s);
  void step_fault_(const Status &s);
  void glow_reading_(uint16_t mohm);
  void save_maintenance_now_();
  void log_(LogKind kind, Source source, uint16_t a, uint32_t b);
  // Why a start is refused now (low fuel, low battery, CO), or ok.
  Outcome start_check_() const;
  void set_alert_(uint16_t bit, bool on, const char *text);
  void raise_(uint16_t bit, const char *text, uint8_t reason = 0);  // 0: the bit's own rule
  void snapshot_(uint32_t seq, uint8_t reason);
  // Nothing burns in this run (or the one that just ended): fan only, or a fuel prime.
  bool no_burn_run_(const Status &s) const;
  // Starts a run as asked. False when the controller refuses it (then it disarms, unless the run
  // only waits for the cooldown: *wait).
  bool start_(Source source, Mode mode, HeatMode heat_mode, uint8_t power, float target_c, bool *wait);
  void stop_(Source source);
  void restore_();
  void set_start_at_(uint32_t utc, const RunSpec &run);
  // nullptr when a run's mode fields are in range (timers and START_AT), else why not.
  const char *run_fields_ok_(uint8_t mode, uint8_t heat_mode, uint8_t power, int16_t target_x10) const;
  const char *run_spec_ok_(const RunSpec &r) const {
    static_assert(RUN_MINUTES_MAX == 1440, "the text says 1440 minutes");
    return r.minutes > RUN_MINUTES_MAX ? "the run lasts 0 to 1440 minutes" : this->run_fields_ok_(r.mode, r.heat_mode, r.power, r.target_x10);
  }
  void disarm_(const char *why);
  void save_();
  void save_meter_();
  int32_t local_day_(uint32_t utc) const;
  // The local start (UTC) of a weekly timer on the local date `days_ago` days before utc; 0 if the
  // timer does not run that day.
  uint32_t weekly_start_(const TimerSpec &t, uint32_t utc, int days_ago) const;
  void apply_tz_() const;
  uint8_t fuel_left_() const;

  Controller &c_;
  Checkup checkup_;
  RoomSensors sensors_;
  FuelMeter meter_;
  TimerSpec timers_[TIMERS];
  uint32_t fired_[TIMERS] = {};  // the occurrence (its UTC start) each timer last acted on

  // clock
  static const uint32_t UTC_REBASE_MS = 60 * 60 * 1000;  // step_() moves the clock's base forward this often
  uint32_t utc_base_{0};
  uint32_t utc_base_ms_{0};
  bool trusted_{false};    // set by a real source (not an estimate)
  // The board does not start timer occurrences that begin before this time (the time the clock
  // became trusted, or the board's start after a restart with a trusted clock).
  uint32_t sched_from_utc_{0};
  ClockSource clock_source_{ClockSource::NONE};
  ClockSource best_source_{ClockSource::NONE};  // the highest-ranked source lately, for the 24 h rule
  uint32_t best_ms_{0};
  uint32_t time_saved_ms_{0};
  bool time_saved_{false};
  std::string tz_;
  std::string zone_name_;
  void log_skipped_(uint32_t from, uint32_t to);

  // runs
  uint32_t last_ms_{0};
  bool started_{false};
  Source prev_run_{Source::NONE};
  uint32_t prev_run_id_{0};  // the heat run seen last (State's run id)
  Source auto_run_{Source::NONE};
  int timer_slot_{-1};
  uint32_t run_end_utc_{0};  // the current run stops then: its timer's end, or RUN_UNTIL (0 none)
  uint32_t start_at_utc_{0};  // START_AT's start to come (0 none)
  RunSpec start_at_{};
  float tank_seen_ml_{-1.0f};  // the tank size last seen (-1 until the first tick)
  bool start_at_seen_{false};  // ...seen ahead, the clock known, since the board started
  bool stop_asked_{false};    // someone (or this) asked for off during the current run
  bool person_off_{false};    // a person did
  bool own_stop_{false};      // this stops it (low fuel), not a person
  uint8_t no_reply_starts_{0};  // automatic starts in a row that the heater did not answer
  uint32_t frost_no_room_ms_{0};  // a frost run has had no room temperature since (0: it has one)
  bool start_refused_{false};     // the safety MCU refused the start of this run (event 0A)
  const char *start_refused_text_{""};  // ...and why
  mutable char start_text_[64]{};  // the last refusal text of start_check_
  uint32_t sensor_chosen_ms_{0};
  uint32_t wired_chosen_ms_{0};  // the wired sensor is the chosen room source since (or now, while not)
  Restore saved_settings_;
  bool disarmed_{false};
  uint16_t alerts_{0};
  Fault prev_fault_{Fault::NONE};
  uint8_t prev_reason_{0};
  bool fault_alerted_{false};  // the current fault has raised its alert (or step_co_ raises it)
  bool fault_retried_{false};  // ...it is a retry the heater has not given up yet

  // burn check: the heat exchanger every 10 s over 5 minutes, and the fuel and air it burns on
  bool priming_run_{false};  // the current run is a fuel prime
  Mode run_mode_{Mode::OFF};  // the current run's mode, or the last run's once it is over
  Status last_run_{};         // the last status while a run was on: a stop's snapshot shows it
  bool snap_last_run_{false};  // snapshot_ takes last_run_'s readings (for a stop log entry)
  uint8_t stop_snap_{snap::STOPPED_BY_ITSELF};  // the snapshot reason of a "stopped by itself"
  float hx_window_[HX_WINDOW];
  size_t hx_count_{0};
  uint32_t hx_last_ms_{0};
  uint32_t heating_since_ms_{0};
  bool burn_warned_{false};    // the fast fall or the fading flame raised its alert this run
  float fuel_ref_hz_{NAN};     // the pump rate since the last fuel cut (it follows rises)
  float air_ref_rpm_{NAN};     // the fan speed since the last air rise (it follows falls)
  uint32_t steady_since_ms_{0};  // fuel and air steady since (the last cut, or heating began)
  float fading_from_c_{NAN};   // the level the fading flame was warned from; NAN = not fading
  size_t hx_since_cut_{0};     // samples since the last fuel cut or air rise (or heating began), up to 30
  uint8_t fast_low_{0};        // samples in a row 30 C or more under the fast window's top
  uint8_t fade_low_{0};        // samples in a row past the fading line in play (the warning's, then the stop's)

  // battery
  uint32_t battery_low_since_ms_{0};
  // glow plug
  uint32_t glow_on_since_ms_{0};
  uint16_t glow_window_[10];
  size_t glow_window_n_{0};
  bool glow_read_this_run_{false};
  // maintenance
  Maintenance maint_{MAINTENANCE_CHECK, 0xFFFF, 0, 0, {}, 0};
  float soot_s_{0.0f};          // the soot meter (maint_.soot_s keeps it, whole seconds)
  bool soot_draining_{false};   // the soot burns off now (State flag bit 3)
  bool flame_armed_{false};     // this heating went past the flame-out temperature
  uint8_t flame_low_{0};        // readings in a row under it
  uint32_t flame_last_ms_{0};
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
  std::function<void(const Maintenance &)> maint_cb_;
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
