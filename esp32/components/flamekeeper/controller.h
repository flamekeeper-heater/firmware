// The one place for every request to the heater, whatever its source (a Home Assistant entity, an
// app, the board's own buttons). It applies the checks common to all sources and gives the request
// to the backend. It keeps the source that started the current run, and it runs the Home Assistant
// failsafe. It also owns what the ESP32 owns on every board (DESIGN.md): the room temperature, the
// heat mode and the thermostat (with cycling), the altitude fuel trim, the live trims, and those
// settings as parameters next to the parameters of the heater.
//
// Plain C++ (host-tested in tests/test_controller.cpp). Time is a wrapping uint32_t millisecond
// count; elapsed time is always uint32_t(now - then).
#pragma once

#include <functional>
#include <vector>

#include "heater.h"
#include "link.h"
#include "room_sensors.h"
#include "thermostat.h"
#include "tuning.h"

namespace esphome {
namespace flamekeeper {

// Room temperature from the wired sensor (a DS18B20 on the harness), a Bluetooth thermometer, a
// Home Assistant sensor, the board's intake air sensor and the HTTP API (WIR-4). Only the chosen source is used.
// The board adds the offset of each source (a board setting) to its readings.
class RoomTemperature {
 public:
  static const uint32_t STALE_MS = RoomSensors::STALE_MS;  // Bluetooth, wired and HTTP API readings

  // A good reading from the wired sensor.
  void wired(float celsius, uint32_t now) {
    this->wired_c_ = celsius;
    this->wired_ms_ = now == 0 ? 1 : now;
  }
  // A Home Assistant sensor only updates on change, so it is valid while it has a number (HA sends
  // "unavailable" as NaN, and Controller::tick drops the value while the API is disconnected).
  void home_assistant(float celsius) { this->ha_c_ = celsius; }
  float home_assistant_c() const { return this->ha_c_; }  // as Home Assistant sends it, no offset
  // The intake air sensor's reading; NAN when it has none.
  void intake(float celsius) { this->intake_c_ = celsius; }
  float intake_c() const { return this->intake_c_; }  // as the sensor reads it, no offset
  // The chosen Bluetooth thermometer's reading (as it sends it); NAN forgets it.
  void bluetooth(float celsius, uint32_t now) {
    this->bt_c_ = celsius;
    this->bt_ms_ = now == 0 ? 1 : now;
  }
  // A reading from the HTTP API; NAN forgets it.
  void web_api(float celsius, uint32_t now) {
    this->web_c_ = celsius;
    this->web_ms_ = now == 0 ? 1 : now;
  }
  // The one source in use (Bluetooth until one is chosen): no other source stands in for it.
  void set_source(RoomSource source) { this->source_ = source; }
  RoomSource source() const { return this->source_; }
  void set_offset(RoomSource source, float celsius) {
    if (uint8_t(source) < 6)
      this->offset_[uint8_t(source)] = celsius;
  }

  // One source's reading now, offset added (NAN if it has none).
  float reading(RoomSource source, uint32_t now) const;
  // The temperature to use now: the chosen source's reading (NAN if it has none).
  // Seconds since the reading in use came; UINT32_MAX with none, or from a source that gives no time.
  uint32_t age_s(uint32_t now) const;
  float value(uint32_t now) const { return this->reading(this->source_, now); }

 protected:
  RoomSource source_{RoomSource::BLUETOOTH};
  float ha_c_{NAN};
  float bt_c_{NAN};
  uint32_t bt_ms_{0};
  float wired_c_{NAN};
  uint32_t wired_ms_{0};
  float intake_c_{NAN};
  float web_c_{NAN};
  uint32_t web_ms_{0};
  float offset_[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};  // by source code
};

// The heater's status plus what the controller adds.
struct Status : HeaterStatus {
  uint32_t capabilities{0};
  float room_c{NAN};
  RoomSource room_source{RoomSource::BLUETOOTH};
  float room_ha_c{NAN};  // each source's reading, offset added (Telemetry)
  float room_bt_c{NAN};
  float room_wired_c{NAN};
  float room_web_c{NAN};
  float intake_c{NAN};
  // The session: from a start out of off until off again, in any mode. The automations use it.
  Source run_source{Source::NONE};  // who started the session (NONE while off)
  // The run: a heat run only, from the start of heat (out of off, fan only or priming) to its stop or
  // to a switch to fan only. Fan only and priming are not runs. The apps show it.
  Source heat_source{Source::NONE};  // who started the run (NONE outside one; State byte 12)
  uint32_t run_id{0};               // this run: boot id << 16 | run number this boot (0 with no run)
  uint32_t run_s{0};                // seconds this run has run, up to its stop (0 with no run; Telemetry)
  Source ending_source{Source::NONE};  // who started the run that stops or cools down now (State byte 12)
  bool failsafe_stopped{false};     // the last stop came from the failsafe
  bool thermo_paused{false};        // a heat run the thermostat holds off: warm enough (State flag bit 6)
  uint8_t starter_slot{0xFF};       // the key slot of the phone that started this run (0xFF none; the live card)
  int8_t altitude_trim_pct{INT8_MIN};  // the altitude's fuel trim, % (INT8_MIN: off, or no altitude yet; Telemetry)
  int8_t fuel_trim_pct{0};             // the fuel trim in effect: as the pump gets it, else the set trim plus the altitude's
  float altitude_smoothed_m{NAN};      // the smoothed altitude the trim follows
  PowerParts power_parts;              // what the thermostat's target power is made of (Telemetry)
  uint32_t failsafe_left_s{UINT32_MAX};  // UINT32_MAX = not counting
  // Filled by the board's automation (automation.h)
  uint16_t alerts{0};
  uint8_t automatic{0};      // State byte 20
  uint8_t fuel_left{0xFF};   // %, 0xFF = no tank size
  uint8_t soot_pct{0xFF};        // the soot meter, % of the burn-off alert level (0-250), 0xFF off
  bool soot_draining{false};     // the soot burns off now (State flag bit 3)
  uint8_t timer_slot{0xFF};      // the timer whose run this is (0xFF none)
  uint32_t run_end_utc{0};       // when the current run stops by itself: its timer's end or RUN_UNTIL (0 none)
  uint32_t start_at_utc{0};      // START_AT's start to come (0 none)
  uint16_t start_at_min{0};      // ...and its run's minutes
  bool board_updating{false};    // a board firmware update runs: the board refuses every start
  bool configured{false};        // the heater is set up (SETUP): the board permits runs
  uint8_t relay_phones{0};       // phones signed in through the internet relay (State flag bit 5)
  bool support_on{false};        // remote support access is on (State flag bit 7)
  const char *wifi_boot{nullptr};  // what the board read for Wi-Fi at its last start (nullptr: no Wi-Fi)
};

// Why the heater runs at its power, in words: the heater's own reasons first, then the thermostat's limits.
const char *power_reason_text(const Status &s);

class Automation;
class AuxIo;

class Controller : public HeaterListener {
 public:
  static const uint32_t DEFAULT_FAILSAFE_MS = 15 * 60 * 1000;  // the same as failsafe_timeout's default (__init__.py)

  explicit Controller(Heater *heater);

  Heater *heater() const { return this->heater_; }
  void set_failsafe_timeout(uint32_t ms) { this->failsafe_ms_ = ms; }
  // A random number per boot: the high half of State's run id, so runs from different boots differ.
  void set_boot_id(uint16_t id) { this->boot_id_ = id; }

  // --- requests (every source) ---
  Outcome set_mode(Mode mode, Source source);
  // The phone key slot behind the next set_mode (the command handler sets it around the call, -1
  // after). The controller keeps it as the run's starter when that call starts a run.
  void set_start_slot(int slot) { this->start_slot_ = slot; }
  // The next start may run on a heater that is not set up (CHK-1: a check up from the USB port).
  void set_start_not_set_up(bool on) { this->start_not_set_up_ = on; }
  Outcome set_heat_mode(HeatMode mode, Source source);
  Outcome set_power(int percent, Source source);  // 1..100 %
  Outcome set_target(float celsius, Source source);
  Outcome set_room_source(RoomSource room, Source source);
  Outcome start_prime(Source source) { return this->set_mode(Mode::PRIME, source); }
  Outcome stop_prime(Source source);
  Outcome start_firmware_update(Source source);
  Outcome retry_firmware_update(Source source);  // HEATER_UPDATE
  Outcome param_set(uint16_t id, int32_t value, Source source);
  // The staged changes applied and saved in the heater (one Apply that always saves).
  Outcome param_apply(Source source);
  Outcome param_discard(Source source);
  Outcome reset_fault(Source source);
  // Runs a failed start-up self-test again, with the heater off. It clears no fault.
  Outcome rerun_self_test(Source source);
  // OVH-18: the latch test. The USB port is its only caller.
  Outcome start_latch_test();

  // --- the heater's own fault log (cap::FAULT_LOG): read, and cleared as a request ---
  size_t fault_log(size_t from, HeaterLogEntry *out, size_t max) const;
  Outcome clear_fault_log(Source source);

  // --- the parameter table: the heater's, then the board's own (tuning.h) ---
  size_t param_count() const;
  bool param_info(size_t index, ParamInfo &out) const;
  bool param_get(uint16_t id, ParamValue &out) const;
  // What the parameter does; "" when not known (yet), nullptr when there is no such parameter.
  const char *param_help(uint16_t id) const;
  const Tuning &tuning() const { return this->tuning_; }
  // The heater parameters that hold its heat exchanger thresholds, for EXCHANGER_MARKS: from the
  // board's configuration, 0 where its heater has none.
  struct ExchangerParams {
    uint16_t cooldown_end{0};  // a cooldown runs until the heat exchanger is under it
    uint16_t glow_off{0};      // in warm-up the glow plug goes off above it (0 or less: the heater's own rule)
    uint16_t derate{0};        // above it the fuel is cut back (the derate, OVH-15)
    uint16_t stop{0};          // above it the firmware stops the heater
    bool hardware_cutout{false};  // a hardware overheat cut-out stops the heater whatever the firmware does
  };
  void set_exchanger_params(const ExchangerParams &p) { this->exchanger_ = p; }
  const ExchangerParams &exchanger_params() const { return this->exchanger_; }
  // The heater parameters with its pump and fan ranges, for GAUGE_MARKS: from the board's
  // configuration, 0 where its heater has none. With no limit parameter, the limit is the top of the
  // maximum's own range.
  struct GaugeParams {
    uint16_t pump_min{0}, pump_max{0}, pump_limit{0};  // Hz
    uint16_t fan_min{0}, fan_max{0}, fan_limit{0};     // rpm
    uint16_t fan_only_min{0}, fan_only_max{0};         // rpm: only where fan only has its own range
    uint16_t pump_prime{0};                            // Hz: not a gauge mark; a pump change prorates it
  };
  void set_gauge_params(const GaugeParams &p) { this->gauge_ = p; }
  const GaugeParams &gauge_params() const { return this->gauge_; }
  // A parameter in its own unit (raw / 10^decimals); NAN when id is 0, it is not known, or it is 0 or less.
  float param_number(uint16_t id) const;

  // --- setup (PROTOCOL.md, Setup) ---
  // A board that is not set up refuses every run (heat, fan only, priming) from every source. Its
  // heater specifications read "not known". SETUP writes them all, and the board is set up when the
  // heater confirms them.
  struct SetupValues {
    uint16_t fuel_low_chz, fuel_high_chz;  // 0.01 Hz
    uint16_t fan_low_rpm, fan_high_rpm;
    uint16_t pump_size;   // 0.0001 mL per stroke (F_PUMP_SIZE's raw)
    uint16_t cutoff;      // 0.1 V (B_CUTOFF's raw), 0 off
    uint8_t altitude_trim;  // 0 or 1
  };
  Outcome setup(const SetupValues &v, Source source);
  // PUMP_SIZE_SET: Pump size (F_PUMP_SIZE, raw). rescale false: the same as PARAM_SET. rescale true
  // (a different pump fitted): the heater's Pump min, Pump max and Prime rate (the gauge's ids) become
  // old x old_size / new_size, at their step, so the fuel per hour stays. Pump min and max out of
  // range refuse the change; the prime rate is held to its range (it only fills the line). Then all
  // or nothing: the rates are applied and saved in the heater first, and the size is set only when
  // the heater confirms. Refused unless the heater is off.
  Outcome set_pump_size(int32_t size, bool rescale, Source source);
  bool configured() const { return this->configured_; }
  // At start-up: as stored, or set up by the board's own configuration.
  void load_configured(bool on) { this->configured_ = on; }
  void on_configured_changed(std::function<void(bool)> &&cb) { this->configured_cb_ = std::move(cb); }
  static const uint32_t SETUP_WAIT_MS = 60 * 1000;
  static constexpr float SUPPLY_24V_ABOVE = LINK_SUPPLY_24V_ABOVE_CV / 100.0f;  // a supply above this is a 24 V system (and so is a cut-off of 18.0 V or more)
  // The top of a parameter's range in its own unit; NAN when id is 0 or there is no such parameter.
  float param_range_max(uint16_t id) const;
  // Stored tuning, from the board's preferences at start-up.
  void load_tuning(const Tuning::Store &store);
  // A stored tuning value changed: save it.
  void on_tuning_changed(std::function<void(const Tuning &)> &&cb) { this->tuning_cbs_.push_back(std::move(cb)); }

  // --- inputs from the board ---
  RoomTemperature &room() { return this->room_; }
  void set_altitude(float measured);  // the board's own reading; the altitude offset is added
  void set_pressure(float hpa) { this->pressure_hpa_ = hpa; }
  void set_intake_temperature(float celsius) { this->room_.intake(celsius); }

  // The board can use Bluetooth thermometers (capability bit 7, room source 2).
  void set_bluetooth_room(bool on) { this->bluetooth_room_ = on; }
  void set_ha_room(bool on) { this->ha_room_ = on; }  // the build has a Home Assistant room sensor
  void set_wired_room(bool on) { this->wired_room_ = on; }  // the build reads a wired room sensor
  void set_web_room(bool on) { this->web_room_ = on; }  // the build has the HTTP API
  // The HTTP API is on. Off forgets its reading; the choice of the source stays.
  void set_web_api_on(bool on);
  bool web_api_on() const { return this->web_api_on_; }
  // The Home Assistant entity that the room reading comes from: the "Room temperature sensor" text
  // setting in Home Assistant. "" when none is set. ha_entity_valid(): "", or the form
  // domain.object_id of lower-case letters, digits and '_', at most HA_ENTITY_MAX characters.
  static const size_t HA_ENTITY_MAX = 100;
  static bool ha_entity_valid(const char *id, size_t len);
  bool set_ha_entity(const char *id, size_t len);  // false: not valid, nothing changed
  const char *ha_entity() const { return this->ha_entity_; }
  bool ha_connected() const { return this->ha_connected_; }  // as at the last tick
  bool bluetooth_room() const { return this->bluetooth_room_; }
  // A board firmware update runs (board_update.h): the board refuses every start, from any source.
  void set_board_updating(bool on) {
    this->board_updating_ = on;
    this->heater_->set_board_updating(on);
    this->refresh_();
  }
  // The controller asks each check before every start (off -> heat, fan or priming), whatever the
  // source, in the order added. The first refusal stops the start.
  void add_start_check(std::function<Outcome(Source, Mode)> &&check) { this->start_checks_.push_back(std::move(check)); }
  // Fills the status fields the controller does not own, at every refresh.
  void on_refresh(std::function<void(Status &)> &&cb) { this->refresh_cbs_.push_back(std::move(cb)); }
  // The board's automation (frost protection, timers, fuel, alerts), for the protocol; may be null.
  void set_automation(Automation *a) { this->automation_ = a; }
  Automation *automation() const { return this->automation_; }
  // The AUX1/AUX2 wires (aux_io.h), for the protocol; may be null.
  void set_aux(AuxIo *a) { this->aux_ = a; }
  AuxIo *aux() const { return this->aux_; }
  // An event to every listener (apps, the log), as the heater's own.
  void emit_event(Event event, Result result, uint16_t id, const char *text) {
    for (auto &cb : this->event_cbs_)
      cb(event, result, id, text);
  }

  // Call often (every loop is fine). ha_connected: the Home Assistant API has a client.
  void tick(uint32_t now, bool ha_connected);

  // tick() and every request refresh it.
  const Status &status() const { return this->status_; }
  // The thermostat wants the held heat run to restart, and a start check refuses it.
  bool restart_refused() const { return this->thermo_stopped_ && this->restart_refused_; }
  uint32_t now() const { return this->now_; }  // the last tick's time
  void refresh() { this->refresh_(); }

  // Every request and its outcome, for the log: (source, what, outcome). "what" is a log text only:
  // code that needs to know what was asked uses a typed callback (on_stop_asked).
  void on_request(std::function<void(Source, const char *, const Outcome &)> &&cb) {
    this->request_cbs_.push_back(std::move(cb));
  }
  // An accepted request to turn the heater off (set_mode(OFF)), after its log entry: who, and the
  // mode it stops (OFF when it was off already).
  void on_stop_asked(std::function<void(Source, Mode)> &&cb) { this->stop_cbs_.push_back(std::move(cb)); }
  // An accepted request that changes the mode to one other than off (a stop is on_stop_asked): who,
  // the mode before and after. A change of heat mode while the heater heats comes as HEAT to HEAT.
  void on_mode_changed(std::function<void(Source, Mode, Mode, HeatMode)> &&cb) {
    this->mode_cbs_.push_back(std::move(cb));
  }
  // Events from the backend and the failsafe.
  void on_event(std::function<void(Event, Result, uint16_t, const char *)> &&cb) {
    this->event_cbs_.push_back(std::move(cb));
  }

  void on_heater_event(Event event, Result result, uint16_t id, const char *text) override;

 protected:
  Outcome finish_(const char *what, Source source, const Outcome &outcome);
  void refresh_();
  void apply_tuning_();
  void thermostat_step_(uint32_t now);
  void send_trims_();
  Mode user_mode_(const HeaterStatus &hs) const { return this->thermo_stopped_ ? Mode::HEAT : hs.mode; }
  Outcome set_mode_(Mode mode, Source source);
  Outcome start_check_(const HeaterStatus &before, Mode mode, Source source);
  void thermostat_restart_(const HeaterStatus &hs, const char *what);
  void note_(const char *what, const Outcome &o);

  Heater *heater_;
  Status status_;
  RoomTemperature room_;
  float altitude_m_{NAN};
  float pressure_hpa_{NAN};
  uint32_t now_{0};
  uint32_t failsafe_ms_{DEFAULT_FAILSAFE_MS};
  uint16_t boot_id_{0};
  uint16_t run_number_{0};  // heat runs started since boot
  uint32_t run_start_ms_{0};
  // State's run (id, seconds, source) lasts until the heater is off: through the stop and the
  // cooldown, after heat_source_ goes back to NONE. A switch to fan only ends it at once.
  bool run_shown_{false};
  Source run_shown_source_{Source::NONE};
  uint32_t run_stop_ms_{0};  // when the stop was asked (0: the run continues); the run time stops there
  Source run_source_{Source::NONE};   // the session's
  Source heat_source_{Source::NONE};  // the heat run's
  bool start_not_set_up_{false};  // set_start_not_set_up
  int start_slot_{-1};  // the phone key slot asking for the next start (set_start_slot)
  int run_slot_{-1};    // ...and the one that started this run
  bool failsafe_stopped_{false};
  uint32_t ha_lost_ms_{0};  // 0 = not counting

  HeatMode heat_mode_{HeatMode::POWER};
  float target_c_{DEFAULT_TARGET_C};
  uint8_t power_{1};          // the user's power setting, 1..100 %
  Thermostat thermostat_;
  bool thermo_stopped_{false};  // the thermostat has the heater off between cycles: still a heat run
  bool restart_refused_{false};  // the start checks refused the thermostat's restart of the held run
  uint32_t last_thermo_ms_{0};
  int demand_sent_{-1};       // the last power demand handed to the heater in temperature mode
  Tuning tuning_;
  ExchangerParams exchanger_;
  // Host tests build with FLAMEKEEPER_TEST_SET_UP: their controllers start set up, and the setup tests
  // start theirs not set up. A board build never defines it.
#ifdef FLAMEKEEPER_TEST_SET_UP
  bool configured_{true};
#else
  bool configured_{false};
#endif
  bool setup_pending_{false};  // the heater applies SETUP's values now
  uint32_t mcu_hellos_seen_{0};  // the last HELLO of the safety MCU whose checks this controller read
  char mismatch_text_[96]{};   // the last MISMATCH refusal's text (Outcome keeps a pointer)
  char setup_text_[80]{};      // the last SETUP range refusal's text
  char pump_text_[112]{};      // the last PUMP_SIZE_SET range refusal's text
  uint32_t setup_since_ms_{0};
  std::function<void(bool)> configured_cb_;
  void setup_done_(Result r, const char *why);
  // PUMP_SIZE_SET with new rates: the size to set when the heater confirms their apply.
  bool pump_size_pending_{false};
  int32_t pump_size_new_{0};
  uint32_t pump_size_since_ms_{0};
  bool pump_size_ok_{false};  // the last apply's outcome
  void pump_size_done_(Result r);
  bool spec_id_(uint16_t id) const;
  GaugeParams gauge_;
  AltitudeTrim altitude_;
  int altitude_trim_{0};
  int trims_sent_fuel_{0x7FFF}, trims_sent_fan_{0x7FFF};
  int fuel_trim_() const;  // the set fuel trim plus the altitude's, held to +-30 %
  bool bluetooth_room_{false};
  bool ha_room_{false};
  bool wired_room_{false};
  bool web_room_{false};
  bool web_api_on_{false};
  bool ha_connected_{false};
  char ha_entity_[HA_ENTITY_MAX + 1]{};
  bool board_updating_{false};
  std::vector<std::function<Outcome(Source, Mode)>> start_checks_;
  std::vector<std::function<void(Status &)>> refresh_cbs_;
  Automation *automation_{nullptr};
  AuxIo *aux_{nullptr};
  std::vector<std::function<void(const Tuning &)>> tuning_cbs_;
  std::vector<std::function<void(Source, const char *, const Outcome &)>> request_cbs_;
  std::vector<std::function<void(Source, Mode)>> stop_cbs_;
  std::vector<std::function<void(Source, Mode, Mode, HeatMode)>> mode_cbs_;
  std::vector<std::function<void(Event, Result, uint16_t, const char *)>> event_cbs_;
};

const char *source_name(Source s);
// Home Assistant's "Safety chip firmware" (the safety MCU's name and version, "Unknown" before it
// answered) and "Safety chip update status" ("Not available" without an image to install).
const char *heater_firmware_text(const Heater &h);
// The fuel the pump delivers now, L/h: its frequency x the pump size set (0 idle, NAN with no reply).
float fuel_rate_l_h(const Status &s, const Tuning &t);
const char *firmware_update_status(const Status &s, const Heater &h);

}  // namespace flamekeeper
}  // namespace esphome
