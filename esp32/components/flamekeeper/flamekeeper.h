// The Flamekeeper hub. It owns the Controller for the configured heater backend and ticks it
// (failsafe, room temperature). It logs each request and publishes the shared Home Assistant entities.
// Each entity here is the same on all board profiles, and no entity knows the backend.
#pragma once

#include <memory>
#include <vector>

#include "automation.h"
#include "aux_io.h"
#include "board_services.h"
#include "controller.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/core/preferences.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_CLIMATE
#include "esphome/components/climate/climate.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_SELECT
#include "esphome/components/select/select.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_TEXT
#include "esphome/components/text/text.h"
#endif
#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif
#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

namespace esphome {
namespace flamekeeper {

class FlamekeeperHub;

// An object that shows part of the status. The hub's loop calls it with the current status.
class StatusView {
 public:
  virtual ~StatusView() = default;
  virtual void show(const Status &s) = 0;
};

enum class SensorKey : uint8_t {
  ROOM_TEMPERATURE,
  HEAT_EXCHANGER_TEMPERATURE,
  SUPPLY_VOLTAGE,
  FAN_SPEED,
  PUMP_FREQUENCY,
  GLOW_PLUG_POWER,
  GLOW_PLUG_TARGET_POWER,
  GLOW_PLUG_VOLTAGE,
  FAN_VOLTAGE,
  GLOW_PLUG_CURRENT,
  POWER_DEMAND,
  ALTITUDE,
  PRIMING_TIME_LEFT,
  CO,
  SETTINGS_PENDING,
  FIRMWARE_UPDATE_PROGRESS,
  FUEL_LEFT,
  FUEL_USED,      // lifetime, L
  RUN_FUEL_USED,  // this run (between runs: the last run), L
  FUEL_RATE,      // L/h at this time: the pump's frequency x the pump size (0 idle)
  BURNER_HOURS,   // lifetime, the board's own count
  GLOW_PLUG_HOURS,
  CARBON_BUILDUP,  // % of the burn-off alert level
  // The heater's fault log (on the safety MCU).
  HEATER_FAULT_LOG_ENTRIES,
  AUX1_VOLTAGE,  // unknown unless the wire is an input
  AUX2_VOLTAGE,
  BOARD_TEMPERATURE,  // the board thermistor (safety MCU)
  FAN_CURRENT,
  PUMP_CURRENT,
  TARGET_POWER,      // %, unknown with none (off, priming)
  POWER_FROM_THERMOSTAT,  // what the thermostat's power is made of (PowerParts), unknown without parts
  POWER_FROM_BOOST,
};

enum class TextKey : uint8_t {
  RUN_STATE,
  CONTROLLER_STATUS,
  ERROR,
  HEATER_FIRMWARE,
  SETTINGS_STATUS,
  FIRMWARE_UPDATE_STATUS,
  RUN_STARTED_BY,
  ALERTS,
  RELAY,
  FAULT_REASON,  // the cause in addition to the fault: the safety MCU's reason (heater.h, Reason)
  CO_SENSOR,     // the CO sensor's state (not fitted, warming up, OK, alarm, sensor fault, too cold)
  // The newest entry of the heater's fault log (on the safety MCU), in words.
  LAST_HEATER_FAULT,
  SETUP,  // set up, or what a run needs first
  AUX1,   // the wire's function and its state in words
  AUX2,
  POWER_REASON,  // why the heater runs at its power
};

// The pins of the AUX wires, from the board's YAML (`aux:`). For each wire: its switch, its voltage
// (a sensor in volts at the wire) and its read-back if it has one (high while the wire is not at ground).
class AuxWires : public AuxHardware {
 public:
  void add(GPIOPin *out, sensor::Sensor *sense, GPIOPin *contact) {
    if (this->n_ >= AuxIo::WIRES)
      return;
    this->out_[this->n_] = out;
    this->sense_[this->n_] = sense;
    this->contact_[this->n_] = contact;
    this->n_++;
  }
  void setup() {
    for (size_t i = 0; i < this->n_; i++) {
      this->out_[i]->setup();
      this->out_[i]->digital_write(false);
      if (this->contact_[i] != nullptr)
        this->contact_[i]->setup();
    }
  }
  size_t wires() const override { return this->n_; }
  float volts(size_t i) const override {
    return this->sense_[i] != nullptr && this->sense_[i]->has_state() ? this->sense_[i]->state : NAN;
  }
  bool has_contact(size_t i) const override { return this->contact_[i] != nullptr; }
  bool contact_low(size_t i) const override { return this->contact_[i] != nullptr && !this->contact_[i]->digital_read(); }
  void drive(size_t i, bool on) override { this->out_[i]->digital_write(on); }

 protected:
  size_t n_{0};
  GPIOPin *out_[AuxIo::WIRES]{};
  sensor::Sensor *sense_[AuxIo::WIRES]{};
  GPIOPin *contact_[AuxIo::WIRES]{};
};

class FlamekeeperHub : public Component {
 public:
  void set_heater(Heater *heater) {
    this->controller_.reset(new Controller(heater));
    this->board_.reset(new BoardServices(this->controller_.get()));
    this->automation_.reset(new Automation(*this->controller_));
    this->aux_.reset(new AuxIo(*this->controller_, this->automation_.get()));
    this->controller_->set_bluetooth_room(this->bluetooth_room_);
  }
  // Bluetooth thermometers (flamekeeper_thermo): capability bit 7. This call can come before set_heater
  // (the order of code generation is not fixed). Thus the hub keeps it until the controller exists.
  void enable_bluetooth_room() {
    this->bluetooth_room_ = true;
    if (this->controller_)
      this->controller_->set_bluetooth_room(true);
  }
  // Frost protection, timers, fuel meters and tank, alerts, the clock, maintenance.
  Automation &automation() { return *this->automation_; }
  // The AUX wires: their records always (the app's page), the pins only if the YAML gives them.
  AuxIo &aux() { return *this->aux_; }
  void add_aux_wire(GPIOPin *out, sensor::Sensor *sense, GPIOPin *contact) { this->aux_wires_.add(out, sense, contact); }
#ifdef USE_TIME
  // A time source (Home Assistant or other): sets the board's clock while it has a valid time.
  void set_time(time::RealTimeClock *rtc) { this->rtc_ = rtc; }        // Home Assistant's time
  void set_ntp_time(time::RealTimeClock *rtc) { this->ntp_ = rtc; }    // NTP
#endif
  Controller &controller() { return *this->controller_; }
  // The board's own settings (PIN, Wi-Fi, Home Assistant, Wi-Fi keys) for both transports.
  BoardServices &board() { return *this->board_; }
  const Status &status() const { return this->controller_->status(); }

  void set_failsafe_timeout(uint32_t ms) { this->failsafe_ms_ = ms; }
  // The board's own configuration sets its heater as set up (no SETUP needed). A factory reset keeps it.
  // The heater parameters with its pump and fan ranges (GAUGE_MARKS), from the YAML.
  void set_gauge_params(uint16_t pump_min, uint16_t pump_max, uint16_t pump_limit, uint16_t fan_min,
                        uint16_t fan_max, uint16_t fan_limit, uint16_t fan_only_min, uint16_t fan_only_max,
                        uint16_t pump_prime) {
    this->gauge_ = Controller::GaugeParams{pump_min, pump_max,  pump_limit,   fan_min,   fan_max,
                                           fan_limit, fan_only_min, fan_only_max, pump_prime};
  }
  // The heater parameters with its heat exchanger thresholds (EXCHANGER_MARKS), from the YAML.
  void set_exchanger_params(uint16_t cooldown_end, uint16_t glow_off, uint16_t derate, uint16_t stop,
                            bool hardware_cutout) {
    this->exchanger_ = Controller::ExchangerParams{cooldown_end, glow_off, derate, stop, hardware_cutout};
  }
  // The Home Assistant room sensor ("Room temperature sensor" in Home Assistant). The YAML gives the
  // entity until one is set in Home Assistant. set_room_entity(): false when the id is not valid.
  void set_room_entity_default(const char *id) { this->room_entity_default_ = id; }
  // Home Assistant's text and HA_ROOM_SET both set it here; the text shows the entity in use.
  bool set_room_entity(const std::string &id);
#ifdef USE_TEXT
  void set_room_text(text::Text *t) { this->room_text_ = t; }
#endif
#ifdef USE_SENSOR
  void set_altitude_sensor(sensor::Sensor *s);
  void set_pressure_sensor(sensor::Sensor *s);
  void set_intake_sensor(sensor::Sensor *s);
  void add_sensor(SensorKey key, sensor::Sensor *s) { this->sensors_.push_back({key, s, NAN, 0}); }
#endif
#ifdef USE_TEXT_SENSOR
  void add_text_sensor(TextKey key, text_sensor::TextSensor *s) { this->texts_.push_back({key, s}); }
#endif
  void add_view(StatusView *view) { this->views_.push_back(view); }

  void setup() override;
  void loop() override;
  void dump_config() override;
  // After the backend (DATA), before the entities that restore their state through the hub.
  float get_setup_priority() const override { return setup_priority::DATA - 0.5f; }

 protected:
  bool ha_connected_() const;
  void subscribe_room_entity_();
  void publish_(uint32_t now, bool force);

  std::unique_ptr<Controller> controller_;
  std::unique_ptr<BoardServices> board_;
  std::unique_ptr<Automation> automation_;
  std::unique_ptr<AuxIo> aux_;
  AuxWires aux_wires_;
  ESPPreferenceObject aux_pref_;
  bool bluetooth_room_{false};
  ESPPreferenceObject tuning_pref_;
  ESPPreferenceObject setup_pref_;
  static const uint32_t SETUP_KEY = 0x464B5355UL;   // "FKSU"
  static const uint32_t SETUP_DONE = 0x53455431UL;  // "SET1"
  ESPPreferenceObject maintenance_pref_;
  ESPPreferenceObject log_pref_;
  ESPPreferenceObject automation_pref_;
  ESPPreferenceObject meter_pref_;
  ESPPreferenceObject start_at_pref_;
  ESPPreferenceObject snapshot_pref_[Automation::SNAPSHOTS];
  ESPPreferenceObject time_pref_;       // the last trusted time, saved every 10 minutes (kept through a power cut)
  ESPPreferenceObject zone_name_pref_;  // the zone's IANA name (TIME_ZONE_SET)
  ESPPreferenceObject room_entity_pref_;  // the Home Assistant room sensor
  struct RoomEntity {
    char id[Controller::HA_ENTITY_MAX + 1];
  };
  const char *room_entity_default_{""};
  // The entity that Home Assistant is asked for. The API keeps a pointer to it: it holds the last
  // entity set (also after the setting is cleared, when the readings are ignored).
  char room_subscribed_[Controller::HA_ENTITY_MAX + 1]{};
  bool room_subscription_{false};
#ifdef USE_TEXT
  text::Text *room_text_{nullptr};
#endif
  struct ZoneName {
    char name[Automation::ZONE_NAME_MAX + 1];
  };
  uint32_t app_clock_ms_{0};
  std::string alerts_text_;
  char reason_text_[128]{};
  char heater_log_text_[200]{};  // TextKey::LAST_HEATER_FAULT
#ifdef USE_TIME
  time::RealTimeClock *rtc_{nullptr};
  time::RealTimeClock *ntp_{nullptr};
  void time_synced_(time::RealTimeClock *rtc, ClockSource source);
#endif
  uint32_t failsafe_ms_{0};  // set from the YAML option (__init__.py holds the default)
  Controller::ExchangerParams exchanger_;
  Controller::GaugeParams gauge_;
  uint32_t last_publish_ms_{0};
  uint32_t co_check_logged_{0};  // the CO heater check try last logged
  bool co_recover_logged_{false};  // ...and its reading 30 s after (co_check_recover)
  void log_co_check_();
  uint32_t last_force_ms_{0};
  std::vector<StatusView *> views_;
#ifdef USE_SENSOR
  struct SensorSlot {
    SensorKey key;
    sensor::Sensor *sensor;
    float last;
    uint32_t last_ms;
  };
  std::vector<SensorSlot> sensors_;
#endif
#ifdef USE_TEXT_SENSOR
  struct TextSlot {
    TextKey key;
    text_sensor::TextSensor *sensor;
  };
  std::vector<TextSlot> texts_;
#endif
};

// ---------------------------------------------------------------- entities
// Each change through an entity is a Home Assistant request. A value restored at boot is a request of
// the board.

#ifdef USE_CLIMATE
class FlamekeeperClimate : public climate::Climate, public Component, public StatusView {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }
  void show(const Status &s) override;

 protected:
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;
  FlamekeeperHub *hub_{nullptr};
  bool published_once_{false};
};
#endif

#ifdef USE_SWITCH
// A parameter of the heater or of the board, as a switch (on/off parameters: 1 / 0). Not restored:
// the switch shows the heater's value (or the stored tuning) as it is.
class ParamSwitch : public switch_::Switch, public Component, public StatusView {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_param(uint16_t id) { this->id_ = id; }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }
  void show(const Status &s) override;

 protected:
  void write_state(bool state) override;
  FlamekeeperHub *hub_{nullptr};
  uint16_t id_{0};
  int8_t shown_{-1};
};
#endif

#ifdef USE_SWITCH
// "AUX1 switch", "AUX2 switch": the wire's output with the switch function (20). Other functions refuse.
class AuxSwitch : public switch_::Switch, public Component, public StatusView {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_wire(uint8_t wire) { this->wire_ = wire; }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }
  void show(const Status &s) override;

 protected:
  void write_state(bool state) override;
  FlamekeeperHub *hub_{nullptr};
  uint8_t wire_{0};
};
#endif

#ifdef USE_SELECT
enum class SelectKind : uint8_t { HEAT_MODE, ROOM_SOURCE };
class FlamekeeperSelect : public select::Select, public Component, public StatusView {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_kind(SelectKind kind) { this->kind_ = kind; }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }
  void show(const Status &s) override;

 protected:
  void control(size_t index) override;
  void apply_(size_t index, Source source);
  size_t index_(const Status &s) const;
  void keep_(const Status &s);
  size_t base_() const { return this->kind_ == SelectKind::ROOM_SOURCE ? 1 : 0; }  // option 0's code
  FlamekeeperHub *hub_{nullptr};
  SelectKind kind_{SelectKind::HEAT_MODE};
  ESPPreferenceObject pref_;
  uint8_t kept_code_{0xFF};  // as last saved (0xFF: none)
};
#endif

#ifdef USE_TEXT
// "Heater name": the name that the apps show, and the board's Bluetooth name (SET_NAME). An empty
// name sets the board's default.
class NameText : public text::Text, public Component, public StatusView {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }
  void show(const Status &s) override;

 protected:
  void control(const std::string &value) override;
  FlamekeeperHub *hub_{nullptr};
};
#endif

#ifdef USE_TEXT
// "Room temperature sensor": the Home Assistant entity that the room reading comes from.
class RoomEntityText : public text::Text, public Component {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }

 protected:
  void control(const std::string &value) override;
  FlamekeeperHub *hub_{nullptr};
};
#endif

#ifdef USE_NUMBER
// "Power" 1-100 % (1 the low end of the heater's range): the fixed power demand, and the fan speed in fan-only mode.
class PowerNumber : public number::Number, public Component, public StatusView {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }
  void show(const Status &s) override;

 protected:
  void control(float value) override;
  FlamekeeperHub *hub_{nullptr};
  ESPPreferenceObject pref_;
};
#endif

#ifdef USE_NUMBER
// A parameter of the heater (through the link) or of the board, as a number: shown = raw / multiply.
// The board stages heater parameters until Apply / Save. Board settings apply at once.
class ParamNumber : public number::Number, public Component, public StatusView {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_param(uint16_t id, float multiply) {
    this->id_ = id;
    this->multiply_ = multiply;
  }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }
  void show(const Status &s) override;

 protected:
  void control(float value) override;
  FlamekeeperHub *hub_{nullptr};
  uint16_t id_{0};
  float multiply_{1.0f};
  bool shown_once_{false};
};
#endif

#ifdef USE_BUTTON
enum class ButtonKind : uint8_t {
  PRIME,
  STOP_PRIME,
  SAVE_SETTINGS,
  DISCARD_SETTINGS,
  FIRMWARE_UPDATE,
  RESET_FAULT,
  TANK_FILLED,
  REARM_AUTOMATIC,
  CLEAR_ALERTS,
  CARBON_RESET,
  GLOW_NEW_PLUG,
  // Empties the heater's fault log (on the safety MCU).
  CLEAR_HEATER_FAULT_LOG,
};
class FlamekeeperButton : public button::Button, public Component {
 public:
  void set_hub(FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_kind(ButtonKind kind) { this->kind_ = kind; }

 protected:
  void press_action() override;
  FlamekeeperHub *hub_{nullptr};
  ButtonKind kind_{ButtonKind::PRIME};
};
#endif

}  // namespace flamekeeper
}  // namespace esphome
