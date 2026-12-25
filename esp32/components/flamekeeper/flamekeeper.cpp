#include "flamekeeper.h"
#include "ble_protocol.h"
#include "heater_log.h"
#include "kept_memory.h"
#include "settings_sync.h"

#include <esp_random.h>
#include <esp_system.h>
#include <sys/time.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include <esp_attr.h>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#ifdef USE_NETWORK
#include "esphome/components/network/util.h"
#endif
#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif

namespace esphome {
namespace flamekeeper {

// Whether the system clock is trusted. Kept through a restart (RTC memory), not through a power cut.
namespace {
struct ClockKeep {
  uint32_t magic, trusted, source, check;
};
const uint32_t CLOCK_KEEP_MAGIC = 0x434B3031;  // "CK01"
static_assert(sizeof(ClockKeep) <= sizeof(kept::Block::clock), "the clock keep outgrew its kept room");
// In the board's single kept block (kept_memory.h).
ClockKeep &clock_keep() { return *reinterpret_cast<ClockKeep *>(kept::block().clock); }
void clock_keep_set(bool trusted, ClockSource source) {
  ClockKeep &k = clock_keep();
  k.magic = CLOCK_KEEP_MAGIC;
  k.trusted = trusted ? 1 : 0;
  k.source = uint32_t(source);
  k.check = CLOCK_KEEP_MAGIC ^ k.trusted ^ k.source ^ 0x5A5A5A5A;
}
void clock_keep_get(bool *trusted, ClockSource *source) {
  const ClockKeep &k = clock_keep();
  if (k.magic != CLOCK_KEEP_MAGIC || k.trusted > 1 || k.source > 4 ||
      k.check != (CLOCK_KEEP_MAGIC ^ k.trusted ^ k.source ^ 0x5A5A5A5A))
    return;
  *trusted = k.trusted != 0;
  *source = ClockSource(k.source);
}
}  // namespace

static const char *const TAG = "flamekeeper";
static const uint32_t PUBLISH_MS = 500;
static const uint32_t REPUBLISH_MS = 60000;

// ---------------------------------------------------------------- hub

#ifdef USE_SENSOR
void FlamekeeperHub::set_altitude_sensor(sensor::Sensor *s) {
  s->add_on_state_callback([this](float v) { this->controller_->set_altitude(v); });
}

void FlamekeeperHub::set_pressure_sensor(sensor::Sensor *s) {
  s->add_on_state_callback([this](float v) { this->controller_->set_pressure(v); });
}
void FlamekeeperHub::set_intake_sensor(sensor::Sensor *s) {
  s->add_on_state_callback([this](float v) { this->controller_->set_intake_temperature(v); });
}
#endif

#ifdef USE_TIME
void FlamekeeperHub::time_synced_(time::RealTimeClock *rtc, ClockSource source) {
  ESPTime t = rtc->now();
  if (!t.is_valid())
    return;
#ifdef USE_NETWORK
  // The SNTP platform also reports a sync when the system time it finds is valid: the time the board
  // kept over a restart. With no network that is not NTP, and it must not take NTP's rank.
  if (source == ClockSource::NTP && !network::is_connected())
    return;
#endif
  Automation &a = *this->automation_;
  const uint32_t now = millis();
  a.set_clock(uint32_t(t.timestamp), source, now);
  // The platform sets the system clock itself. A source with a lower rank than the last source does
  // not change the board's clock. Thus the system clock is set to the board's clock again.
  const uint32_t utc = a.utc(now);
  if (utc != 0 && utc != uint32_t(t.timestamp)) {
    struct timeval tv {};
    tv.tv_sec = time_t(utc);
    settimeofday(&tv, nullptr);
  }
}
#endif

void FlamekeeperHub::setup() {
  // First: it decides whether the Home Assistant API starts (the API sets up later).
  this->board_->setup();
  Controller &c = *this->controller_;
  // The board's settings (tuning.h): one record of (id, value) pairs.
  this->tuning_pref_ = global_preferences->make_preference<Tuning::Store>(Tuning::STORE_KEY);
  {
    auto *stored = new Tuning::Store();  // 400 bytes: not on the loop task's stack
    if (this->tuning_pref_.load(stored))
      c.load_tuning(*stored);
    delete stored;
  }
  c.on_tuning_changed([this](const Tuning &t) {
    auto *st = new Tuning::Store();
    t.save(*st);
    this->tuning_pref_.save(st);
    delete st;
  });
  // Set up (SETUP), kept until a factory reset.
  this->setup_pref_ = global_preferences->make_preference<uint32_t>(SETUP_KEY);
  {
    uint32_t stored = 0;
    c.load_configured(this->setup_pref_.load(&stored) && stored == SETUP_DONE);
  }
  c.on_configured_changed([this](bool on) {
    uint32_t v = on ? SETUP_DONE : 0;
    this->setup_pref_.save(&v);
    settings::write();
  });

  // Automation: timers, the disarmed state, the chosen thermometer, the time zone; the fuel meters.
  Automation &a = *this->automation_;
  this->automation_pref_ = global_preferences->make_preference<Automation::Saved>(Automation::SAVED_CHECK);
  this->meter_pref_ = global_preferences->make_preference<FuelMeter::Saved>(FuelMeter::SAVED_CHECK);
  this->maintenance_pref_ =
      global_preferences->make_preference<Automation::Maintenance>(Automation::MAINTENANCE_CHECK);
  this->log_pref_ = global_preferences->make_preference<EventLog::Saved>(EventLog::SAVED_CHECK);
  this->start_at_pref_ = global_preferences->make_preference<Automation::StartAt>(Automation::START_AT_CHECK);
  {
    auto *saved = new Automation::Saved();  // too large for the loop task's stack with the meters
    if (this->automation_pref_.load(saved))
      a.load(*saved);
    delete saved;
    auto *meter = new FuelMeter::Saved();
    if (this->meter_pref_.load(meter))
      a.load_meter(*meter);
    delete meter;
    Automation::Maintenance maint;
    if (this->maintenance_pref_.load(&maint))
      a.load_maintenance(maint);
    auto *log = new EventLog::Saved();
    if (this->log_pref_.load(log))
      a.load_log(*log);
    delete log;
    Automation::StartAt start;
    if (this->start_at_pref_.load(&start))
      a.load_start_at(start);
    const Automation::StartAt kept = a.start_at_get();
    if (kept.utc != 0)
      ESP_LOGI(TAG, "Start at kept: %u UTC, %u min, mode %u", unsigned(kept.utc), kept.run.minutes, kept.run.mode);
  }
  a.on_maintenance_save([this](const Automation::Maintenance &m) { this->maintenance_pref_.save(&m); });
  a.on_log_save([this](const EventLog::Saved &l) { this->log_pref_.save(&l); });
  a.on_save([this](const Automation::Saved &s) { this->automation_pref_.save(&s); });
  a.on_meter_save([this](const FuelMeter::Saved &s) { this->meter_pref_.save(&s); });
  a.on_start_at_save([this](const Automation::StartAt &s) {
    if (s.utc != 0)
      ESP_LOGI(TAG, "Start at set: %u UTC, %u min, mode %u", unsigned(s.utc), s.run.minutes, s.run.mode);
    else
      ESP_LOGI(TAG, "Start at cleared");
    this->start_at_pref_.save(&s);
  });
  // The AUX wires: the records (kept on all boards, the app's page shows them), then the pins.
  this->aux_pref_ = global_preferences->make_preference<AuxIo::Saved>(AuxIo::SAVED_CHECK);
  {
    AuxIo::Saved saved;
    if (this->aux_pref_.load(&saved))
      this->aux_->load(saved);
    this->aux_->on_save([this](const AuxIo::Saved &s) { this->aux_pref_.save(&s); });
    this->aux_wires_.setup();
    this->aux_->set_hardware(&this->aux_wires_);
  }
  // Snapshots: one flash slot each, written (and synced) only for a logged alert or fault.
  for (size_t i = 0; i < Automation::SNAPSHOTS; i++)
    this->snapshot_pref_[i] =
        global_preferences->make_preference<Automation::Snapshot>(Automation::SNAPSHOT_CHECK + uint32_t(i));
  a.use_snapshots([this](size_t i, Automation::Snapshot &s) { return this->snapshot_pref_[i].load(&s); },
                  [this](size_t i, const Automation::Snapshot &s) {
                    Automation::Snapshot copy = s;
                    this->snapshot_pref_[i].save(&copy);
                    settings::write();
                  });
  // The clock (PROTOCOL.md, Clock). The system clock continues to count through a restart, but not
  // through a power cut. Its trust flag is in memory that a restart keeps. After a power cut, the
  // board uses the time saved every 10 minutes as an estimate.
  this->time_pref_ = global_preferences->make_preference<uint32_t>(fnv1_hash("flamekeeper_last_time"), true);
  this->zone_name_pref_ = global_preferences->make_preference<ZoneName>(fnv1_hash("flamekeeper_zone_name"), true);
  {
    ZoneName zn{};
    if (this->zone_name_pref_.load(&zn)) {
      zn.name[Automation::ZONE_NAME_MAX] = '\0';
      a.load_zone_name(zn.name);
    }
  }
  // The Home Assistant room sensor: the one set in Home Assistant, else the YAML's.
#ifdef USE_API
  c.set_ha_room(true);
  // HA_ROOM_SET from an app: the same path as the "Room temperature sensor" text.
  this->board_->on_ha_room_entity([this](const char *id, size_t len) { return this->set_room_entity(std::string(id, len)); });
#endif
  this->room_entity_pref_ = global_preferences->make_preference<RoomEntity>(fnv1_hash("flamekeeper_room_entity"), true);
  {
    RoomEntity stored{};
    const char *id = this->room_entity_default_;
    if (this->room_entity_pref_.load(&stored)) {
      stored.id[Controller::HA_ENTITY_MAX] = '\0';
      id = stored.id;
    }
    if (c.set_ha_entity(id, std::strlen(id)) && id[0] != '\0') {
      std::strcpy(this->room_subscribed_, id);
      this->subscribe_room_entity_();
    }
  }
  a.on_zone_name_save([this](const std::string &name) {
    ZoneName zn{};
    std::strncpy(zn.name, name.c_str(), Automation::ZONE_NAME_MAX);
    this->zone_name_pref_.save(&zn);
  });
  a.on_time_save([this](uint32_t utc) { this->time_pref_.save(&utc); });
  a.on_clock_set([](uint32_t utc, bool trusted, ClockSource source) {
    ESP_LOGI(TAG, "Clock set: %u UTC, source %u%s", unsigned(utc), unsigned(source), trusted ? "" : ", an estimate");
    struct timeval tv {};
    tv.tv_sec = time_t(utc);
    settimeofday(&tv, nullptr);
    clock_keep_set(trusted, source);
  });
  {
    const time_t sys = ::time(nullptr);
    bool trusted = true;  // no flag: then only a real source set the clock
    ClockSource source = a.clock_source() == ClockSource::NONE ? ClockSource::APP : a.clock_source();
    clock_keep_get(&trusted, &source);
    uint32_t saved = 0;
    if (sys > time_t(Automation::EARLIEST_UTC))
      a.restore_clock(uint32_t(sys), millis(), trusted, source);
    else if (this->time_pref_.load(&saved) && saved > Automation::EARLIEST_UTC)
      a.restore_estimated(saved, millis());
  }
#ifdef USE_TIME
  // The time from Home Assistant and from NTP at each sync (ranked in Automation::set_clock).
  if (this->rtc_ != nullptr)
    this->rtc_->add_on_time_sync_callback([this]() { this->time_synced_(this->rtc_, ClockSource::HOME_ASSISTANT); });
  if (this->ntp_ != nullptr)
    this->ntp_->add_on_time_sync_callback([this]() { this->time_synced_(this->ntp_, ClockSource::NTP); });
#endif
  a.log_board_started(uint16_t(esp_reset_reason()));
  c.set_failsafe_timeout(this->failsafe_ms_);
  c.set_exchanger_params(this->exchanger_);
  c.set_gauge_params(this->gauge_);
  c.set_boot_id(uint16_t(esp_random()));
  c.on_request([](Source source, const char *what, const Outcome &o) {
    if (o.result == Result::OK)
      ESP_LOGI(TAG, "%s: %s", source_name(source), what);
    else if (o.result == Result::STORED)
      ESP_LOGI(TAG, "%s: %s (stored: %s)", source_name(source), what, o.reason);
    else
      ESP_LOGW(TAG, "%s: %s refused: %s", source_name(source), what, o.reason);
  });
  c.on_event([](Event e, Result r, uint16_t id, const char *text) {
    if (e == Event::FAILSAFE_STOP)
      ESP_LOGW(TAG, "Failsafe stop: %s", text);
    else if (e == Event::ALERT)
      ESP_LOGW(TAG, "Alert: %s", text);
    else if (e == Event::START_REFUSED)
      ESP_LOGW(TAG, "Start refused: %s", text);
    else if (e != Event::PARAM_CHANGED)
      ESP_LOGI(TAG, "Parameters: %s (%s)", text, r == Result::OK ? "ok" : "failed");
    (void) id;
  });
  c.tick(millis(), this->ha_connected_());
}

void FlamekeeperHub::dump_config() {
  ESP_LOGCONFIG(TAG, "Flamekeeper hub");
  if (this->failsafe_ms_ == 0)
    ESP_LOGCONFIG(TAG, "  Home Assistant failsafe: off");
  else
    ESP_LOGCONFIG(TAG, "  Home Assistant failsafe: %u s, for runs started from Home Assistant",
                  (unsigned) (this->failsafe_ms_ / 1000));
  ESP_LOGCONFIG(TAG, "  Heater capabilities: 0x%02X", (unsigned) this->status().capabilities);
  this->board_->dump_config();
}

bool FlamekeeperHub::set_room_entity(const std::string &id) {
  Controller &c = *this->controller_;
  if (!c.set_ha_entity(id.data(), id.size())) {
    ESP_LOGW(TAG, "Room temperature sensor refused: an entity id such as sensor.bedroom_temperature");
#ifdef USE_TEXT
    if (this->room_text_ != nullptr)
      this->room_text_->publish_state(c.ha_entity());
#endif
    return false;
  }
#ifdef USE_TEXT
  if (this->room_text_ != nullptr)
    this->room_text_->publish_state(c.ha_entity());
#endif
  RoomEntity stored{};
  std::memcpy(stored.id, c.ha_entity(), std::strlen(c.ha_entity()));
  this->room_entity_pref_.save(&stored);
  ESP_LOGI(TAG, "Room temperature sensor: %s", id.empty() ? "none" : c.ha_entity());
  if (!id.empty() && std::strcmp(this->room_subscribed_, c.ha_entity()) != 0) {
    std::strcpy(this->room_subscribed_, c.ha_entity());
    this->subscribe_room_entity_();
#ifdef USE_API
    // Home Assistant learns the entities to send when it connects: it connects again at once.
    if (api::global_api_server != nullptr)
      for (auto &client : api::global_api_server->active_clients())
        client->on_fatal_error();
#endif
  }
  return true;
}

void FlamekeeperHub::subscribe_room_entity_() {
#ifdef USE_API
  if (this->room_subscription_ || this->room_subscribed_[0] == '\0' || api::global_api_server == nullptr)
    return;
  this->room_subscription_ = true;
  api::global_api_server->subscribe_home_assistant_state(this->room_subscribed_, nullptr, [this](StringRef state) {
    Controller &c = *this->controller_;
    if (c.ha_entity()[0] == '\0' || std::strcmp(c.ha_entity(), this->room_subscribed_) != 0)
      return;  // the setting was cleared, or changed and not sent again yet
    char *end = nullptr;
    const float v = std::strtof(state.c_str(), &end);
    c.room().home_assistant(end != state.c_str() && *end == '\0' && std::isfinite(v) ? v : NAN);
  });
#endif
}

bool FlamekeeperHub::ha_connected_() const {
#ifdef USE_API
  // A log viewer has no state subscription: it is not Home Assistant.
  return api::global_api_server != nullptr && api::global_api_server->is_connected_with_state_subscription();
#else
  return false;
#endif
}

// "Run started by": who started a heat run; for a session with no heat (a check up, fan only,
// priming), its mode.
static const char *run_started_by(const Status &s) {
  if (s.heat_source != Source::NONE)
    return source_name(s.heat_source);
  if (s.run_source == Source::NONE)
    return "Not running";
  switch (s.mode) {
    case Mode::CHECKUP: return "Check up";
    case Mode::FAN: return "Fan only";
    case Mode::PRIME: return "Priming";
    default: return source_name(s.run_source);
  }
}

// CO-4: one line for each heater check try that ends, for the bench figures (cold and warm).
void FlamekeeperHub::log_co_check_() {
  const Status &s = this->status();
  const uint32_t key = uint32_t(s.co_check_try) << 24 ^ uint32_t(s.co_check_before) << 12 ^ s.co_check_after;
  if (s.co_check_try == 0)
    return;
  if (key != this->co_check_logged_) {
    this->co_check_logged_ = key;
    this->co_recover_logged_ = false;
    const int fall = s.co_check_before == 0 ? 0 : 100 - int(100u * s.co_check_after / s.co_check_before);
    ESP_LOGI(TAG, "CO heater check try %u %s: ADC %u to %u (fall %d %%), board %.1f C", s.co_check_try,
             s.co_check_passed ? "passed" : "failed", s.co_check_before, s.co_check_after, fall, s.co_check_board_c);
  }
  // The second line: the reading 30 s after the sensor heater came back on, once the MCU has it.
  if (!this->co_recover_logged_ && s.co_check_recover != 0xFFFF) {
    this->co_recover_logged_ = true;
    ESP_LOGI(TAG, "CO heater check try %u: ADC %u 30 s after the heater came back on", s.co_check_try,
             s.co_check_recover);
  }
}

void FlamekeeperHub::loop() {
  uint32_t now = millis();
  this->controller_->tick(now, this->ha_connected_());
  this->automation_->tick(now);
  this->aux_->tick(now);
  this->board_->loop(now);
  this->log_co_check_();
  if (now - this->last_publish_ms_ < PUBLISH_MS)
    return;
  this->last_publish_ms_ = now;
  bool force = now - this->last_force_ms_ >= REPUBLISH_MS;
  if (force)
    this->last_force_ms_ = now;
  this->publish_(now, force);
}

void FlamekeeperHub::publish_(uint32_t now, bool force) {
  const Status &s = this->status();
  for (StatusView *v : this->views_)
    v->show(s);
#ifdef USE_SENSOR
  for (SensorSlot &slot : this->sensors_) {
    float v = NAN;
    switch (slot.key) {
      case SensorKey::ROOM_TEMPERATURE: v = s.room_c; break;
      case SensorKey::HEAT_EXCHANGER_TEMPERATURE: v = s.heat_exchanger_c; break;
      case SensorKey::SUPPLY_VOLTAGE: v = s.supply_v; break;
      case SensorKey::FAN_SPEED: v = s.fan_rpm; break;
      case SensorKey::PUMP_FREQUENCY: v = s.pump_hz; break;
      case SensorKey::GLOW_PLUG_POWER: v = s.glow_w; break;
      case SensorKey::GLOW_PLUG_TARGET_POWER: v = s.glow_target_w; break;
      case SensorKey::GLOW_PLUG_VOLTAGE: v = s.glow_v; break;
      case SensorKey::FAN_VOLTAGE: v = s.fan_v; break;
      case SensorKey::GLOW_PLUG_CURRENT: v = s.glow_a; break;
      case SensorKey::FAN_CURRENT: v = s.fan_a; break;
      case SensorKey::PUMP_CURRENT: v = s.pump_a; break;
      case SensorKey::BOARD_TEMPERATURE: v = s.board_temp_c; break;
      case SensorKey::POWER_DEMAND: v = s.power_pct; break;
      case SensorKey::TARGET_POWER: v = s.target_pct == 0 ? NAN : float(s.target_pct); break;
      case SensorKey::POWER_FROM_THERMOSTAT: v = s.power_parts.add_up() ? float(s.power_parts.room) : NAN; break;
      case SensorKey::POWER_FROM_BOOST: v = s.power_parts.add_up() ? float(s.power_parts.boost) : NAN; break;
      case SensorKey::ALTITUDE: v = s.altitude_m; break;
      case SensorKey::PRIMING_TIME_LEFT: v = s.prime_left_s; break;
      case SensorKey::CO: v = s.co_ppm; break;
      case SensorKey::SETTINGS_PENDING: v = s.params_pending; break;
      case SensorKey::FIRMWARE_UPDATE_PROGRESS: v = s.update_progress; break;
      case SensorKey::FUEL_LEFT: v = s.fuel_left == 0xFF ? NAN : float(s.fuel_left); break;
      case SensorKey::CARBON_BUILDUP: v = s.soot_pct == 0xFF ? NAN : float(s.soot_pct); break;
      case SensorKey::FUEL_USED: v = float(this->automation_->meter().saved().life_fuel_ml / 1000.0); break;
      case SensorKey::RUN_FUEL_USED: v = this->automation_->meter().saved().run_fuel_ml / 1000.0f; break;
      case SensorKey::FUEL_RATE: v = fuel_rate_l_h(s, this->controller_->tuning()); break;
      case SensorKey::BURNER_HOURS: v = float(this->automation_->meter().saved().life_burn_s / 3600.0); break;
      case SensorKey::GLOW_PLUG_HOURS: v = float(this->automation_->meter().saved().life_glow_s / 3600.0); break;
      // The heater's fault log: the entries from the last read (kept while the heater is silent).
      case SensorKey::HEATER_FAULT_LOG_ENTRIES: v = float(s.fault_log_count); break;
      case SensorKey::AUX1_VOLTAGE: v = this->aux_->volts(0); break;
      case SensorKey::AUX2_VOLTAGE: v = this->aux_->volts(1); break;
    }
    bool same = (std::isnan(v) && std::isnan(slot.last)) || v == slot.last;
    if (same && !force && slot.last_ms != 0)
      continue;
    if (same && std::isnan(v) && slot.last_ms != 0)
      continue;  // an unknown value stays unknown: nothing to repeat
    slot.last = v;
    slot.last_ms = now == 0 ? 1 : now;
    slot.sensor->publish_state(v);
  }
#endif
#ifdef USE_TEXT_SENSOR
  for (TextSlot &slot : this->texts_) {
    const char *t = "";
    Heater *h = this->controller_->heater();
    switch (slot.key) {
      case TextKey::RUN_STATE:
        t = s.mode == Mode::CHECKUP && s.state != HeaterState::OFF ? "Check up" : heater_state_name(s.state);
        break;
      case TextKey::CONTROLLER_STATUS: t = control_status_name(s.control); break;
      case TextKey::SETUP: t = s.configured ? "Set up" : "Set up needed: finish the heater's setup in the app"; break;
      case TextKey::ERROR: t = fault_name(s.fault); break;
      case TextKey::FAULT_REASON:
        fault_reason_text(s, this->reason_text_, sizeof(this->reason_text_));
        t = this->reason_text_;
        break;
      case TextKey::CO_SENSOR: t = co_state_name(s); break;
      case TextKey::HEATER_FIRMWARE: t = heater_firmware_text(*h); break;
      case TextKey::SETTINGS_STATUS:
        t = (s.capabilities & cap::PARAMETERS) ? h->param_status_text() : "This heater has no parameters";
        break;
      case TextKey::FIRMWARE_UPDATE_STATUS: t = firmware_update_status(s, *h); break;
      case TextKey::RUN_STARTED_BY: t = run_started_by(s); break;
      case TextKey::RELAY:
        t = this->board_->relay_client() != nullptr ? relay_state_name(this->board_->relay_client()->state()) : "Not available";
        break;
      case TextKey::ALERTS: {
        // Most urgent first: Home Assistant keeps 255 characters of a state.
        static const uint8_t URGENCY[] = {10, 11, 2, 7, 1, 13, 14, 12, 6, 3, 5, 4, 0, 9, 8};
        static_assert(sizeof(URGENCY) == 15, "one place for each alert");
        this->alerts_text_.clear();
        for (uint8_t i : URGENCY) {
          if (s.alerts & (1u << i)) {
            if (!this->alerts_text_.empty())
              this->alerts_text_ += ", ";
            this->alerts_text_ += alert_name(i);
          }
        }
        t = this->alerts_text_.empty() ? "None" : this->alerts_text_.c_str();
        break;
      }
      case TextKey::POWER_REASON: t = power_reason_text(s); break;
      case TextKey::AUX1: t = this->aux_->text(0); break;
      case TextKey::AUX2: t = this->aux_->text(1); break;
      // The newest entry of the heater's fault log, from the last read.
      case TextKey::LAST_HEATER_FAULT: {
        HeaterLogEntry e;
        const bool any = this->controller_->fault_log(0, &e, 1) == 1;
        heater_log_text(any ? &e : nullptr, this->heater_log_text_, sizeof(this->heater_log_text_));
        t = this->heater_log_text_;
        break;
      }
    }
    if (!force && slot.sensor->has_state() && slot.sensor->state == t)
      continue;
    slot.sensor->publish_state(t);
  }
#endif
}

// ---------------------------------------------------------------- climate

#ifdef USE_CLIMATE
void FlamekeeperClimate::setup() {
  // Restore only the target temperature: the heater is always off after a restart.
  auto restore = this->restore_state_();
  if (restore.has_value() && !std::isnan(restore->target_temperature))
    this->hub_->controller().set_target(restore->target_temperature, Source::BOARD);
  this->hub_->add_view(this);
  this->mode = climate::CLIMATE_MODE_OFF;
  this->show(this->hub_->status());
}

void FlamekeeperClimate::dump_config() { LOG_CLIMATE("", "Flamekeeper heater", this); }

climate::ClimateTraits FlamekeeperClimate::traits() {
  climate::ClimateTraits traits;
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE | climate::CLIMATE_SUPPORTS_ACTION);
  traits.add_supported_mode(climate::CLIMATE_MODE_OFF);
  traits.add_supported_mode(climate::CLIMATE_MODE_HEAT);
  traits.add_supported_mode(climate::CLIMATE_MODE_FAN_ONLY);  // refused when the heater has none
  Heater *h = this->hub_->controller().heater();
  traits.set_visual_min_temperature(h->min_target());
  traits.set_visual_max_temperature(h->max_target());
  traits.set_visual_target_temperature_step(1);
  traits.set_visual_current_temperature_step(0.1f);
  return traits;
}

void FlamekeeperClimate::control(const climate::ClimateCall &call) {
  Controller &c = this->hub_->controller();
  if (call.get_target_temperature().has_value())
    c.set_target(*call.get_target_temperature(), Source::HOME_ASSISTANT);
  if (call.get_mode().has_value()) {
    climate::ClimateMode m = *call.get_mode();
    c.set_mode(m == climate::CLIMATE_MODE_HEAT       ? Mode::HEAT
               : m == climate::CLIMATE_MODE_FAN_ONLY ? Mode::FAN
                                                     : Mode::OFF,
               Source::HOME_ASSISTANT);
  }
  this->published_once_ = false;  // show the value that the heater uses, also if it refused
  this->show(this->hub_->status());
}

void FlamekeeperClimate::show(const Status &s) {
  // Priming shows as Off: it is not heating, and Off stops it.
  climate::ClimateMode mode = s.mode == Mode::HEAT  ? climate::CLIMATE_MODE_HEAT
                              : s.mode == Mode::FAN ? climate::CLIMATE_MODE_FAN_ONLY
                                                    : climate::CLIMATE_MODE_OFF;
  climate::ClimateAction action;
  switch (s.state) {
    case HeaterState::STARTING:
    case HeaterState::HEATING: action = climate::CLIMATE_ACTION_HEATING; break;
    case HeaterState::PRIMING: action = climate::CLIMATE_ACTION_IDLE; break;  // only the pump runs
    case HeaterState::STOPPING:
    case HeaterState::COOLING:
    case HeaterState::FAN_ONLY: action = climate::CLIMATE_ACTION_FAN; break;
    default: action = mode == climate::CLIMATE_MODE_OFF ? climate::CLIMATE_ACTION_OFF : climate::CLIMATE_ACTION_IDLE;
  }
  float current = std::isnan(s.room_c) ? NAN : std::round(s.room_c * 10.0f) / 10.0f;
  bool same_current =
      (std::isnan(current) && std::isnan(this->current_temperature)) || current == this->current_temperature;
  if (this->published_once_ && mode == this->mode && action == this->action && same_current &&
      s.target_c == this->target_temperature)
    return;
  this->mode = mode;
  this->action = action;
  this->current_temperature = current;
  this->target_temperature = s.target_c;
  this->published_once_ = true;
  this->publish_state();
}
#endif

// ---------------------------------------------------------------- switch

#ifdef USE_SWITCH
void ParamSwitch::setup() {
  this->hub_->add_view(this);
  this->show(this->hub_->status());
}

void ParamSwitch::show(const Status &s) {
  (void) s;
  ParamValue v;
  if (!this->hub_->controller().param_get(this->id_, v) || !v.known)
    return;  // stays unknown until the heater sends the value
  int8_t on = (v.staged ? v.staged_value : v.value) != 0 ? 1 : 0;
  if (on != this->shown_) {
    this->shown_ = on;
    this->publish_state(on != 0);
  }
}

void ParamSwitch::write_state(bool state) {
  this->hub_->controller().param_set(this->id_, state ? 1 : 0, Source::HOME_ASSISTANT);
  this->shown_ = -1;
  this->show(this->hub_->status());
}

#endif

#ifdef USE_SWITCH
void AuxSwitch::setup() {
  this->hub_->add_view(this);
  this->publish_state(false);  // off after a restart
}

void AuxSwitch::show(const Status &) {
  const bool on = (this->hub_->aux().status(this->wire_).flags & aux::ST_ON) != 0;
  if (on != this->state)
    this->publish_state(on);
}

void AuxSwitch::write_state(bool state) {
  Outcome o = this->hub_->aux().switch_output(this->wire_, state);
  if (!o.accepted())
    ESP_LOGW(TAG, "AUX%u switch: %s", unsigned(this->wire_) + 1, o.reason);
  this->publish_state(o.accepted() ? state : !state);
}
#endif

// ---------------------------------------------------------------- selects

#ifdef USE_SELECT
void FlamekeeperSelect::setup() {
  this->hub_->add_view(this);
  // The preference keeps the choice's code: the heat mode's (0-1), the room source's (version 1:
  // 1-5; 0 is none chosen, so the default stays).
  const bool room = this->kind_ == SelectKind::ROOM_SOURCE;
  this->pref_ = this->make_entity_preference<uint8_t>(room ? 1 : 0);
  uint8_t code;
  if (this->pref_.load(&code)) {
    this->kept_code_ = code;
    if (code >= this->base_() && code - this->base_() < this->size())
      this->apply_(code - this->base_(), Source::BOARD);
    else if (!(room && code == 0))
      ESP_LOGW(TAG, "%s: the kept choice %u is not an option; the default is used",
               room ? "Room temperature source" : "Heat mode", code);
  }
  this->show(this->hub_->status());
}

void FlamekeeperSelect::apply_(size_t index, Source source) {
  Controller &c = this->hub_->controller();
  if (this->kind_ == SelectKind::HEAT_MODE)
    c.set_heat_mode(HeatMode(index), source);
  else
    c.set_room_source(RoomSource(index + 1), source);
}

size_t FlamekeeperSelect::index_(const Status &s) const {
  return this->kind_ == SelectKind::HEAT_MODE ? size_t(s.heat_mode) : size_t(s.room_source) - 1;
}

void FlamekeeperSelect::control(size_t index) {
  this->apply_(index, Source::HOME_ASSISTANT);
  this->publish_state(this->index_(this->hub_->status()));
  this->keep_(this->hub_->status());
}

void FlamekeeperSelect::show(const Status &s) {
  size_t index = this->index_(s);
  if (!this->has_state() || this->active_index() != index)
    this->publish_state(index);
  this->keep_(s);
}

// Saves the choice when it changed: the board also keeps a change from the phone through a restart.
void FlamekeeperSelect::keep_(const Status &s) {
  uint8_t v = uint8_t(this->index_(s) + this->base_());
  if (v != this->kept_code_) {
    this->kept_code_ = v;
    this->pref_.save(&v);
  }
}
#endif

// ---------------------------------------------------------------- number

#ifdef USE_TEXT
void NameText::setup() {
  this->hub_->add_view(this);
  this->show(this->hub_->status());
}

void NameText::control(const std::string &value) {
  const uint8_t *p = reinterpret_cast<const uint8_t *>(value.data());
  if (!ble::valid_name(p, value.size()))
    ESP_LOGW(TAG, "Heater name refused: at most 29 bytes of text, no control characters");
  else
    this->hub_->board().name_set(p, value.size());
  this->publish_state(this->hub_->board().name());
}

void NameText::show(const Status &) {
  const char *name = this->hub_->board().name();
  if (!this->has_state() || this->state != name)
    this->publish_state(name);
}
#endif

#ifdef USE_TEXT
void RoomEntityText::setup() {
  this->hub_->set_room_text(this);
  this->publish_state(this->hub_->controller().ha_entity());
}

// The hub publishes the entity in use, set or refused.
void RoomEntityText::control(const std::string &value) { this->hub_->set_room_entity(value); }
#endif

#ifdef USE_NUMBER
void PowerNumber::setup() {
  this->hub_->add_view(this);
  // Stored as a float (1-100).
  this->pref_ = this->make_entity_preference<float>();
  float power;
  if (this->pref_.load(&power) && power >= 1.0f && power <= 100.0f)
    this->hub_->controller().set_power(int(std::lround(power)), Source::BOARD);
  this->show(this->hub_->status());
}

void PowerNumber::control(float value) {
  this->hub_->controller().set_power(int(std::lround(value)), Source::HOME_ASSISTANT);
  this->publish_state(this->hub_->status().power);
}

void PowerNumber::show(const Status &s) {
  if (!this->has_state() || this->state != float(s.power)) {
    this->publish_state(s.power);
    float v = s.power;
    this->pref_.save(&v);
  }
}
#endif

#ifdef USE_NUMBER
void ParamNumber::setup() {
  this->hub_->add_view(this);
  this->show(this->hub_->status());
}

void ParamNumber::show(const Status &s) {
  (void) s;
  ParamValue v;
  float shown = NAN;
  if (this->hub_->controller().param_get(this->id_, v) && v.known)
    shown = float(v.staged ? v.staged_value : v.value) / this->multiply_;
  bool same = (std::isnan(shown) && std::isnan(this->state)) || shown == this->state;
  if (same && this->shown_once_)
    return;
  if (std::isnan(shown) && !this->shown_once_)
    return;  // stays unknown until the heater sends the value
  this->shown_once_ = true;
  this->publish_state(shown);
}

void ParamNumber::control(float value) {
  this->hub_->controller().param_set(this->id_, int32_t(std::lround(value * this->multiply_)), Source::HOME_ASSISTANT);
  this->shown_once_ = false;  // show the value in use: the new or, if refused, the previous
  this->show(this->hub_->status());
}
#endif

// ---------------------------------------------------------------- buttons

#ifdef USE_BUTTON
void FlamekeeperButton::press_action() {
  Controller &c = this->hub_->controller();
  const Source src = Source::HOME_ASSISTANT;
  switch (this->kind_) {
    case ButtonKind::PRIME: c.start_prime(src); break;
    case ButtonKind::STOP_PRIME:
      // On a heater without "stop priming", Off stops the priming.
      if (c.status().capabilities & cap::PRIME_STOP)
        c.stop_prime(src);
      else if (c.status().mode == Mode::PRIME)
        c.set_mode(Mode::OFF, src);
      break;
    case ButtonKind::SAVE_SETTINGS: c.param_apply(src); break;
    case ButtonKind::DISCARD_SETTINGS: c.param_discard(src); break;
    case ButtonKind::FIRMWARE_UPDATE: c.start_firmware_update(src); break;
    case ButtonKind::RESET_FAULT: c.reset_fault(src); break;
    case ButtonKind::TANK_FILLED: this->hub_->automation().tank_set(100, Source::HOME_ASSISTANT); break;
    case ButtonKind::REARM_AUTOMATIC: this->hub_->automation().rearm(Source::HOME_ASSISTANT); break;
    case ButtonKind::CLEAR_ALERTS: this->hub_->automation().clear_alerts(0xFFFF); break;
    case ButtonKind::CARBON_RESET: this->hub_->automation().soot_reset(); break;
    case ButtonKind::GLOW_NEW_PLUG: this->hub_->automation().glow_new_plug(); break;
    case ButtonKind::CLEAR_HEATER_FAULT_LOG: c.clear_fault_log(src); break;
  }
}
#endif

}  // namespace flamekeeper
}  // namespace esphome
