// The heater as the rest of the firmware sees it: what can be asked of it, what it reports, and its
// parameters. Every backend (the Flamekeeper safety MCU, or another heater's) implements Heater;
// nothing above this file may know which one is in use.
//
// Plain C++ with no ESPHome or ESP-IDF headers, so the controller and the BLE codec built on it run
// as host tests (tests/).
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace flamekeeper {

static constexpr float DEFAULT_TARGET_C = 20.0f;  // the room target before one is set
static const uint16_t RUN_MINUTES_MAX = 1440;     // a run's length: at most a day (timers, START_AT, POST /mode)

// What is asked of the heater.
enum class Mode : uint8_t { OFF = 0, HEAT = 1, FAN = 2, PRIME = 3, CHECKUP = 4 };  // CHECKUP: Checkup::start
enum class HeatMode : uint8_t { POWER = 0, TEMPERATURE = 1 };  // a fixed power, or the thermostat
// WIRED: the DS18B20 on the harness. INTAKE: the board's intake air sensor, which the heater's own heat warms.
enum class RoomSource : uint8_t { HOME_ASSISTANT = 1, BLUETOOTH = 2, WIRED = 3, INTAKE = 4, WEB_API = 5 };

// Who asked. A run's source decides whether the Home Assistant failsafe covers it.
// PHONE: an app over Bluetooth; WIFI_APP: a phone app signed in over Wi-Fi (PROTOCOL.md).
// FROST and TIMER: the board's own automatic starts; never a person.
enum class Source : uint8_t {
  NONE = 0,
  HOME_ASSISTANT = 1,
  PHONE = 2,
  BOARD = 3,
  WIFI_APP = 4,
  FROST = 5,
  TIMER = 6,
  RELAY_APP = 7,  // a phone through the internet relay
  // 8 is reserved (a browser sign-in with a web password): do not use it.
  HTTP_API = 9,   // the HTTP API, the board's own web page included
  WIRED = 10,     // an AUX input (aux_io.h): a person's switch or a thermostat's contact
  SUPPORT = 11,   // the support tool, with the temporary support key (support.h)
  USB = 12,       // a tool on the board's USB port (BoardServices: a check up for provisioning)
};
inline bool is_automatic(Source s) { return s == Source::FROST || s == Source::TIMER; }

// The heater's own state, mapped by the backend (PROTOCOL.md).
enum class HeaterState : uint8_t {
  UNKNOWN = 0,
  OFF = 1,
  STARTING = 2,
  HEATING = 3,
  FAN_ONLY = 4,
  STOPPING = 5,
  COOLING = 6,
  PRIMING = 7,
  UPDATING = 8,
  // The heater is off while the thermostat holds a heat run: the room is warm enough. The controller
  // sets it (Status, not a backend): while the heater stops or cools down, the state stays 5 or 6.
  PAUSED = 9,
};

// The power scale, 1..100 % (1 the low end of the heater's range, 100 its maximum), and the level the
// link asks (0..100 of the range): 1 % is level 0 and 100 % level 100, a straight line between. The
// MCU reports the running power back on the 1..100 % scale (burn_power_pct).
inline uint8_t power_to_level(uint8_t percent) {
  return percent <= 1 ? 0 : percent >= 100 ? 100 : uint8_t((uint32_t(percent - 1) * 100 + 49) / 99);
}

// What the controller does now (PROTOCOL.md).
enum class ControlStatus : uint8_t {
  IDLE = 0,
  STARTING = 1,
  RUNNING = 2,
  PRIMING = 3,
  STOPPING = 4,
  NO_REPLY = 5,
};

// Heater faults, mapped by the backend from the heater's own code (PROTOCOL.md).
enum class Fault : uint8_t {
  NONE = 0,
  VOLTAGE = 1,
  VOLTAGE_LOW = 2,
  VOLTAGE_HIGH = 3,
  GLOW_PLUG = 4,
  PUMP = 5,
  OVERHEAT = 6,
  FAN = 7,
  FLAME_OUT = 8,
  TEMP_SENSOR = 9,
  START_FAILURE = 10,
  CO = 11,
  INTAKE_SENSOR = 12,
  COMMS = 13,
  // 14: not used. A CO sensor fault is alert bit 11 only (CO-2)
  CONTROLLER = 15, // the safety MCU's own supply or clock failed (PWR-5, GLW-1)
  OTHER = 255,
};

// Why the heater stopped or refused a start, beyond its fault code (HeaterStatus::fault_reason,
// Telemetry byte 19): the Flamekeeper safety MCU's codes (stm32/core/burn.h, BURN_WHY_*). Their text
// and the alert each raises are in one table (controller.cpp, REASONS).
enum class Reason : uint8_t {
  NONE = 0,
  ASKED = 1,            // a normal stop
  DEADMAN = 2,          // the board went silent (the safety MCU: during a burn)
  NO_FLAME = 3,         // every ignition attempt failed
  FLAME_LOST = 4,
  OVERHEAT_LIMIT = 5,   // the firmware's limit
  OVERHEAT_LATCH = 6,   // the hardware latch tripped
  FAN_STALL = 7,        // asked to turn, and it did not: retried (see fault_retrying)
  FAN_SPIN_UP = 8,      // too slow to reach the glow's minimum speed in time: retried
  SENSOR_OPEN = 9,      // the heat-exchanger sensor reads open
  NO_TEMP_RISE = 10,    // fuel and glow, but the heat exchanger never warmed
  SUPPLY = 11,          // the supply voltage out of range
  COOLDOWN_LIMIT = 12,  // the heat exchanger never cooled within the cooldown limit
  CO = 13,              // the CO alarm
  GLOW_STAGE = 14,      // the glow plug's switching stopped it (stuck low side, repeated trips)
  FAN_STAGE = 15,       // the fan's switch stuck on, or the fan turns against its command
  SELF_TEST = 16,       // the pre-start self-test of the interlocks failed
  PUMP_STAGE = 17,      // the pump's circuit (overcurrent, open coil, high side)
  BOARD_HOT = 18,       // the heater electronics stayed too hot even at the lowest power
  PLUG_TYPE = 19,       // the glow plug not recognised, or (24 V supply) its type not found yet
  // 20: not used (CO-2)
  VDDA_HIGH = 21,       // the safety MCU's 3.3 V supply above 3.6 V
  VDDA_LOW = 22,        // the safety MCU's 3.3 V supply below 3.0 V, or never up after a reset
  TICK = 23,            // the safety loop's clock and the second clock disagree
  // Why a start is refused, with no fault:
  GLOW_BUDGET = 24,     // more than half of the glow budget is used: the glow plug driver cools
  STILL_HOT = 25,       // the heater is still hot (NOT_OFF)
  GLOW_WINDOW = 26,     // the 24 V glow window (REFUSED)
  NO_STARTS = 27,       // the safety MCU takes no starts (power-up test, board check, update)
};

static const size_t MCU_SNAPSHOT_SIZE = 54;  // LINK_SNAPSHOT_SIZE

// The last latch test (OVH-18; link_latch_test). step and at: LINK_LATCH_*, or SELF_TEST while the
// restarted safety MCU runs its power-up test.
struct LatchTestReading {
  static const uint8_t SELF_TEST = 8;
  uint8_t step{0}, at{0};
  uint8_t hold{0};      // LINK_HOLD_*: the power-up test's latch step since the MCU reset
  uint8_t refused{0};   // the safety MCU's result code when it refused the start
  uint16_t failed{0};   // CHECK_FAIL_* (check_names.h)
  uint16_t armed_ma{0}, armed_cv{0}, stopped_cv{0}, tripped_ma{0}, tripped_cv{0};
};

// The safety MCU's record of its last check up (CHK-5; link_checkup).
struct CheckupReading {
  uint8_t step{0};          // 0 none, 1 self-test .. 6 purge, 7 done, 8 ended
  uint8_t at{0};            // the step it runs, or the step it ended in
  uint8_t fault{0}, why{0}; // with 8: the heater's fault and its reason (0 0: a stop)
  uint8_t plug_type{0};     // 12, 24, or 0
  uint8_t plug_verdict{0xFF};  // 0 fine, 1 warning, 2 or more refused, 0xFF not judged
  uint8_t strokes{0};
  uint16_t self_test_failed{0};
  uint16_t fan_min_target{0xFFFF}, fan_min_rpm{0xFFFF}, fan_max_target{0xFFFF}, fan_max_rpm{0xFFFF};
  uint16_t fan_max_ca{0xFFFF}, plug_mohm{0xFFFF}, glow_cv{0xFFFF}, glow_ca{0xFFFF};
  uint16_t stroke_ma{0xFFFF}, rise_ma{0xFFFF}, supply_min_cv{0xFFFF};
  int16_t hx_c10{INT16_MIN}, board_c10{INT16_MIN};
};

// The alert a fault raises (automation.h maps it to the alert bit, push.h to the urgency).
enum class FaultAlert : uint8_t {
  NONE = 0,       // shown, never an alert
  BURN = 1,       // "burn problem" (alert bit 2)
  CO_ALARM = 2,   // the CO alarm (alert bit 10)
};

// The outcome of a request. Codes are the BLE result codes (PROTOCOL.md).
enum class Result : uint8_t {
  OK = 0x00,
  STORED = 0x01,  // accepted, takes effect later
  UNKNOWN_OPCODE = 0x10,
  BAD_LENGTH = 0x11,
  OUT_OF_RANGE = 0x12,
  NOT_SUPPORTED = 0x13,
  NOT_OFF = 0x20,
  NO_REPLY = 0x21,
  BUSY = 0x22,
  NOT_CONFIRMED = 0x23,
  KEY_UNKNOWN = 0x24,      // Wi-Fi sign-in with a key the board does not have
  // 0x25 and 0x26 are reserved (a web password sign-in): do not use them.
  TABLE_FULL = 0x27,       // no room for another key
  BLUETOOTH_ONLY = 0x28,   // a command only a bonded phone may send
  // 0x29 is reserved (a web password sign-in): do not use it.
  TOO_BIG = 0x2A,          // a board firmware image larger than the update slot
  HASH_MISMATCH = 0x2B,    // a board firmware image not as announced (SHA-256), or incomplete
  BAD_IMAGE = 0x2C,        // a board firmware image not signed by a trusted key, or not valid
  NOT_SET_UP = 0x2D,       // a run on a board whose heater was never set up (SETUP)
  MISMATCH = 0x2E,         // a setting does not match the heater (the text names it): correct it
  REFUSED = 0x2F,
  NOT_ALLOWED = 0x30,      // a command that remote support access may not send
};

struct Outcome {
  Result result{Result::OK};
  const char *reason{""};  // English, as shown in the log; static storage

  static Outcome ok() { return {Result::OK, ""}; }
  static Outcome stored(const char *why) { return {Result::STORED, why}; }
  static Outcome refuse(Result r, const char *why) { return {r, why}; }
  bool accepted() const { return result == Result::OK || result == Result::STORED; }
};

// Capability bits (PROTOCOL.md).
namespace cap {
static const uint32_t FAN_ONLY = 1u << 0;
static const uint32_t TEMPERATURE = 1u << 1;
static const uint32_t PRIME = 1u << 2;
static const uint32_t PRIME_STOP = 1u << 3;
static const uint32_t PARAMETERS = 1u << 4;
static const uint32_t ROOM_SOURCE = 1u << 5;
static const uint32_t FIRMWARE_UPDATE = 1u << 6;  // not in the BLE capability word (no BLE command)
static const uint32_t BLUETOOTH_ROOM = 1u << 7;   // Bluetooth thermometers as a room source
static const uint32_t HA_ROOM = 1u << 8;          // a Home Assistant room sensor is set up in this build
static const uint32_t FAULT_LOG = 1u << 9;        // the heater keeps a fault log (fault_log, clear_fault_log)
static const uint32_t WIRED_ROOM = 1u << 10;       // a wired room sensor port (room source 3)
static const uint32_t WEB_ROOM = 1u << 11;         // room readings through the HTTP API (room source 5)
}  // namespace cap

// Everything the heater reports. NAN / 0xFF... = not reported by this heater.
// Why the running power is, or is not, the target power (Telemetry byte 46). 1-12 come from the
// safety MCU (link_status.power_reason); 1 also when it does not answer; 13 is the thermostat's, and
// 6 also when the thermostat's ramp still moves the running power to its target.
enum class PowerReason : uint8_t {
  AT_TARGET = 0,
  NOT_HEATING = 1,
  STARTING = 2,
  IGNITION = 3,
  PURGE = 4,
  WARM_UP = 5,
  RAMPING = 6,
  FAULT = 12,
  THERMOSTAT_PAUSE = 13
};
// What the thermostat's power is made of (Telemetry bytes 54-58), whole %.
struct PowerParts {
  enum Code : uint8_t { NONE = 0, SUM = 1, AT_MAX = 2, AT_MIN = 3, NO_ROOM = 4 };
  Code code{NONE};    // NONE: the power is not the thermostat's now
  uint8_t asked{0};   // the power asked of the heater, after the thermostat's ramp
  // Codes 1 to 3: these three add up to the power that the thermostat wants (target_pct). At a limit,
  // the thermostat part is what is left of it inside the limit. NO_ROOM: all 0, the power is the fallback's.
  uint8_t minimum{0};
  int8_t room{0};     // the thermostat part, from the difference to the target; negative above the target
  uint8_t boost{0};   // the integral
  bool add_up() const { return this->code == SUM || this->code == AT_MAX || this->code == AT_MIN; }
};
// Before the flame (the target is the Ignition power), from the reason the safety MCU gives.
inline bool before_flame(uint8_t reason) {
  return reason == uint8_t(PowerReason::STARTING) || reason == uint8_t(PowerReason::IGNITION) ||
         reason == uint8_t(PowerReason::PURGE);
}

struct HeaterStatus {
  // what is asked of it (held by the backend, which acts on it)
  Mode mode{Mode::OFF};
  HeatMode heat_mode{HeatMode::POWER};
  uint8_t power{0};  // %, the fixed power demand (and the fan speed in fan-only mode)
  float target_c{DEFAULT_TARGET_C};

  // what it and its controller do now
  bool answering{false};
  bool update_running{false};
  bool update_pending{false};  // an update erased the safety MCU's flash, and its new firmware is not confirmed yet
  HeaterState state{HeaterState::UNKNOWN};
  ControlStatus control{ControlStatus::NO_REPLY};
  Fault fault{Fault::NONE};
  uint8_t fault_reason{0};  // why, beyond the fault: the safety MCU's reason code (Reason; Telemetry byte 19)
  uint16_t prime_left_s{0};
  uint8_t params_pending{0};
  bool plug_warning{false};  // the run started although the glow plug may not be the type set
  float update_progress{NAN};  // %, safety MCU update
  bool update_failed{false};   // the board's own update of the heater's firmware gave up (alert bit 14)
  // WDG-17: the safety MCU's first install stopped in this ESP32's restart. The link stays silent
  // until a power-on (alert bit 14).
  bool install_unfinished{false};
  bool stop_waiting{false};    // a stop asked while the heater did not answer: it gets it when it answers
  // The safety MCU's start-up checks (its HELLO), on a board that has one and has heard it.
  bool mcu_known{false};
  uint8_t mcu_version[3]{};       // the safety MCU's firmware: major, minor, patch; 0.0.0 until it answers
  uint8_t mcu_checks{0};          // LINK_CHECK_*
  uint8_t mcu_reset{0};           // LINK_RESET_*: why it started
  uint32_t mcu_hellos{0};         // the safety MCU's HELLO replies heard: a new one brings new checks
  uint16_t self_test_failed{0};   // the power-up test's failed checks (check_names.h)
  uint16_t self_test_peak_ma{0};  // the peak pump current of its last test pulse

  // measurements
  float heat_exchanger_c{NAN};
  float supply_v{NAN};
  float fan_rpm{NAN};
  float pump_hz{NAN};
  float glow_w{NAN};         // the power the plug took, the mean of the last second
  float glow_target_w{NAN};  // the power the safety MCU asks of the plug
  float glow_v{NAN};
  float fan_v{NAN};  // the fan drive voltage
  float glow_a{NAN};
  float fan_a{NAN};         // the fan's average current
  float pump_a{NAN};        // the pump's average current
  float fan_target_rpm{NAN};  // the fan speed the safety MCU asks for
  float hall_edges{NAN};    // the fan's Hall edges since the safety MCU's power-up (wrapping at 65536)
  uint8_t pump_fault{0};    // the pump stage's fault (check_names.h), 0 none
  float pump_end_ma{NAN};   // the last stroke's peak current
  float pump_mid_ma{NAN};   // ... at half the decay time after it
  float pump_decay_ma{NAN}; // ... at the decay time after it (PMP-8)
  float pump_low_strokes{NAN}; // full strokes with no current rise since the safety MCU's power-up (PMP-15)
  float pump_low_v{NAN};    // the pump's + wire in the last of them
  float board_temp_c{NAN};  // the board thermistor
  float power_pct{NAN};
  uint8_t target_pct{0};         // the target power, 1..100 %: by phase (Telemetry byte 45); 0 when off or priming
  uint8_t power_reason{0};      // PowerReason: why power_pct is, or is not, target_pct (Telemetry byte 46)
  uint8_t overheat_trim_pct{0}; // OVH-15: the share a hot heat exchanger takes off the pump, as applied
  int8_t pump_fuel_trim_pct{INT8_MIN};  // the fuel trim as the pump gets it (INT8_MIN: the heater does not say)
  float co_ppm{NAN};
  float altitude_m{NAN};
  float pressure_hpa{NAN};  // barometric pressure (a board sensor)
  bool co_known{false};     // co_state is read since the safety MCU's last restart by the board
  uint8_t co_state{0};      // CoState: the CO sensor as the safety MCU judges it
  // CO-4: the last heater check try that ended (0: none since the safety MCU's power-up; 1, 2), passed
  // or not, the CO ADC reading before it and at its end, and the board temperature at its start.
  uint8_t co_check_try{0};
  bool co_check_passed{false};
  uint16_t co_check_before{0}, co_check_after{0};
  float co_check_board_c{NAN};
  uint16_t co_check_recover{0xFFFF};  // the CO ADC reading 30 s after the sensor heater came back on (0xFFFF: unknown)
  float run_time_s{NAN};  // lifetime run time
  // The heater's own fault log (cap::FAULT_LOG), as last read: its newest entry's number (1-255,
  // 0 when empty) and its entries. Kept while the heater does not answer.
  uint8_t fault_log_seq{0};
  uint8_t fault_log_count{0};
};

// One entry of the heater's own fault log (PROTOCOL.md, HEATER_LOG): the Flamekeeper safety MCU's,
// field for field (DESIGN.md).
struct HeaterLogEntry {
  uint8_t kind{0};   // HEATER_LOG_FAULT, HEATER_LOG_RESET
  uint8_t code{0};   // a fault: the Fault (0: a stop for a reason, the why); a reset: its reason
  uint8_t why{0};    // a fault: why the run or start ended (the heater's own code, as fault_reason)
  uint8_t step{0};   // the heater's own step it happened in (a reset: the step after it)
  uint8_t seq{0};    // 1-255, one more for each entry, wrapping past 0
  int8_t board_c{-128};       // the board's temperature then, C (-128 unknown)
  int16_t hx_c10{INT16_MIN};  // the heat exchanger then, 0.1 C
  uint16_t supply_cv{0xFFFF}; // the supply then, 0.01 V
  uint32_t uptime_s{0};       // seconds since the heater's controller last reset
};
static const uint8_t HEATER_LOG_FAULT = 1;
static const uint8_t HEATER_LOG_RESET = 2;
static const size_t HEATER_LOG_MAX = 32;  // entries a heater's log holds at most

// One parameter in the heater's table (PROTOCOL.md).
namespace pflag {
static const uint8_t NEEDS_OFF = 1u << 0;
static const uint8_t BOARD = 1u << 1;  // a board setting: applied at once, no Apply needed
static const uint8_t READ_ONLY = 1u << 2;
static const uint8_t DEFAULT_KNOWN = 1u << 3;  // ParamInfo::def holds the default value
}  // namespace pflag

// The settings menu a parameter belongs in (PROTOCOL.md). Codes are stable; the order
// here is the menu order, with OTHER last.
enum class ParamGroup : uint8_t {
  OTHER = 0,
  THERMOSTAT = 1,
  FUEL_PUMP = 2,
  FAN = 3,
  START_UP = 4,
  GLOW_PLUG = 5,
  SHUT_DOWN = 6,
  ALTITUDE = 7,
  FUEL_USE = 8,
  FROST = 9,
  ROOM = 10,
  BATTERY = 11,
  MAINTENANCE = 12,
};
static const ParamGroup PARAM_GROUP_ORDER[] = {
    ParamGroup::THERMOSTAT, ParamGroup::FROST,     ParamGroup::ROOM,     ParamGroup::FUEL_USE,
    ParamGroup::BATTERY,    ParamGroup::FUEL_PUMP, ParamGroup::FAN,      ParamGroup::START_UP,
    ParamGroup::GLOW_PLUG,  ParamGroup::SHUT_DOWN, ParamGroup::ALTITUDE, ParamGroup::MAINTENANCE,
    ParamGroup::OTHER};

// The CO sensor as the safety MCU judges it (PROTOCOL.md).
enum class CoState : uint8_t {
  NOT_FITTED = 0,
  WARMING_UP = 1,
  LEARNING = 2,
  OK = 3,
  ALARM = 4,
  SENSOR_FAULT = 5,
  TOO_COLD = 6,
};
// Who should see it: everyone, those who open Advanced, or only with Expert mode on.
enum class ParamLevel : uint8_t { BASIC = 0, ADVANCED = 1, EXPERT = 2 };
// What a parameter does, as the app shows it: one or two sentences, at most this many bytes (a
// PARAM_HELP result must fit one Bluetooth indication at the minimum MTU).
static const size_t PARAM_HELP_MAX = 120;
enum class Unit : uint8_t {
  UNITLESS = 0,
  SECONDS = 1,
  PERCENT = 2,
  HERTZ = 3,
  RPM = 4,
  CELSIUS = 5,
  WATTS = 6,
  METRES = 7,
  MINUTES = 8,
  ON_OFF = 9,
  CELSIUS_DIFFERENCE = 10,  // a temperature difference (a band, an offset): x1.8 in F, no +32
  LITRES = 11,              // a volume (the app may show US gallons)
  MILLILITRES = 12,
  VOLTS = 13,
  HOURS = 14,
  PERCENT_90W = 15,  // % of 90 W: an app may show the watts
  ML_PER_STROKE = 16,  // mL per pump stroke
  KILOOHMS = 17,
};  // long names: HZ and similar names are macros on some toolchains

struct ParamInfo {
  uint16_t id{0};
  uint8_t flags{0};
  Unit unit{Unit::UNITLESS};
  uint8_t decimals{0};  // shown value = raw / 10^decimals
  int32_t min{0};
  int32_t max{0};
  int32_t step{1};
  const char *name{""};
  ParamGroup group{ParamGroup::OTHER};
  ParamLevel level{ParamLevel::BASIC};
  int32_t def{0};  // the default value, raw; valid with pflag::DEFAULT_KNOWN
};

struct ParamValue {
  bool known{false};
  bool staged{false};
  int32_t value{0};
  int32_t staged_value{0};
};

// Things a backend reports as they happen.
enum class Event : uint8_t {
  PARAMS_APPLIED = 0x01,  // applied and saved in the heater, or refused
  // 0x02 (saved) is not sent: every Apply saves.
  PARAM_CHANGED = 0x03,
  FAILSAFE_STOP = 0x04,
  // 0x05 is the app protocol's Wi-Fi event (ble_protocol.h).
  FAULT_RESET = 0x06,      // the heater's answer to "Reset heater fault"
  PARAMS_DEFAULTS = 0x07,  // the heater's answer to "parameters back to defaults" (factory reset)
  ALERT = 0x08,            // an alert came on (id = the alert bit)
  SETUP = 0x09,            // SETUP's outcome: OK, the board is set up; else why not
  START_REFUSED = 0x0A,    // the safety MCU refused a start (id = its reason; the controller adds the text)
  CHECKUP_STEP = 0x0B,     // the check up's step changed (id = the step)
};

class HeaterListener {
 public:
  virtual ~HeaterListener() = default;
  virtual void on_heater_event(Event event, Result result, uint16_t id, const char *text) = 0;
};

// The interface every backend implements. Calls come only from the Controller, which applies the
// checks common to every source; the backend applies its own (wire, state) and says why it refuses.
class Heater {
 public:
  virtual ~Heater() = default;

  virtual uint32_t capabilities() const = 0;
  virtual void read_status(HeaterStatus &out) const = 0;
  // A short description of the heater's firmware ("Extension 0.1 (protocol 1)", ...).
  virtual const char *firmware_text() const { return ""; }
  // The safety MCU's first install (WDG-17): false on a heater with no MCU updater.
  virtual bool mcu_install(uint8_t &result, const char *&text) const {
    (void) result;
    (void) text;
    return false;
  }
  virtual float min_target() const { return 5.0f; }
  virtual float max_target() const { return 35.0f; }

  virtual Outcome set_mode(Mode mode) = 0;  // PRIME starts priming
  // The power that the heater lights at, %: its "Ignition power" setting, or that setting's default (25)
  // while the board has not read it.
  virtual uint8_t ignition_power() const { return 25; }
  virtual Outcome set_power_demand(uint8_t percent) = 0;  // 1..100, 1 the low end of the range
  virtual Outcome set_target(float celsius) = 0;
  virtual Outcome stop_prime() { return Outcome::refuse(Result::NOT_SUPPORTED, "stop priming is not supported"); }
  virtual Outcome start_firmware_update() {
    return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no firmware update");
  }
  virtual const char *firmware_update_text() const { return ""; }
  // Factory reset: the heater's parameters back to their defaults where the board stores them (the
  // Flamekeeper safety MCU). Heaters that keep their own do nothing.
  virtual Outcome reset_parameters() { return Outcome::ok(); }

  // The fuel trim and the fan trim (both %, -30..30; the fuel trim includes the altitude trim)
  // the controller wants applied.
  virtual void set_trims(int fuel_pct, int fan_pct) {
    (void) fuel_pct;
    (void) fan_pct;
  }
  // A new glow plug is fitted: a heater that checks the plug's type forgets the old one.
  virtual Outcome glow_plug_fitted() { return Outcome::ok(); }
  // Clears a latched fault that needs a user reset, if its cause is gone.
  virtual Outcome reset_fault() { return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no fault reset"); }
  // The heater's fault log (cap::FAULT_LOG), newest first: up to max entries from the from-th newest
  // (0: the newest). Returns how many.
  virtual size_t fault_log(size_t from, HeaterLogEntry *out, size_t max) const {
    (void) from;
    (void) out;
    (void) max;
    return 0;
  }
  // Empties it, in the heater too.
  virtual Outcome clear_fault_log() { return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no fault log"); }
  // LNK-14: the safety MCU's record of the newest latched fault (which 0) or failed power-up test
  // (which 1), MCU_SNAPSHOT_SIZE bytes as the link sends it (PROTOCOL.md, LOG_DETAIL part 2). True
  // once for each new record; false when there is none (or this heater has no safety MCU).
  virtual bool take_mcu_snapshot(uint8_t which, uint8_t *out) {
    (void) which;
    (void) out;
    return false;
  }
  // The last check up's record; false when there is none (or this heater has no check up).
  virtual bool checkup(CheckupReading &out) const {
    (void) out;
    return false;
  }

  // OVH-18: the test of the overheat latch on the bench, with a person who closes and opens the
  // exchanger sensor's pins. It restarts the safety MCU first. Only the USB port starts it.
  virtual Outcome start_latch_test() {
    return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no latch test");
  }
  virtual void latch_test(LatchTestReading &out) const { out = LatchTestReading{}; }

  // Parameters: an empty table by default.
  virtual size_t param_count() const { return 0; }
  virtual bool param_info(size_t index, ParamInfo &out) const {
    (void) index;
    (void) out;
    return false;
  }
  virtual bool param_get(uint16_t id, ParamValue &out) const {
    (void) id;
    (void) out;
    return false;
  }
  virtual Outcome param_set(uint16_t id, int32_t value) {
    (void) id;
    (void) value;
    return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no parameters");
  }
  // "Try again" (HEATER_UPDATE): the board's own update of the heater's firmware, a new round now.
  virtual Outcome retry_firmware_update() {
    return Outcome::refuse(Result::NOT_SUPPORTED, "this board does not update the heater's firmware by itself");
  }
  // A board firmware update runs (board_update.h): the heater's own update waits for it.
  virtual void set_board_updating(bool on) { (void) on; }
  // The staged changes applied and saved in the heater.
  virtual Outcome param_apply() { return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no parameters"); }
  virtual Outcome param_discard() { return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no parameters"); }
  // What the parameter does (PARAM_HELP_MAX bytes at most), "" if not known (yet).
  virtual const char *param_help(uint16_t id) const {
    (void) id;
    return "";
  }
  // A text for the parameter state ("Saved in the heater", "2 change(s) not sent yet", ...).
  virtual const char *param_status_text() const { return ""; }

  void set_listener(HeaterListener *listener) { this->listener_ = listener; }

 protected:
  void emit_(Event event, Result result, uint16_t id, const char *text) {
    if (this->listener_ != nullptr)
      this->listener_->on_heater_event(event, result, id, text);
  }
  HeaterListener *listener_{nullptr};
};

const char *heater_state_name(HeaterState s);
const char *control_status_name(ControlStatus s);
const char *fault_name(Fault f);

// The fault and reason table (controller.cpp): every fault and reason code with its text and alert.
// The reason's text, lower case ("the fan stalled"), "" for none; nullptr for a code not in the table.
const char *reason_text(uint8_t reason);
// Whether the heater retries a fault with this reason (while it starts or runs fan only).
bool reason_retried(uint8_t reason);
// The alert a fault raises: by its reason when the table knows it, else by its fault code.
FaultAlert fault_alert(Fault fault, uint8_t reason);
// A fault the heater still retries (a fan stall while it starts or runs fan only, FAN-5): the
// fault clears if the retry works. If not, the run ends with the fault, and the alert comes then.
bool fault_retrying(const HeaterStatus &s);
// Home Assistant's "Fault reason": the reason in a sentence, "None", or "Reason <n>" for a code not
// in the table. While the heater retries: "...: trying again".
void fault_reason_text(const HeaterStatus &s, char *out, size_t size);
// The CO sensor's state as Home Assistant shows it ("Unknown" while the heater does not answer).
const char *co_state_name(const HeaterStatus &s);
const char *param_group_name(ParamGroup g);

}  // namespace flamekeeper
}  // namespace esphome
