// The single definition of the HTTP API (PROTOCOL.md, "HTTP API and the board's page"): all
// endpoints, their parameters with types, units and ranges, the status fields and the errors.
// The board routes and checks requests from these tables (http_api.cpp). tests/dump_api.cpp writes
// the OpenAPI description (esp32/api/openapi.json) from the same tables: there is no second list.
//
// The texts (summaries, descriptions, examples) are only in the host build that writes the
// description: FK_API_DOCS. On the board they compile to nullptr and use no flash.
//
// Plain C++, no ESPHome or ESP-IDF headers.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "heater.h"

#ifdef FK_API_DOCS
#define FK_DOC(text) text
#else
#define FK_DOC(text) nullptr
#endif

namespace esphome {
namespace flamekeeper {
namespace webapi {

static const char *const PREFIX = "/api/http/v1";
static const uint16_t MINUTES_MAX = RUN_MINUTES_MAX;  // the end of a run set with POST /mode
static const uint8_t POWER_MIN = 1;
static const uint8_t POWER_MAX = 100;
static const float TARGET_STEP_C = 0.1f;   // the board's step (SET_TARGET is in 0.1 degC)

enum class Method : uint8_t { GET, POST };
enum class Type : uint8_t { INTEGER, NUMBER, STRING, BOOLEAN, OBJECT, ARRAY };

// What an endpoint does after the check of its parameters.
enum class Action : uint8_t { STATUS, MODE, HEAT_MODE, POWER, TARGET, ALERTS_CLEAR, UPDATE, ROOM_TEMPERATURE };

static const char *const MODES[] = {"off", "heat", "fan"};
static const char *const HEAT_MODES[] = {"power", "temperature"};

struct Param {
  const char *name;
  Type type;
  const char *unit;            // "" none
  float min, max;              // checked for numbers (NAN: no limit of its own)
  const char *const *values;   // the permitted values of a string, nullptr for all values
  uint8_t value_count;
  bool required;
  const char *doc;
};

struct Endpoint {
  Method method;
  const char *path;  // after PREFIX
  Action action;
  bool needs_token;  // true for all endpoints
  const Param *params;
  uint8_t param_count;
  const char *summary;
  const char *doc;
  const char *example_body;    // "" none
  const char *example_answer;
};

// The body of POST /update is the image itself, not JSON.
static const char *const IMAGE_TYPE = "application/octet-stream";

static const Param MODE_PARAMS[] = {
    {"mode", Type::STRING, "", 0, 0, MODES, 3, true,
     FK_DOC("off stops the heater (it cools down first if it was burning); heat starts a heat run; fan runs "
            "the fan only, at the power level as its speed.")},
    {"minutes", Type::INTEGER, "min", 1, MINUTES_MAX, nullptr, 0, false,
     FK_DOC("Optional, with heat or fan: the run stops by itself after this many minutes. Needs the board "
            "to know the time.")},
};
static const Param HEAT_MODE_PARAMS[] = {
    {"heat_mode", Type::STRING, "", 0, 0, HEAT_MODES, 2, true,
     FK_DOC("power runs at a fixed power level; temperature lets the thermostat hold the target.")},
};
static const Param POWER_PARAMS[] = {
    {"percent", Type::INTEGER, "%", POWER_MIN, POWER_MAX, nullptr, 0, true,
     FK_DOC("The power level: 1 is the low end of the heater's range, 100 its maximum, a straight line "
            "between. Also the fan speed in fan-only mode.")},
};
static const Param TARGET_PARAMS[] = {
    {"celsius", Type::NUMBER, "degC", NAN, NAN, nullptr, 0, true,
     FK_DOC("The target room temperature in temperature mode, within status.limits.target_min_c to "
            "target_max_c (the heater's own range), in steps of 0.1.")},
};

static const Param ROOM_TEMPERATURE_PARAMS[] = {
    {"celsius", Type::NUMBER, "degC", -40, 60, nullptr, 0, true, FK_DOC("The room temperature now.")},
};

#define FK_PARAMS(p) p, uint8_t(sizeof(p) / sizeof(p[0]))

static const Endpoint ENDPOINTS[] = {
    {Method::GET, "/status", Action::STATUS, true, nullptr, 0, FK_DOC("The heater's state and live readings"),
     FK_DOC("Everything in one answer: what is asked of the heater, what it is doing, its readings, the "
            "current run, faults, alerts, fuel and the limits the board enforces. A reading the heater or "
            "the board does not have is null."),
     "", FK_DOC("{\"state\": \"heating\", \"mode\": \"heat\", \"heat_exchanger_c\": 142.5, \"fan_rpm\": 3150, ...}")},
    {Method::POST, "/mode", Action::MODE, true, FK_PARAMS(MODE_PARAMS), FK_DOC("Start or stop the heater"),
     FK_DOC("Starts a heat or fan-only run, or stops the heater. A start is accepted from off, and heat "
            "also during fan only (the fan stops, then heat starts), as from any app; a run started here has no failsafe and runs until stopped or until its "
            "minutes are up."),
     "{\"mode\": \"heat\", \"minutes\": 60}", "{\"ok\": true}"},
    {Method::POST, "/heat-mode", Action::HEAT_MODE, true, FK_PARAMS(HEAT_MODE_PARAMS),
     FK_DOC("Choose power level or temperature mode"), FK_DOC("How a heat run is controlled."),
     "{\"heat_mode\": \"temperature\"}", "{\"ok\": true}"},
    {Method::POST, "/power", Action::POWER, true, FK_PARAMS(POWER_PARAMS), FK_DOC("Set the power level"),
     FK_DOC("The power used in power-level mode, and the fan speed in fan-only mode."), "{\"percent\": 60}",
     "{\"ok\": true}"},
    {Method::POST, "/target", Action::TARGET, true, FK_PARAMS(TARGET_PARAMS),
     FK_DOC("Set the target temperature"), FK_DOC("The room temperature temperature mode holds."),
     "{\"celsius\": 21.5}", "{\"ok\": true}"},
    {Method::POST, "/room-temperature", Action::ROOM_TEMPERATURE, true, FK_PARAMS(ROOM_TEMPERATURE_PARAMS),
     FK_DOC("Send a room temperature reading"),
     FK_DOC("For a thermometer of your own. The thermostat uses it while the room temperature source is the web API, "
            "chosen in the app or in Home Assistant. in_use tells if it is; the board keeps the reading in any case. "
            "A reading is valid for 10 minutes: send one each minute or so. With no valid reading the heater runs at "
            "the thermostat's power without room temperature, and an alert follows."),
     "{\"celsius\": 20.5}", "{\"ok\": true, \"in_use\": true}"},
    {Method::POST, "/alerts/clear", Action::ALERTS_CLEAR, true, nullptr, 0, FK_DOC("Clear the alerts"),
     FK_DOC("Clears the alerts that can be cleared; an alert whose cause is still there comes back."), "",
     "{\"ok\": true}"},
    {Method::POST, "/update", Action::UPDATE, true, nullptr, 0, FK_DOC("Install a board firmware image"),
     FK_DOC("The body is a signed Flamekeeper firmware image for this board, as published, with its Content-Length "
            "and Content-Type: application/octet-stream (always). The heater must be off, and no start is accepted "
            "during the update. The board installs the image only when all of it arrived and its signature is "
            "good; a signed older version is accepted too. A cut upload, or 15 s with no data, changes nothing. The "
            "answer comes when the image is installed; about 1 s later the board restarts into it. After that, "
            "status.update.last is installed (after 1 minute) or went_back (the image did not start, and the board "
            "runs its previous firmware)."),
     "", "{\"ok\": true}"},
};
static const size_t ENDPOINT_COUNT = sizeof(ENDPOINTS) / sizeof(ENDPOINTS[0]);

// The fields of GET /status, in order. The board writes each field (http_api.cpp). A host test
// checks that the board writes all fields here and no other field.
struct Field {
  const char *name;
  Type type;
  const char *unit;
  bool nullable;
  const char *doc;
};

static const Field STATUS_FIELDS[] = {
    {"name", Type::STRING, "", false, FK_DOC("The heater's name, as set in the app (UTF-8, at most 29 bytes)")},
    {"state", Type::STRING, "", false,
     FK_DOC("unknown, off, starting, heating, fan_only, stopping, cooling_down, priming, updating, paused (the thermostat holds the run off)")},
    {"controller", Type::STRING, "", false, FK_DOC("idle, starting, running, priming, stopping, no_reply")},
    {"heater_answering", Type::BOOLEAN, "", false, FK_DOC("Whether the heater answers the board")},
    {"wifi_boot", Type::STRING, "", true,
     FK_DOC("What the board read for Wi-Fi at its last start: mode on, off, yaml or unread; network own, empty, bad "
            "or none; fallback none or restored (a Wi-Fi change cut short by a restart). null with no Wi-Fi")},
    {"mode", Type::STRING, "", false, FK_DOC("The requested mode: off, heat, fan, priming, check_up")},
    {"heat_mode", Type::STRING, "", false, FK_DOC("power or temperature")},
    {"power_percent", Type::INTEGER, "%", false, FK_DOC("The power level set (also the fan speed in fan-only mode)")},
    {"running_power_percent", Type::INTEGER, "%", true, FK_DOC("The power the heater is running at")},
    {"target_power_percent", Type::INTEGER, "%", false,
     FK_DOC("The power the heater heads for: the set power, or in temperature mode the thermostat's, before its ramp; 0 when off or priming")},
    {"power_reason", Type::STRING, "", false,
     FK_DOC("Why running_power_percent is, or is not, target_power_percent: at_target, not_heating, starting, ignition, "
            "purge, warm_up, ramping, fan_behind, overheat_trim, board_hot, current_limit, stopping, fault, "
            "thermostat_pause, unknown")},
    {"target_c", Type::NUMBER, "degC", false, FK_DOC("The target temperature")},
    {"room_c", Type::NUMBER, "degC", true, FK_DOC("The room temperature in use")},
    {"room_source", Type::STRING, "", false, FK_DOC("wired, bluetooth, home_assistant, intake or web_api (POST /room-temperature): where room_c comes from")},
    {"heat_exchanger_c", Type::NUMBER, "degC", true, FK_DOC("Heat exchanger temperature")},
    {"heat_exchanger_marks_c", Type::OBJECT, "degC", false,
     FK_DOC("The heat exchanger temperatures that matter, as set now: cooldown_end (after a stop the fan runs until "
            "it is below this), carbon_builds_below, carbon_burns_off_above (both null with Track carbon buildup off), "
            "derate (above it the fuel is cut back), stop (above it the heater stops); null where not known")},
    {"intake_c", Type::NUMBER, "degC", true, FK_DOC("Intake air temperature")},
    {"board_c", Type::NUMBER, "degC", true, FK_DOC("Board temperature (the safety MCU's thermistor)")},
    {"supply_v", Type::NUMBER, "V", true, FK_DOC("Supply voltage")},
    {"fan_rpm", Type::INTEGER, "rpm", true, FK_DOC("Fan speed")},
    {"fan_target_rpm", Type::INTEGER, "rpm", true,
     FK_DOC("The fan speed the safety MCU asks for (0: off); null with no safety MCU")},
    {"fan_v", Type::NUMBER, "V", true, FK_DOC("The fan's drive voltage")},
    {"fan_a", Type::NUMBER, "A", true, FK_DOC("The fan's average current")},
    {"hall_edges", Type::INTEGER, "", true,
     FK_DOC("The fan speed sensor's edges since the safety MCU's power-up, wrapping at 65536; turning the fan "
            "by hand must raise it")},
    {"pump_hz", Type::NUMBER, "Hz", true, FK_DOC("Fuel pump rate")},
    {"glow_w", Type::NUMBER, "W", true, FK_DOC("Glow plug power: what the plug took, the mean of the last second")},
    {"glow_target_w", Type::NUMBER, "W", true, FK_DOC("Glow plug target power: what the safety MCU asks of the plug")},
    {"glow_v", Type::NUMBER, "V", true, FK_DOC("Glow plug voltage inside its pulse (the last pulse in the past second; 0 when none)")},
    {"glow_a", Type::NUMBER, "A", true, FK_DOC("Glow plug current inside its pulse (the last pulse in the past second; 0 when none)")},
    {"co_ppm", Type::INTEGER, "ppm", true, FK_DOC("Carbon monoxide")},
    {"co_sensor", Type::STRING, "", false,
     FK_DOC("not_fitted, warming_up, learning, ok, alarm, fault, too_cold")},
    {"co_check", Type::OBJECT, "", true,
     FK_DOC("The CO sensor's last heater check try: {\"try\" (1 or 2), \"passed\", \"before\", \"after\" (the "
            "sensor's ADC reading before the heater went off and at the end), \"board_c\" (the board temperature at "
            "its start), \"recover\" (the ADC reading 30 s after the heater came back on; null until then)}; null "
            "when no try has ended since the safety MCU's power-up")},
    {"altitude_m", Type::INTEGER, "m", true, FK_DOC("Altitude")},
    {"run_started_by", Type::STRING, "", true,
     FK_DOC("Who started the current run (a heat run): home_assistant, phone, board, wifi_app, frost, timer, "
            "relay_app, http_api, wired_input; null with no run (also in fan only and priming)")},
    {"run_s", Type::INTEGER, "s", false,
     FK_DOC("How long the current run (a heat run) has run (0 with no run, also in fan only and priming)")},
    {"run_ends_at", Type::STRING, "", true,
     FK_DOC("When the current run stops by itself, UTC (ISO 8601): a timer's end or the end its minutes set")},
    {"fault", Type::OBJECT, "", true,
     FK_DOC("The heater's fault: {\"code\", \"text\", \"retrying\"}; retrying is true while the heater is "
            "still trying again by itself. null with none. A fault is reset in the app, not here.")},
    {"fault_reason", Type::INTEGER, "", true,
     FK_DOC("Why the heater stopped or refused a start: the safety MCU's reason code (as Telemetry byte 19). null with none")},
    {"alerts", Type::ARRAY, "", false, FK_DOC("The active alerts, by name")},
    {"mcu_checks", Type::INTEGER, "", true,
     FK_DOC("The safety MCU's start-up check bits: 1 option bytes, 2 self-test failed, 4 sensor open, 8 default "
            "heater settings run (the setup runs again); null on a board with no safety MCU or before it answers")},
    {"self_test", Type::STRING, "", true,
     FK_DOC("The safety MCU's power-up test: the failed checks by name (pump_no_current, latch_rearm, ...), "
            "none when it passed or still runs; null as mcu_checks")},
    {"self_test_peak_ma", Type::INTEGER, "mA", true,
     FK_DOC("The peak pump current of the power-up test's last test pulse; null as mcu_checks")},
    {"pump_fault", Type::STRING, "", true,
     FK_DOC("The pump stage's fault: none, overcurrent, low_side, open_coil, high_side; kept until a fault "
            "reset; null as mcu_checks")},
    {"pump_end_ma", Type::INTEGER, "mA", true, FK_DOC("The last pump stroke's peak current")},
    {"pump_mid_ma", Type::INTEGER, "mA", true, FK_DOC("The pump current 15 ms after the last stroke")},
    {"pump_decay_ma", Type::INTEGER, "mA", true,
     FK_DOC("The pump current 30 ms after the last stroke: above 100 mA is the low_side fault")},
    {"pump_low_strokes", Type::INTEGER, "", true,
     FK_DOC("Full pump strokes with no current rise (below 300 mA) since the safety MCU's power-up; two in "
            "a row are the open_coil fault")},
    {"pump_low_v", Type::NUMBER, "V", true,
     FK_DOC("The pump's + wire in the last of those strokes: near supply_v, the coil or its wiring is open; "
            "near 0, the pump's supply switch was off; null before one")},
    {"fuel_left_percent", Type::INTEGER, "%", true, FK_DOC("Fuel left; null with no tank size set in the app")},
    {"fuel_left_l", Type::NUMBER, "L", true, FK_DOC("Fuel left; null with no tank size set in the app")},
    {"tank_l", Type::NUMBER, "L", true, FK_DOC("The tank size set in the app; null with none")},
    {"fuel_low_percent", Type::INTEGER, "%", false, FK_DOC("The low fuel alert's level set in the app; 0 is off")},
    {"fuel_stop_percent", Type::INTEGER, "%", false,
     FK_DOC("The fuel level at which the heater stops, set in the app; 0 is off")},
    {"fuel_rate_l_h", Type::NUMBER, "L/h", true,
     FK_DOC("The fuel the pump delivers now (its rate times the pump size set): 0 while it is idle; null when the "
            "heater does not answer")},
    {"run_fuel_l", Type::NUMBER, "L", true,
     FK_DOC("Fuel used this run; between runs the last run's, 0 once the next one starts")},
    {"fuel_used_l", Type::NUMBER, "L", true, FK_DOC("Fuel used in all, as the board has counted it")},
    {"burner_h", Type::NUMBER, "h", true, FK_DOC("Burner hours, as the board has counted them")},
    {"glow_plug_h", Type::NUMBER, "h", true, FK_DOC("Glow plug hours, as the board has counted them")},
    {"carbon_buildup_percent", Type::INTEGER, "%", true,
     FK_DOC("Carbon buildup, % of its alert level (0-250); null with Track carbon buildup off")},
    {"failsafe_left_s", Type::INTEGER, "s", true,
     FK_DOC("Seconds before the Home Assistant failsafe stops a run Home Assistant started; null when not counting")},
    {"limits", Type::OBJECT, "", false,
     FK_DOC("What the board enforces: target_min_c, target_max_c, target_step_c, power_min_percent, "
            "power_max_percent, power_step_percent, minutes_max")},
    {"firmware", Type::STRING, "", false, FK_DOC("The version of the board firmware that runs")},
    {"firmware_build", Type::INTEGER, "s", false,
     FK_DOC("The build time of that firmware, Unix seconds (the build of its release manifest)")},
    {"update", Type::OBJECT, "", true,
     FK_DOC("Board firmware updates, from the app or POST /update: {\"state\" (none, receiving, installing, or "
            "confirming in the first minute of a new build), \"percent\" (received, 0 with no update), \"last\" (the "
            "last update: none, installed, went_back, dropped)}; null on a board that takes no updates")},
    {"room_age_s", Type::INTEGER, "s", true,
     FK_DOC("Seconds since the reading in room_c came; null with none, and for home_assistant and intake")},
    {"thermostat_power", Type::OBJECT, "%", true,
     FK_DOC("What the thermostat's target_power_percent is made of: minimum_percent, thermostat_percent (from the "
            "difference to the target; negative above it) and boost_percent add up to it. limit: none, max or min "
            "(the power is held at that setting; thermostat_percent is what is left of it inside the limit), or "
            "no_room_temperature (the power without room temperature; the three are 0). asked_percent is the power "
            "asked of the heater now: it differs from target_power_percent while the thermostat's ramp moves it, by "
            "ramp_percent_per_minute (null when no ramp holds it). In the warm-up asked_percent is the Ignition "
            "power setting. pauses_at_c is the room temperature at which the "
            "thermostat pauses the heater (null with Pause when warm off). "
            "null while the thermostat does not set the power: power mode, before the flame, stopping, paused, no run")},
};
static const size_t STATUS_FIELD_COUNT = sizeof(STATUS_FIELDS) / sizeof(STATUS_FIELDS[0]);

// All error answers: {"error": name, "text": ...}.
struct Error {
  int status;
  const char *name;
  const char *doc;
};
static const Error ERRORS[] = {
    {400, "bad_parameter", FK_DOC("A parameter is missing, of the wrong type or out of range; text names it. Also a POST without "
                               "Content-Type: application/json while no token is required, and a POST /update without its own content type")},
    {401, "bad_token", FK_DOC("No token, or a wrong one (Authorization: Bearer <token>). Never while the app has set that no token is required")},
    {403, "other_origin", FK_DOC("Sent by a page from another website; only the board's own page may call the API")},
    {404, "no_such_endpoint", FK_DOC("No such path or method under /api/http/v1/")},
    {408, "upload_stalled", FK_DOC("The image stopped arriving for 15 s, or took more than 5 minutes; nothing changed")},
    {409, "refused", FK_DOC("The board refused the command (for example a start while the heater is not off); "
                            "result is the protocol's result code, text says why")},
    {421, "wrong_host", FK_DOC("The Host header is not the board's name or address (another website's trick)")},
    {429, "too_many_wrong_tokens", FK_DOC("Wrong tokens or codes are paced, at most 5 a second for the board")},
    {503, "off", FK_DOC("The web page and API are switched off in the app")},
    {503, "busy", FK_DOC("The board did not answer in time; try again")},
};
static const size_t ERROR_COUNT = sizeof(ERRORS) / sizeof(ERRORS[0]);

}  // namespace webapi
}  // namespace flamekeeper
}  // namespace esphome
