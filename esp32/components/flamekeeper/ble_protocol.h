// The records and commands of the Flamekeeper protocol (PROTOCOL.md), without a transport.
// This file has the encoders for Info, State and Telemetry, and the encoders for event records.
// The command handler turns a Command record into a Controller request (or a board setting) and a
// Result record. Bluetooth and the Wi-Fi WebSocket carry the same bytes.
//
// Plain C++. The host tests are in tests/test_ble_protocol.cpp.
#pragma once

#include <cstddef>
#include <cstdint>

#include "board.h"
#include "controller.h"

namespace esphome {
namespace flamekeeper {
namespace ble {

static const uint8_t PROTOCOL_MAJOR = 1;

// 81ceXXXX-024c-414c-9ca7-e0972fed52ee
// 1000 is the service. The characteristics are 1001 Info, 1002 State, 1003 Telemetry, 1004 Command,
// 1005 Result and 1006 board update data.
static const char *const SERVICE_UUID = "81ce1000-024c-414c-9ca7-e0972fed52ee";
// The same UUID as the 16 bytes that Bluetooth sends (least significant byte first).
void uuid_bytes(uint16_t short_id, uint8_t out[16]);

enum Board : uint8_t { BOARD_FLAMEKEEPER_REV_A2 = 2 };

// Info: the fixed part, u8 length and the heater's name (0 to HEATER_NAME_MAX bytes of UTF-8), then
// the safety MCU's version (3 bytes).
static const size_t INFO_FIXED = 16;
static const size_t INFO_MAX = INFO_FIXED + 1 + HEATER_NAME_MAX + 3;
static const size_t STATE_SIZE = 40;
static const size_t TELEMETRY_SIZE = 54;
// The records revision (Info flags bits 4-7) goes up by one when a record gets new fields at its end.
// An app that does not know the revision reads the start of the record that it knows. A size change
// here without a new revision fails the build.
static const uint8_t RECORDS_REVISION = 5;
static_assert(RECORDS_REVISION == 5 && STATE_SIZE == 40 && TELEMETRY_SIZE == 54,
              "a record's layout changed: raise RECORDS_REVISION and update this check");
// The largest result or event record: one indication at the minimum ATT MTU of 135.
static const size_t RESULT_MAX = 132;
// The longest command, with space to spare. WIFI_SET with a 32-byte SSID and a 63-byte password is
// request id, opcode, 1 + 32, 1 + 63 = 99 bytes. handle_command checks the length of each command.
static const size_t COMMAND_MAX = 128;
static const size_t PARAM_NAME_MAX = 40;    // parameter names in PARAM_DESCRIBE
static const size_t PARAM_DESC_FIXED = 25;  // the bytes of PARAM_DESCRIBE before the name
static const uint8_t PRIME_CONFIRM = 0xA5;
static const uint8_t RESET_CONFIRM = 0xA5;  // FACTORY_RESET: "the user confirmed the reset"

namespace op {
static const uint8_t SET_MODE = 0x01;
static const uint8_t SET_HEAT_MODE = 0x02;
static const uint8_t SET_POWER = 0x03;  // 1-100 %
static const uint8_t SET_TARGET = 0x04;
static const uint8_t SET_ROOM_SOURCE = 0x06;
static const uint8_t PRIME_START = 0x07;
static const uint8_t CHECKUP_START = 0x13;   // u8 0xA5: the check up (Bluetooth only)
static const uint8_t CHECKUP_STATUS = 0x14;  // -> the check up's steps and readings (Checkup::STATUS_SIZE)
static const uint8_t PRIME_STOP = 0x08;
static const uint8_t FAULT_RESET = 0x09;
static const uint8_t HEATER_LOG = 0x0A;        // the heater's own fault log, newest first
static const uint8_t HEATER_LOG_CLEAR = 0x0B;
// The name's UTF-8 bytes, 0 to HEATER_NAME_MAX.
static const uint8_t SET_NAME = 0x0C;
// Answers the serial (u8 n, n bytes) and the Wi-Fi and Bluetooth MACs.
static const uint8_t BOARD_IDS = 0x0D;
// The heat exchanger thresholds as set on this board.
static const uint8_t EXCHANGER_MARKS = 0x0F;
// The ranges of the pump and the fan as set on this board.
static const uint8_t GAUGE_MARKS = 0x10;
// "Try again": the board updates the safety MCU at once.
static const uint8_t HEATER_UPDATE = 0x12;
// The heater's specifications, all at once: the board setup (SETUP_SIZE bytes).
static const uint8_t SETUP = 0x11;
// u32 first record wanted, u8 most records (1-11).
static const uint8_t HISTORY_READ = 0x0E;
static const uint8_t PARAM_DESCRIBE = 0x20;
static const uint8_t PARAM_GET = 0x21;
static const uint8_t PARAM_SET = 0x22;
static const uint8_t PARAM_APPLY = 0x23;
static const uint8_t PARAM_DISCARD = 0x24;
static const uint8_t PARAM_GROUP = 0x25;
static const uint8_t PARAM_HELP = 0x26;
static const uint8_t PARAM_DESCRIBE_ID = 0x27;
static const uint8_t FORGET_ME = 0x30;
// u8 RESET_CONFIRM. The same as a long push on BOOT. Bluetooth only, with the heater off.
static const uint8_t FACTORY_RESET = 0x31;
static const uint8_t WIFI_KEY = 0x32;
static const uint8_t PAIRINGS = 0x33;  // -> u8 app keys, u8 app key slots, u8 bonds, u8 bond slots
static const uint8_t FORGET_BOND = 0x01;  // FORGET_ME flags bit 0: also this device's Bluetooth bond
static const uint8_t PIN_SET = 0x40;
// 0x41 is reserved: do not use it.
static const uint8_t WIFI_STATUS = 0x50;
static const uint8_t WIFI_SET = 0x51;
static const uint8_t WIFI_OFF = 0x52;
static const uint8_t HA_STATUS = 0x60;
static const uint8_t HA_SET = 0x61;
static const uint8_t HA_KEY = 0x62;
static const uint8_t HA_KEY_NEW = 0x63;
static const uint8_t CLOCK_SET = 0x70;
static const uint8_t CLOCK_GET = 0x71;
static const uint8_t TIME_ZONE_SET = 0x84;  // u8 n, POSIX TZ, u8 m, IANA name
static const uint8_t METERS = 0x72;
static const uint8_t TANK_SET = 0x73;
static const uint8_t ALERTS_CLEAR = 0x74;
static const uint8_t AUTO_REARM = 0x75;
static const uint8_t TIMER_GET = 0x76;
static const uint8_t TIMER_SET = 0x77;
static const uint8_t TIMER_DELETE = 0x78;
static const uint8_t LOG_READ = 0x79;
static const uint8_t GLOW_HEALTH = 0x7A;
static const uint8_t GLOW_NEW_PLUG = 0x7B;
static const uint8_t SOOT_RESET = 0x85;     // sets the soot buildup to 0, clears alert bit 9
static const uint8_t RUN_UNTIL = 0x7D;  // u32 UTC: the current run stops then (0 = no end)
static const uint8_t START_AT = 0x7E;   // u32 UTC start (0 = cancel), u16 run minutes (0 = no end), the run's mode
static const uint8_t START_AT_GET = 0x8E;  // -> START_AT's arguments as stored (all 0: none)
static const uint8_t LOG_DETAIL = 0x7F; // u32 log sequence number, u8 part: the readings kept with it
static const uint8_t SENSOR_SCAN = 0x80;
static const uint8_t SENSOR_FOUND = 0x81;
static const uint8_t SENSOR_USE = 0x82;
static const uint8_t SENSOR_STATUS = 0x83;
// -> u8 flags (bit 0 Home Assistant connected, bit 1 a sensor set, bit 2 a reading), i16 0.1 C (no
// offset; 0x8000 none), u8 n, the entity id (n bytes)
static const uint8_t HA_ROOM_STATUS = 0x8B;
// u8 n, the entity id (n bytes, 0-100, n = 0 clears it): the same as the "Room temperature sensor"
// text in Home Assistant.
static const uint8_t HA_ROOM_SET = 0x8C;
// u16 Pump size (0x130's raw), u8 how: 0 the rates stay, 1 a different pump (the rates follow).
static const uint8_t PUMP_SIZE_SET = 0x8D;
static const uint8_t SENSOR_DETAILS = 0x86;  // the chosen thermometer's advertised name and model
static const uint8_t AUX_GET = 0x87;     // u8 wire -> u8 wire, u8 wires, the wire's 8-byte record
static const uint8_t AUX_SET = 0x88;     // u8 wire, the 8-byte record
static const uint8_t AUX_STATUS = 0x89;  // -> u8 wires, then AUX1's and AUX2's: u8 function, u8 flags, u16 0.01 V
static const uint8_t AUX_SWITCH = 0x8A;  // u8 wire, u8 on: an output with the switch function
static const uint8_t UPDATE_BEGIN = 0x90;
static const uint8_t UPDATE_STATUS = 0x91;
static const uint8_t UPDATE_FINISH = 0x92;
static const uint8_t UPDATE_ABORT = 0x93;
static const uint8_t RELAY_STATUS = 0xA0;
static const uint8_t RELAY_SET = 0xA1;
static const uint8_t RELAY_KEY = 0xA6;  // -> the relay public key, 65 bytes (REL-34)
static const uint8_t PUSH_PREFS = 0xA2;
static const uint8_t PUSH_PREFS_GET = 0xA3;
static const uint8_t HTTP_API_STATUS = 0xB0;        // u8 flags: bit 0 on, bit 1 a token, bit 2 no token required, bit 3 HTTP_API_TOKEN_REQUIRED known
static const uint8_t HTTP_API_SET = 0xB1;           // u8 0 off, 1 on (off deletes the token and requires a token again)
static const uint8_t HTTP_API_TOKEN_NEW = 0xB2;     // answers the token, 22 characters
static const uint8_t HTTP_API_TOKEN_REVOKE = 0xB3;
static const uint8_t HTTP_API_TOKEN_REQUIRED = 0xB4;  // u8 1 a request needs the token, 0 it needs no token
// -> u8 flags (bit 0 on, bit 1 a support session, bit 2 the end UTC known), u8 hours, u32 seconds
// left, u32 end UTC, u8 n, the code (phones only)
static const uint8_t SUPPORT_STATUS = 0xA4;
static const uint8_t SUPPORT_SET = 0xA5;  // u8 hours: 0 off, 24 or 168 on -> as SUPPORT_STATUS
}  // namespace op

// Remote support access: may the support tool send this command? Reads only (PROTOCOL.md).
bool support_allowed(uint8_t opcode);

// Capability bit 4 (Info): a wired room sensor port, room source 3.
static const uint32_t CAP_WIRED_ROOM = 1u << 4;
// Capability bit 6 (Info): the app can switch Home Assistant on and off. Always set.
static const uint32_t CAP_HA_SWITCH = 1u << 6;
// Capability bit 7: Bluetooth thermometers.
static const uint32_t CAP_BLUETOOTH_ROOM = 1u << 7;
// Capability bit 8: board firmware updates from the app (UPDATE_*).
static const uint32_t CAP_BOARD_UPDATE = 1u << 8;
// Capability bit 9: the internet relay and push notifications (RELAY_*, PUSH_*).
static const uint32_t CAP_RELAY = 1u << 9;
static const uint32_t CAP_HA_ROOM = 1u << 10;  // a Home Assistant room temperature sensor is set up
// The heater keeps a fault log (HEATER_LOG, State byte 32).
static const uint32_t CAP_HEATER_LOG = 1u << 11;
static const uint32_t CAP_HTTP_API = 1u << 12;  // the board's web page and HTTP API (HTTP_API_* opcodes)
static const uint32_t CAP_SUPPORT = 1u << 13;   // remote support access (SUPPORT_* opcodes)
static const uint32_t CAP_WEB_ROOM = 1u << 14;  // room readings through the HTTP API: room source 5
static const size_t HEATER_LOG_ENTRY_SIZE = 14;
static const size_t HEATER_LOG_PAGE = 8;  // entries in one HEATER_LOG result
static const size_t EXCHANGER_MARKS_SIZE = 13;  // u8 flags, 6 x i16 0.1 C (0x7FFF none)
static const size_t GAUGE_MARKS_SIZE = 17;  // u8 flags, 8 x u16: pump 0.01 Hz x3, fan rpm x5 (0xFFFF none)
static const size_t SETUP_SIZE = 13;
static const size_t PUSH_PREFS_SIZE = 4;  // u16 alerts, u8 events, u8 flags
// Bluetooth: an Update data write is the ATT MTU minus the ATT header (3) and the offset (4).
static const size_t UPDATE_BLE_OVERHEAD = 7;
static const size_t TIMER_RECORD_SIZE = 15;
// START_AT's arguments and START_AT_GET's reply: u32 start, u16 minutes, u8 mode, u8 heat mode, u8 power,
// i16 target x10 (the timer record's last 7 bytes).
static const size_t START_AT_SIZE = 11;
static const size_t SENSOR_NAME_MAX = 20;
static const size_t SENSOR_MODEL_MAX = 16;

// Event 05: a Wi-Fi change finished.
static const uint8_t EVENT_WIFI_CHANGED = 0x05;

// Writes Info (at most INFO_MAX bytes) and returns its length.
size_t encode_info(uint32_t heater_capabilities, const BoardInfo &info, uint8_t *out);
// True for a name that SET_NAME accepts: at most HEATER_NAME_MAX bytes of valid UTF-8 (shortest
// forms, no surrogates), without control characters (U+0000-001F, U+007F-009F).
bool valid_name(const uint8_t *s, size_t len);
size_t encode_state(const Status &s, uint8_t *out);
size_t encode_telemetry(const Status &s, uint8_t *out);

// Runs one Command record through the controller or the board settings. The source is PHONE over
// Bluetooth and WIFI_APP over Wi-Fi. Writes the Result record into out (out_cap >= RESULT_MAX).
// Returns its length. Returns 0 when there is nothing to answer: an empty record, or request id 0
// (reserved for events).
size_t handle_command(const uint8_t *in, size_t len, Controller &controller, Link &link, BoardSettings &board,
                      uint8_t *out, size_t out_cap);

// An unsolicited event record (request id 0). Returns 0 for an event that apps do not get.
size_t encode_event(Event event, Result result, uint16_t id, const char *text, uint8_t *out, size_t out_cap);
// Event 05: connected (address and SSID), or failed with the reason (the board restored the
// previous settings).
size_t encode_wifi_event(const WifiStatus *connected, const char *failure, uint8_t *out, size_t out_cap);

}  // namespace ble
}  // namespace flamekeeper
}  // namespace esphome
