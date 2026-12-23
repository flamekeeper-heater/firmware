// The requests that the apps send to the board itself, not to the heater (PROTOCOL.md): the PIN,
// Wi-Fi, Home Assistant, and the connection of the command. The command handler (ble_protocol.h)
// checks lengths and ranges and calls these functions. The ESPHome components implement them.
//
// Plain C++, no ESPHome or ESP-IDF headers. The host tests are in tests/test_ble_protocol.cpp.
#pragma once

#include <cstddef>
#include <cstdint>

#include "bytes.h"
#include "heater.h"

namespace esphome {
namespace flamekeeper {
namespace history {
class Store;
}

enum class Transport : uint8_t { BLUETOOTH = 0, WIFI = 1, RELAY = 2, HTTP_API = 3 };
enum class WifiState : uint8_t { OFF = 0, CONNECTING = 1, CONNECTED = 2, FAILED = 3 };
enum class HaState : uint8_t { OFF = 0, WAITING = 1, CONNECTED = 2 };

static const size_t SSID_MAX = 32;
// The board's host name on the network: its mDNS name without ".local" (the ESPHome name).
static const size_t HOST_NAME_MAX = 31;
static const size_t WIFI_PASSWORD_MIN = 8;  // 0 = an open network
static const size_t WIFI_PASSWORD_MAX = 63;
static const size_t HA_KEY_SIZE = 32;
static const size_t KEY_ID_SIZE = 16;
static const size_t KEY_SECRET_SIZE = 32;
// The heater's name (SET_NAME): UTF-8, at most this many bytes. A scan response holds this many
// bytes in full, with the type and length bytes.
static const size_t HEATER_NAME_MAX = 29;

struct WifiStatus {
  WifiState state{WifiState::OFF};
  int8_t rssi{0};      // dBm, 0 when not connected
  uint8_t ip[4]{};     // IPv4, zero when not connected
  char ssid[SSID_MAX + 1]{};
  char host[HOST_NAME_MAX + 1]{};  // the host name in all Wi-Fi states: <host>.local
};

// BOARD_IDS: the board's serial number (none on boards without one) and its two addresses.
static const size_t SERIAL_MAX = 32;
struct BoardIds {
  char serial[SERIAL_MAX + 1]{};  // printable ASCII, empty when the board has none
  uint8_t wifi_mac[6]{};          // as printed, most significant byte first
  uint8_t bluetooth_mac[6]{};     // the public (identity) address, as printed
};

// PAIRINGS: the phone app keys and the Bluetooth bonds on the board.
struct Pairings {
  uint8_t app_keys{0}, app_key_slots{0};  // the support key not counted
  uint8_t bonds{0}, bond_slots{0};
};

static const size_t HTTP_API_TEXT = 22;  // the token as text: base64url of 16 bytes

// All that Info (1001) reports in addition to the heater's capabilities.
struct BoardInfo {
  // Bluetooth only (0 in Info over Wi-Fi): a pairing waits after failed pairings, and for how long.
  bool pairing_locked{false};
  uint16_t pairing_wait_s{0};
  WifiState wifi{WifiState::OFF};
  bool pin_changed{false};
  bool configured{false};  // the heater was set up (Info flags bit 2)
  HaState ha{HaState::OFF};
  bool can_update{false};     // capability bit 8: board firmware updates from the app
  bool has_relay{false};      // capability bit 9: the internet relay
  bool has_http_api{false};   // capability bit 12: the board's web page and HTTP API
  bool has_support{false};    // capability bit 13: remote support access
  uint8_t version[3]{};       // this build: major, minor, patch
  uint32_t build_utc{0};      // the time of this build
  uint8_t safety_version[3]{};  // the safety MCU's firmware (Info tail); 0.0.0 until it answers
  char name[HEATER_NAME_MAX + 1]{};  // the heater's name in use: the user's name, else the board's default
};

// A board firmware update from the app (PROTOCOL.md).
enum class UpdateState : uint8_t { NONE = 0, RECEIVING = 1, RECEIVED = 2, INSTALLING = 3 };
enum class UpdateLast : uint8_t { NOTHING = 0, INSTALLED = 1, ROLLED_BACK = 2, DROPPED = 3 };
static const size_t UPDATE_HASH_SIZE = 32;
static const size_t UPDATE_HEADER_SIZE = 4;   // a data chunk: u32 offset, then the bytes
struct UpdateStatus {
  UpdateState state{UpdateState::NONE};
  uint32_t size{0};
  uint32_t received{0};
  uint8_t sha256[UPDATE_HASH_SIZE]{};
  UpdateLast last{UpdateLast::NOTHING};
};

class BoardUpdater {
 public:
  virtual ~BoardUpdater() = default;
  // offset: the position to send from (0, or the progress of a resumed update).
  virtual Outcome update_begin(uint32_t size, const uint8_t sha256[UPDATE_HASH_SIZE], uint32_t *offset) = 0;
  virtual void update_status(UpdateStatus &out) const = 0;
  virtual Outcome update_finish() = 0;
  virtual void update_abort() = 0;
};

// The same update as one upload from start to end, with no resume and no SHA-256 (the HTTP API). The
// signature in the image covers its bytes.
class UpdateStream {
 public:
  virtual ~UpdateStream() = default;
  virtual Outcome stream_begin(uint32_t size) = 0;
  // The next bytes. The last byte installs the image: OK then means that the board restarts into it.
  // After a refusal, the board has dropped the update.
  virtual Outcome stream_data(const uint8_t *data, size_t len) = 0;
  virtual void stream_drop() = 0;
  virtual void update_status(UpdateStatus &out) const = 0;
  // The build that runs came with an update and has not confirmed itself.
  virtual bool confirming() const = 0;
};

// The connection of a command: a bonded phone, or an app signed in over Wi-Fi.
class Link {
 public:
  virtual ~Link() = default;
  virtual Transport transport() const = 0;
  // Deletes this app's keys. With bond (Bluetooth only), the board also removes this device's bond
  // and closes the link once the result is out.
  virtual Outcome forget_me(bool bond) = 0;
  // Bluetooth only: a new Wi-Fi key for this bonded phone (id, then secret).
  virtual Outcome issue_wifi_key(uint8_t id[KEY_ID_SIZE], uint8_t secret[KEY_SECRET_SIZE]) {
    (void) id;
    (void) secret;
    return Outcome::refuse(Result::BLUETOOTH_ONLY, "only a phone paired over Bluetooth can get a Wi-Fi key");
  }
  // The largest board firmware chunk that this connection accepts (bytes after the offset). 0: none
  // (updates go over Bluetooth only).
  virtual uint16_t update_chunk_max() const { return 0; }
  // The phone key slot of this app: the key that it signed in with, or the key issued to this bonded
  // phone. -1 if it has none.
  virtual int phone_slot() const { return -1; }
  // The support tool signed in with the support key (support.h): only the commands it may send.
  virtual bool support() const { return false; }
};

// Remote support access as the commands see it (PROTOCOL.md).
struct SupportStatus {
  bool on{false};
  bool connected{false};  // a support session is signed in now
  uint8_t hours{0};       // 24 or 168 while on
  uint32_t left_s{0};
  uint32_t end_utc{0};    // 0: not known
  char code[70]{};        // the code for the user ("" when off)
};
class SupportControl {
 public:
  virtual ~SupportControl() = default;
  virtual void support_status(SupportStatus &out) const = 0;
  // hours 0: off; 24 or 168: on. `who` is logged.
  virtual Outcome support_set(uint8_t hours, Source who) = 0;
};

// The internet relay as the commands see it (PROTOCOL.md).
enum class RelayState : uint8_t { OFF = 0, CONNECTING = 1, CONNECTED = 2, REFUSED = 3, NO_INTERNET = 4 };
static const size_t RELAY_HOST_MAX = 63;
struct RelayStatus {
  bool on{false};
  RelayState state{RelayState::OFF};
  bool has_id{false};
  uint8_t id[16]{};
  uint8_t public_key[65]{};  // REL-34: the key the live records are signed with (zeros with no id)
  uint32_t since_s{0xFFFFFFFFu};  // since the last connection; 0 while connected
  char host[RELAY_HOST_MAX + 1]{};  // "" = the default
};
class RelayControl {
 public:
  virtual ~RelayControl() = default;
  virtual void relay_status(RelayStatus &out, uint32_t now) const = 0;
  // host: n bytes, checked before (relay_host_ok). n = 0 selects the default.
  virtual Outcome relay_set(bool on, const uint8_t *host, size_t n) = 0;
};
// A relay host: a name or address with an optional :port; letters, digits, '.', '-', ':'.
inline bool relay_host_ok(const uint8_t *host, size_t len) {
  if (len == 0 || len > RELAY_HOST_MAX || host[0] == '.' || host[0] == '-' || host[0] == ':')
    return false;
  for (size_t i = 0; i < len; i++) {
    const uint8_t c = host[i];
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '-' || c == ':'))
      return false;
  }
  return true;
}

// Push notification preferences, per phone key (PROTOCOL.md).
namespace push {
static const uint16_t DEFAULT_ALERTS = 0x7FEF;  // every alert except bit 4 (thermometer not heard)
static const uint8_t DEFAULT_EVENTS = 0;
static const uint8_t FLAG_ON = 0x01;           // alerts and events on (off: none, the CO alarm too)
static const uint8_t FLAG_LIVE = 0x02;         // the live card on
static const uint8_t FLAG_LIVE_BOARD = 0x04;   // ...for the board's own runs (timer, frost, burn-off)
static const uint8_t FLAG_LIVE_OTHERS = 0x08;  // ...for other runs (other phones, Home Assistant)
static const uint8_t FLAGS_KNOWN = 0x0F;
static const uint8_t DEFAULT_FLAGS = FLAG_ON;  // live cards off until the user turns them on
}  // namespace push
struct PushPrefs {
  uint16_t alerts{push::DEFAULT_ALERTS};
  uint8_t events{push::DEFAULT_EVENTS};  // bits 0-6 (bit 7 ignored)
  uint8_t flags{push::DEFAULT_FLAGS};
};

// The side of the commands (PUSH_PREFS, PUSH_PREFS_GET), for a phone key slot.
class PushControl {
 public:
  virtual ~PushControl() = default;
  virtual bool prefs_get(int slot, PushPrefs &out) const = 0;
  virtual Outcome prefs_set(int slot, const PushPrefs &p) = 0;
};


// Board-wide settings. The command handler checks the length and range of the arguments first.
class BoardSettings {
 public:
  virtual ~BoardSettings() = default;
  virtual Outcome set_pin(uint32_t pin) = 0;
  virtual void wifi_status(WifiStatus &out) const = 0;
  virtual Outcome wifi_set(const uint8_t *ssid, size_t ssid_len, const uint8_t *password, size_t len) = 0;
  virtual Outcome wifi_off() = 0;
  virtual HaState ha_state() const = 0;
  virtual bool ha_key_set() const = 0;
  virtual Outcome ha_set(bool on) = 0;  // restarts the board when it changes
  virtual Outcome ha_key(uint8_t out[HA_KEY_SIZE]) = 0;
  virtual Outcome ha_key_new(uint8_t out[HA_KEY_SIZE]) = 0;
  // FACTORY_RESET, after the checks of its link and of the heater. The board refuses for its own
  // reasons (an update of its firmware). Else it resets as from the button and sends the result
  // before the restart.
  virtual Outcome factory_reset_from_app() {
    return Outcome::refuse(Result::NOT_SUPPORTED, "this board cannot reset itself");
  }
  // Board firmware updates; nullptr when this build does not accept them.
  virtual BoardUpdater *updater() { return nullptr; }
  // The internet relay and push notifications; nullptr when this build has none.
  virtual RelayControl *relay() { return nullptr; }
  virtual PushControl *push() { return nullptr; }
  virtual SupportControl *support() { return nullptr; }
  // The board's web page and HTTP API (http_api.h): the switch and the token, as text of
  // HTTP_API_TEXT characters. A build without them refuses with NOT_SUPPORTED.
  virtual bool http_api_supported() const { return false; }
  virtual uint8_t http_api_flags() const { return 0; }  // the HTTP_API_STATUS byte
  virtual Outcome http_api_set(bool on) {
    (void) on;
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  }
  virtual Outcome http_api_token_new(char out[HTTP_API_TEXT + 1]) {
    (void) out;
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  }
  virtual Outcome http_api_token_revoke() {
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  }
  virtual Outcome http_api_token_required(bool required) {
    (void) required;
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  }
  // The history of readings (HISTORY_READ); nullptr when this board keeps none.
  virtual const history::Store *history() const { return nullptr; }
  // The keys and bonds in use (PAIRINGS); all 0 when this board cannot say.
  virtual void pairings(Pairings &out) const { out = Pairings{}; }
  // The board's serial and addresses (BOARD_IDS); false when this board cannot say.
  virtual bool board_ids(BoardIds &out) const {
    (void) out;
    return false;
  }
  // The heater's name: 0 to HEATER_NAME_MAX bytes of checked UTF-8 (ble::valid_name). An empty name
  // sets the board's default.
  virtual Outcome name_set(const uint8_t *name, size_t len) {
    (void) name;
    (void) len;
    return Outcome::refuse(Result::NOT_SUPPORTED, "the name cannot be set on this board");
  }
  // HA_ROOM_SET: the Home Assistant room temperature sensor, as the "Room temperature sensor" text
  // in Home Assistant sets it. id is checked (Controller::ha_entity_valid); len 0 clears it.
  virtual Outcome set_ha_room_entity(const char *id, size_t len) {
    (void) id;
    (void) len;
    return Outcome::refuse(Result::NOT_SUPPORTED, "no Home Assistant room sensor on this board");
  }
};

}  // namespace flamekeeper
}  // namespace esphome
