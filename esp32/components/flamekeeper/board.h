// What the apps can ask of the board itself, beside the heater (PROTOCOL.md): the PIN, Wi-Fi,
// Home Assistant, and the connection the command came in on. The command handler
// (ble_protocol.h) checks lengths and ranges and calls these; the ESPHome components implement them.
//
// Plain C++, no ESPHome or ESP-IDF headers (host-tested through tests/test_ble_protocol.cpp).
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
// The board's host name on the network (its mDNS name without ".local"; the ESPHome name).
static const size_t HOST_NAME_MAX = 31;
static const size_t WIFI_PASSWORD_MIN = 8;  // 0 = an open network
static const size_t WIFI_PASSWORD_MAX = 63;
static const size_t HA_KEY_SIZE = 32;
static const size_t KEY_ID_SIZE = 16;
static const size_t KEY_SECRET_SIZE = 32;
// The heater's name (SET_NAME): UTF-8, at most this many bytes, the most a scan response carries
// whole beside its type and length.
static const size_t HEATER_NAME_MAX = 29;

struct WifiStatus {
  WifiState state{WifiState::OFF};
  int8_t rssi{0};      // dBm, 0 when not connected
  uint8_t ip[4]{};     // IPv4, zero when not connected
  char ssid[SSID_MAX + 1]{};
  char host[HOST_NAME_MAX + 1]{};  // the host name, whatever the Wi-Fi state: <host>.local
};

// BOARD_IDS: the board's serial number (none on boards without one) and its two addresses.
static const size_t SERIAL_MAX = 32;
struct BoardIds {
  char serial[SERIAL_MAX + 1]{};  // printable ASCII, empty when the board has none
  uint8_t wifi_mac[6]{};          // as printed, most significant byte first
  uint8_t bluetooth_mac[6]{};     // the public (identity) address, as printed
};

// Everything Info (1001) reports beyond the heater's capabilities.
static const size_t HTTP_API_TEXT = 22;  // the token and link code as text: base64url of 16 bytes

struct BoardInfo {
  // Bluetooth's own (0 in Info over Wi-Fi): new pairings wait after failed ones, and how long.
  bool pairing_locked{false};
  uint16_t pairing_wait_s{0};
  WifiState wifi{WifiState::OFF};
  bool pin_changed{false};
  HaState ha{HaState::OFF};
  bool ha_switchable{false};  // capability bit 6: Home Assistant can be switched from the app
  bool can_update{false};     // capability bit 8: board firmware updates from the app
  bool has_relay{false};      // capability bit 9: the internet relay
  bool has_http_api{false};   // capability bit 12: the board's web page and HTTP API
  uint8_t version[3]{};       // this build: major, minor, patch
  uint32_t build_utc{0};      // ...and when it was built
  char name[HEATER_NAME_MAX + 1]{};  // the heater's name in effect: the user's, else the board's default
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
  // offset: where to send from (0, or a resumed update's progress).
  virtual Outcome update_begin(uint32_t size, const uint8_t sha256[UPDATE_HASH_SIZE], uint32_t *offset) = 0;
  virtual void update_status(UpdateStatus &out) const = 0;
  virtual Outcome update_finish() = 0;
  virtual void update_abort() = 0;
};

// The connection a command came in on: a bonded phone, or an app signed in over Wi-Fi.
class Link {
 public:
  virtual ~Link() = default;
  virtual Transport transport() const = 0;
  // Deletes this app's bond (Bluetooth) or its key (Wi-Fi), then disconnects.
  virtual Outcome forget_me() = 0;
  // Bluetooth only: a new Wi-Fi key for this bonded phone (id, then secret).
  virtual Outcome issue_wifi_key(uint8_t id[KEY_ID_SIZE], uint8_t secret[KEY_SECRET_SIZE]) {
    (void) id;
    (void) secret;
    return Outcome::refuse(Result::BLUETOOTH_ONLY, "only a phone paired over Bluetooth can get a Wi-Fi key");
  }
  // The largest board firmware chunk this connection takes (bytes after the offset); 0: none
  // (updates go over Bluetooth only).
  virtual uint16_t update_chunk_max() const { return 0; }
  // The phone key slot of this app (the key it signed in with, or the one issued to this bonded
  // phone), -1 if it has none.
  virtual int phone_slot() const { return -1; }
};

// The internet relay as the commands see it (PROTOCOL.md).
enum class RelayState : uint8_t { OFF = 0, CONNECTING = 1, CONNECTED = 2, REFUSED = 3, NO_INTERNET = 4 };
static const size_t RELAY_HOST_MAX = 63;
struct RelayStatus {
  bool on{false};
  RelayState state{RelayState::OFF};
  bool has_id{false};
  uint8_t id[16]{};
  uint32_t since_s{0xFFFFFFFFu};  // since the last connection; 0 while connected
  char host[RELAY_HOST_MAX + 1]{};  // "" = the default
};
class RelayControl {
 public:
  virtual ~RelayControl() = default;
  virtual void relay_status(RelayStatus &out, uint32_t now) const = 0;
  // host: n bytes, already checked (relay_host_ok); n = 0 the default.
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
static const uint16_t DEFAULT_ALERTS = 0x3FEF;  // every alert but bit 4 (thermometer not heard)
static const uint8_t DEFAULT_EVENTS = 0;
static const uint8_t FLAG_ON = 0x01;           // notifications on (off: nothing but the CO alarm)
static const uint8_t FLAG_LIVE = 0x02;         // the live card on
static const uint8_t FLAG_LIVE_BOARD = 0x04;   // ...for the board's own runs (timer, frost, burn-off)
static const uint8_t FLAG_LIVE_OTHERS = 0x08;  // ...for others' runs (other phones, Home Assistant, the panel)
static const uint8_t FLAGS_KNOWN = 0x0F;
static const uint8_t DEFAULT_FLAGS = FLAG_ON | FLAG_LIVE | FLAG_LIVE_BOARD;
}  // namespace push
struct PushPrefs {
  uint16_t alerts{push::DEFAULT_ALERTS};
  uint8_t events{push::DEFAULT_EVENTS};  // bits 0-6 (bit 7 ignored)
  uint8_t flags{push::DEFAULT_FLAGS};
};

// The commands' side (PUSH_PREFS, PUSH_PREFS_GET), on a phone key slot.
class PushControl {
 public:
  virtual ~PushControl() = default;
  virtual bool prefs_get(int slot, PushPrefs &out) const = 0;
  virtual Outcome prefs_set(int slot, const PushPrefs &p) = 0;
};


// Board-wide settings. Arguments arrive checked for length and range.
class BoardSettings {
 public:
  virtual ~BoardSettings() = default;
  virtual Outcome set_pin(uint32_t pin) = 0;
  virtual void wifi_status(WifiStatus &out) const = 0;
  virtual Outcome wifi_set(const uint8_t *ssid, size_t ssid_len, const uint8_t *password, size_t len) = 0;
  virtual Outcome wifi_off() = 0;
  virtual bool ha_switchable() const = 0;
  virtual HaState ha_state() const = 0;
  virtual bool ha_key_set() const = 0;
  virtual Outcome ha_set(bool on) = 0;  // restarts the board when it changes
  virtual Outcome ha_key(uint8_t out[HA_KEY_SIZE]) = 0;
  virtual Outcome ha_key_new(uint8_t out[HA_KEY_SIZE]) = 0;
  // Board firmware updates; nullptr when this build takes none.
  virtual BoardUpdater *updater() { return nullptr; }
  // The internet relay and push notifications; nullptr when this build has none.
  virtual RelayControl *relay() { return nullptr; }
  virtual PushControl *push() { return nullptr; }
  // The board's web page and HTTP API (http_api.h): the switch, its token and the page's one-time
  // link code, as text of HTTP_API_TEXT characters. Refused with NOT_SUPPORTED on a build without it.
  virtual bool http_api_supported() const { return false; }
  virtual uint8_t http_api_flags() const { return 0; }  // bit 0 on, bit 1 a token, bit 2 a link code waits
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
  virtual Outcome http_api_link_code(char out[HTTP_API_TEXT + 1]) {
    (void) out;
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  }
  // The history of readings (HISTORY_READ); nullptr when this board keeps none.
  virtual const history::Store *history() const { return nullptr; }
  // The board's serial and addresses (BOARD_IDS); false when this board cannot say.
  virtual bool board_ids(BoardIds &out) const {
    (void) out;
    return false;
  }
  // The heater's name: 0 to HEATER_NAME_MAX bytes of checked UTF-8 (ble::valid_name); empty puts the
  // board's default back.
  virtual Outcome name_set(const uint8_t *name, size_t len) {
    (void) name;
    (void) len;
    return Outcome::refuse(Result::NOT_SUPPORTED, "the name cannot be set on this board");
  }
};

}  // namespace flamekeeper
}  // namespace esphome
