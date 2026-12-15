// The board's own settings behind the protocol (PROTOCOL.md), on ESPHome: the PIN, the Wi-Fi
// keys (flamekeeper/access.*), the Wi-Fi setup from the app, Home Assistant on demand, and the factory
// reset. Both transports (Bluetooth, the Wi-Fi WebSocket) use the single instance of the hub.
#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#include <functional>
#include <string>
#include <vector>

#include "access.h"
#include "board.h"
#include "board_update.h"
#include "push.h"
#include "relay_client.h"
#include "support.h"
#include "controller.h"
#include "history.h"
#include "http_api.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"

#include <memory>
#ifdef USE_OTA_SIGNED_VERIFICATION

#include "esphome/components/ota/ota_backend_factory.h"
#endif

namespace esphome {
namespace flamekeeper {

enum class PinSource : uint8_t { PIN_RANDOM, PIN_FIXED, PIN_EFUSE };  // prefix: CONFIGURED is a build macro
enum class HaMode : uint8_t { HA_ALWAYS_ON, HA_FROM_APP };

#ifdef USE_OTA_SIGNED_VERIFICATION
// The other app slot, through the OTA backend of ESPHome. The backend erases as it writes. At the
// end it checks the signature and the image (esp32: signed_ota_verification) and selects the build.
class EspUpdateFlash : public UpdateFlash {
 public:
  uint32_t slot_size() const override;
  uint32_t update_slot() const override;
  bool begin(uint32_t size) override;
  bool write(const uint8_t *data, size_t len) override;
  End end() override;
  void abort() override;
  void restart() override;

 protected:
  ota::OTABackendPtr backend_;
};
#endif

class BoardServices : public BoardSettings, public SupportControl {
 public:
  explicit BoardServices(Controller *controller);

  // --- configuration (from the hub's YAML) ---
  void set_board(uint8_t board) { this->board_ = board; }
  uint8_t board() const { return this->board_; }
  void set_fixed_pin(uint32_t pin) {
    this->configured_pin_ = pin;
    this->pin_source_ = PinSource::PIN_FIXED;
  }
  void set_pin_efuse_key(uint8_t key) {
    this->efuse_key_ = key;
    this->pin_source_ = PinSource::PIN_EFUSE;
  }
  void set_ha_mode(HaMode mode) { this->ha_mode_ = mode; }

  // The hub calls these from its setup (before the setup of the API) and from its loop.
  void setup();
  void loop(uint32_t now);
  void dump_config();

  // --- for the transports ---
  Access &access() { return this->access_; }
  uint32_t pin() const { return this->user_pin_valid_ ? this->user_pin_ : this->label_pin_; }
  void on_pin_change(std::function<void(uint32_t)> &&cb) { this->pin_cbs_.push_back(std::move(cb)); }
  // The Bluetooth service started, or will not start. At boot, the first relay connection waits
  // for this: its TLS handshake uses most of the free heap for a short time.
  void set_bluetooth_settled() { this->bluetooth_settled_ = true; }
  bool bluetooth_settled() const { return this->bluetooth_settled_; }
  void info(BoardInfo &out) const;
  // Records for all connected apps (event 05). Each transport registers one callback.
  void on_record(std::function<void(const uint8_t *, size_t)> &&cb) { this->record_cbs_.push_back(std::move(cb)); }
  // Bluetooth registers how to forget all bonds (factory reset).
  void on_forget_bonds(std::function<void()> &&cb) { this->forget_bonds_ = std::move(cb); }

  // BOOT held for 10 s: sets the settings and access to the factory state, then restarts.
  void factory_reset();
  Outcome factory_reset_from_app() override;

  // --- BoardSettings ---
  Outcome set_pin(uint32_t pin) override;
  void wifi_status(WifiStatus &out) const override;
  Outcome wifi_set(const uint8_t *ssid, size_t ssid_len, const uint8_t *password, size_t len) override;
  Outcome wifi_off() override;
  bool ha_switchable() const override { return this->ha_mode_ == HaMode::HA_FROM_APP; }
  HaState ha_state() const override;
  bool ha_key_set() const override;
  Outcome ha_set(bool on) override;
  Outcome ha_key(uint8_t out[HA_KEY_SIZE]) override;
  Outcome ha_key_new(uint8_t out[HA_KEY_SIZE]) override;
  BoardUpdater *updater() override { return this->board_update(); }
  RelayControl *relay() override { return this->relay_.get(); }
  PushControl *push() override { return this->push_.get(); }
  SupportControl *support() override { return this->support_ ? this : nullptr; }
  // SupportControl
  void support_status(SupportStatus &out) const override;
  Outcome support_set(uint8_t hours, Source who) override;
  // The Wi-Fi transport: a support session signed in (true) or ended (false).
  void support_session(bool open);
  // The board's web page and HTTP API (flamekeeper_net serves them; http_api.h makes the answers).
  HttpApi *web_api() { return this->http_api_.get(); }
  bool http_api_supported() const override { return this->http_api_ != nullptr; }
  uint8_t http_api_flags() const override;
  Outcome http_api_set(bool on) override;
  Outcome http_api_token_new(char out[HTTP_API_TEXT + 1]) override;
  Outcome http_api_token_revoke() override;
  Outcome name_set(const uint8_t *name, size_t len) override;
  // The hub sets the Home Assistant room sensor (the same path as its text entity).
  void on_ha_room_entity(std::function<bool(const char *, size_t)> &&set) { this->ha_room_entity_ = std::move(set); }
  Outcome set_ha_room_entity(const char *id, size_t len) override;
  bool board_ids(BoardIds &out) const override;
  const history::Store *history() const override { return this->history_.get(); }
  // The heater's name in use: the user's name, else the board's default (the name of the build).
  const char *name() const;
  // The push engine (an app signed in, a Bluetooth phone disconnected), or nullptr.
  PushEngine *push_engine() { return this->push_.get(); }
  // The connection logic of the internet relay, for the Wi-Fi transport that carries it.
  RelayClient *relay_client() { return this->relay_.get(); }
  // For the data records of the transports; nullptr when this build accepts no updates from the app.
  BoardUpdate *board_update() {
#ifdef USE_OTA_SIGNED_VERIFICATION
    return this->update_.get();
#else
    return nullptr;
#endif
  }

 protected:
  void load_pin_();
  void save_access_();
  void broadcast_(const uint8_t *data, size_t len);
  void wifi_change_done_(bool ok, const char *why);
  void wifi_restore_old_();
  void store_network_(const std::string &ssid, const std::string &password);
  void restart_soon_(const char *why);

  Controller *controller_;
  std::function<bool(const char *, size_t)> ha_room_entity_;
  uint8_t board_{2};
  Access access_;

  PinSource pin_source_{PinSource::PIN_RANDOM};
  uint32_t configured_pin_{0};
  uint8_t efuse_key_{0};
  uint32_t label_pin_{0};
  uint32_t key_check_{0};
  bool key_check_valid_{false};
  uint32_t user_pin_{0};
  bool user_pin_valid_{false};

  HaMode ha_mode_{HaMode::HA_ALWAYS_ON};
  bool ha_on_{true};

  // Wi-Fi: 0 as configured (YAML), 1 on with the app's network, 2 off from the app.
  uint8_t wifi_mode_{0};
  bool wifi_changing_{false};
  bool wifi_saw_down_{false};       // the previous connection went down during a change
  bool wifi_reconnect_pending_{false};
  uint32_t wifi_reconnect_at_ms_{0};
  bool wifi_fallback_checked_{false};
  char wifi_boot_[48]{};  // what the board read for Wi-Fi at this start, for /status
  uint32_t wifi_change_ms_{0};
  std::string old_ssid_, old_password_;
  uint8_t old_mode_{0};
  bool old_enabled_{false};
  std::string new_ssid_;

  ESPPreferenceObject keys_pref_, pin_pref_, random_pin_pref_, wifi_pref_, ha_pref_, wifi_fallback_pref_,
      params_retry_pref_, wifi_network_pref_;
  // The reset of the heater's parameters (factory reset): asked, answered, and still to do after a restart.
  bool params_asked_{false};
  bool params_answered_{false};
  bool params_reset_ok_{false};
  bool params_retry_{false};
  uint32_t params_deadline_ms_{0};
  uint32_t params_next_ms_{0};
  std::vector<std::function<void(uint32_t)>> pin_cbs_;
  std::vector<std::function<void(const uint8_t *, size_t)>> record_cbs_;
  std::function<void()> forget_bonds_;
  bool resetting_{false};
  bool bluetooth_settled_{false};
  std::unique_ptr<RelayClient> relay_;
  ESPPreferenceObject relay_pref_;
  std::unique_ptr<PushEngine> push_;
  ESPPreferenceObject push_pref_;
  std::unique_ptr<SupportAccess> support_;
  ESPPreferenceObject support_pref_;
  uint8_t support_sessions_{0};
  std::unique_ptr<HttpApi> http_api_;
  ESPPreferenceObject http_api_pref_;
  char name_[HEATER_NAME_MAX + 1]{};  // the user's name, empty for the default
  mutable char default_name_[sizeof("Flamekeeper XXXX")]{};  // made once, from the Bluetooth address
  std::unique_ptr<history::RamRing> history_ram_;
  std::unique_ptr<history::Flash> history_flash_dev_;
  std::unique_ptr<history::FlashRing> history_flash_;
  std::unique_ptr<history::Combined> history_;
  std::unique_ptr<history::Recorder> history_rec_;
  uint32_t history_ms_{0};
  ESPPreferenceObject history_seq_pref_;  // the next record number, saved each 10 min
  uint32_t history_seq_ms_{0};
  uint32_t history_seq_saved_{0};
  ESPPreferenceObject name_pref_;
#ifdef USE_OTA_SIGNED_VERIFICATION
  EspUpdateFlash update_flash_;
  std::unique_ptr<BoardUpdate> update_;
  ESPPreferenceObject update_pref_;
#endif
};

}  // namespace flamekeeper
}  // namespace esphome

#endif  // USE_ESP32
