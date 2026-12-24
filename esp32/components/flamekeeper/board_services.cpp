#include "board_services.h"

#ifdef USE_ESP32

#include <esp_random.h>
#include <soc/soc_caps.h>

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "automation.h"
#include "ble_protocol.h"
#include "crypto.h"
#include "kept_memory.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "pairing.h"
#include "settings_sync.h"

#include <esp_attr.h>
#include <esp_efuse.h>
#include <esp_efuse_table.h>
#include <esp_flash_encrypt.h>
#include <esp_secure_boot.h>
#ifdef USE_LOGGER_UART_SELECTION_USB_SERIAL_JTAG
#include <driver/usb_serial_jtag.h>
#endif
#include <esp_partition.h>
#include <esp_mac.h>
#if SOC_HMAC_SUPPORTED
#include <esp_hmac.h>
#endif
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif
#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif
#ifdef USE_MDNS
#include <mdns.h>
#endif
#ifdef USE_OTA_SIGNED_VERIFICATION
#include <esp_ota_ops.h>
#endif

// The app sets the Home Assistant keys only when the YAML does not fix the key.
#if defined(USE_API) && defined(USE_API_NOISE) && !defined(USE_API_NOISE_PSK_FROM_YAML)
#define FK_HA_KEYS
#endif

namespace esphome {
namespace flamekeeper {

static const char *const TAG = "flamekeeper.board";
static const uint32_t WIFI_CHANGE_MS = 60000;  // the time a new network has to connect
static_assert(WIFI_CHANGE_MS == 60000, "the fallback text says 60 s");
static const uint32_t RESET_DELAY_MS = 3000;   // time for the stop to get to the heater before the restart
static const uint32_t RESET_WAIT_MS = 8000;    // ... and for the heater's answer to its parameter reset
static const uint32_t PARAMS_RETRY_MS = 10000; // after the restart: the interval between requests
static const uint32_t PARAMS_RETRY_MAGIC = 0x50445231;  // "PDR1": the heater's reset is still to do

namespace {
struct PinPref {
  uint32_t magic;  // PIN_MAGIC: a PIN the user set
  uint32_t pin;
};
static const uint32_t PIN_MAGIC = 0x50494E31;  // "PIN1"
// The network in use before a Wi-Fi change from an app. The board keeps it until it confirms or undoes
// the change. Thus a restart during the trial goes back to this network.
struct WifiFallbackPref {
  char ssid[33];
  char password[65];
  uint8_t mode;
  uint8_t enabled;
  uint32_t check;
};
static const uint32_t WIFI_FALLBACK_CHECK = 0x57464231;  // "WFB1"
// The network an app set. The board keeps it under its own key: ESPHome keys its own copy with the
// hash of the build's configuration, so each firmware update would lose it, and ESPHome makes that
// copy only once Wi-Fi has started (a board with Wi-Fi off at boot would not save it at all).
struct WifiNetworkPref {
  char ssid[33];
  char password[65];
  uint32_t check;
};
static const uint32_t WIFI_NETWORK_CHECK = 0x57464E31;  // "WFN1"

struct KeysPref {
  uint8_t data[Access::SERIALIZED_MAX];
};
// The format of this preference with browser keys: the board reads it once, then saves it as above.
struct OldKeysPref {
  uint8_t data[Access::OLD_SERIALIZED_SIZE];
};
// The web page and HTTP API: the switch and the token (http_api.h).
struct HttpApiPref {
  uint8_t data[HttpApi::SERIALIZED_SIZE];
};
// The history ring, the end of the hour sampled after a run, and the live card through a restart are
// in the board's single kept block (kept_memory.h). Their places are fixed: no other change moves them.
// More records than 10 minutes can add (40 samples and their markers).
static const uint32_t HISTORY_SEQ_MARGIN = 200;

// The partition of the flash ring ("history", only on boards with one in the partition table).
class PartitionFlash : public history::Flash {
 public:
  explicit PartitionFlash(const esp_partition_t *p) : p_(p) {}
  size_t size() const override { return this->p_->size; }
  bool read(size_t offset, uint8_t *out, size_t len) const override {
    return esp_partition_read(this->p_, offset, out, len) == ESP_OK;
  }
  bool write(size_t offset, const uint8_t *data, size_t len) override {
    return esp_partition_write(this->p_, offset, data, len) == ESP_OK;
  }
  bool erase_sector(size_t sector) override {
    return esp_partition_erase_range(this->p_, sector * history::FlashRing::SECTOR, history::FlashRing::SECTOR) == ESP_OK;
  }

 protected:
  const esp_partition_t *p_;
};

// The heater's name (SET_NAME). len 0 selects the board's default.
struct NamePref {
  uint8_t len;
  char data[HEATER_NAME_MAX];
};
// The record of a web password from builds without the HTTP API. The board writes zeros on it once,
// so the password does not stay in flash.
struct OldWebPasswordPref {
  uint8_t len;
  uint8_t data[64];
};
// The link to the board's own command handler for the HTTP API. Its commands come from source 9.
class HttpApiLink : public Link {
 public:
  Transport transport() const override { return Transport::HTTP_API; }
  Outcome forget_me(bool) override { return Outcome::refuse(Result::REFUSED, "not through the HTTP API"); }
};
// The internet relay: on, the host ("" the default) and the board's key pair. A factory reset clears
// all preferences, this one too.
struct RelayPref {
  uint32_t magic;
  uint8_t on;
  uint8_t has_key;
  char host[relay::HOST_MAX + 1];
  uint8_t key[relay::PRIVATE_KEY_SIZE];
};
static const uint32_t RELAY_MAGIC = 0x524C5931;  // "RLY1"

uint32_t restart_at_ms = 0;  // 0: none pending
const char *restart_why = "";
bool reset_pending = false;
uint32_t reset_at_ms = 0;
bool mdns_api_hidden = false;
const char *const WIFI_PLACEHOLDER = "flamekeeper-not-set-up";  // flamekeeper-rev-a2.yaml: never joined

#ifdef FK_HA_KEYS
// ESPHome keeps the API key under this preference (api_server.cpp, NOISE_PSK_PREF_HASH, 2026.10).
const uint32_t API_KEY_PREF = 88491486UL;
bool load_api_key(noise::psk_t &out) {
  api::SavedNoisePsk saved{};
  if (!global_preferences->make_preference<api::SavedNoisePsk>(API_KEY_PREF, true).load(&saved))
    return false;
  bool any = false;
  for (uint8_t b : saved.psk)
    any |= b != 0;  // all zeros = no key
  out = saved.psk;
  crypto::wipe(saved.psk.data(), saved.psk.size());
  return any;
}
#endif
}  // namespace

BoardServices::BoardServices(Controller *controller)
    : controller_(controller), access_([](uint8_t *out, size_t len) { esp_fill_random(out, len); }) {}

Outcome BoardServices::set_ha_room_entity(const char *id, size_t len) {
  if (!this->ha_room_entity_)
    return Outcome::refuse(Result::NOT_SUPPORTED, "no Home Assistant room sensor on this board");
  if (!this->ha_room_entity_(id, len))
    return Outcome::refuse(Result::OUT_OF_RANGE, "an entity id such as sensor.bedroom_temperature");
  return Outcome::ok();
}

void BoardServices::setup() {
  this->keys_pref_ = global_preferences->make_preference<KeysPref>(fnv1_hash("flamekeeper_wifi_keys"), true);
  this->pin_pref_ = global_preferences->make_preference<PinPref>(fnv1_hash("flamekeeper_user_pin"), true);
  this->wifi_pref_ = global_preferences->make_preference<uint8_t>(fnv1_hash("flamekeeper_wifi_mode"), true);
  this->ha_pref_ = global_preferences->make_preference<uint8_t>(fnv1_hash("flamekeeper_ha_on"), true);
  this->wifi_fallback_pref_ =
      global_preferences->make_preference<WifiFallbackPref>(fnv1_hash("flamekeeper_wifi_fallback"), true);
  this->wifi_network_pref_ =
      global_preferences->make_preference<WifiNetworkPref>(fnv1_hash("flamekeeper_wifi_network"), true);
  this->params_retry_pref_ = global_preferences->make_preference<uint32_t>(fnv1_hash("flamekeeper_params_reset"), true);
  uint32_t owed = 0;
  this->params_retry_ = this->params_retry_pref_.load(&owed) && owed == PARAMS_RETRY_MAGIC;
  // The internet relay (off until an app switches it on).
  this->relay_pref_ = global_preferences->make_preference<RelayPref>(fnv1_hash("flamekeeper_relay"), true);
  this->relay_ = std::make_unique<RelayClient>(this->access_, [](uint8_t *out, size_t n) { esp_fill_random(out, n); });
  {
    RelayPref rp{};
    if (this->relay_pref_.load(&rp) && rp.magic == RELAY_MAGIC) {
      rp.host[relay::HOST_MAX] = '\0';
      this->relay_->configure(rp.on != 0, rp.host, rp.has_key ? rp.key : nullptr);
    }
    crypto::wipe(&rp, sizeof(rp));
  }
  this->relay_->on_settings([this]() {
    RelayPref rp{};
    rp.magic = RELAY_MAGIC;
    rp.on = this->relay_->on() ? 1 : 0;
    std::strncpy(rp.host, this->relay_->custom_host(), relay::HOST_MAX);
    rp.has_key = this->relay_->identity().valid() ? 1 : 0;
    if (rp.has_key)
      std::memcpy(rp.key, this->relay_->identity().private_key(), relay::PRIVATE_KEY_SIZE);
    this->relay_pref_.save(&rp);
    settings::write();
    crypto::wipe(&rp, sizeof(rp));
  });
  // Push notifications, through the relay. The engine starts to read the event log here, before the hub
  // logs this start. Thus the engine can push "the board restarted".
  if (this->controller_->automation() != nullptr) {
    Automation &a = *this->controller_->automation();
    this->push_ = std::make_unique<PushEngine>(*this->controller_, a, this->access_, *this->relay_,
                                               [](uint8_t *out, size_t n) { esp_fill_random(out, n); });
    this->push_pref_ = global_preferences->make_preference<PushEngine::Saved>(fnv1_hash("flamekeeper_push"), true);
    PushEngine::Saved ps{};
    if (this->push_pref_.load(&ps))
      this->push_->load(ps);
    this->push_->on_save([this](const PushEngine::Saved &s) {
      PushEngine::Saved copy = s;
      this->push_pref_.save(&copy);
      settings::write();
    });
    this->push_->keep_live(kept::block().live);
    this->push_->begin(a.log().newest());
  }
#ifdef USE_OTA_SIGNED_VERIFICATION
  this->update_pref_ =
      global_preferences->make_preference<BoardUpdate::Saved>(fnv1_hash("flamekeeper_board_update"), true);
  this->update_ = std::make_unique<BoardUpdate>(*this->controller_, this->update_flash_);
  BoardUpdate::Saved saved{};
  const bool have = this->update_pref_.load(&saved);
  const esp_partition_t *running = esp_ota_get_running_partition();
  this->update_->load(have ? &saved : nullptr, running != nullptr ? running->address : 0);
  this->update_->on_save([this](const BoardUpdate::Saved &s) {
    BoardUpdate::Saved copy = s;
    this->update_pref_.save(&copy);
    settings::write();
  });
#endif
  // The web page and HTTP API: each write is the command that an app sends, through the command handler.
  this->http_api_ = std::make_unique<HttpApi>(
      *this->controller_, [](uint8_t *out, size_t n) { esp_fill_random(out, n); },
      [this](const uint8_t *in, size_t len, uint8_t *out, size_t cap) {
        static HttpApiLink link;
        return ble::handle_command(in, len, *this->controller_, link, *this, out, cap);
      },
      [this]() {
        Automation *a = this->controller_->automation();
        return a != nullptr ? a->utc(millis()) : uint32_t(0);
      });
  // The history of readings: the ring that a restart keeps, and the flash ring if there is a partition.
  // After a power cut the RAM ring starts again. Its numbering continues from the last number in NVS
  // (saved every 10 minutes) plus more than 10 minutes can add. Thus a number never has two records.
  this->history_seq_pref_ = global_preferences->make_preference<uint32_t>(fnv1_hash("flamekeeper_hist_seq"), true);
  uint32_t hist_seq = 0;
  if (this->history_seq_pref_.load(&hist_seq))
    hist_seq += HISTORY_SEQ_MARGIN;
  this->history_ram_ = std::make_unique<history::RamRing>(kept::block().history, kept::HISTORY_WORDS, hist_seq);
  const esp_partition_t *hp_part =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "history");
  if (hp_part != nullptr) {
    this->history_flash_dev_ = std::make_unique<PartitionFlash>(hp_part);
    this->history_flash_ = std::make_unique<history::FlashRing>(*this->history_flash_dev_);
    if (!this->history_flash_->begin())
      this->history_flash_.reset();
  }
  this->history_ = std::make_unique<history::Combined>(*this->history_ram_, this->history_flash_.get());
  this->history_rec_ = std::make_unique<history::Recorder>(*this->history_, kept::block().history_after_run);
  ESP_LOGI(TAG, "History: %u records in memory (%s)%s, records %u to %u", unsigned(this->history_ram_->capacity()),
           this->history_ram_->kept() ? "kept" : "new",
           this->history_flash_ ? ", and a flash ring" : "", unsigned(this->history_->oldest_seq()),
           unsigned(this->history_->next_seq()));

  this->name_pref_ = global_preferences->make_preference<NamePref>(fnv1_hash("flamekeeper_name"), true);
  {
    NamePref np{};
    if (this->name_pref_.load(&np) && np.len <= HEATER_NAME_MAX && ble::valid_name(reinterpret_cast<uint8_t *>(np.data), np.len))
      memcpy(this->name_, np.data, np.len);
  }
  this->http_api_->set_name(this->name());
  BoardInfo build;
  this->info(build);
  this->http_api_->set_firmware(build.version, build.build_utc);
  this->http_api_->set_updates(this->board_update());
  this->http_api_pref_ = global_preferences->make_preference<HttpApiPref>(fnv1_hash("flamekeeper_http_api"), true);
  {
    HttpApiPref hp{};
    if (this->http_api_pref_.load(&hp))
      this->http_api_->deserialize(hp.data, sizeof(hp.data));
    this->http_api_->clean();
    crypto::wipe(&hp, sizeof(hp));
    ESPPreferenceObject old_web =
        global_preferences->make_preference<OldWebPasswordPref>(fnv1_hash("flamekeeper_web_password"), true);
    OldWebPasswordPref ow{};
    if (old_web.load(&ow) && ow.len != 0) {
      OldWebPasswordPref zero{};
      old_web.save(&zero);
      ESP_LOGI(TAG, "The old web password is erased");
    }
    crypto::wipe(&ow, sizeof(ow));
  }

  // The heater's answer to "parameters to defaults" (factory reset, or the retry after it).
  this->controller_->on_event([this](Event e, Result r, uint16_t, const char *) {
    if (e != Event::PARAMS_DEFAULTS)
      return;
    this->params_answered_ = true;
    // Not supported: this heater has no parameters to reset over the link; nothing more to do.
    this->params_reset_ok_ = r == Result::OK || r == Result::NOT_SUPPORTED;
  });

  // ESP32 preferences load nothing when the stored length differs. Thus a record with browser keys
  // fails the first load, and the second load reads it at its own length.
  KeysPref keys{};
  if (this->keys_pref_.load(&keys)) {
    this->access_.deserialize(keys.data, sizeof(keys.data));
  } else {
    OldKeysPref old{};
    if (this->keys_pref_.load(&old) && this->access_.deserialize_old(old.data, sizeof(old.data))) {
      ESP_LOGI(TAG, "Wi-Fi keys moved to the new format: %u phone app key(s) kept", this->access_.count(KeyKind::APP));
      this->save_access_();
    }
    crypto::wipe(&old, sizeof(old));
  }
  crypto::wipe(&keys, sizeof(keys));
  this->load_pin_();

  // Remote support access, after the key table: its key goes into a free slot.
  this->support_ = std::make_unique<SupportAccess>(this->access_, [](uint8_t *out, size_t n) { esp_fill_random(out, n); });
  this->support_pref_ = global_preferences->make_preference<SupportAccess::Saved>(fnv1_hash("flamekeeper_support"), true);
  {
    SupportAccess::Saved sp{};
    if (this->support_pref_.load(&sp))
      this->support_->load(sp, millis());
    crypto::wipe(&sp, sizeof(sp));
    if (this->support_->on())
      ESP_LOGI(TAG, "Remote support access is on: %u s left", unsigned(this->support_->left_s()));
  }
  this->controller_->on_refresh([this](Status &s) { s.support_on = this->support_->on(); });

  // Wi-Fi: as configured (a network in the YAML), the app's network, or off.
  uint8_t mode = 0;
  const bool mode_read = this->wifi_pref_.load(&mode);
  if (mode_read && mode <= 2)
    this->wifi_mode_ = mode;
#ifdef USE_WIFI
  if (wifi::global_wifi_component != nullptr) {
    WifiNetworkPref net{};
    const bool net_read = this->wifi_network_pref_.load(&net);
    const char *net_word = !net_read                         ? "none"
                           : net.check != WIFI_NETWORK_CHECK ? "bad"
                           : net.ssid[0] == 0                ? "empty"
                                                             : "own";
    if (net_read && net.check == WIFI_NETWORK_CHECK && net.ssid[0] != 0) {
      net.ssid[sizeof(net.ssid) - 1] = 0;
      net.password[sizeof(net.password) - 1] = 0;
      wifi::WiFiAP ap;
      ap.set_ssid(net.ssid);
      ap.set_password(net.password);
      wifi::global_wifi_component->set_sta(ap);  // before Wi-Fi starts
    }
    crypto::wipe(&net, sizeof(net));
    snprintf(this->wifi_boot_, sizeof(this->wifi_boot_), "mode %s network %s fallback none",
             mode_read ? (this->wifi_mode_ == 1 ? "on" : this->wifi_mode_ == 2 ? "off" : "yaml") : "unread", net_word);
    ESP_LOGI(TAG, "Wi-Fi at start: %s", this->wifi_boot_);
    this->controller_->on_refresh([this](Status &s) { s.wifi_boot = this->wifi_boot_; });
    // Wi-Fi on or off is applied in loop(): the Wi-Fi component sets up after the hub, and enable()
    // does nothing before that setup.
  }
#endif

  // Home Assistant: off until the app switches it on.
  {
    uint8_t on = 0;
    this->ha_on_ = this->ha_pref_.load(&on) && on == 1;
#ifdef USE_API
    if (!this->ha_on_ && api::global_api_server != nullptr) {
      // This occurs before the setup of the API (the hub sets up first): the API never listens.
      api::global_api_server->mark_failed();
      ESP_LOGI(TAG, "Home Assistant is off (switch it on from the app)");
    }
#endif
  }
}

void BoardServices::load_pin_() {
  bool from_key = false;
#if SOC_HMAC_SUPPORTED
  esp_efuse_block_t block = esp_efuse_block_t(EFUSE_BLK_KEY0 + this->efuse_key_);
  if (esp_efuse_get_key_purpose(block) == ESP_EFUSE_KEY_PURPOSE_HMAC_UP) {
    hmac_key_id_t key = hmac_key_id_t(HMAC_KEY0 + this->efuse_key_);
    const PinHmac hmac = [key](const uint8_t *msg, size_t len, uint8_t out[32]) {
      return esp_hmac_calculate(key, msg, len, out) == ESP_OK;
    };
    uint32_t pin = 0;
    if (label_pin(hmac, &pin)) {
      this->label_pin_ = pin;
      this->key_check_valid_ = key_check(hmac, &this->key_check_);
      from_key = true;
      this->pin_from_key_ = true;
      // INFO: the release builds log no CONFIG lines, and tools/provision.py reads this line.
      if (this->key_check_valid_)
        ESP_LOGI(TAG, "PIN: from the eFuse board key. Board key check: %08" PRIx32, this->key_check_);
      else
        ESP_LOGI(TAG, "PIN: from the eFuse board key. Board key check: failed");
    } else {
      ESP_LOGE(TAG, "The HMAC peripheral failed: using the fixed PIN of an unprovisioned board");
    }
  } else {
    ESP_LOGW(TAG, "eFuse key %u holds no board key (not provisioned): using the fixed PIN", this->efuse_key_);
  }
#else
  ESP_LOGE(TAG, "This chip has no HMAC peripheral: using the fixed PIN");
#endif
  if (!from_key)
    this->label_pin_ = UNPROVISIONED_PIN;  // never logged
  PinPref p{};
  this->user_pin_valid_ = this->pin_pref_.load(&p) && p.magic == PIN_MAGIC && passkey_valid(p.pin);
  this->user_pin_ = this->user_pin_valid_ ? p.pin : 0;
}

void BoardServices::dump_config() {
  ESP_LOGCONFIG(TAG, "Board services:");
  ESP_LOGCONFIG(TAG, "  PIN: %s%s", this->key_check_valid_ ? "from the eFuse board key" : "fixed (not provisioned)",
                this->user_pin_valid_ ? " (changed by the user)" : "");
  if (this->key_check_valid_)
    ESP_LOGCONFIG(TAG, "  Board key check: %08" PRIx32, this->key_check_);
  ESP_LOGCONFIG(TAG, "  Wi-Fi keys: %u phone apps", this->access_.count(KeyKind::APP));
  if (this->relay_) {
    char id[relay::ID_TEXT_SIZE + 1] = "(none yet)";
    if (this->relay_->identity().valid())
      relay::id_text(this->relay_->identity().id(), id);
    ESP_LOGCONFIG(TAG, "  Internet relay: %s, host %s, board id %s", this->relay_->on() ? "on" : "off",
                  this->relay_->host(), id);
  }
#ifdef USE_OTA_SIGNED_VERIFICATION
  UpdateStatus us;
  this->update_->update_status(us);
  static const char *const LAST[] = {"none yet", "installed", "rolled back", "dropped"};
  ESP_LOGCONFIG(TAG, "  Firmware updates from the app: signed images only, slot %u bytes; last update: %s",
                unsigned(this->update_flash_.slot_size()), LAST[uint8_t(us.last) & 3]);
#else
  ESP_LOGCONFIG(TAG, "  Firmware updates from the app: off (no signed_ota_verification in this build)");
#endif
  if (this->history_)
    ESP_LOGCONFIG(TAG, "  History: %u records in memory (%s at start)%s; oldest record %u, next %u",
                  unsigned(this->history_ram_->capacity()), this->history_ram_->kept() ? "kept" : "new",
                  this->history_flash_ ? ", and a flash ring" : "", unsigned(this->history_->oldest_seq()),
                  unsigned(this->history_->next_seq()));
  ESP_LOGCONFIG(TAG, "  Home Assistant: %s",
                this->ha_on_ ? "on (from the app)" : "off");
}

void BoardServices::loop(uint32_t now) {
  settings::loop(now);
  this->usb_poll_();
  if (this->history_rec_ && now - this->history_ms_ >= 1000) {
    this->history_ms_ = now;
    Automation *a = this->controller_->automation();
    this->history_rec_->tick(now, a != nullptr ? a->utc(now) : 0, a != nullptr && a->clock_trusted(),
                             this->controller_->status());
    this->history_->flush();
    const uint32_t next = this->history_->next_seq();
    if (next != this->history_seq_saved_ && now - this->history_seq_ms_ >= 10 * 60 * 1000) {
      this->history_seq_ms_ = now;
      this->history_seq_saved_ = next;
      this->history_seq_pref_.save(&next);
    }
  }
  if (this->push_)
    this->push_->loop(now);
#ifdef USE_OTA_SIGNED_VERIFICATION
  this->update_->loop(now);
#endif
  if (this->access_.dirty())
    this->save_access_();
  if (this->support_) {
    Automation *a = this->controller_->automation();
    const uint8_t end = this->support_->loop(now, a != nullptr && a->clock_trusted() ? a->utc(now) : 0);
    if (end != 0) {
      const bool over = end == uint8_t(SupportAccess::End::TIME_OVER);
      ESP_LOGI(TAG, "Remote support access ended: %s", over ? "its time is over" : "its key was removed");
      if (a != nullptr)
        a->log_event(LogKind::SUPPORT, Source::NONE,
                     uint16_t(over ? SupportLog::TIME_OVER : SupportLog::TURNED_OFF), 0);
    }
    if (this->support_->dirty()) {
      SupportAccess::Saved sp = this->support_->saved();
      this->support_pref_.save(&sp);
      settings::write();
      crypto::wipe(&sp, sizeof(sp));
      this->support_->clean();
    }
  }
  if (this->http_api_ && this->http_api_->dirty()) {
    HttpApiPref hp{};
    this->http_api_->serialize(hp.data);
    this->http_api_pref_.save(&hp);
    settings::write();
    crypto::wipe(&hp, sizeof(hp));
    this->http_api_->clean();
  }

#if defined(USE_MDNS) && defined(USE_API)
  // Home Assistant off: remove the API service from mDNS after ESPHome announces it.
  if (!this->ha_on_ && !mdns_api_hidden && millis() > 5000) {
    mdns_api_hidden = true;
    mdns_service_remove("_esphomelib", "_tcp");
  }
#endif

#ifdef USE_WIFI
  if (!this->wifi_fallback_checked_ && wifi::global_wifi_component != nullptr &&
      wifi::global_wifi_component->is_ready()) {
    // After the Wi-Fi setup: the stored mode, then a change that a restart interrupted goes back to
    // the previous network.
    this->wifi_fallback_checked_ = true;
    if (this->wifi_mode_ == 1)
      wifi::global_wifi_component->enable();
    else if (this->wifi_mode_ == 2)
      wifi::global_wifi_component->disable();
    WifiFallbackPref fb{};
    if (this->wifi_fallback_pref_.load(&fb) && fb.check == WIFI_FALLBACK_CHECK) {
      fb.ssid[sizeof(fb.ssid) - 1] = 0;
      fb.password[sizeof(fb.password) - 1] = 0;
      this->old_ssid_ = fb.ssid;
      this->old_password_ = fb.password;
      this->old_mode_ = fb.mode;
      this->old_enabled_ = fb.enabled != 0;
      memset(&fb, 0, sizeof(fb));
      ESP_LOGW(TAG, "A Wi-Fi change was cut short by a restart: going back to the old settings");
      char *f = strstr(this->wifi_boot_, "fallback none");
      if (f != nullptr)
        strcpy(f, "fallback restored");
      this->wifi_restore_old_();
    }
  }
  if (this->wifi_reconnect_pending_ && int32_t(now - this->wifi_reconnect_at_ms_) >= 0) {
    this->wifi_reconnect_pending_ = false;
    wifi::global_wifi_component->disable();
    wifi::global_wifi_component->enable();
  }
  if (this->wifi_changing_ && !this->wifi_reconnect_pending_ && wifi::global_wifi_component != nullptr) {
    char ssid[wifi::SSID_BUFFER_SIZE] = {};
    bool connected = wifi::global_wifi_component->is_connected();
    if (!connected)
      this->wifi_saw_down_ = true;  // the previous connection is down: the next connection is a new one
    if (connected)
      wifi::global_wifi_component->wifi_ssid_to(ssid);
    if (connected && this->wifi_saw_down_ && this->new_ssid_ == ssid) {
      this->wifi_change_done_(true, "");
    } else if (now - this->wifi_change_ms_ >= WIFI_CHANGE_MS) {
      this->wifi_change_done_(false, "the new network did not connect within 60 s; the old settings are back");
    }
  }
#endif

  if (reset_pending && int32_t(now - reset_at_ms) >= 0 &&
      (!this->params_asked_ || this->params_answered_ || int32_t(now - this->params_deadline_ms_) >= 0)) {
    reset_pending = false;
    ESP_LOGW(TAG, "Factory reset: every setting and every paired app is forgotten");
    bool owed = !(this->params_answered_ && this->params_reset_ok_);
    if (owed)
      ESP_LOGW(TAG, "The heater did not confirm its parameter reset: asking again after the restart");
    if (this->forget_bonds_)
      this->forget_bonds_();
    this->access_.clear();
    // All ESPHome preferences (Wi-Fi, the API key, entity settings, ours) and the history of readings.
    global_preferences->reset();
    if (this->history_ram_)
      this->history_ram_->clear(0);
    if (this->history_flash_)
      this->history_flash_->reset(0);
    if (owed) {
      uint32_t magic = PARAMS_RETRY_MAGIC;
      this->params_retry_pref_.save(&magic);  // the only thing kept: the heater's reset is still to do
      global_preferences->sync();
    }
    App.safe_reboot();
  }
  // The heater did not confirm a factory reset: ask it again until it answers.
  if (this->params_retry_ && !reset_pending) {
    if (this->params_asked_ && this->params_answered_) {
      this->params_asked_ = false;
      if (this->params_reset_ok_) {
        this->params_retry_ = false;
        uint32_t none = 0;
        this->params_retry_pref_.save(&none);
        settings::write();
        ESP_LOGI(TAG, "The heater's parameters are back to their defaults (owed since the factory reset)");
      }
    }
    if (!this->params_asked_ || int32_t(now - this->params_deadline_ms_) >= 0) {
      if (this->params_next_ms_ == 0 || int32_t(now - this->params_next_ms_) >= 0) {
        this->params_next_ms_ = now + PARAMS_RETRY_MS;
        this->params_answered_ = false;
        this->params_asked_ = this->controller_->heater()->reset_parameters().result == Result::OK;
        this->params_deadline_ms_ = now + RESET_WAIT_MS;
      }
    }
  }
  if (restart_at_ms != 0 && int32_t(now - restart_at_ms) >= 0) {
    ESP_LOGI(TAG, "Restarting: %s", restart_why);
    restart_at_ms = 0;
    App.safe_reboot();
  }
}

void BoardServices::save_access_() {
  KeysPref keys{};
  this->access_.serialize(keys.data, sizeof(keys.data));
  this->keys_pref_.save(&keys);
  memset(&keys, 0, sizeof(keys));
  settings::write();
  this->access_.clean();
}

void BoardServices::info(BoardInfo &out) const {
  WifiStatus w;
  this->wifi_status(w);
  out.wifi = w.state;
  out.pin_changed = this->user_pin_valid_;
  out.configured = this->controller_->configured();
  out.ha = this->ha_state();
#ifdef USE_OTA_SIGNED_VERIFICATION
  out.can_update = true;
#endif
#ifdef ESPHOME_PROJECT_VERSION
  // "major.minor.patch" (the parts after a missing part stay 0)
  const char *v = ESPHOME_PROJECT_VERSION;
  for (int i = 0; i < 3 && *v != '\0'; i++) {
    unsigned n = 0;
    while (*v >= '0' && *v <= '9')
      n = n * 10 + unsigned(*v++ - '0');
    out.version[i] = uint8_t(n > 255 ? 255 : n);
    if (*v != '.')
      break;
    v++;
  }
#endif
  out.build_utc = uint32_t(App.get_build_time());
  out.has_relay = this->relay_ != nullptr;
  out.has_http_api = this->http_api_ != nullptr;
  out.has_support = this->support_ != nullptr;
  strncpy(out.name, this->name(), HEATER_NAME_MAX);
  out.name[HEATER_NAME_MAX] = 0;
  memcpy(out.safety_version, this->controller_->status().mcu_version, 3);
}

void BoardServices::support_status(SupportStatus &out) const {
  out = SupportStatus{};
  out.on = this->support_->on();
  out.connected = this->support_sessions_ != 0;
  out.hours = this->support_->hours();
  out.left_s = out.on ? this->support_->left_s() : 0;
  out.end_utc = this->support_->end_utc();
  if (out.on && this->relay_->identity().valid())
    this->support_->code(this->relay_->identity().id(), out.code);
}

Outcome BoardServices::support_set(uint8_t hours, Source who) {
  Automation *a = this->controller_->automation();
  if (hours == 0) {
    if (this->support_->turn_off()) {
      ESP_LOGI(TAG, "Remote support access turned off (%s)", source_name(who));
      if (a != nullptr)
        a->log_event(LogKind::SUPPORT, who, uint16_t(SupportLog::TURNED_OFF), 0);
    }
    return Outcome::ok();
  }
  if (!SupportAccess::hours_ok(hours))
    return Outcome::refuse(Result::OUT_OF_RANGE, "support access lasts 24 or 168 hours");
  if (!this->relay_->on() || !this->relay_->identity().valid())
    return Outcome::refuse(Result::REFUSED, "turn on internet access first");
  // The code holds no host: a support tool dials the default relay.
  if (this->relay_->custom_host()[0] != 0)
    return Outcome::refuse(Result::REFUSED, "support access needs the default internet relay");
  const uint32_t now = millis();
  const Outcome o =
      this->support_->turn_on(hours, a != nullptr && a->clock_trusted() ? a->utc(now) : 0, now);
  if (o.accepted()) {
    ESP_LOGI(TAG, "Remote support access turned on for %u hours (%s)", unsigned(hours), source_name(who));
    if (a != nullptr)
      a->log_event(LogKind::SUPPORT, who, uint16_t(SupportLog::TURNED_ON), hours);
  }
  return o;
}

void BoardServices::support_session(bool open) {
  if (open)
    this->support_sessions_++;
  else if (this->support_sessions_ != 0)
    this->support_sessions_--;
  Automation *a = this->controller_->automation();
  if (a != nullptr)
    a->log_event(LogKind::SUPPORT, Source::SUPPORT, uint16_t(open ? SupportLog::OPENED : SupportLog::CLOSED), 0);
}

// tools/provision.py sends "status" and a line end on the USB port (logger on USB Serial/JTAG). The
// board answers with one INFO line, "STATUS " and a JSON object, without a restart. The answer only
// reads: it holds no PIN and no key, and nothing on the USB port writes an eFuse.
void BoardServices::usb_poll_() {
#ifdef USE_LOGGER_UART_SELECTION_USB_SERIAL_JTAG
  uint8_t buf[32];
  int n;
  while ((n = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0)) > 0) {
    for (int i = 0; i < n; i++) {
      const char c = char(buf[i]);
      if (c == '\r' || c == '\n') {
        this->usb_line_[this->usb_len_] = 0;
        if (strcmp(this->usb_line_, "status") == 0)
          this->usb_status_();
        else if (strncmp(this->usb_line_, "checkup", 7) == 0 && (this->usb_line_[7] == 0 || this->usb_line_[7] == ' '))
          this->usb_checkup_(this->usb_line_[7] == ' ' ? this->usb_line_ + 8 : "");
        else if (strcmp(this->usb_line_, "selftest") == 0)
          this->usb_self_test_();
        else if (strcmp(this->usb_line_, "latchtest") == 0 || strcmp(this->usb_line_, "latchtest a5") == 0)
          this->usb_latch_test_(this->usb_line_[9] != 0);
        this->usb_len_ = 0;
      } else if (this->usb_len_ < sizeof(this->usb_line_) - 1) {
        this->usb_line_[this->usb_len_++] = c;
      }
    }
  }
#endif
}

// The latch test's steps (LatchTestReading) and the power-up test's latch step, as tools/provision.py
// reads them.
static const char *latch_step_name(uint8_t step) {
  static const char *const NAMES[] = {"none",       "pump_armed",    "close_pins", "pump_tripped", "open_pins",
                                      "power_up_test", "passed",     "failed",     "self_test"};
  return step < 9 ? NAMES[step] : "other";
}
static const char *latch_hold_name(uint8_t hold) {
  return hold == LINK_HOLD_RAN ? "ran" : hold == LINK_HOLD_SKIPPED ? "skipped" : "not_run";
}

void BoardServices::usb_status_() {
  // The 6-byte factory MAC. esp_efuse_mac_get_default writes 8 bytes (EUI-64) on a chip with 802.15.4.
  uint8_t mac[6] = {};
  esp_read_mac(mac, ESP_MAC_EFUSE_FACTORY);
  BoardIds ids;
  this->board_ids(ids);
  for (char &c : ids.serial)
    if (c == '"' || c == '\\')
      c = '?';  // keeps the JSON valid for a serial that production did not write
  Pairings p;
  this->pairings(p);
  const esp_efuse_block_t key = esp_efuse_block_t(EFUSE_BLK_KEY0 + this->efuse_key_);
  const esp_efuse_purpose_t purpose = esp_efuse_get_key_purpose(key);
  const bool key_empty = esp_efuse_key_block_unused(key);
  const bool key_protected = esp_efuse_get_key_dis_read(key) && esp_efuse_get_key_dis_write(key);
  const bool serial_locked = esp_efuse_read_field_bit(ESP_EFUSE_WR_DIS_BLOCK_USR_DATA);
  uint8_t usr[SERIAL_MAX] = {};
  esp_efuse_read_block(EFUSE_BLK3, usr, 0, SERIAL_MAX * 8);
  bool block3_empty = true;
  for (uint8_t b : usr)
    block3_empty = block3_empty && b == 0;
  char check[12] = "null";
  if (this->key_check_valid_)
    snprintf(check, sizeof(check), "\"%08" PRIx32 "\"", this->key_check_);
  const Status &s = this->controller_->status();
  const Heater *h = this->controller_->heater();
  char supply[12] = "null";  // no value while the safety MCU does not answer
  if (s.answering && !std::isnan(s.supply_v))
    snprintf(supply, sizeof(supply), "%.2f", s.supply_v);
  // FIRST_INSTALL's record (McuUpdate::ProbeRecord::Result order).
  static const char *const INSTALL[] = {"none", "running", "no_answer", "done", "failed"};
  char install[120] = "null";
  uint8_t install_result = 0;
  const char *install_text = "";
  if (h != nullptr && h->mcu_install(install_result, install_text)) {
    int n = snprintf(install, sizeof(install), "{\"result\":\"%s\",\"text\":\"",
                     install_result < 5 ? INSTALL[install_result] : "none");
    for (const char *c = install_text; *c != 0 && n < int(sizeof(install)) - 3; c++)
      install[n++] = *c == '"' || *c == '\\' ? '?' : *c;
    install[n++] = '"', install[n++] = '}', install[n] = 0;
  }
#ifdef ESPHOME_PROJECT_VERSION
  const char *version = ESPHOME_PROJECT_VERSION;
#else
  const char *version = "";
#endif
  LatchTestReading lt;
  if (h != nullptr)
    h->latch_test(lt);
  // The safety MCU's own state: null while it does not answer.
  static const char *const CO[] = {"\"not_fitted\"", "\"warming_up\"",   "\"learning\"", "\"ok\"",
                                   "\"alarm\"",      "\"sensor_fault\"", "\"too_cold\""};
  static const char *const RESET[] = {"\"unknown\"",   "\"power_on\"",   "\"watchdog\"", "\"pin\"",
                                      "\"brown_out\"", "\"bootloader\"", "\"software\""};
  const char *co = s.answering && s.co_known && s.co_state < 7 ? CO[s.co_state] : "null";
  const char *reset = s.answering && s.mcu_reset < 7 ? RESET[s.mcu_reset] : "null";
  char fault[6] = "null", fault_reason[6] = "null";
  if (s.answering) {
    snprintf(fault, sizeof(fault), "%u", unsigned(s.fault));
    snprintf(fault_reason, sizeof(fault_reason), "%u", unsigned(s.fault_reason));
  }
  const Automation *a = this->controller_->automation();
  // Names as in tools/provision.py. "mcu_hellos" 0: the safety MCU has not answered yet.
  ESP_LOGI(TAG,
           "STATUS {\"version\":\"%s\",\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"serial\":\"%s\","
           "\"block3_empty\":%s,\"serial_locked\":%s,\"key_block\":%u,\"key_purpose\":%d,\"key_empty\":%s,"
           "\"key_protected\":%s,\"secure_boot\":%s,\"flash_encryption\":%s,\"pin\":\"%s\",\"key_check\":%s,\"app_keys\":%u,\"app_key_slots\":%u,"
           "\"bonds\":%u,\"bond_slots\":%u,\"mcu_hellos\":%" PRIu32 ",\"mcu\":\"%s\",\"mcu_checks\":%u,"
           "\"self_test\":%u,\"self_test_peak_ma\":%u,\"mcu_install\":%s,\"supply_v\":%s,"
           "\"latch_hold\":\"%s\",\"latch_test\":\"%s\",\"co\":%s,\"fault\":%s,\"fault_reason\":%s,\"alerts\":%u,"
           "\"pin_changed\":%s,\"mcu_reset\":%s}",
           version, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], ids.serial, block3_empty ? "true" : "false",
           serial_locked ? "true" : "false", unsigned(this->efuse_key_), int(purpose), key_empty ? "true" : "false",
           key_protected ? "true" : "false", esp_secure_boot_enabled() ? "true" : "false",
           esp_flash_encryption_enabled() ? "true" : "false", this->pin_from_key_ ? "efuse" : "fixed", check, unsigned(p.app_keys),
           unsigned(p.app_key_slots), unsigned(p.bonds), unsigned(p.bond_slots), s.mcu_hellos,
           h != nullptr ? h->firmware_text() : "", unsigned(s.mcu_checks), unsigned(s.self_test_failed),
           unsigned(s.self_test_peak_ma), install, supply, latch_hold_name(lt.hold), latch_step_name(lt.step),
           co, fault, fault_reason, unsigned(a != nullptr ? a->alerts() : 0), this->user_pin_valid_ ? "true" : "false",
           reset);
}

// A refusal in a USB answer: 22 characters of JSON, the code included, and the text. The longest text
// is the one that names the failed self-test checks (LinkClient::refusal_text_, 111 characters).
static const size_t USB_REFUSED_SIZE = 144;

// "selftest" runs the safety MCU's failed start-up self-test again (PMP-13), with the heater off: the
// safety MCU restarts. The answer is one SELFTEST line: the refusal or null, and the number of HELLO
// replies before the restart. The result is in STATUS after a later HELLO.
void BoardServices::usb_self_test_() {
  const uint32_t hellos = this->controller_->status().mcu_hellos;
  const Outcome o = this->controller_->rerun_self_test(Source::USB);
  char refused[USB_REFUSED_SIZE] = "null";
  if (!o.accepted())
    snprintf(refused, sizeof(refused), "{\"code\":%u,\"text\":\"%s\"}", unsigned(o.result), o.reason);
  ESP_LOGI(TAG, "SELFTEST {\"mcu_hellos\":%" PRIu32 ",\"refused\":%s}", hellos, refused);
}

// "latchtest a5" starts the latch test (OVH-18), "latchtest" reads it. The answer is one LATCHTEST
// line: the step, the step it runs or ended in, the failed checks (CHECK_FAIL_*), the readings, and
// the refusal or null.
void BoardServices::usb_latch_test_(bool start) {
  const Outcome o = start ? this->controller_->start_latch_test() : Outcome::ok();
  LatchTestReading r;
  if (this->controller_->heater() != nullptr)
    this->controller_->heater()->latch_test(r);
  char refused[USB_REFUSED_SIZE] = "null";
  if (!o.accepted())
    snprintf(refused, sizeof(refused), "{\"code\":%u,\"text\":\"%s\"}", unsigned(o.result), o.reason);
  else if (r.refused != 0)
    snprintf(refused, sizeof(refused), "{\"code\":%u,\"text\":\"the safety MCU refused the test\"}", unsigned(r.refused));
  ESP_LOGI(TAG,
           "LATCHTEST {\"step\":\"%s\",\"at\":\"%s\",\"failed\":%u,\"latch_hold\":\"%s\",\"armed_ma\":%u,"
           "\"armed_v\":%.2f,\"stopped_v\":%.2f,\"tripped_ma\":%u,\"tripped_v\":%.2f,\"refused\":%s}",
           latch_step_name(r.step), latch_step_name(r.at), unsigned(r.failed), latch_hold_name(r.hold),
           unsigned(r.armed_ma), r.armed_cv / 100.0, r.stopped_cv / 100.0, unsigned(r.tripped_ma), r.tripped_cv / 100.0,
           refused);
}

// "checkup a5" starts the check up (CHK-1: the a5 is the user's confirmation, as over Bluetooth),
// "checkup stop" stops it, "checkup" reads it. The answer is one CHECKUP line: the CHECKUP_STATUS
// record in hex, and the refusal of the last start (the board's, or the safety MCU's in the record),
// kept until the next start, or the refusal of this command.
void BoardServices::usb_checkup_(const char *arg) {
  Automation *a = this->controller_->automation();
  if (a == nullptr)
    return;
  Outcome now = Outcome::ok();
  if (strcmp(arg, "a5") == 0) {
    this->controller_->set_start_not_set_up(true);
    this->usb_refused_ = now = a->checkup().start(Source::USB);
    this->controller_->set_start_not_set_up(false);
  } else if (strcmp(arg, "stop") == 0) {
    if (this->controller_->status().mode != Mode::CHECKUP)
      now = Outcome::refuse(Result::REFUSED, "no check up runs");
    else
      now = this->controller_->set_mode(Mode::OFF, Source::USB);
  } else if (arg[0] != 0) {
    now = Outcome::refuse(Result::NOT_CONFIRMED, "checkup a5 starts it, checkup stop stops it");
  }
  uint8_t rec[Checkup::STATUS_SIZE];
  a->checkup().encode(rec);
  char hex[2 * Checkup::STATUS_SIZE + 1];
  for (size_t i = 0; i < Checkup::STATUS_SIZE; i++)
    snprintf(hex + 2 * i, 3, "%02x", rec[i]);
  char refused[USB_REFUSED_SIZE] = "null";
  const Outcome &shown = !now.accepted() ? now : this->usb_refused_;
  if (!shown.accepted())
    snprintf(refused, sizeof(refused), "{\"code\":%u,\"text\":\"%s\"}", unsigned(shown.result), shown.reason);
  else if (rec[0] == Checkup::ENDED && rec[1] == Checkup::REFUSED)
    snprintf(refused, sizeof(refused), "{\"code\":%u,\"text\":\"the safety MCU refused the start\"}", unsigned(rec[2]));
  ESP_LOGI(TAG, "CHECKUP {\"record\":\"%s\",\"refused\":%s}", hex, refused);
}

void BoardServices::pairings(Pairings &out) const {
  out = Pairings{};
  for (size_t slot = 0; slot < Access::APP_KEYS; slot++)
    if (this->access_.app_key(slot) != nullptr)
      out.app_keys++;
  out.app_key_slots = uint8_t(Access::APP_KEYS);
  out.bonds = this->bonds_;
  out.bond_slots = this->bond_slots_;
}

bool BoardServices::board_ids(BoardIds &out) const {
  out = BoardIds{};
  esp_read_mac(out.wifi_mac, ESP_MAC_WIFI_STA);
  esp_read_mac(out.bluetooth_mac, ESP_MAC_BT);
  // The serial: production writes it into the eFuse user-data block (BLOCK3) with the board key
  // (PROTOCOL.md, The PIN). It is printable ASCII with zero padding.
  uint8_t raw[SERIAL_MAX] = {};
  if (esp_efuse_read_block(EFUSE_BLK3, raw, 0, SERIAL_MAX * 8) != ESP_OK)
    return true;
  size_t n = 0;
  while (n < SERIAL_MAX && raw[n] >= 0x21 && raw[n] <= 0x7E)
    n++;
  bool padded = true;
  for (size_t i = n; i < SERIAL_MAX; i++)
    padded = padded && raw[i] == 0;
  if (n > 0 && padded)
    memcpy(out.serial, raw, n);
  return true;
}

const char *BoardServices::name() const {
  if (this->name_[0] != 0)
    return this->name_;
  // The board's default: "Flamekeeper " and the last four hex digits of its Bluetooth identity
  // address (BOARD_IDS). Each board shows the same name on its sticker.
  if (this->default_name_[0] == 0) {
    uint8_t bt[6] = {};
    esp_read_mac(bt, ESP_MAC_BT);
    snprintf(this->default_name_, sizeof(this->default_name_), "Flamekeeper %02X%02X", bt[4], bt[5]);
  }
  return this->default_name_;
}

Outcome BoardServices::name_set(const uint8_t *name, size_t len) {
  NamePref np{};
  np.len = uint8_t(len);
  memcpy(np.data, name, len);
  memset(this->name_, 0, sizeof(this->name_));
  memcpy(this->name_, name, len);
  this->name_pref_.save(&np);
  settings::write();
  if (this->http_api_)
    this->http_api_->set_name(this->name());
  ESP_LOGI(TAG, "The heater's name: \"%s\"%s", this->name(), len == 0 ? " (the default)" : "");
  return Outcome::ok();
}

#ifdef USE_OTA_SIGNED_VERIFICATION
uint32_t EspUpdateFlash::slot_size() const {
  const esp_partition_t *p = esp_ota_get_next_update_partition(nullptr);
  return p != nullptr ? p->size : 0;
}

uint32_t EspUpdateFlash::update_slot() const {
  const esp_partition_t *p = esp_ota_get_next_update_partition(nullptr);
  return p != nullptr ? p->address : 0;
}

bool EspUpdateFlash::begin(uint32_t size) {
  this->backend_ = ota::make_ota_backend();
  if (this->backend_->begin(size) == ota::OTA_RESPONSE_OK)
    return true;
  ESP_LOGW(TAG, "Firmware update: the update slot could not be prepared");
  this->backend_->abort();
  this->backend_.reset();
  return false;
}

bool EspUpdateFlash::write(const uint8_t *data, size_t len) {
  if (!this->backend_)
    return false;
  // The backend does not change the bytes (ota_backend.h).
  return this->backend_->write(const_cast<uint8_t *>(data), len) == ota::OTA_RESPONSE_OK;
}

UpdateFlash::End EspUpdateFlash::end() {
  if (!this->backend_)
    return End::FAILED;
  const ota::OTAResponseTypes r = this->backend_->end();
  this->backend_->abort();  // safe after end(); frees the resources of a failed end()
  this->backend_.reset();
  if (r == ota::OTA_RESPONSE_OK) {
    ESP_LOGI(TAG, "Firmware update: installed, restarting into it");
    return End::OK;
  }
  ESP_LOGW(TAG, "Firmware update: refused by the OTA check (0x%02X)", unsigned(r));
  switch (r) {
    case ota::OTA_RESPONSE_ERROR_SIGNATURE_INVALID:
    case ota::OTA_RESPONSE_ERROR_UPDATE_END:
    case ota::OTA_RESPONSE_ERROR_MAGIC:
    case ota::OTA_RESPONSE_ERROR_VERSION_DOWNGRADE:
      return End::BAD_IMAGE;
    default:
      return End::FAILED;
  }
}

void EspUpdateFlash::abort() {
  if (this->backend_)
    this->backend_->abort();
  this->backend_.reset();
}

void EspUpdateFlash::restart() { App.safe_reboot(); }
#endif

void BoardServices::broadcast_(const uint8_t *data, size_t len) {
  for (auto &cb : this->record_cbs_)
    cb(data, len);
}

void BoardServices::restart_soon_(const char *why) {
  restart_why = why;
  restart_at_ms = millis() + 1500;  // the result goes out first
  if (restart_at_ms == 0)
    restart_at_ms = 1;
}

Outcome BoardServices::factory_reset() {
  if (reset_pending)
    return Outcome::ok();
  // An update of the safety MCU that runs, or that waits for its confirmation, must finish first:
  // the reset restarts the board and resets the MCU's parameters.
  HeaterStatus hs;
  this->controller_->heater()->read_status(hs);
  if (hs.update_running || hs.update_pending) {
    ESP_LOGW(TAG, "Factory reset refused: a safety MCU update is not complete");
    return Outcome::refuse(Result::BUSY, "a safety MCU update is not complete: try again when it is done");
  }
  ESP_LOGW(TAG, "Factory reset requested: stopping the heater first");
  this->controller_->set_mode(Mode::OFF, Source::BOARD);
  this->relay_->leave();  // the relay forgets the board before the key goes
  this->params_answered_ = false;
  this->params_reset_ok_ = false;
  Outcome o = this->controller_->heater()->reset_parameters();
  this->params_asked_ = o.result == Result::OK;
  if (!this->params_asked_)
    ESP_LOGW(TAG, "The heater's parameters could not be reset now: %s", o.reason);
  reset_pending = true;
  reset_at_ms = millis() + RESET_DELAY_MS;
  this->params_deadline_ms_ = millis() + RESET_WAIT_MS;
  return Outcome::ok();
}

Outcome BoardServices::factory_reset_from_app() {
  if (reset_pending)
    return Outcome::ok();  // a reset is in progress (a repeated command)
  BoardUpdate *u = this->board_update();
  if (u != nullptr) {
    if (u->confirming())
      return Outcome::refuse(Result::BUSY, "the new board firmware is still being checked: try again in a minute");
    UpdateStatus us;
    u->update_status(us);
    if (us.state == UpdateState::INSTALLING)
      return Outcome::refuse(Result::BUSY, "a board firmware update is being installed");
    if (us.state != UpdateState::NONE)
      u->update_abort();  // the reset also removes an upload in progress
  }
  ESP_LOGW(TAG, "Factory reset from the app");
  return this->factory_reset();
}

// ---------------------------------------------------------------- the web page and HTTP API

uint8_t BoardServices::http_api_flags() const {
  return this->http_api_ ? this->http_api_->status_flags() : 0;
}

Outcome BoardServices::http_api_set(bool on) {
  if (!this->http_api_)
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  this->http_api_->set_on(on);
  ESP_LOGI(TAG, "Web page and API switched %s", on ? "on" : "off (its token deleted)");
  return Outcome::ok();
}

Outcome BoardServices::http_api_token_new(char out[HTTP_API_TEXT + 1]) {
  if (!this->http_api_)
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  if (!this->http_api_->on())
    return Outcome::refuse(Result::REFUSED, "switch the web page and API on first");
  this->http_api_->new_token(out);
  ESP_LOGI(TAG, "A new HTTP API token was made; the old one no longer works");
  return Outcome::ok();
}

Outcome BoardServices::http_api_token_revoke() {
  if (!this->http_api_)
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  this->http_api_->revoke_token();
  ESP_LOGI(TAG, "The HTTP API token was revoked");
  return Outcome::ok();
}

Outcome BoardServices::http_api_token_required(bool required) {
  if (!this->http_api_)
    return Outcome::refuse(Result::NOT_SUPPORTED, "no web page and API on this board");
  if (!this->http_api_->on())
    return Outcome::refuse(Result::REFUSED, "switch the web page and API on first");
  this->http_api_->set_token_required(required);
  ESP_LOGI(TAG, "Web page and API: %s", required ? "the token is required" : "no token is required");
  return Outcome::ok();
}

// ---------------------------------------------------------------- BoardSettings

Outcome BoardServices::set_pin(uint32_t pin) {
  PinPref p{PIN_MAGIC, pin};
  if (!this->pin_pref_.save(&p) || !settings::write())
    return Outcome::refuse(Result::REFUSED, "the PIN could not be saved");
  this->user_pin_ = pin;
  this->user_pin_valid_ = true;
  for (auto &cb : this->pin_cbs_)
    cb(pin);
  ESP_LOGI(TAG, "The PIN was changed from an app");
  return Outcome::ok();
}

void BoardServices::wifi_status(WifiStatus &out) const {
  out = WifiStatus{};
  // The mDNS host name is the ESPHome name, never the heater's name (which can be any text).
  strncpy(out.host, App.get_name().c_str(), HOST_NAME_MAX);
#ifdef USE_WIFI
  wifi::WiFiComponent *w = wifi::global_wifi_component;
  if (w == nullptr || w->is_disabled())
    return;
  if (!w->is_connected()) {
    out.state = WifiState::CONNECTING;
    return;
  }
  out.state = WifiState::CONNECTED;
  out.rssi = w->wifi_rssi();
  char ssid[wifi::SSID_BUFFER_SIZE] = {};
  w->wifi_ssid_to(ssid);
  strncpy(out.ssid, ssid, SSID_MAX);
  for (auto &ip : w->wifi_sta_ip_addresses()) {
    if (!ip.is_ip4())
      continue;
    char buf[network::IP_ADDRESS_BUFFER_SIZE];
    unsigned a, b, c, d;
    if (sscanf(ip.str_to(buf), "%u.%u.%u.%u", &a, &b, &c, &d) == 4) {
      out.ip[0] = uint8_t(a), out.ip[1] = uint8_t(b), out.ip[2] = uint8_t(c), out.ip[3] = uint8_t(d);
      break;
    }
  }
#endif
}

Outcome BoardServices::wifi_set(const uint8_t *ssid, size_t ssid_len, const uint8_t *password, size_t len) {
#ifdef USE_WIFI
  wifi::WiFiComponent *w = wifi::global_wifi_component;
  if (w == nullptr)
    return Outcome::refuse(Result::NOT_SUPPORTED, "this board has no Wi-Fi");
  if (this->wifi_changing_)
    return Outcome::refuse(Result::BUSY, "a Wi-Fi change is still being tried");
  // Keep the previous settings in RAM and in flash until the new network connects. A restart during
  // the trial goes back to them.
  wifi::WiFiAP old = w->get_sta();
  this->old_ssid_ = std::string(old.get_ssid().c_str());
  this->old_password_ = std::string(old.get_password().c_str());
  this->old_mode_ = this->wifi_mode_;
  this->old_enabled_ = !w->is_disabled();
  WifiFallbackPref fb{};
  strncpy(fb.ssid, this->old_ssid_.c_str(), sizeof(fb.ssid) - 1);
  strncpy(fb.password, this->old_password_.c_str(), sizeof(fb.password) - 1);
  fb.mode = this->old_mode_;
  fb.enabled = this->old_enabled_ ? 1 : 0;
  fb.check = WIFI_FALLBACK_CHECK;
  this->wifi_fallback_pref_.save(&fb);
  memset(&fb, 0, sizeof(fb));
  // Wi-Fi on goes to flash with the trial: a restart during the trial takes the old mode from the
  // fallback record.
  const uint8_t on = 1;
  this->wifi_pref_.save(&on);
  this->new_ssid_.assign(reinterpret_cast<const char *>(ssid), ssid_len);
  std::string pw(reinterpret_cast<const char *>(password), len);
  this->store_network_(this->new_ssid_, pw);  // writes the preferences at once (the fallback too)
  pw.assign(pw.size(), '\0');
  // A connected board uses new settings only on its next connection. Thus drop the current connection
  // in 0.5 s, so the result of this command gets to an app on Wi-Fi first. For success, the link must
  // go down and then come up on the new network.
  this->wifi_reconnect_at_ms_ = millis() + 500;
  this->wifi_reconnect_pending_ = true;
  this->wifi_saw_down_ = false;
  this->wifi_changing_ = true;
  this->wifi_change_ms_ = millis();
  ESP_LOGI(TAG, "Trying the Wi-Fi network '%s' from an app", this->new_ssid_.c_str());
  return Outcome::ok();
#else
  return Outcome::refuse(Result::NOT_SUPPORTED, "this board has no Wi-Fi");
#endif
}

void BoardServices::wifi_change_done_(bool ok, const char *why) {
  this->wifi_changing_ = false;
  uint8_t out[ble::RESULT_MAX];
  size_t n;
#ifdef USE_WIFI
  wifi::WiFiComponent *w = wifi::global_wifi_component;
  WifiFallbackPref none{};
  this->wifi_fallback_pref_.save(&none);  // confirmed or undone: a restart has nothing to go back to
  if (ok) {
    this->wifi_mode_ = 1;
    this->wifi_pref_.save(&this->wifi_mode_);
    global_preferences->sync();  // at once, as the trial record was: a restart keeps the new network
    this->old_password_.assign(this->old_password_.size(), '\0');
    this->old_password_.clear();
    WifiStatus st;
    this->wifi_status(st);
    n = ble::encode_wifi_event(&st, nullptr, out, sizeof(out));
    ESP_LOGI(TAG, "Connected to the new Wi-Fi network");
  } else {
    this->wifi_restore_old_();
    n = ble::encode_wifi_event(nullptr, why, out, sizeof(out));
    ESP_LOGW(TAG, "Wi-Fi change failed: %s", why);
  }
#else
  (void) ok;
  n = ble::encode_wifi_event(nullptr, why, out, sizeof(out));
#endif
  this->broadcast_(out, n);
}

// Restores the state before a Wi-Fi change from an app: the previous network (or none), on or off.
void BoardServices::wifi_restore_old_() {
#ifdef USE_WIFI
  wifi::WiFiComponent *w = wifi::global_wifi_component;
  bool had_network = !this->old_ssid_.empty() && this->old_ssid_ != WIFI_PLACEHOLDER;
  this->store_network_(had_network ? this->old_ssid_ : std::string(),
                       had_network ? this->old_password_ : std::string());
  w->disable();
  if (this->old_enabled_)
    w->enable();  // reconnects with the previous settings
  this->wifi_mode_ = this->old_mode_;
  this->wifi_pref_.save(&this->wifi_mode_);
  WifiFallbackPref none{};
  this->wifi_fallback_pref_.save(&none);
  settings::write();
  this->old_password_.assign(this->old_password_.size(), '\0');
  this->old_password_.clear();
#endif
}

// The network for ESPHome now and, in the board's own preference, after a restart or an update.
// Written at once, as ESPHome writes its own copy.
void BoardServices::store_network_(const std::string &ssid, const std::string &password) {
#ifdef USE_WIFI
  WifiNetworkPref net{};
  strncpy(net.ssid, ssid.c_str(), sizeof(net.ssid) - 1);
  strncpy(net.password, password.c_str(), sizeof(net.password) - 1);
  net.check = WIFI_NETWORK_CHECK;
  this->wifi_network_pref_.save(&net);
  crypto::wipe(&net, sizeof(net));
  global_preferences->sync();
  wifi::WiFiAP ap;
  ap.set_ssid(ssid);
  ap.set_password(password);
  wifi::global_wifi_component->set_sta(ap);
#else
  (void) ssid;
  (void) password;
#endif
}

Outcome BoardServices::wifi_off() {
#ifdef USE_WIFI
  wifi::WiFiComponent *w = wifi::global_wifi_component;
  if (w == nullptr)
    return Outcome::refuse(Result::NOT_SUPPORTED, "this board has no Wi-Fi");
  this->wifi_changing_ = false;
  this->wifi_reconnect_pending_ = false;
  WifiFallbackPref none{};
  this->wifi_fallback_pref_.save(&none);
  this->store_network_("", "");
  w->disable();
  this->wifi_mode_ = 2;
  this->wifi_pref_.save(&this->wifi_mode_);
  settings::write();
  ESP_LOGW(TAG, "Wi-Fi switched off from an app");
  return Outcome::ok();
#else
  return Outcome::refuse(Result::NOT_SUPPORTED, "this board has no Wi-Fi");
#endif
}

HaState BoardServices::ha_state() const {
  if (!this->ha_on_)
    return HaState::OFF;
#ifdef USE_API
  if (api::global_api_server != nullptr && api::global_api_server->is_connected())
    return HaState::CONNECTED;
#endif
  return HaState::WAITING;
}

bool BoardServices::ha_key_set() const {
#ifdef FK_HA_KEYS
  noise::psk_t psk;
  bool set = load_api_key(psk);
  crypto::wipe(psk.data(), psk.size());
  return set;
#else
  return false;
#endif
}

Outcome BoardServices::ha_set(bool on) {
  if (on == this->ha_on_)
    return Outcome::ok();
#ifdef FK_HA_KEYS
  if (on && !this->ha_key_set()) {
    uint8_t key[HA_KEY_SIZE];
    Outcome o = this->ha_key_new(key);
    crypto::wipe(key, sizeof(key));
    if (o.result != Result::OK)
      return o;
  }
#endif
  uint8_t v = on ? 1 : 0;
  if (!this->ha_pref_.save(&v) || !settings::write())
    return Outcome::refuse(Result::REFUSED, "the setting could not be saved");
  this->restart_soon_(on ? "Home Assistant switched on" : "Home Assistant switched off");
  return Outcome::ok();
}

Outcome BoardServices::ha_key(uint8_t out[HA_KEY_SIZE]) {
#ifdef FK_HA_KEYS
  noise::psk_t psk;
  if (!load_api_key(psk))
    return this->ha_key_new(out);
  memcpy(out, psk.data(), HA_KEY_SIZE);
  crypto::wipe(psk.data(), psk.size());
  return Outcome::ok();
#else
  (void) out;
  return Outcome::refuse(Result::NOT_SUPPORTED, "this firmware has no Home Assistant encryption");
#endif
}

Outcome BoardServices::ha_key_new(uint8_t out[HA_KEY_SIZE]) {
#ifdef FK_HA_KEYS
  if (api::global_api_server == nullptr)
    return Outcome::refuse(Result::NOT_SUPPORTED, "this firmware has no Home Assistant API");
  noise::psk_t psk;
  esp_fill_random(psk.data(), psk.size());
  // With Home Assistant off the API never ran its setup, so its own copy of the key has no place in
  // flash: the board writes the key under the API's key, where the API reads it at its next setup.
  bool saved;
  if (api::global_api_server->is_failed()) {
    api::SavedNoisePsk rec{};
    rec.psk = psk;
    saved = global_preferences->make_preference<api::SavedNoisePsk>(API_KEY_PREF, true).save(&rec) &&
            global_preferences->sync();
    crypto::wipe(rec.psk.data(), rec.psk.size());
  } else {
    saved = api::global_api_server->save_noise_psk(psk, true);
  }
  if (!saved) {
    crypto::wipe(psk.data(), psk.size());
    return Outcome::refuse(Result::REFUSED, "the key could not be saved");
  }
  memcpy(out, psk.data(), HA_KEY_SIZE);
  crypto::wipe(psk.data(), psk.size());
  ESP_LOGI(TAG, "New Home Assistant key from an app");
  return Outcome::ok();
#else
  (void) out;
  return Outcome::refuse(Result::NOT_SUPPORTED, "this firmware has no Home Assistant encryption");
#endif
}

}  // namespace flamekeeper
}  // namespace esphome

#endif  // USE_ESP32
