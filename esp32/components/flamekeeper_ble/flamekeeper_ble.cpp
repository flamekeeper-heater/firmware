#include "flamekeeper_ble.h"

#ifdef USE_ESP32

#include <esp_heap_caps.h>
#include <esp_bt_defs.h>
#include <esp_gatt_common_api.h>

#include <algorithm>
#include <cstring>

#include "esphome/components/esp32_ble/ble.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome {
namespace esp32_ble {
// ESPHome's GATT server callback only queues the event (ble.cpp); declared here to forward to it.
template<typename... Args> void enqueue_ble_event(Args... args);
}  // namespace esp32_ble

namespace flamekeeper_ble {

static const char *const TAG = "flamekeeper_ble";
static const uint16_t APP_ID = 0x464B;  // "FK"; ESPHome's own BLE server is app 0

// ESPHome copies each GATT server event and hands it to the components later, from its main loop.
// That is too late or too unsure for the service's own start:
// - The attribute-table event only points at its handle list, and Bluedroid clears that list as
//   soon as the callback returns (btc_gatts.c, "reset the env after sent the data to app"): read
//   later, every handle is 0.
// - ESPHome's queue drops events when it is full ("Dropped N BLE events"), and the scanner for
//   Bluetooth thermometers keeps it busy.
// A service that never starts is invisible: a phone sees only Device Information, which Bluedroid
// then reports as ending at 0xFFFF (the last started primary service). So registration, the
// handle list and the start are taken here, in the Bluetooth task, as ESP-IDF's own examples do;
// the main loop only reads the result (poll_table_).
static volatile esp_gatt_if_t g_our_if = ESP_GATT_IF_NONE;
static uint16_t g_tab_handles[A_COUNT];
static volatile int g_tab_status = -1;           // the table event's status, -1 until it comes
static volatile uint16_t g_tab_service = 0;      // a failed table's service handle (deleted before a retry)
static volatile esp_err_t g_start_err = ESP_OK;  // esp_ble_gatts_start_service's own answer
static volatile int g_start_status = -1;         // the start event's status, -1 until it comes

static void gatts_callback(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) {
  if (param != nullptr) {
    if (event == ESP_GATTS_REG_EVT && param->reg.app_id == APP_ID && param->reg.status == ESP_GATT_OK) {
      g_our_if = gatts_if;
    } else if (event == ESP_GATTS_CREAT_ATTR_TAB_EVT && gatts_if == g_our_if && g_tab_status < 0) {
      const auto &t = param->add_attr_tab;
      if (t.status == ESP_GATT_OK && t.handles != nullptr && t.num_handle == A_COUNT) {
        memcpy(g_tab_handles, t.handles, sizeof(g_tab_handles));
        g_start_err = esp_ble_gatts_start_service(g_tab_handles[A_SERVICE]);
        g_tab_status = ESP_GATT_OK;
      } else {
        g_tab_service = t.handles != nullptr && t.num_handle > 0 ? t.handles[0] : 0;
        g_tab_status = t.status != ESP_GATT_OK ? int(t.status) : int(ESP_GATT_ERROR);
      }
    } else if (event == ESP_GATTS_START_EVT && gatts_if == g_our_if && g_tab_status == ESP_GATT_OK &&
               param->start.service_handle == g_tab_handles[A_SERVICE]) {
      g_start_status = param->start.status;
    }
  }
  esp32_ble::enqueue_ble_event(event, gatts_if, param);  // what ESPHome's own callback does
  App.wake_loop_threadsafe();
}
static const uint32_t UNBONDED_DROP_MS = 30000;
static const uint32_t STATE_MIN_MS = 250;          // at most 4 State notifications a second
static const uint32_t TELEMETRY_RUN_MS = 1000;     // Telemetry while the heater is not off
static const uint32_t TELEMETRY_IDLE_MS = 10000;   // ... and while it is off

static const uint16_t UUID_PRIMARY = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t UUID_CHAR_DECL = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t UUID_CCCD = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint8_t PROP_READ = ESP_GATT_CHAR_PROP_BIT_READ;
static const uint8_t PROP_READ_NOTIFY = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t PROP_WRITE = ESP_GATT_CHAR_PROP_BIT_WRITE;
static const uint8_t PROP_INDICATE = ESP_GATT_CHAR_PROP_BIT_INDICATE;
static const uint8_t PROP_UPDATE = ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
static const uint16_t UPDATE_WRITE_MAX = 512;  // the longest attribute value ATT allows
static const uint16_t LOCAL_MTU = 247;         // the ATT MTU the board offers
static uint8_t cccd_init[2] = {0, 0};

// Encrypted and authenticated (passkey: MITM protection) on everything but Info.
static const esp_gatt_perm_t PERM_SECURE_READ = ESP_GATT_PERM_READ_ENC_MITM;
static const esp_gatt_perm_t PERM_SECURE_RW = ESP_GATT_PERM_READ_ENC_MITM | ESP_GATT_PERM_WRITE_ENC_MITM;

static esp_gatts_attr_db_t attr(uint8_t rsp, uint16_t uuid_len, const uint8_t *uuid, esp_gatt_perm_t perm,
                                uint16_t max_len, uint16_t len, uint8_t *value) {
  esp_gatts_attr_db_t a{};
  a.attr_control.auto_rsp = rsp;
  a.att_desc.uuid_length = uuid_len;
  a.att_desc.uuid_p = const_cast<uint8_t *>(uuid);
  a.att_desc.perm = perm;
  a.att_desc.max_length = max_len;
  a.att_desc.length = len;
  a.att_desc.value = value;
  return a;
}

void FlamekeeperBLE::build_table_() {
  using namespace fk::ble;
  uuid_bytes(0x1000, this->uuid_service_);
  uuid_bytes(0x1001, this->uuid_info_);
  uuid_bytes(0x1002, this->uuid_state_);
  uuid_bytes(0x1003, this->uuid_telemetry_);
  uuid_bytes(0x1004, this->uuid_command_);
  uuid_bytes(0x1005, this->uuid_result_);
  uuid_bytes(0x1006, this->uuid_update_);
  const uint8_t AUTO = ESP_GATT_AUTO_RSP;
  const uint8_t BY_APP = ESP_GATT_RSP_BY_APP;
  auto u16 = [](const uint16_t &u) { return reinterpret_cast<const uint8_t *>(&u); };
  auto prop = [](const uint8_t &p) { return const_cast<uint8_t *>(&p); };
  // A stack-answered value's maximum is its size, never a literal: Bluedroid refuses a characteristic
  // whose value is longer than its maximum (gatt_db.c, gatts_add_char_desc_value_check), and then the
  // whole table fails to build and no phone sees the service (a 32-byte maximum did that once State
  // and Telemetry outgrew it). What can still refuse a record that grows is checked here.
  static_assert(INFO_MAX <= ESP_GATT_MAX_ATTR_LEN && STATE_SIZE <= ESP_GATT_MAX_ATTR_LEN &&
                    TELEMETRY_SIZE <= ESP_GATT_MAX_ATTR_LEN && RESULT_MAX <= ESP_GATT_MAX_ATTR_LEN &&
                    fk::ble::COMMAND_MAX <= ESP_GATT_MAX_ATTR_LEN && UPDATE_WRITE_MAX <= ESP_GATT_MAX_ATTR_LEN,
                "an attribute longer than the stack's maximum");
  // Notifications and indications are not split: each record fits one at the MTU the board offers.
  static_assert(STATE_SIZE <= LOCAL_MTU - 3 && TELEMETRY_SIZE <= LOCAL_MTU - 3 && RESULT_MAX <= LOCAL_MTU - 3,
                "a notified record longer than one notification");
  esp_gatts_attr_db_t *t = this->table_;
  t[A_SERVICE] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_PRIMARY), ESP_GATT_PERM_READ, 16, 16, this->uuid_service_);
  t[A_INFO_DECL] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CHAR_DECL), ESP_GATT_PERM_READ, 1, 1, prop(PROP_READ));
  t[A_INFO] = attr(AUTO, ESP_UUID_LEN_128, this->uuid_info_, ESP_GATT_PERM_READ, INFO_MAX, INFO_FIXED + 1, this->info_);
  t[A_STATE_DECL] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CHAR_DECL), ESP_GATT_PERM_READ, 1, 1, prop(PROP_READ_NOTIFY));
  t[A_STATE] = attr(AUTO, ESP_UUID_LEN_128, this->uuid_state_, PERM_SECURE_READ, STATE_SIZE, STATE_SIZE, this->state_);
  t[A_STATE_CCCD] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CCCD), PERM_SECURE_RW, 2, 2, cccd_init);
  t[A_TELEMETRY_DECL] =
      attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CHAR_DECL), ESP_GATT_PERM_READ, 1, 1, prop(PROP_READ_NOTIFY));
  t[A_TELEMETRY] = attr(AUTO, ESP_UUID_LEN_128, this->uuid_telemetry_, PERM_SECURE_READ, TELEMETRY_SIZE,
                        TELEMETRY_SIZE, this->telemetry_);
  t[A_TELEMETRY_CCCD] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CCCD), PERM_SECURE_RW, 2, 2, cccd_init);
  t[A_COMMAND_DECL] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CHAR_DECL), ESP_GATT_PERM_READ, 1, 1, prop(PROP_WRITE));
  // Answered by us: a write is refused (0xFD) while Result indications are off. The stack does not
  // enforce the length of a write answered by the app; the command handler checks it.
  t[A_COMMAND] = attr(BY_APP, ESP_UUID_LEN_128, this->uuid_command_, ESP_GATT_PERM_WRITE_ENC_MITM,
                      fk::ble::COMMAND_MAX, 0, nullptr);
  t[A_RESULT_DECL] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CHAR_DECL), ESP_GATT_PERM_READ, 1, 1, prop(PROP_INDICATE));
  t[A_RESULT] = attr(AUTO, ESP_UUID_LEN_128, this->uuid_result_, PERM_SECURE_READ, RESULT_MAX, 0, nullptr);
  t[A_RESULT_CCCD] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CCCD), PERM_SECURE_RW, 2, 2, cccd_init);
  // Board firmware update data, written without response (the app asks UPDATE_STATUS after a block).
  t[A_UPDATE_DECL] = attr(AUTO, ESP_UUID_LEN_16, u16(UUID_CHAR_DECL), ESP_GATT_PERM_READ, 1, 1, prop(PROP_UPDATE));
  t[A_UPDATE] = attr(BY_APP, ESP_UUID_LEN_128, this->uuid_update_, ESP_GATT_PERM_WRITE_ENC_MITM, UPDATE_WRITE_MAX, 0,
                     nullptr);
}

// ---------------------------------------------------------------- setup

// The connection a command came in on, as the command handler sees it.
class ConnLink : public fk::Link {
 public:
  ConnLink(FlamekeeperBLE *ble, uint16_t id) : ble_(ble), id_(id) {}
  fk::Transport transport() const override { return fk::Transport::BLUETOOTH; }
  int phone_slot() const override {
    FlamekeeperBLE::Conn *c = this->ble_->conn_(this->id_);
    return c == nullptr ? -1 : this->ble_->hub_->board().access().app_slot_of_owner(c->identity);
  }
  uint16_t update_chunk_max() const override {
    FlamekeeperBLE::Conn *c = this->ble_->conn_(this->id_);
    uint16_t mtu = c != nullptr ? c->mtu : 23;
    if (mtu > UPDATE_WRITE_MAX + 3)
      mtu = UPDATE_WRITE_MAX + 3;
    return uint16_t(mtu - fk::ble::UPDATE_BLE_OVERHEAD);
  }
  fk::Outcome forget_me() override {
    FlamekeeperBLE::Conn *c = this->ble_->conn_(this->id_);
    return c == nullptr ? fk::Outcome::refuse(fk::Result::REFUSED, "no connection") : this->ble_->forget_me_(*c);
  }
  fk::Outcome issue_wifi_key(uint8_t id[fk::KEY_ID_SIZE], uint8_t secret[fk::KEY_SECRET_SIZE]) override {
    FlamekeeperBLE::Conn *c = this->ble_->conn_(this->id_);
    return c == nullptr ? fk::Outcome::refuse(fk::Result::REFUSED, "no connection")
                        : this->ble_->issue_wifi_key_(*c, id, secret);
  }

 protected:
  FlamekeeperBLE *ble_;
  uint16_t id_;
};

void FlamekeeperBLE::setup() {
  fk::BoardServices &board = this->hub_->board();
  board.on_pin_change([this](uint32_t pin) { this->set_passkey_(pin); });
  board.on_forget_bonds([this]() { this->forget_all_bonds(); });
  this->recency_pref_ = global_preferences->make_preference<RecencyStore>(fnv1_hash("flamekeeper_bond_recency"), true);
  RecencyStore stored{};
  if (this->recency_pref_.load(&stored))
    this->recency_.deserialize(stored.data, sizeof(stored.data));
  board.on_record([this](const uint8_t *data, size_t len) {
    for (Conn &c : this->conns_)
      if (c.result_sub)
        this->queue_result_(c, data, len);
  });
  this->hub_->controller().on_event(
      [this](fk::Event e, fk::Result r, uint16_t id, const char *text) { this->broadcast_event_(e, r, id, text); });
  this->build_table_();
}

void FlamekeeperBLE::dump_config() {
  ESP_LOGCONFIG(TAG, "Flamekeeper BLE service (protocol %u)", fk::ble::PROTOCOL_MAJOR);
  ESP_LOGCONFIG(TAG, "  Service: %s (handles %u-%u)",
                g_start_status == ESP_GATT_OK ? "running" : this->service_settled_ ? "NOT RUNNING" : "starting",
                this->handles_[A_SERVICE], this->handles_[A_COUNT - 1]);
  ESP_LOGCONFIG(TAG, "  Phones paired: %u of %u", this->bonds_, this->max_bonds_);
  if (this->stack_started_)
    this->log_bonds_();
  const fk::PairingLimits &l = fk::PAIRING_LIMITS;
  ESP_LOGCONFIG(TAG, "  Pairing: LE Legacy passkey, at any time; %u s between attempts, %u free failures, then %u s "
                     "doubling to %u s",
                (unsigned) (l.attempt_gap_ms / 1000), unsigned(l.free_failures), (unsigned) (l.first_delay_ms / 1000),
                (unsigned) (l.max_delay_ms / 1000));
}

// Security for every pairing on this board: LE Legacy passkey entry (MITM) and bonding. Without the
// Secure Connections bit a phone falls back to Legacy pairing, where it must commit to a whole PIN
// before the board reveals anything: one guess per attempt, which the rate limit then slows. (LE
// Secure Connections with a fixed passkey gives away one bit of it per failed attempt.) Only that is
// accepted: a phone that offers no MITM (Just Works) is refused. Phones bonded earlier under
// Secure Connections keep their bonds: reconnecting only encrypts with the stored key.
void FlamekeeperBLE::start_stack_() {
  esp_ble_auth_req_t auth = ESP_LE_AUTH_REQ_MITM | ESP_LE_AUTH_BOND;
  esp_ble_io_cap_t iocap = ESP_IO_CAP_OUT;  // "display only": the phone types the board's passkey
  uint8_t key_size = 16;
  uint8_t keys = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  uint8_t only_specified = ESP_BLE_ONLY_ACCEPT_SPECIFIED_AUTH_ENABLE;
  esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth, sizeof(auth));
  esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(iocap));
  esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &keys, sizeof(keys));
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &keys, sizeof(keys));
  esp_ble_gap_set_security_param(ESP_BLE_SM_ONLY_ACCEPT_SPECIFIED_SEC_AUTH, &only_specified, sizeof(only_specified));
  this->set_passkey_(this->hub_->board().pin());
  esp_ble_gatt_set_local_mtu(LOCAL_MTU);
  // Our callback in front of ESPHome's (it forwards every event): see gatts_callback.
  esp_err_t err = esp_ble_gatts_register_callback(gatts_callback);
  if (err != ESP_OK)
    ESP_LOGE(TAG, "esp_ble_gatts_register_callback failed: %d", err);
  err = esp_ble_gatts_app_register(APP_ID);
  if (err != ESP_OK)
    ESP_LOGE(TAG, "esp_ble_gatts_app_register failed: %d", err);
#ifdef USE_ESP32_BLE_ADVERTISING
  esp32_ble::global_ble->advertising_add_service_uuid(esp32_ble::ESPBTUUID::from_raw(fk::ble::SERVICE_UUID));
  esp32_ble::global_ble->advertising_start();
#endif
  this->refresh_bonds_();
  this->stack_started_ = true;
  this->stack_ms_ = millis();
}

void FlamekeeperBLE::create_table_(esp_gatt_if_t gatts_if) {
  if (this->table_asked_)
    return;
  this->table_asked_ = true;
  this->gatts_if_ = gatts_if;
  esp_err_t err = esp_ble_gatts_create_attr_tab(this->table_, gatts_if, A_COUNT, 0);
  if (err != ESP_OK)
    ESP_LOGE(TAG, "esp_ble_gatts_create_attr_tab failed: %d", err);
}

// What the Bluetooth task did with the service (gatts_callback): a table that failed to build is
// deleted and built again, a start that failed is tried again, each a few times, 2 s apart (a
// failure is most likely a moment short of heap). Settled, started or not, it lets the relay connect.
void FlamekeeperBLE::poll_table_(uint32_t now) {
  if (this->service_settled_)
    return;
  if (this->gatts_if_ == ESP_GATT_IF_NONE && g_our_if != ESP_GATT_IF_NONE) {
    // Registered, but the event has not reached the main loop: lost, after a grace period (made
    // as soon as the event comes, the table keeps its place after Device Information's).
    if (this->reg_seen_ms_ == 0) {
      this->reg_seen_ms_ = now == 0 ? 1 : now;
    } else if (now - this->reg_seen_ms_ > 2000) {
      ESP_LOGW(TAG, "The registration event was lost; creating the attribute table now");
      this->create_table_(g_our_if);
    }
  }
  const int tab = g_tab_status;
  if (tab > 0) {
    if (this->builds_ >= RETRIES) {
      ESP_LOGE(TAG, "Service not started: the attribute table failed to build (status %d); phones cannot see it", tab);
      this->settle_();
    } else if (this->retry_ms_ == 0) {
      ESP_LOGW(TAG, "Attribute table failed to build (status %d); trying again in 2 s", tab);
      if (g_tab_service != 0)
        esp_ble_gatts_delete_service(g_tab_service);
      this->retry_ms_ = now == 0 ? 1 : now;
    } else if (now - this->retry_ms_ >= 2000) {
      this->retry_ms_ = 0;
      this->builds_++;
      g_tab_service = 0;
      g_tab_status = -1;
      this->table_asked_ = false;
      this->create_table_(this->gatts_if_);
    }
    return;
  }
  if (tab == ESP_GATT_OK) {
    if (!this->table_ready_) {
      memcpy(this->handles_, g_tab_handles, sizeof(this->handles_));
      this->table_ready_ = true;
    }
    const int st = g_start_status;
    if (st == ESP_GATT_OK) {
      ESP_LOGI(TAG, "Service started (handles %u-%u)", this->handles_[A_SERVICE], this->handles_[A_COUNT - 1]);
      this->settle_();
      return;
    }
    if (g_start_err != ESP_OK || st > 0) {
      if (this->starts_ >= RETRIES) {
        ESP_LOGE(TAG, "Service not started (start %d, status %d); phones cannot see it", g_start_err, st);
        this->settle_();
      } else if (this->retry_ms_ == 0) {
        ESP_LOGW(TAG, "Service did not start (start %d, status %d); trying again in 2 s", g_start_err, st);
        this->retry_ms_ = now == 0 ? 1 : now;
      } else if (now - this->retry_ms_ >= 2000) {
        this->retry_ms_ = 0;
        this->starts_++;
        g_start_status = -1;
        g_start_err = esp_ble_gatts_start_service(this->handles_[A_SERVICE]);
      }
      return;
    }
  }
  if (now - this->stack_ms_ > 30000) {
    ESP_LOGE(TAG, "Service not started 30 s after the stack (registered %s, table %s); phones cannot see it",
             YESNO(g_our_if != ESP_GATT_IF_NONE), YESNO(tab == ESP_GATT_OK));
    this->settle_();
  }
}

void FlamekeeperBLE::settle_() {
  this->service_settled_ = true;
  this->hub_->board().set_bluetooth_settled();
}

// ---------------------------------------------------------------- loop

void FlamekeeperBLE::loop() {
  uint32_t now = millis();
  if (!this->stack_started_) {
    if (esp32_ble::global_ble != nullptr && esp32_ble::global_ble->is_active())
      this->start_stack_();
    return;
  }
  this->poll_table_(now);
  if (now - this->last_bonds_ms_ > 5000) {
    this->refresh_bonds_();
    if (this->bonds_ > this->max_bonds_)
      this->trim_bonds_(nullptr);  // over the limit without a pairing seen here: the oldest go
  }
  // Strangers may not hold the connection slots: drop links that have not authenticated 30 s after
  // they connected or last asked to pair.
  for (Conn &c : this->conns_)
    if (!c.authenticated && now - c.since_ms > UNBONDED_DROP_MS) {
      ESP_LOGI(TAG, "Dropping a connection that did not authenticate");
      c.since_ms = now;  // once
      esp_ble_gatts_close(this->gatts_if_, c.id);
    }
  if (this->table_ready_)
    this->update_values_(now);
  this->publish_entities_(now);
}

void FlamekeeperBLE::update_values_(uint32_t now) {
  const fk::Status &s = this->hub_->status();
  fk::BoardInfo p;
  this->hub_->board().info(p);
  const uint32_t locked = this->limiter_.locked_ms(now);
  p.pairing_locked = locked != 0;
  p.pairing_wait_s = uint16_t((locked + 999) / 1000);
  this->info_len_ = fk::ble::encode_info(this->hub_->board().board(), s.capabilities, p, this->info_);
  if ((this->info_len_ != this->last_info_len_ || memcmp(this->info_, this->last_info_, this->info_len_) != 0) &&
      now - this->last_info_ms_ >= 1000) {
    memcpy(this->last_info_, this->info_, this->info_len_);
    this->last_info_len_ = this->info_len_;
    this->last_info_ms_ = now;
    esp_ble_gatts_set_attr_value(this->handles_[A_INFO], this->info_len_, this->info_);
  }
  this->apply_name_(p.name);

  fk::ble::encode_state(s, this->state_);
  if (memcmp(this->state_, this->last_state_, sizeof(this->state_)) != 0 && now - this->last_state_ms_ >= STATE_MIN_MS) {
    memcpy(this->last_state_, this->state_, sizeof(this->state_));
    this->last_state_ms_ = now;
    esp_ble_gatts_set_attr_value(this->handles_[A_STATE], sizeof(this->state_), this->state_);
    this->notify_(A_STATE, this->state_, sizeof(this->state_), &Conn::state_sub);
  }

  fk::ble::encode_telemetry(s, this->telemetry_);
  uint32_t every = s.state == fk::HeaterState::OFF ? TELEMETRY_IDLE_MS : TELEMETRY_RUN_MS;
  if (memcmp(this->telemetry_, this->last_telemetry_, sizeof(this->telemetry_)) != 0 &&
      now - this->last_telemetry_ms_ >= every) {
    memcpy(this->last_telemetry_, this->telemetry_, sizeof(this->telemetry_));
    this->last_telemetry_ms_ = now;
    esp_ble_gatts_set_attr_value(this->handles_[A_TELEMETRY], sizeof(this->telemetry_), this->telemetry_);
    this->notify_(A_TELEMETRY, this->telemetry_, sizeof(this->telemetry_), &Conn::telemetry_sub);
  }
}

void FlamekeeperBLE::notify_(uint8_t a, const uint8_t *data, size_t len, bool Conn::*sub) {
  for (Conn &c : this->conns_)
    if (c.*sub)
      esp_ble_gatts_send_indicate(this->gatts_if_, c.id, this->handles_[a], len, const_cast<uint8_t *>(data), false);
}

void FlamekeeperBLE::publish_entities_(uint32_t now) {
  if (now - this->last_entities_ms_ < 1000)
    return;
  this->last_entities_ms_ = now;
#ifdef USE_SENSOR
  if (this->bonds_sensor_ != nullptr && (!this->bonds_sensor_->has_state() || this->bonds_sensor_->state != this->bonds_))
    this->bonds_sensor_->publish_state(this->bonds_);
#endif
}

// ---------------------------------------------------------------- pairing and bonds

void FlamekeeperBLE::refresh_bonds_() {
  this->last_bonds_ms_ = millis();
  if (!this->stack_started_ && !(esp32_ble::global_ble != nullptr && esp32_ble::global_ble->is_active()))
    return;
  int n = esp_ble_get_bond_device_num();
  const uint8_t bonds = n < 0 ? 0 : uint8_t(n > 255 ? 255 : n);
  const bool changed = bonds != this->bonds_ || !this->bonds_logged_;
  this->bonds_ = bonds;
  if (changed)
    this->log_bonds_();
}

// The stored bonds, as the stack keeps them: a phone that reconnects from a private address is
// recognised only through its identity key (IRK, "PID"), so the log shows whether each bond has one.
void FlamekeeperBLE::log_bonds_() {
  this->bonds_logged_ = true;
  int n = esp_ble_get_bond_device_num();
  ESP_LOGI(TAG, "Bonds stored: %d", n);
  if (n <= 0)
    return;
  std::vector<esp_ble_bond_dev_t> list(n);
  if (esp_ble_get_bond_device_list(&n, list.data()) != ESP_OK)
    return;
  for (int i = 0; i < n; i++) {
    const esp_ble_bond_dev_t &d = list[i];
    const esp_ble_bond_key_info_t &k = d.bond_key;
    bool irk = false;
    for (uint8_t b : k.pid_key.irk)
      irk = irk || b != 0;
    const uint8_t *a = d.bd_addr, *s = k.pid_key.static_addr;
    ESP_LOGI(TAG,
             "  Bond %d: %02X:%02X:%02X:%02X:%02X:%02X type %u, keys 0x%02X (LTK %s, ID %s, IRK %s), identity "
             "%02X:%02X:%02X:%02X:%02X:%02X type %u",
             i, a[0], a[1], a[2], a[3], a[4], a[5], unsigned(d.bd_addr_type), unsigned(k.key_mask),
             YESNO(k.key_mask & ESP_LE_KEY_PENC), YESNO(k.key_mask & ESP_LE_KEY_PID), irk ? "set" : "zero", s[0], s[1],
             s[2], s[3], s[4], s[5], unsigned(k.pid_key.addr_type));
  }
}

void FlamekeeperBLE::forget_all_bonds() {
  int n = esp_ble_get_bond_device_num();
  if (n > 0) {
    std::vector<esp_ble_bond_dev_t> list(n);
    esp_ble_get_bond_device_list(&n, list.data());
    for (int i = 0; i < n; i++)
      esp_ble_remove_bond_device(list[i].bd_addr);
  }
  for (Conn &c : this->conns_)
    esp_ble_gatts_close(this->gatts_if_, c.id);
  ESP_LOGW(TAG, "Forgot every paired phone (%d)", n < 0 ? 0 : n);
  this->recency_ = fk::BondRecency();
  this->save_recency_();
  this->refresh_bonds_();
}

void FlamekeeperBLE::set_passkey_(uint32_t pin) {
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_STATIC_PASSKEY, &pin, sizeof(pin));
}

// FORGET_ME over Bluetooth: the phone's app keys go (Wi-Fi, relay and push all hang on its key), its
// bond stays. The phone may still hold its own copy of the bond (iOS keeps it until the user forgets
// the board in its settings); if the board dropped its copy, that phone could not connect again
// until then. With both kept, the phone comes back either way: still bonded, it reconnects without
// the PIN; forgotten on the phone, it pairs again over its own bond with the PIN. A full table drops
// the bond later if the phone never returns.
fk::Outcome FlamekeeperBLE::forget_me_(Conn &c) {
  std::vector<esp_ble_bond_dev_t> list;
  std::vector<fk::BondAddrs> addrs;
  this->bond_list_(list, addrs);
  size_t n = this->hub_->board().access().revoke_owner(c.identity);
  if (memcmp(c.bda, c.identity, sizeof(esp_bd_addr_t)) != 0)
    n += this->hub_->board().access().revoke_owner(c.bda);
  for (size_t i : fk::bonds_of(addrs, {c.identity, c.bda}))  // the same phone under another bond
    if (memcmp(addrs[i].addr, c.identity, 6) != 0 && memcmp(addrs[i].addr, c.bda, 6) != 0)
      n += this->hub_->board().access().revoke_owner(addrs[i].addr);
  const uint8_t *a = c.identity;
  ESP_LOGI(TAG, "A phone (%02X:%02X:%02X:%02X:%02X:%02X) removed this board: %u app key(s) revoked, its bond kept",
           a[0], a[1], a[2], a[3], a[4], a[5], unsigned(n));
  return fk::Outcome::ok();
}

// The stored bonds, with each one's own address and identity address.
void FlamekeeperBLE::bond_list_(std::vector<esp_ble_bond_dev_t> &list, std::vector<fk::BondAddrs> &addrs) {
  list.clear();
  addrs.clear();
  int n = esp_ble_get_bond_device_num();
  if (n <= 0)
    return;
  list.resize(n);
  if (esp_ble_get_bond_device_list(&n, list.data()) != ESP_OK || n <= 0) {
    list.clear();
    return;
  }
  list.resize(n);
  addrs.resize(n);
  for (int i = 0; i < n; i++) {
    memcpy(addrs[i].addr, list[i].bd_addr, 6);
    if (list[i].bond_key.key_mask & ESP_LE_KEY_PID)
      memcpy(addrs[i].identity, list[i].bond_key.pid_key.static_addr, 6);
    else
      memset(addrs[i].identity, 0, 6);
  }
}

// The table holds one more bond than max_bonds (the stack's own limit is set one higher), so a new
// phone always completes its pairing; then the phone that connected longest ago goes, with its app
// keys. Nothing is dropped before a pairing has succeeded, so nobody without the PIN can push a
// phone out. `keep` (the phone just paired) is never the one dropped.
void FlamekeeperBLE::trim_bonds_(const uint8_t *keep) {
  std::vector<esp_ble_bond_dev_t> list;
  std::vector<fk::BondAddrs> addrs;
  this->bond_list_(list, addrs);
  bool changed = false;
  while (addrs.size() > this->max_bonds_) {
    int i = this->recency_.oldest(addrs, keep);
    if (i < 0)
      break;
    uint8_t *x = list[i].bd_addr;
    size_t keys = this->hub_->board().access().revoke_owner(x);
    for (Conn &c : this->conns_)
      if (memcmp(c.identity, x, 6) == 0)
        esp_ble_gatts_close(this->gatts_if_, c.id);
    esp_ble_remove_bond_device(x);
    changed = this->recency_.forget(x) || changed;
    ESP_LOGW(TAG, "Bond table full: dropped %02X:%02X:%02X:%02X:%02X:%02X, the phone that connected longest ago "
                  "(%u app key(s) revoked)",
             x[0], x[1], x[2], x[3], x[4], x[5], unsigned(keys));
    list.erase(list.begin() + i);
    addrs.erase(addrs.begin() + i);
  }
  if (changed)
    this->save_recency_();
}

void FlamekeeperBLE::save_recency_() {
  RecencyStore stored{};
  this->recency_.serialize(stored.data, sizeof(stored.data));
  this->recency_pref_.save(&stored);
}

// A phone that kept a bond from before Legacy pairing (made with LE Secure Connections) asks to pair
// again: it lost its own copy (forgotten in the phone's settings). The stack would refuse a Legacy
// pairing over that bond as a downgrade (BLE_SMP_HARDENED_REPAIRING) and keep it, so the phone could
// never pair again. Such a bond is recognised by its key: Secure Connections stores the LTK with
// EDIV and Rand zero, Legacy never does. The board drops it with its Wi-Fi key, refuses this request
// (removing the bond closes the link) and lets the next one pair afresh with the PIN. Only the
// phone itself reaches here with that address (its private address resolves through the bond's
// identity key); a phone with a fixed address could be imitated, which costs it one pairing with the
// PIN, never access. Bonds made under Legacy re-pair over themselves and never come here.
bool FlamekeeperBLE::drop_secure_connections_bond_(const uint8_t addr[6]) {
  int n = esp_ble_get_bond_device_num();
  if (n <= 0)
    return false;
  std::vector<esp_ble_bond_dev_t> list(n);
  if (esp_ble_get_bond_device_list(&n, list.data()) != ESP_OK)
    return false;
  auto secure_connections = [](const esp_ble_bond_dev_t &d) {
    const esp_ble_penc_keys_t &k = d.bond_key.penc_key;
    if (!(d.bond_key.key_mask & ESP_LE_KEY_PENC) || k.ediv != 0)
      return false;
    for (uint8_t b : k.rand)
      if (b != 0)
        return false;
    return true;
  };
  const esp_ble_bond_dev_t *bond = nullptr;
  for (int i = 0; i < n; i++)
    if (memcmp(list[i].bd_addr, addr, sizeof(esp_bd_addr_t)) == 0)
      bond = &list[i];
  if (bond == nullptr || !secure_connections(*bond))
    return false;
  esp_ble_gap_security_rsp(const_cast<uint8_t *>(addr), false);
  this->hub_->board().access().revoke_owner(addr);
  esp_ble_remove_bond_device(const_cast<uint8_t *>(addr));
  if (this->recency_.forget(addr))
    this->save_recency_();
  ESP_LOGW(TAG, "%02X:%02X:%02X:%02X:%02X:%02X asked to pair over its old Secure Connections bond: bond and Wi-Fi key "
                "removed; its next pairing starts afresh",
           addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
  this->refresh_bonds_();
  return true;
}

fk::Outcome FlamekeeperBLE::issue_wifi_key_(Conn &c, uint8_t id[fk::KEY_ID_SIZE],
                                            uint8_t secret[fk::KEY_SECRET_SIZE]) {
  fk::Access &access = this->hub_->board().access();
  const fk::WifiKey *k = access.issue_app_key(c.identity);
  if (k == nullptr) {
    // Full: keys of phones whose bond has gone make room (a bonded phone is never refused).
    std::vector<esp_ble_bond_dev_t> list;
    std::vector<fk::BondAddrs> addrs;
    this->bond_list_(list, addrs);
    size_t freed = access.revoke_unbonded([&](const uint8_t owner[6]) { return !fk::bonds_of(addrs, {owner}).empty(); });
    ESP_LOGW(TAG, "App key table full: %u key(s) of phones no longer bonded revoked", unsigned(freed));
    k = access.issue_app_key(c.identity);
  }
  if (k == nullptr)
    return fk::Outcome::refuse(fk::Result::TABLE_FULL, "no room for another app's Wi-Fi key");
  memcpy(id, k->id, fk::KEY_ID_SIZE);
  memcpy(secret, k->secret, fk::KEY_SECRET_SIZE);
  ESP_LOGI(TAG, "Wi-Fi key issued to a paired phone");
  return fk::Outcome::ok();
}

// The heater's name on the air: the GAP Device Name (what a connected phone reads) and the scan
// response, which carries the name alone as the Complete Local Name. ESPHome builds its scan
// response from the Device Name only when it starts advertising; setting ours directly renames the
// board at once without restarting advertising, and it is set again each time ESPHome sets its own
// (gap_event_handler). Links and bonds do not depend on the name.
void FlamekeeperBLE::apply_name_(const char *name) {
  if (name[0] == 0 || strncmp(name, this->name_, sizeof(this->name_)) == 0)
    return;
  strncpy(this->name_, name, fk::HEATER_NAME_MAX);
  this->name_[fk::HEATER_NAME_MAX] = 0;
  esp_err_t err = esp_ble_gap_set_device_name(this->name_);
  if (err != ESP_OK)
    ESP_LOGW(TAG, "Device name not set: %s", esp_err_to_name(err));
  this->send_scan_response_(true);
}

void FlamekeeperBLE::send_scan_response_(bool announce) {
  size_t n = strlen(this->name_);
  if (n == 0)
    return;
  uint8_t rsp[2 + fk::HEATER_NAME_MAX];
  rsp[0] = uint8_t(n + 1);
  rsp[1] = 0x09;  // Complete Local Name
  memcpy(rsp + 2, this->name_, n);
  esp_err_t err = esp_ble_gap_config_scan_rsp_data_raw(rsp, uint32_t(2 + n));
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Scan response not set: %s", esp_err_to_name(err));
  } else if (announce) {
    char hex[format_hex_pretty_size(2 + fk::HEATER_NAME_MAX)];
    ESP_LOGI(TAG, "Name on the air: \"%s\" (scan response %s)", this->name_,
             format_hex_pretty_to(hex, rsp, 2 + n, ' '));
  }
}

void FlamekeeperBLE::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  if (param == nullptr)
    return;
  uint32_t now = millis();
  switch (event) {
    case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
      // ESPHome set its scan response (each time it starts advertising): ours goes over it.
      this->send_scan_response_(false);
      break;
    case ESP_GAP_BLE_SEC_REQ_EVT: {
      // A phone asks to pair (a bonded phone reconnecting only encrypts and never comes here). At
      // the pace the rate limit allows; a full bond table makes room once the pairing succeeds.
      this->refresh_bonds_();
      const uint8_t *addr = param->ble_security.ble_req.bd_addr;
      if (this->drop_secure_connections_bond_(addr))
        break;  // refused and its link closed: the phone pairs afresh on its next try, not counted
      const uint32_t wait = this->limiter_.wait_ms(now);
      bool accept = this->limiter_.accept(now);
      esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, accept);
      Conn *c = this->conn_by_addr_(addr);
      if (c == nullptr)  // an address the stack resolved: the newest link not yet in
        for (Conn &k : this->conns_)
          if (!k.authenticated)
            c = &k;
      if (accept) {
        if (c != nullptr) {
          c->pairing = true;
          c->since_ms = now;  // 30 s more to finish it
        }
        ESP_LOGI(TAG, "Pairing request accepted");
      } else {
        ESP_LOGW(TAG, "Pairing request refused: too soon after the last attempt (%u ms to wait, %u failed)",
                 (unsigned) wait, this->limiter_.failures(now));
      }
      break;
    }
    case ESP_GAP_BLE_PASSKEY_NOTIF_EVT:
      ESP_LOGD(TAG, "Passkey shown to the phone");
      break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT: {
      const esp_ble_auth_cmpl_t &a = param->ble_security.auth_cmpl;
      ESP_LOGI(TAG, "Authentication with %02X:%02X:%02X:%02X:%02X:%02X type %u: %s (reason 0x%02X, mode 0x%02X)",
               a.bd_addr[0], a.bd_addr[1], a.bd_addr[2], a.bd_addr[3], a.bd_addr[4], a.bd_addr[5],
               unsigned(a.addr_type), a.success ? "ok" : "failed", unsigned(a.fail_reason), unsigned(a.auth_mode));
      // The link that was pairing: by address, or else, when no link has that address (a resolved
      // private address can differ from the one the connection reported), the one still pairing.
      Conn *pairing = this->conn_by_addr_(a.bd_addr);
      if (pairing == nullptr)
        for (Conn &c : this->conns_)
          if (c.pairing)
            pairing = &c;
      if (pairing != nullptr && !pairing->pairing)
        pairing = nullptr;  // a reconnection, or a request this board refused
      if (pairing != nullptr)
        pairing->pairing = false;
      if (!a.success) {
        ESP_LOGW(TAG, "Bluetooth authentication failed (reason 0x%02X)", a.fail_reason);
        // Only a pairing this board accepted counts; a refused request or a reconnection does not.
        if (pairing != nullptr) {
          this->limiter_.failed(now);
          ESP_LOGW(TAG, "Failed pairing %u since the last good one; the next waits %u ms",
                   this->limiter_.failures(now), (unsigned) this->limiter_.wait_ms(now));
        }
        break;
      }
      // Mark the link: by address, or else the one link still waiting (a resolved private address
      // can differ from the one the connection reported).
      Conn *match = nullptr;
      for (Conn &c : this->conns_)
        if (memcmp(c.bda, a.bd_addr, sizeof(esp_bd_addr_t)) == 0)
          match = &c;
      if (match == nullptr)
        for (Conn &c : this->conns_)
          if (!c.authenticated)
            match = &c;
      if (match != nullptr) {
        match->authenticated = true;
        memcpy(match->identity, a.bd_addr, sizeof(esp_bd_addr_t));
      }
      // The most recent phone (for which one a full table drops); stored only when the order changes.
      if (this->recency_.touch(a.bd_addr))
        this->save_recency_();
      this->refresh_bonds_();
      if (pairing != nullptr) {
        this->limiter_.paired();
        ESP_LOGI(TAG, "Phone paired (%u bonds, room for %u)", this->bonds_, this->max_bonds_);
        if (this->bonds_ > this->max_bonds_) {
          this->trim_bonds_(a.bd_addr);
          this->refresh_bonds_();
        }
      }
      break;
    }
    default:
      break;
  }
}

// ---------------------------------------------------------------- GATT

FlamekeeperBLE::Conn *FlamekeeperBLE::conn_(uint16_t id) {
  for (Conn &c : this->conns_)
    if (c.id == id)
      return &c;
  return nullptr;
}

FlamekeeperBLE::Conn *FlamekeeperBLE::conn_by_addr_(const uint8_t addr[6]) {
  for (Conn &c : this->conns_)
    if (memcmp(c.bda, addr, sizeof(esp_bd_addr_t)) == 0)
      return &c;
  return nullptr;
}

void FlamekeeperBLE::gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                                         esp_ble_gatts_cb_param_t *param) {
  if (event == ESP_GATTS_REG_EVT) {
    if (param->reg.app_id != APP_ID)
      return;
    if (param->reg.status != ESP_GATT_OK) {
      ESP_LOGE(TAG, "GATT application registration failed: %d", param->reg.status);
      return;
    }
    this->create_table_(gatts_if);
    return;
  }
  if (gatts_if != this->gatts_if_ || this->gatts_if_ == ESP_GATT_IF_NONE)
    return;

  switch (event) {
    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
      // Taken and started in the Bluetooth task (gatts_callback); poll_table_ reports it.
      if (param->add_attr_tab.status != ESP_GATT_OK || param->add_attr_tab.num_handle != A_COUNT)
        ESP_LOGE(TAG, "Attribute table not created: status %d", param->add_attr_tab.status);
      break;
    case ESP_GATTS_CONNECT_EVT: {
      Conn c{};
      c.id = param->connect.conn_id;
      memcpy(c.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
      memcpy(c.identity, param->connect.remote_bda, sizeof(esp_bd_addr_t));
      c.since_ms = millis();
      this->conns_.push_back(c);
      const uint8_t *a = param->connect.remote_bda;
      // With the heap as it stands now: what each Bluetooth link costs (2026-11-24, heap budget).
      ESP_LOGI(TAG, "Phone connected from %02X:%02X:%02X:%02X:%02X:%02X (%u connected; heap %u free, %u block)", a[0],
               a[1], a[2], a[3], a[4], a[5], (unsigned) this->conns_.size(),
               (unsigned) heap_caps_get_free_size(MALLOC_CAP_8BIT),
               (unsigned) heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
      break;
    }
    case ESP_GATTS_DISCONNECT_EVT: {
      uint16_t id = param->disconnect.conn_id;
      this->conns_.erase(std::remove_if(this->conns_.begin(), this->conns_.end(),
                                        [id](const Conn &c) { return c.id == id; }),
                         this->conns_.end());
      ESP_LOGI(TAG, "Phone disconnected (heap %u free, %u block)", (unsigned) heap_caps_get_free_size(MALLOC_CAP_8BIT),
               (unsigned) heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
      break;
    }
    case ESP_GATTS_WRITE_EVT:
      this->on_write_(param);
      break;
    case ESP_GATTS_MTU_EVT: {
      Conn *c = this->conn_(param->mtu.conn_id);
      if (c != nullptr)
        c->mtu = param->mtu.mtu;
      break;
    }
    case ESP_GATTS_CONF_EVT: {
      Conn *c = this->conn_(param->conf.conn_id);
      if (c != nullptr && param->conf.handle == this->handles_[A_RESULT]) {
        c->indicating = false;
        this->pump_indications_(*c);
      }
      break;
    }
    default:
      break;
  }
}

void FlamekeeperBLE::on_write_(esp_ble_gatts_cb_param_t *param) {
  auto &w = param->write;
  Conn *c = this->conn_(w.conn_id);
  if (c == nullptr)
    return;
  // Any write here passed the stack's encrypted + authenticated permission check.
  if (!c->authenticated && this->hub_->board().push_engine() != nullptr)
    this->hub_->board().push_engine()->app_seen();
  c->authenticated = true;
  uint16_t h = w.handle;
  if (h == this->handles_[A_STATE_CCCD] || h == this->handles_[A_TELEMETRY_CCCD] || h == this->handles_[A_RESULT_CCCD]) {
    uint16_t v = w.len >= 2 ? uint16_t(w.value[0] | (w.value[1] << 8)) : 0;
    if (h == this->handles_[A_STATE_CCCD])
      c->state_sub = v & 0x0001;
    else if (h == this->handles_[A_TELEMETRY_CCCD])
      c->telemetry_sub = v & 0x0001;
    else
      c->result_sub = v & 0x0002;
    return;
  }
  if (h == this->handles_[A_UPDATE]) {
    // Board firmware data: taken in order or ignored, never answered.
    if (w.is_prep) {
      if (w.need_rsp)
        esp_ble_gatts_send_response(this->gatts_if_, w.conn_id, w.trans_id, ESP_GATT_REQ_NOT_SUPPORTED, nullptr);
      return;
    }
    if (w.need_rsp)
      esp_ble_gatts_send_response(this->gatts_if_, w.conn_id, w.trans_id, ESP_GATT_OK, nullptr);
    fk::BoardUpdate *u = this->hub_->board().board_update();
    if (u != nullptr)
      u->data(w.value, w.len);
    return;
  }
  if (h != this->handles_[A_COMMAND])
    return;
  if (w.is_prep) {
    if (w.need_rsp)
      esp_ble_gatts_send_response(this->gatts_if_, w.conn_id, w.trans_id, ESP_GATT_REQ_NOT_SUPPORTED, nullptr);
    return;
  }
  if (!c->result_sub) {
    if (w.need_rsp)
      esp_ble_gatts_send_response(this->gatts_if_, w.conn_id, w.trans_id, ESP_GATT_CCC_CFG_ERR, nullptr);
    return;
  }
  if (w.need_rsp)
    esp_ble_gatts_send_response(this->gatts_if_, w.conn_id, w.trans_id, ESP_GATT_OK, nullptr);
  uint8_t out[fk::ble::RESULT_MAX];
  uint16_t conn_id = c->id;
  ConnLink link(this, conn_id);
  size_t n = fk::ble::handle_command(w.value, w.len, this->hub_->controller(), link, this->hub_->board(), out,
                                     sizeof(out));
  c = this->conn_(conn_id);
  if (n != 0 && c != nullptr)
    this->queue_result_(*c, out, n);
}

void FlamekeeperBLE::queue_result_(Conn &c, const uint8_t *data, size_t len) {
  if (c.pending.size() >= 8)
    c.pending.erase(c.pending.begin());  // a phone that never confirms: keep the newest
  c.pending.emplace_back(data, data + len);
  this->pump_indications_(c);
}

// One indication in flight per connection; the next goes out on its confirmation.
void FlamekeeperBLE::pump_indications_(Conn &c) {
  if (c.indicating || c.pending.empty() || !c.result_sub)
    return;
  std::vector<uint8_t> &r = c.pending.front();
  esp_err_t err = esp_ble_gatts_send_indicate(this->gatts_if_, c.id, this->handles_[A_RESULT], r.size(), r.data(), true);
  c.pending.erase(c.pending.begin());
  c.indicating = err == ESP_OK;
}

void FlamekeeperBLE::broadcast_event_(fk::Event e, fk::Result r, uint16_t id, const char *text) {
  uint8_t out[fk::ble::RESULT_MAX];
  size_t n = fk::ble::encode_event(e, r, id, text, out, sizeof(out));
  if (n == 0)
    return;
  for (Conn &c : this->conns_)
    if (c.result_sub)
      this->queue_result_(c, out, n);
}

}  // namespace flamekeeper_ble
}  // namespace esphome

#endif  // USE_ESP32
