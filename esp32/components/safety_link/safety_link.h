// The heater backend of the Flamekeeper board: the link to the STM32 safety MCU over UART1
// (DESIGN.md). The protocol is flamekeeper/link_client.* on the shared C codec; this
// file only moves its bytes over the UART and runs it from ESPHome's loop.
//
// It never touches STM_NRST or STM_BOOT itself: only the safety-MCU updater (flamekeeper/mcu_update.*)
// drives them, through the calls below, and only after UPDATE_PREPARE. Until then both are inputs
// with no pull, as if not configured. The UART is 115200 8N1 (flamekeeper-rev-a2.yaml), 8E1 while
// the updater talks to the ROM bootloader.
#pragma once

#include <cstring>

#include "esphome/components/flamekeeper/check_names.h"
#include "esphome/components/flamekeeper/link_client.h"
#include "esphome/components/flamekeeper/mcu_update.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"

#ifdef USE_ESP32
#include <esp_system.h>
#endif

namespace esphome {
namespace safety_link {

namespace fk = ::esphome::flamekeeper;

static const char *const TAG = "safety_link";

class SafetyLink : public Component, public uart::UARTDevice, public fk::BootPort, public fk::LinkClient {
 public:
  SafetyLink() : fk::LinkClient(this), updater_(this) {}

  void set_reset_pin(InternalGPIOPin *pin) { this->reset_pin_ = pin; }
  void set_boot_pin(InternalGPIOPin *pin) { this->boot_pin_ = pin; }
  void set_mcu_image(const uint8_t *data, uint32_t size, uint8_t major, uint8_t minor, uint8_t patch) {
    const uint8_t version[3] = {major, minor, patch};
    this->updater_.set_image(data, size, version);
  }
  // For a YAML lambda at bring-up: the option bytes (WDG-1). The write is UNVERIFIED (WDG-13).
  fk::Outcome read_option_bytes() { return this->start_mcu_job(fk::McuJob::READ_OPTIONS); }
  fk::Outcome write_option_bytes() { return this->start_mcu_job(fk::McuJob::WRITE_OPTIONS); }

  void setup() override {
    if (this->reset_pin_ == nullptr || this->boot_pin_ == nullptr)
      return;  // no updater on this board
    this->reset_pin_->setup();  // inputs with no pull: released
    this->boot_pin_->setup();
    // The flag of an update that erased the MCU's flash and has no confirmation. It stays over
    // restarts.
    this->pref_ = global_preferences->make_preference<uint8_t>(fnv1_hash("safety_link_mcu_update"));
    uint8_t pending = 0;
    if (this->pref_.load(&pending))
      this->updater_.load(pending != 0);
    this->updater_.on_save([this](bool p) {
      uint8_t v = p ? 1 : 0;
      this->pref_.save(&v);
      global_preferences->sync();  // the flag is there for a power loss
    });
    this->updater_.on_option_note([](const char *line) { ESP_LOGW(TAG, "%s", line); });
    this->set_mcu_updater(&this->updater_);
#ifdef USE_SAFETY_LINK_PROBE_RECORD
    // WDG-17, development builds: the whole record of the first-install probes, written at each
    // start and kept over restarts and power cuts.
    this->record_pref_ =
        global_preferences->make_preference<fk::McuUpdate::ProbeRecord>(fnv1_hash("safety_link_probe_record"));
    fk::McuUpdate::ProbeRecord record{};
    if (this->record_pref_.load(&record))
      this->updater_.load_record(record);
    char text[256];
    this->updater_.record_text(text, sizeof(text));
    ESP_LOGI(TAG, "First install record before this start: %s", text);
    this->updater_.on_record([this](const fk::McuUpdate::ProbeRecord &r) {
      this->record_pref_.save(&r);
      global_preferences->sync();  // read after a restart or a power cut
    });
#else
    // WDG-17: only whether an install did not finish (the loader answered a probe, and the job did
    // not end). The flash write occurs only when this changes.
    this->record_pref_ = global_preferences->make_preference<uint8_t>(fnv1_hash("safety_link_install_running"));
    uint8_t running = 0;
    if (this->record_pref_.load(&running) && running == 1) {
      fk::McuUpdate::ProbeRecord record{};
      record.result = fk::McuUpdate::ProbeRecord::RUNNING;
      this->updater_.load_record(record);
      this->install_running_ = true;
    }
    this->updater_.on_record([this](const fk::McuUpdate::ProbeRecord &r) {
      const bool running = r.result == fk::McuUpdate::ProbeRecord::RUNNING;
      if (running == this->install_running_)
        return;
      this->install_running_ = running;
      const uint8_t v = running ? 1 : 0;
      this->record_pref_.save(&v);
      global_preferences->sync();  // read after a restart or a power cut
    });
#endif
#ifdef USE_ESP32
    const esp_reset_reason_t reason = esp_reset_reason();
    // WDG-17: the probe drives no pin, and a running safety firmware drops its bytes.
    const bool probe = this->updater_.probe_at_start(reason == ESP_RST_POWERON);
    this->updater_.note_start(uint8_t(reason), probe);
    this->set_first_install_probe(probe);
    if (!probe) {  // only after a start whose install did not finish, and with no power-on since
      ESP_LOGW(TAG, "%s: the link stays silent until then", INSTALL_UNFINISHED_TEXT);
      this->set_install_unfinished(true);
    }
#endif
  }
  void loop() override {
    fk::LinkClient::loop(millis());
    // The bootloader exchange goes faster with the loop at full speed (start() and stop() only
    // count a change).
    if (this->updater_.running())
      this->high_freq_.start();
    else
      this->high_freq_.stop();
    if (this->hello_count() != this->hellos_logged_) {
      this->hellos_logged_ = this->hello_count();
      char checks[48], failed[64];
      fk::checks_text(this->info().checks, checks, sizeof(checks));
      fk::self_test_text(this->info().self_test_failed, failed, sizeof(failed));
      ESP_LOGI(TAG, "HELLO: %s, checks 0x%02X (%s), self-test 0x%04X (%s), peak %u mA", this->info().text,
               this->info().checks, checks, this->info().self_test_failed, failed,
               unsigned(this->info().self_test_peak_ma));
    }
    const char *text = this->updater_.text();
    if (std::strcmp(text, this->logged_) != 0 && std::strncmp(text, "Writing", 7) != 0) {
      ESP_LOGI(TAG, "Safety MCU update: %s", text);
      std::strncpy(this->logged_, text, sizeof(this->logged_) - 1);
    }
  }
  float get_setup_priority() const override { return setup_priority::DATA; }
  void dump_config() override {
    ESP_LOGCONFIG(TAG, "Safety MCU link (protocol %u) on UART", LINK_MAJOR);
    if (this->up())
      ESP_LOGCONFIG(TAG, "  MCU: %s", this->info().text);
    else
      ESP_LOGCONFIG(TAG, "  MCU: %s", this->incompatible() ? "unknown link version" : "not answering");
    if (this->reset_pin_ != nullptr) {
      LOG_PIN("  Reset pin: ", this->reset_pin_);
      LOG_PIN("  Boot pin: ", this->boot_pin_);
      ESP_LOGCONFIG(TAG, "  Safety MCU update: %s", this->firmware_update_text());
#ifdef USE_SAFETY_LINK_PROBE_RECORD
      char text[256];
      this->updater_.record_text(text, sizeof(text));
      ESP_LOGCONFIG(TAG, "  First install record: %s", text);
#endif
    }
  }

  // LinkTransport
  void send(const uint8_t *data, size_t len) override { this->write_array(data, len); }
  int read() override {
    uint8_t c;
    if (this->available() == 0 || !this->read_byte(&c))
      return -1;
    return c;
  }

  // BootPort: only the updater calls these.
  void bootloader_framing(bool on) override {
    this->parent_->set_parity(on ? uart::UART_CONFIG_PARITY_EVEN : uart::UART_CONFIG_PARITY_NONE);
#if defined(USE_ESP32) || defined(USE_ESP8266)
    this->parent_->load_settings(false);  // reinstalls the driver: the bytes in transit are lost
#endif
  }
  void drive_boot(bool high) override {
    if (high) {
      this->boot_pin_->digital_write(true);
      this->boot_pin_->pin_mode(gpio::FLAG_OUTPUT);
    } else {
      this->boot_pin_->pin_mode(gpio::FLAG_INPUT);  // the MCU's pull-down holds BOOT0 low
    }
  }
  void drive_reset(bool low) override {
    if (low) {
      this->reset_pin_->digital_write(false);
      this->reset_pin_->pin_mode(gpio::FLAG_OUTPUT | gpio::FLAG_OPEN_DRAIN);  // LNK-3
    } else {
      this->reset_pin_->pin_mode(gpio::FLAG_INPUT);
    }
  }

 protected:
  fk::McuUpdate updater_;
  InternalGPIOPin *reset_pin_{nullptr};
  InternalGPIOPin *boot_pin_{nullptr};
  ESPPreferenceObject pref_;
  ESPPreferenceObject record_pref_;
  bool install_running_{false};  // the kept flag (builds without the whole probe record)
  HighFrequencyLoopRequester high_freq_;
  char logged_[96]{};
  uint32_t hellos_logged_{0};
};

}  // namespace safety_link
}  // namespace esphome
