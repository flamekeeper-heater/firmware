// Bluetooth thermometers into the hub (see __init__.py): reads each advert that the BLE tracker
// gives, raw and in place, and sends the readings to the automation's thermometer list.
#pragma once

#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/components/flamekeeper/flamekeeper.h"
#include "esphome/core/component.h"

namespace esphome {
namespace flamekeeper_thermo {

class ThermoListener : public Component {
 public:
  void set_hub(flamekeeper::FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_tracker(esp32_ble_tracker::ESP32BLETracker *tracker) { this->tracker_ = tracker; }
  void setup() override;
  void dump_config() override;
  void loop() override;
  // The tracker's scan interval, 0.625 ms units: the window is a share of it (Automation::thermo_listen_percent).
  void set_interval(uint32_t interval) { this->interval_ = interval; }

 protected:
  static void on_advert_(void *self, const ble_device_base::RawAdvertisement &adv);
  void advert_(const ble_device_base::RawAdvertisement &adv);

  flamekeeper::FlamekeeperHub *hub_{nullptr};
  esp32_ble_tracker::ESP32BLETracker *tracker_{nullptr};
  uint32_t interval_{0};
  uint8_t percent_{0xFF};  // as applied; 0xFF: not yet
};

}  // namespace flamekeeper_thermo
}  // namespace esphome
