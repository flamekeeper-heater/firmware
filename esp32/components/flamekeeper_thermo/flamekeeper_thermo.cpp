#include "flamekeeper_thermo.h"

#include <cstring>

#include "esphome/components/flamekeeper/ble_thermo.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome {
namespace flamekeeper_thermo {

static const char *const TAG = "flamekeeper_thermo";
namespace fk = flamekeeper;

void ThermoListener::dump_config() {
  ESP_LOGCONFIG(TAG, "Bluetooth thermometers: BTHome v2, Xiaomi (custom and unencrypted stock firmware), Govee, "
                "SwitchBot, RuuviTag, Qingping");
}

// The scan follows the automation's listening share (all of it while an app searches, a share with a
// thermometer chosen, none otherwise). The tracker applies a new window when its scan restarts, so
// the scan is stopped and, unless the share is 0, its own loop starts it again.
void ThermoListener::loop() {
  const uint8_t percent = this->hub_->automation().thermo_listen_percent(millis());
  if (percent == this->percent_ || this->interval_ == 0)
    return;
  this->percent_ = percent;
  uint32_t window = this->interval_ * percent / 100;
  if (percent != 0 && window == 0)
    window = 1;
  if (window != 0)
    this->tracker_->set_scan_window(window);
  this->tracker_->stop_scan();  // also clears "continuous"...
  if (window != 0)
    this->tracker_->set_scan_continuous(true);  // ...so the tracker starts it again once stopped
  ESP_LOGD(TAG, "Thermometers: listening %u %% (scan window %.1f of %.1f ms)", unsigned(percent), window * 0.625f,
           this->interval_ * 0.625f);
}

// The raw adverts, not the tracker's parsed devices. The tracker builds those for every advert of
// every device in range, with a few heap blocks each. That fragments the heap over the day.
void ThermoListener::setup() { this->tracker_->set_raw_advertisement_callback({this, &ThermoListener::on_advert_}); }

void ThermoListener::on_advert_(void *self, const ble_device_base::RawAdvertisement &adv) {
  static_cast<ThermoListener *>(self)->advert_(adv);
}

void ThermoListener::advert_(const ble_device_base::RawAdvertisement &adv) {
  const uint32_t now = millis();
  fk::RoomSensors &rs = this->hub_->automation().sensors();
  if (!rs.listening(now))
    return;
  fk::ThermoReading reading;
  char name[21];
  if (!fk::parse_thermo_advert(adv.data, adv.data_len, reading, name, sizeof(name)))
    return;
  uint8_t address[6];
  ble_device_base::uint64_to_mac_msb_first(adv.address, address);
  if (rs.is_chosen(address)) {
    ESP_LOGV(TAG, "Room thermometer: %.2f C", reading.temperature_c);
  }
  rs.advert(address, adv.rssi, name, reading, now);
}

}  // namespace flamekeeper_thermo
}  // namespace esphome
