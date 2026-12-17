// The wired room sensor (see __init__.py; WIR-1 to WIR-3): 1-Wire on the harness DATA pin. The
// board drives the line through an open-drain N-FET (TX pin high = line low) and reads it on another
// pin through a divider, so the bus is bit-banged on two pins. Interrupts are off for one bit slot at
// a time (at most about 70 us), never for a whole byte.
#pragma once

#include "esphome/components/flamekeeper/flamekeeper.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"

namespace esphome {
namespace flamekeeper_wired {

class WiredSensor : public Component {
 public:
  static const uint32_t PERIOD_MS = 5000;   // a reading each 5 s; a search each 5 s while none is found
  static const uint32_t CONVERT_MS = 800;   // a 12-bit conversion takes 750 ms at most
  static const uint8_t LOST_AFTER = 3;      // failed reads in a row before a new search

  void set_hub(flamekeeper::FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_tx_pin(InternalGPIOPin *pin) { this->tx_ = pin; }
  void set_rx_pin(InternalGPIOPin *pin) { this->rx_ = pin; }
  void set_power_pin(GPIOPin *pin) { this->power_ = pin; }
  void setup() override;
  void loop() override;
  void dump_config() override;
  // Before the room source select: it may apply a kept choice of the wired sensor.
  float get_setup_priority() const override { return setup_priority::DATA; }

 protected:
  bool reset_();  // true when a device answers with a presence pulse
  void write_bit_(bool bit);
  bool read_bit_();
  void write_byte_(uint8_t b);
  uint8_t read_byte_();
  bool find_();
  bool select_();  // reset and match ROM; false with no presence
  void read_(uint32_t now);
  void failed_(const char *why);

  flamekeeper::FlamekeeperHub *hub_{nullptr};
  InternalGPIOPin *tx_{nullptr};
  InternalGPIOPin *rx_{nullptr};
  GPIOPin *power_{nullptr};
  ISRInternalGPIOPin tx_isr_;
  ISRInternalGPIOPin rx_isr_;
  uint8_t rom_[8]{};
  bool found_{false};
  bool converting_{false};
  uint8_t failures_{0};
  uint32_t due_ms_{0};
  bool other_logged_{false};  // a device that is not a DS18B20 was logged
};

}  // namespace flamekeeper_wired
}  // namespace esphome
