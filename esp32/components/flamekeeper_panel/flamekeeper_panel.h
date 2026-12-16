// The panel port, listen only (see __init__.py): the "Panel" setting selects what to listen for,
// the port's 5 V follows it, and each frame the panel sends goes to the log.
#pragma once

#include "esphome/components/flamekeeper/flamekeeper.h"
#include "esphome/components/flamekeeper/panel_listen.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"

namespace esphome {
namespace flamekeeper_panel {

class PanelPort : public Component, public uart::UARTDevice {
 public:
  void set_hub(flamekeeper::FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_power_pin(GPIOPin *pin) { this->power_ = pin; }
  void setup() override;
  void loop() override;
  void dump_config() override;

 protected:
  void frame_();

  flamekeeper::FlamekeeperHub *hub_{nullptr};
  GPIOPin *power_{nullptr};
  flamekeeper::PanelLog log_;
  flamekeeper::PanelType baud_type_{flamekeeper::PanelType::NONE};  // the UART is set for this type
  flamekeeper::PanelType found_{flamekeeper::PanelType::NONE};      // as last logged
};

}  // namespace flamekeeper_panel
}  // namespace esphome
