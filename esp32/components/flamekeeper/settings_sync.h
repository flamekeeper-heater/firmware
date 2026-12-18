// Writes the settings to flash (ESPHome's preferences sync).
//
// The shared package switches off ESPHome's own write each minute (flash_write_interval: never):
// loop() does this write, and write() writes a setting at once.
#pragma once

#include <cstdint>

namespace esphome {
namespace flamekeeper {
namespace settings {

static const uint32_t WRITE_EVERY_MS = 60000;  // ESPHome's default interval

// Writes the waiting settings now. False when the flash refused the write.
bool write();
// From the board's loop: a write each minute.
void loop(uint32_t now);

}  // namespace settings
}  // namespace flamekeeper
}  // namespace esphome
