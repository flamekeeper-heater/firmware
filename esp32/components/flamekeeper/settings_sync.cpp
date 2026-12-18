#include "settings_sync.h"

#include "esphome/core/preferences.h"

namespace esphome {
namespace flamekeeper {
namespace settings {

static uint32_t next_ms = WRITE_EVERY_MS;

bool write() { return global_preferences->sync(); }

void loop(uint32_t now) {
  if (int32_t(now - next_ms) < 0)
    return;
  write();
  next_ms = now + WRITE_EVERY_MS;
}

}  // namespace settings
}  // namespace flamekeeper
}  // namespace esphome
