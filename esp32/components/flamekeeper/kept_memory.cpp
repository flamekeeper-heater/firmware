#include "kept_memory.h"

#include <esp_attr.h>

namespace esphome {
namespace flamekeeper {
namespace kept {

// The only RTC_NOINIT_ATTR variable in these components (tests/run.sh checks this). Thus it
// starts the section, and no other variable of these components can come before it.
RTC_NOINIT_ATTR static Block kept_block;

Block &block() { return kept_block; }

}  // namespace kept
}  // namespace flamekeeper
}  // namespace esphome
