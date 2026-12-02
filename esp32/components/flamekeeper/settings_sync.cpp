#include "settings_sync.h"

#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "esphome/core/log.h"
#include "esphome/core/preferences.h"

namespace esphome {
namespace flamekeeper {
namespace settings {

static const char *const TAG = "flamekeeper.settings";

static SemaphoreHandle_t lock() {
  static SemaphoreHandle_t m = xSemaphoreCreateMutex();
  return m;
}

void heavy_begin() { xSemaphoreTake(lock(), portMAX_DELAY); }
void heavy_end() { xSemaphoreGive(lock()); }

static uint32_t next_ms = WRITE_EVERY_MS;
static uint32_t wait_from_ms = 0;
static bool waiting = false;

// 1 written, 0 waits, -1 flash refused it.
static int try_write() {
  if (xSemaphoreTake(lock(), 0) != pdTRUE)
    return 0;
  int r = 0;
  if (heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) >= MIN_BLOCK)
    r = global_preferences->sync() ? 1 : -1;
  xSemaphoreGive(lock());
  return r;
}

bool write() { return try_write() >= 0; }

void loop(uint32_t now) {
  if (int32_t(now - next_ms) < 0)
    return;
  if (try_write() != 0) {
    if (waiting)
      ESP_LOGI(TAG, "Settings written after a wait of %u s for heap", unsigned((now - wait_from_ms) / 1000));
    waiting = false;
    next_ms = now + WRITE_EVERY_MS;
    return;
  }
  if (!waiting) {
    waiting = true;
    wait_from_ms = now;
    ESP_LOGW(TAG, "Settings write waits: %u bytes free, largest block %u",
             unsigned(heap_caps_get_free_size(MALLOC_CAP_8BIT)),
             unsigned(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
  }
  next_ms = now + RETRY_MS;
}

}  // namespace settings
}  // namespace flamekeeper
}  // namespace esphome
