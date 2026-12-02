// Writing the settings to flash (ESPHome's preferences sync) without running the board out of heap.
//
// ESPHome compares a setting longer than 256 bytes with the copy in flash through a buffer from the
// heap, and aborts the board when it cannot have one (the event log's setting is 2 KB). So the
// write waits while the largest free block is small, and never overlaps the relay's TLS handshake,
// which takes most of the heap for a few seconds: the two hold one lock in turn. A setting saved
// while the write waits is not lost: it is written once there is room, and a clean restart writes
// everything; only a power cut in that wait loses it.
//
// The shared package turns ESPHome's own minute-by-minute write off (flash_write_interval: never);
// loop() does it instead.
#pragma once

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace flamekeeper {
namespace settings {

static const uint32_t WRITE_EVERY_MS = 60000;  // ESPHome's default interval
static const uint32_t RETRY_MS = 5000;         // after a wait
static const size_t MIN_BLOCK = 4096;          // the largest setting, with room to spare

// Writes what is waiting now if the heap allows, or leaves it to loop(). False only when flash
// refused the write.
bool write();
// From the board's loop: a write every minute, every 5 s while one waits.
void loop(uint32_t now);
// Around anything that takes most of the heap at once (the relay's TLS handshake): a write waits
// for it, and it waits for a write under way.
void heavy_begin();
void heavy_end();

}  // namespace settings
}  // namespace flamekeeper
}  // namespace esphome
