// Writes the settings to flash (ESPHome's preferences sync) without a heap shortage on the board.
//
// ESPHome compares a setting longer than 256 bytes with the copy in flash through a buffer from the
// heap. It aborts the board when it cannot get the buffer (the event log's setting is 2 KB). Thus
// the write waits while the largest free block is small. It never overlaps the relay's TLS
// handshake, which uses most of the heap for a few seconds: the two hold one lock in turn. A
// setting saved during the wait is not lost: the board writes it when there is space, and a clean
// restart writes all settings. Only a power cut during the wait loses it.
//
// The shared package switches off ESPHome's own write each minute (flash_write_interval: never).
// loop() does this write.
#pragma once

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace flamekeeper {
namespace settings {

static const uint32_t WRITE_EVERY_MS = 60000;  // ESPHome's default interval
static const uint32_t RETRY_MS = 5000;         // after a wait
static const size_t MIN_BLOCK = 4096;          // the largest setting, with space to spare

// Writes the waiting settings now if the heap permits, else loop() writes them later. False only
// when the flash refused the write.
bool write();
// From the board's loop: a write each minute, or each 5 s while a write waits.
void loop(uint32_t now);
// Around a task that uses most of the heap at once (the relay's TLS handshake). A write waits for
// the task, and the task waits for a write in progress.
void heavy_begin();
void heavy_end();

}  // namespace settings
}  // namespace flamekeeper
}  // namespace esphome
