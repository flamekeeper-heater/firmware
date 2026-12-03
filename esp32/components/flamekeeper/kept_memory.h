// The memory that a restart keeps (an update, a crash; not a power cut): RTC slow memory on the
// ESP32, LP SRAM on the C6. It has a single fixed block. The history ring is first, then fixed
// space for the other data. Thus a change to other data never moves the ring and its readings stay.
// The static_asserts check the layout at build time, also in the host builds (tests include it).
#pragma once

#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>  // CONFIG_IDF_TARGET_*
#endif
#include <cstddef>
#include <cstdint>

#include "push.h"

namespace esphome {
namespace flamekeeper {
namespace kept {

// Most of the free space of each chip there (8,136 and 16,360 bytes in the build map files).
#if defined(CONFIG_IDF_TARGET_ESP32C6)
static const size_t HISTORY_WORDS = 16000 / 4;
#else
static const size_t HISTORY_WORDS = 8000 / 4;
#endif
static const size_t LIVE_ROOM_WORDS = 16;  // the live card (PushEngine::LiveKeep), space to grow
static const size_t CLOCK_ROOM_WORDS = 4;  // whether the clock was trusted (flamekeeper.cpp)

struct Block {
  uint32_t history[HISTORY_WORDS];   // the ring of the history of readings: first, never moves
  uint32_t history_after_run[2];     // the end of the hour sampled after a run
  uint32_t live[LIVE_ROOM_WORDS];
  uint32_t clock[CLOCK_ROOM_WORDS];
};

// A change here moves the kept data: the next flash loses it once. Change these values only on
// purpose, and tell this in the report of the flash.
static_assert(offsetof(Block, history) == 0, "the history ring must stay first");
static_assert(offsetof(Block, history_after_run) == HISTORY_WORDS * 4, "kept memory moved");
static_assert(offsetof(Block, live) == HISTORY_WORDS * 4 + 8, "kept memory moved");
static_assert(offsetof(Block, clock) == HISTORY_WORDS * 4 + 8 + 64, "kept memory moved");
static_assert(sizeof(Block) == HISTORY_WORDS * 4 + 88, "kept memory changed size");
static_assert(PushEngine::LIVE_KEEP_WORDS <= LIVE_ROOM_WORDS, "the live card outgrew its kept room");

// The board's single block (kept_memory.cpp; boards only).
Block &block();

}  // namespace kept
}  // namespace flamekeeper
}  // namespace esphome
