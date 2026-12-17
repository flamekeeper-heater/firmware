// The wired room sensor: one DS18B20 on the harness DATA pin (1-Wire). The checks of what it sends,
// in plain C++ with no ESPHome or ESP-IDF headers, so the unit tests run on the host
// (tests/test_wired_sensor.cpp). flamekeeper_wired drives the bus.
#pragma once

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace flamekeeper {

static const uint8_t DS18B20_FAMILY = 0x28;

// The 1-Wire CRC-8 (polynomial x^8 + x^5 + x^4 + 1, as the DS18B20 sends it).
uint8_t onewire_crc8(const uint8_t *data, size_t n);

// A ROM code (8 bytes, family code first) of a DS18B20, with a good CRC.
bool ds18b20_rom_ok(const uint8_t rom[8]);

// The temperature in a scratchpad (9 bytes). False on a bad CRC, an all-zero scratchpad, the
// power-on value (85.0 C: no conversion done yet), or a value out of the part's range.
bool ds18b20_celsius(const uint8_t scratchpad[9], float *celsius);

}  // namespace flamekeeper
}  // namespace esphome
