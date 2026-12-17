#include "wired_sensor.h"

namespace esphome {
namespace flamekeeper {

uint8_t onewire_crc8(const uint8_t *data, size_t n) {
  uint8_t crc = 0;
  for (size_t i = 0; i < n; i++) {
    uint8_t b = data[i];
    for (int k = 0; k < 8; k++) {
      const bool mix = (crc ^ b) & 0x01;
      crc >>= 1;
      if (mix)
        crc ^= 0x8C;
      b >>= 1;
    }
  }
  return crc;
}

bool ds18b20_rom_ok(const uint8_t rom[8]) { return rom[0] == DS18B20_FAMILY && onewire_crc8(rom, 7) == rom[7]; }

bool ds18b20_celsius(const uint8_t sp[9], float *celsius) {
  bool zero = true;
  for (int i = 0; i < 9; i++)
    zero = zero && sp[i] == 0;
  if (zero || onewire_crc8(sp, 8) != sp[8])
    return false;
  const int16_t raw = int16_t(uint16_t(sp[1]) << 8 | sp[0]);  // 1/16 C
  if (raw == 0x0550 || raw < -55 * 16 || raw > 125 * 16)
    return false;
  *celsius = float(raw) / 16.0f;
  return true;
}

}  // namespace flamekeeper
}  // namespace esphome
