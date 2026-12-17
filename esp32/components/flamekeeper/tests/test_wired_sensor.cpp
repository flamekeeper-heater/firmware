// The checks of the wired sensor's ROM code and scratchpad (wired_sensor.h).
#include "../wired_sensor.h"

#include "check.h"

namespace fk = esphome::flamekeeper;

int main() {
  // The CRC example of Maxim's application note 27: ROM 02 1C B8 01 00 00 00, CRC A2.
  const uint8_t an27[7] = {0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00};
  CHECK(fk::onewire_crc8(an27, 7) == 0xA2);
  const uint8_t rom[8] = {0x28, 0xFF, 0x64, 0x1E, 0x0F, 0x16, 0x03, 0x00};
  uint8_t good[8];
  for (int i = 0; i < 7; i++)
    good[i] = rom[i];
  good[7] = fk::onewire_crc8(rom, 7);
  CHECK(fk::ds18b20_rom_ok(good));
  good[0] = 0x10;  // another family
  good[7] = fk::onewire_crc8(good, 7);
  CHECK(!fk::ds18b20_rom_ok(good));

  auto pad = [](uint8_t lo, uint8_t hi, uint8_t out[9]) {
    const uint8_t sp[8] = {lo, hi, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10};
    for (int i = 0; i < 8; i++)
      out[i] = sp[i];
    out[8] = fk::onewire_crc8(sp, 8);
  };
  uint8_t sp[9];
  float c = 0;
  pad(0x50, 0x01, sp);  // 21.0 C
  CHECK(fk::ds18b20_celsius(sp, &c) && c == 21.0f);
  pad(0x5E, 0xFF, sp);  // -10.125 C
  CHECK(fk::ds18b20_celsius(sp, &c) && c == -10.125f);
  sp[0] ^= 0x01;  // a bit lost on the wire
  CHECK(!fk::ds18b20_celsius(sp, &c));
  pad(0x50, 0x05, sp);  // 85.0 C: the power-on value
  CHECK(!fk::ds18b20_celsius(sp, &c));
  const uint8_t zero[9] = {};  // the line held low: all zero, and the CRC of zeros is zero
  CHECK(!fk::ds18b20_celsius(zero, &c));

  return report("wired_sensor");
}
