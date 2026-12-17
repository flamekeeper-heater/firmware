#include "flamekeeper_wired.h"

#include "esphome/components/flamekeeper/wired_sensor.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome {
namespace flamekeeper_wired {

static const char *const TAG = "flamekeeper.wired";

static const uint8_t SEARCH_ROM = 0xF0;
static const uint8_t MATCH_ROM = 0x55;
static const uint8_t CONVERT_T = 0x44;
static const uint8_t READ_SCRATCHPAD = 0xBE;

void WiredSensor::setup() {
  this->hub_->controller().set_wired_room(true);
  this->tx_->setup();
  this->tx_->digital_write(false);  // the line released
  this->rx_->setup();
  this->tx_isr_ = this->tx_->to_isr();
  this->rx_isr_ = this->rx_->to_isr();
  // The harness 5 V stays on: it powers the sensor and the line's pull-up. On USB-only power the
  // switch's undervoltage lockout keeps it off.
  this->power_->setup();
  this->power_->digital_write(true);
  this->due_ms_ = millis() + 100;
}

// Reset: the line low for 480 us, then a device pulls it low again 15-60 us after the release, for
// 60-240 us. The line is sampled 70 us after the release.
bool WiredSensor::reset_() {
  if (!this->rx_isr_.digital_read())
    return false;  // the line held low: no pull-up, or a short
  this->tx_isr_.digital_write(true);
  delayMicroseconds(480);
  bool present;
  {
    InterruptLock lock;
    this->tx_isr_.digital_write(false);
    delayMicroseconds(70);
    present = !this->rx_isr_.digital_read();
  }
  delayMicroseconds(410);
  return present;
}

// A write slot: low for 6 us (a 1) or 60 us (a 0), then released; 70 us in all.
void IRAM_ATTR WiredSensor::write_bit_(bool bit) {
  {
    InterruptLock lock;
    this->tx_isr_.digital_write(true);
    delayMicroseconds(bit ? 6 : 60);
    this->tx_isr_.digital_write(false);
  }
  delayMicroseconds(bit ? 64 : 10);
}

// A read slot: low for 2 us, released, sampled 13 us after the start (the device holds a 0 for at
// least 15 us). The 11 us between leave room for the rise through the 4.7 k pull-up.
bool IRAM_ATTR WiredSensor::read_bit_() {
  bool r;
  {
    InterruptLock lock;
    this->tx_isr_.digital_write(true);
    delayMicroseconds(2);
    this->tx_isr_.digital_write(false);
    delayMicroseconds(11);
    r = this->rx_isr_.digital_read();
  }
  delayMicroseconds(55);
  return r;
}

void WiredSensor::write_byte_(uint8_t b) {
  for (int i = 0; i < 8; i++)
    this->write_bit_((b >> i) & 1);
}

uint8_t WiredSensor::read_byte_() {
  uint8_t b = 0;
  for (int i = 0; i < 8; i++)
    b |= uint8_t(this->read_bit_()) << i;
  return b;
}

// The first device of a ROM search: at each bit where devices differ, the 0 branch.
bool WiredSensor::find_() {
  if (!this->reset_())
    return false;
  uint8_t rom[8] = {};
  this->write_byte_(SEARCH_ROM);
  for (int i = 0; i < 64; i++) {
    const bool bit = this->read_bit_();
    const bool complement = this->read_bit_();
    if (bit && complement)
      return false;  // no device took part
    const bool take = bit != complement ? bit : false;
    this->write_bit_(take);
    if (take)
      rom[i / 8] |= uint8_t(1u << (i % 8));
  }
  if (!flamekeeper::ds18b20_rom_ok(rom)) {
    if (!this->other_logged_)
      ESP_LOGW(TAG, "A device answers on the wired sensor pin, but not as a DS18B20 (family %02X)", rom[0]);
    this->other_logged_ = true;
    return false;
  }
  this->other_logged_ = false;
  memcpy(this->rom_, rom, sizeof(rom));
  this->found_ = true;
  this->failures_ = 0;
  ESP_LOGI(TAG, "Wired sensor found: %02X-%02X%02X%02X%02X%02X%02X", rom[0], rom[6], rom[5], rom[4], rom[3],
           rom[2], rom[1]);
  return true;
}

bool WiredSensor::select_() {
  if (!this->reset_())
    return false;
  this->write_byte_(MATCH_ROM);
  for (uint8_t b : this->rom_)
    this->write_byte_(b);
  return true;
}

void WiredSensor::read_(uint32_t now) {
  if (!this->select_())
    return this->failed_("no answer");
  this->write_byte_(READ_SCRATCHPAD);
  uint8_t sp[9];
  for (uint8_t &b : sp)
    b = this->read_byte_();
  float c;
  if (!flamekeeper::ds18b20_celsius(sp, &c))
    return this->failed_("a bad reading");
  this->failures_ = 0;
  ESP_LOGV(TAG, "Wired sensor: %.2f C", c);
  this->hub_->controller().room().wired(c, now);
}

void WiredSensor::failed_(const char *why) {
  if (++this->failures_ < LOST_AFTER)
    return;
  this->found_ = false;
  ESP_LOGW(TAG, "Wired sensor lost (%s %u times in a row)", why, unsigned(LOST_AFTER));
}

void WiredSensor::loop() {
  const uint32_t now = millis();
  if (int32_t(now - this->due_ms_) < 0)
    return;
  if (this->converting_) {
    this->converting_ = false;
    this->read_(now);
    this->due_ms_ = now + PERIOD_MS - CONVERT_MS;
    return;
  }
  this->due_ms_ = now + PERIOD_MS;
  if (!this->found_ && !this->find_())
    return;
  if (!this->select_())
    return this->failed_("no answer");
  this->write_byte_(CONVERT_T);
  this->converting_ = true;
  this->due_ms_ = now + CONVERT_MS;
}

void WiredSensor::dump_config() {
  ESP_LOGCONFIG(TAG, "Wired room sensor (DS18B20, 1-Wire):");
  LOG_PIN("  TX (line low when high): ", this->tx_);
  LOG_PIN("  RX: ", this->rx_);
  LOG_PIN("  5 V switch: ", this->power_);
}

}  // namespace flamekeeper_wired
}  // namespace esphome
