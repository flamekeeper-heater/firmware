#include "burn_watch.h"
#include "automation.h"
#include "bytes.h"

#include <algorithm>

namespace esphome {
namespace flamekeeper {

// The burn check (OVH-12). The safety MCU stops a flame that goes out (OVH-11). A flame that fades (a
// blocked exhaust or air intake, the fuel runs out, coking) cools the heat exchanger slowly while the fuel and the air stay the same, and the heater smokes. A fall
// of FADE_WARN_C below the highest value of the last 5 minutes raises an alert, when the pump and
// the fan are steady for STEADY_MS. A fall of FADE_STOP_C below the start of the fade stops the run
// and turns the automatic starts off. Thus frost protection or a timer does not start the heater
// again into the same fault. A pump cut (more than FUEL_CUT_HZ below its level) or a fan rise (more
// than AIR_RISE of its level) also cools the heat exchanger, so it starts the wait again.
namespace {
const uint32_t BURN_SAMPLE_MS = 10000;
static_assert(BURN_SAMPLE_MS * BurnWatch::HX_WINDOW == 5 * 60 * 1000, "OVH-12: a 5 min window");
const uint32_t STEADY_MS = 10 * 60 * 1000;
const float FUEL_CUT_HZ = 0.15f;
const float AIR_RISE = 0.10f;
const float FADE_WARN_C = 15.0f;
const float FADE_STOP_C = 25.0f;
}  // namespace

void BurnWatch::step(uint32_t now, const Status &s) {
  if (s.state != HeaterState::HEATING || !std::isfinite(s.heat_exchanger_c)) {
    this->heating_since_ms_ = 0;
    this->hx_count_ = 0;
    this->hx_since_cut_ = 0;
    this->fade_low_ = 0;
    this->fading_from_c_ = NAN;
    return;
  }
  if (this->heating_since_ms_ == 0) {
    this->heating_since_ms_ = now == 0 ? 1 : now;
    this->steady_since_ms_ = this->heating_since_ms_;
    this->fuel_ref_hz_ = s.pump_hz;
    this->air_ref_rpm_ = s.fan_rpm;
  }
  // OVH-13: a run a person started that heats for SETTLE_MS without a break turns the automatic
  // starts on again (timers, frost protection and START_AT runs do not).
  if (this->a_.disarmed() && s.run_source != Source::NONE && !is_automatic(s.run_source) &&
      uint32_t(now - this->heating_since_ms_) >= SETTLE_MS)
    this->a_.rearm(s.run_source, true);
  // Fuel and air: a cut of the fuel or a rise of the air starts the wait for a steady burn again.
  bool cut = false;
  if (std::isfinite(s.pump_hz)) {
    if (!std::isfinite(this->fuel_ref_hz_) || s.pump_hz > this->fuel_ref_hz_)
      this->fuel_ref_hz_ = s.pump_hz;
    else if (s.pump_hz < this->fuel_ref_hz_ - FUEL_CUT_HZ)
      this->fuel_ref_hz_ = s.pump_hz, cut = true;
  }
  if (std::isfinite(s.fan_rpm)) {
    if (!std::isfinite(this->air_ref_rpm_) || s.fan_rpm < this->air_ref_rpm_)
      this->air_ref_rpm_ = s.fan_rpm;
    else if (s.fan_rpm > this->air_ref_rpm_ * (1.0f + AIR_RISE))
      this->air_ref_rpm_ = s.fan_rpm, cut = true;
  }
  if (cut) {
    this->steady_since_ms_ = now;
    this->fading_from_c_ = NAN;
    this->hx_since_cut_ = 0;
    this->fade_low_ = 0;
  }

  if (this->hx_count_ != 0 && uint32_t(now - this->hx_last_ms_) < BURN_SAMPLE_MS)
    return;
  this->hx_last_ms_ = now;
  const size_t N = HX_WINDOW;
  if (this->hx_count_ == N) {
    for (size_t i = 1; i < N; i++)
      this->hx_window_[i - 1] = this->hx_window_[i];
    this->hx_count_--;
  }
  const float hx = s.heat_exchanger_c;
  this->hx_window_[this->hx_count_++] = hx;
  if (this->hx_since_cut_ < N)
    this->hx_since_cut_++;
  if (uint32_t(now - this->heating_since_ms_) < SETTLE_MS)
    return;

  // The flame fades: slowly, with the fuel and the air steady. Needs the pump rate. Each line (the
  // warning FADE_WARN_C under the top, the stop FADE_STOP_C under where the fading began) needs two
  // readings in a row past it: one odd reading neither warns nor stops the heater.
  if (!std::isfinite(s.pump_hz) || s.pump_hz <= 0.0f || uint32_t(now - this->steady_since_ms_) < STEADY_MS ||
      this->hx_count_ < N) {
    this->fade_low_ = 0;
    return;
  }
  float top = hx;
  for (size_t i = 0; i < this->hx_count_; i++)
    top = std::max(top, this->hx_window_[i]);
  if (!std::isfinite(this->fading_from_c_)) {
    this->fade_low_ = top - hx >= FADE_WARN_C ? uint8_t(this->fade_low_ + 1) : 0;
    if (this->fade_low_ < 2)
      return;
    this->fade_low_ = 0;
    this->fading_from_c_ = top;
    if (!this->warned_) {
      this->warned_ = true;
      this->a_.raise_(alert::BURN,
                      "the heat exchanger is cooling while the fuel is steady: the flame may be failing. Check the "
                      "exhaust, fuel and air intake",
                      snap::FADE_WARNING);
    }
    return;
  }
  if (hx > this->fading_from_c_ - FADE_WARN_C / 2.0f) {  // it recovered
    this->fading_from_c_ = NAN;
    this->fade_low_ = 0;
    return;
  }
  this->fade_low_ = this->fading_from_c_ - hx >= FADE_STOP_C ? uint8_t(this->fade_low_ + 1) : 0;
  if (this->fade_low_ < 2 || this->a_.stop_asked_)
    return;
  this->fade_low_ = 0;
  this->fading_from_c_ = NAN;
  this->a_.stop_(Source::BOARD);
  this->a_.raise_(alert::BURN,
                  "the heater was stopped: its flame was failing. Check the fuel, exhaust and air intake before the "
                  "next start",
                  snap::FADE_STOP);
  this->a_.disarm("the heater was stopped because its flame was failing");
}

void BurnWatch::encode_window(uint8_t w[40], uint32_t now) const {
  // Its top, then each sample as whole degrees below it.
  float top = -1000.0f;
  for (size_t i = 0; i < this->hx_count_; i++)
    top = std::max(top, this->hx_window_[i]);
  const long top_c = this->hx_count_ != 0 ? std::lround(top) : 0x8000;
  put_u16(w, uint16_t(int16_t(top_c)));
  w[2] = uint8_t(this->hx_count_);
  for (size_t i = 0; i < this->hx_count_ && i < 30; i++) {
    const long below = std::lround(top - this->hx_window_[i]);
    w[3 + i] = uint8_t(below < 0 ? 0 : (below > 255 ? 255 : below));
  }
  w[33] = uint8_t(this->hx_since_cut_);
  w[34] = std::isfinite(this->fuel_ref_hz_) ? uint8_t(std::min(254L, std::lround(this->fuel_ref_hz_ * 10.0f))) : 0xFF;
  put_u16(w + 35, std::isfinite(this->air_ref_rpm_) ? uint16_t(std::min(65534L, std::lround(this->air_ref_rpm_)))
                                                     : uint16_t(0xFFFF));
  const uint32_t steady_s = this->heating_since_ms_ != 0 ? (now - this->steady_since_ms_) / 1000 : 0;
  put_u16(w + 37, uint16_t(std::min<uint32_t>(steady_s, 65535)));
}

}  // namespace flamekeeper
}  // namespace esphome
