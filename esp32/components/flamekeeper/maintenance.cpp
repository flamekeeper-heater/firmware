#include "maintenance.h"
#include "automation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

namespace esphome {
namespace flamekeeper {

namespace {
const float SOOT_DRAIN_MIN_S = 5 * 60;
const float SOOT_STEP_C = 15.0f;  // each step above the burn-off temperature halves the time
}  // namespace

// ---------------------------------------------------------------- glow plug

void MaintenanceWatch::step_glow(uint32_t now, const Status &s) {
  // The heater started with a plug-type warning (a 12 V supply: it could not overheat the plug).
  if (s.answering && s.plug_warning)
    this->a_.set_alert_(alert::GLOW_PLUG_TYPE, true,
                        "glow plug: a 24 V plug on a 12 V supply, or a plug not checked since installed: it may "
                        "heat less; a cold start checks it");
  if (this->a_.c_.tuning().extra(M_GLOW_TRACK) == 0)
    this->a_.set_alert_(alert::GLOW_DRIFT, false, "");  // wear not tracked: no alert
  const bool on = s.answering && s.state == HeaterState::STARTING && std::isfinite(s.glow_v) &&
                  std::isfinite(s.glow_a) && s.glow_v > 4.0f && s.glow_a > 2.0f;
  if (on) {
    if (this->glow_on_since_ms_ == 0)
      this->glow_on_since_ms_ = now == 0 ? 1 : now;
    if (uint32_t(now - this->glow_on_since_ms_) >= 15 * 1000) {
      const float r = s.glow_v / s.glow_a * 1000.0f;
      if (r > 0.0f && r < 60000.0f) {
        const size_t N = sizeof(this->glow_window_) / sizeof(this->glow_window_[0]);
        if (this->glow_window_n_ == N) {
          for (size_t i = 1; i < N; i++)
            this->glow_window_[i - 1] = this->glow_window_[i];
          this->glow_window_n_--;
        }
        this->glow_window_[this->glow_window_n_++] = uint16_t(std::lround(r));
      }
    }
    return;
  }
  // The plug went off: one reading for this start, the median of its last 10 s. Only a preheat that
  // ran to its end counts (the heater still starting or heating): a start stopped or refused earlier
  // reads a cooler plug.
  const bool preheat_done = s.state == HeaterState::STARTING || s.state == HeaterState::HEATING;
  if (this->glow_on_since_ms_ != 0 && !this->glow_read_this_run_ && this->glow_window_n_ >= 5 && preheat_done) {
    uint16_t sorted[10];
    const size_t n = this->glow_window_n_;
    std::memcpy(sorted, this->glow_window_, n * sizeof(uint16_t));
    for (size_t i = 1; i < n; i++)
      for (size_t j = i; j > 0 && sorted[j - 1] > sorted[j]; j--)
        std::swap(sorted[j - 1], sorted[j]);
    this->glow_read_this_run_ = true;
    this->glow_reading_(sorted[n / 2]);
  }
  this->glow_on_since_ms_ = 0;
  this->glow_window_n_ = 0;
}

void MaintenanceWatch::glow_reading_(uint16_t mohm) {
  Saved &m = this->saved_;
  if (m.glow_n == GLOW_READINGS) {
    for (size_t i = 1; i < GLOW_READINGS; i++)
      m.glow_readings[i - 1] = m.glow_readings[i];
    m.glow_n--;
  }
  m.glow_readings[m.glow_n++] = mohm;
  if (m.glow_starts < 0xFFFF)
    m.glow_starts++;
  this->a_.log_(LogKind::GLOW_READING, Source::NONE, 0, mohm);
  if (m.glow_starts <= 3) {
    // The baseline: the average of the first 3 starts with this plug.
    uint32_t sum = 0;
    const size_t k = m.glow_starts < m.glow_n ? m.glow_starts : m.glow_n;
    for (size_t i = m.glow_n - k; i < m.glow_n; i++)
      sum += m.glow_readings[i];
    m.glow_baseline_mohm = uint16_t(sum / k);
  } else {
    // The alert comes only while wear tracking is on. The readings and the baseline stay in both cases.
    const Tuning &t = this->a_.c_.tuning();
    const int drift = t.extra(M_GLOW_DRIFT);
    bool all = t.extra(M_GLOW_TRACK) != 0 && m.glow_n >= 3 && m.glow_baseline_mohm != 0xFFFF && m.glow_baseline_mohm != 0;
    for (size_t i = m.glow_n >= 3 ? m.glow_n - 3 : 0; all && i < m.glow_n; i++) {
      const float off = std::fabs(float(m.glow_readings[i]) - m.glow_baseline_mohm) / m.glow_baseline_mohm * 100.0f;
      all = off > float(drift);
    }
    if (all) {
      this->a_.set_alert_(alert::GLOW_DRIFT, true,
                          "the glow plug's resistance has drifted from when it was new: it may be wearing out");
    }
  }
  this->save_now();
}

Outcome MaintenanceWatch::glow_new_plug() {
  // The heater forgets the old plug's type check too (a safety MCU that has one).
  if (Heater *h = this->a_.c_.heater())
    h->glow_plug_fitted();
  this->a_.set_alert_(alert::GLOW_PLUG_TYPE, false, "");
  this->saved_.glow_baseline_mohm = 0xFFFF;
  this->saved_.glow_starts = 0;
  this->saved_.glow_n = 0;
  this->a_.set_alert_(alert::GLOW_DRIFT, false, "");
  this->save_now();
  this->a_.c_.refresh();
  return Outcome::ok();
}

// ---------------------------------------------------------------- carbon burn-off

void MaintenanceWatch::step_carbon(uint32_t now, const Status &s, float dt) {
  if (!(dt > 0.0f) || dt > FuelMeter::GAP_MAX_S)
    dt = 0.0f;
  const Tuning &t = this->a_.c_.tuning();
  const bool was_draining = this->soot_draining_;
  this->soot_draining_ = false;
  if (t.extra(M_SOOT_TRACK) == 0) {  // off: nothing counts, no alert; the value is kept
    this->a_.set_alert_(alert::CARBON_HIGH, false, "");
    if (was_draining)
      this->a_.c_.refresh();
    return;
  }
  const float full = float(t.extra(M_REMINDER)) * 3600.0f;
  // A steady burn: heating, past the first minutes (the start and the warm-up do not count).
  const float hx = s.heat_exchanger_c;
  const bool steady = s.answering && s.state == HeaterState::HEATING && std::isfinite(hx) && this->a_.burn_.settled(now);
  const float burnoff_c = float(t.extra(M_BURNOFF_C));
  const float before = this->soot_s_;
  if (steady) {
    if (hx < float(t.extra(M_SOOT_FLOOR))) {
      this->soot_s_ += dt;
    } else if (hx > burnoff_c && this->soot_s_ > 0.0f) {
      // "Carbon clear time" at the burn-off temperature clears it all; each 15 C above halves the
      // time, never under 5 minutes.
      const float drain_s = std::max(SOOT_DRAIN_MIN_S, float(t.extra(M_LENGTH)) * 60.0f /
                                                           std::exp2((hx - burnoff_c) / SOOT_STEP_C));
      this->soot_s_ = std::max(0.0f, this->soot_s_ - full * dt / drain_s);
      this->soot_draining_ = true;
    }
  }
  this->saved_.soot_s = uint32_t(std::lround(this->soot_s_));
  if (before > 0.0f && this->soot_s_ <= 0.0f) {  // burnt clean: log it and save it at once
    this->a_.log_(LogKind::SOOT_CLEARED, Source::NONE, 0, 0);
    this->save_now();
  }
  // Alert bit 9 at 100 %, until the buildup is gone again.
  const bool due = this->soot_s_ >= full || ((this->a_.alerts_ & alert::CARBON_HIGH) && this->soot_s_ > 0.0f);
  char text[Automation::ALERT_TEXT_MAX + 1];
  std::snprintf(text, sizeof(text), "carbon buildup is high: run the heater above %d °C for about %d min",
                int(t.extra(M_BURNOFF_C)), int(t.extra(M_LENGTH)));
  this->a_.set_alert_(alert::CARBON_HIGH, due, text);
  if (this->soot_draining_ != was_draining)
    this->a_.c_.refresh();
}

uint8_t MaintenanceWatch::soot_percent() const {
  const Tuning &t = this->a_.c_.tuning();
  if (t.extra(M_SOOT_TRACK) == 0)
    return 0xFF;
  const float pct = this->soot_s_ * 100.0f / (float(t.extra(M_REMINDER)) * 3600.0f);
  return uint8_t(std::min(250.0f, std::floor(pct)));
}

Outcome MaintenanceWatch::soot_reset() {
  this->soot_s_ = 0.0f;
  this->saved_.soot_s = 0;
  this->soot_draining_ = false;
  this->a_.set_alert_(alert::CARBON_HIGH, false, "");
  this->a_.log_(LogKind::SOOT_CLEARED, Source::NONE, 1, 0);
  this->save_now();
  this->a_.c_.refresh();
  return Outcome::ok();
}

}  // namespace flamekeeper
}  // namespace esphome
