#include "checkup.h"

#include <cstdlib>

namespace esphome {
namespace flamekeeper {

static const uint16_t U16_UNKNOWN = 0xFFFF;
// GLW-11, OVH-6: a cool heat exchanger reads near the board, or below 40 C; below 0 C and more than
// 20 K under the board it is a sensor fault. A heat exchanger at 40 C or more and more than 10 K above
// the board is still warm from a run: the check up cannot judge the sensors.
static const int16_t NEAR_BOARD_C10 = 100;
static const int16_t COOL_C10 = 400;
static const int16_t BELOW_BOARD_C10 = 200;

static void put16(uint8_t *p, uint16_t v) {
  p[0] = uint8_t(v);
  p[1] = uint8_t(v >> 8);
}

Checkup::Checkup(Controller &controller) : c_(controller) {
  this->c_.on_event([this](Event e, Result, uint16_t id, const char *) {
    if (e == Event::START_REFUSED && this->following_ && !this->have_) {
      this->refused_ = true;
      this->refused_why_ = uint8_t(id);
      this->following_ = false;
      this->shown_step_ = ENDED;
      if (this->step_cb_)
        this->step_cb_(ENDED);
      if (this->end_cb_)
        this->end_cb_(ENDED, REFUSED, 0);
    }
  });
}

Outcome Checkup::start(Source source) {
  const Outcome o = this->c_.set_mode(Mode::CHECKUP, source);
  if (!o.accepted())
    return o;
  this->r_ = CheckupReading{};
  this->have_ = false;
  this->following_ = true;
  this->source_ = source;
  this->refused_ = false;
  this->refused_why_ = 0;
  this->shown_step_ = NONE;
  return o;
}

void Checkup::tick() {
  if (!this->following_)
    return;
  CheckupReading r;
  if (!this->c_.heater()->checkup(r))
    return;
  this->r_ = r;
  this->have_ = true;
  if (r.step != this->shown_step_) {
    this->shown_step_ = r.step;
    if (this->step_cb_)
      this->step_cb_(r.step);
  }
  if (r.step == DONE || r.step == ENDED) {
    this->following_ = false;
    uint8_t looks = 0;
    for (uint8_t i = 0; i < ITEMS; i++)
      if (this->verdict(Item(i)) == LOOK)
        looks |= uint8_t(1u << i);
    if (this->end_cb_)
      this->end_cb_(r.step, this->why_(), looks);
  }
}

uint8_t Checkup::step_() const {
  if (this->refused_)
    return ENDED;
  if (!this->have_)
    return this->following_ ? SELF_TEST : NONE;
  return this->r_.step;
}

uint8_t Checkup::why_() const {
  if (this->refused_)
    return REFUSED;
  if (this->step_() != ENDED)
    return 0;
  return this->r_.fault != 0 ? FAULT : STOPPED;
}

static bool near(uint16_t rpm, uint16_t asked) {
  return rpm != U16_UNKNOWN && asked != U16_UNKNOWN &&
         uint32_t(std::abs(int(rpm) - int(asked))) * 100u <= uint32_t(asked) * Checkup::FAN_LINE_PCT;
}

Checkup::Verdict Checkup::verdict(Item item) const {
  if (this->refused_)
    return CANNOT;
  if (!this->have_)
    return NOT_YET;
  const CheckupReading &r = this->r_;
  const bool ended = this->ended_();
  switch (item) {
    case SELF_TEST_ITEM:
      if (r.self_test_failed != 0 || (ended && r.why == uint8_t(Reason::SELF_TEST)))
        return LOOK;
      return this->past_(SELF_TEST) ? FINE : ended ? CANNOT : NOT_YET;
    case FAN_ITEM:
      if (ended && r.fault == uint8_t(Fault::FAN))
        return LOOK;
      if (this->past_(SWEEP))
        return near(r.fan_min_rpm, r.fan_min_target) && near(r.fan_max_rpm, r.fan_max_target) ? FINE : LOOK;
      return ended ? CANNOT : NOT_YET;
    case GLOW_ITEM:
      if (ended && r.fault == uint8_t(Fault::GLOW_PLUG))
        return LOOK;
      if (r.plug_verdict != 0xFF)
        return r.plug_verdict == 0 ? FINE : LOOK;  // GLW-10 to GLW-13: a warning or a refusal
      return this->past_(GLOW) || ended ? CANNOT : NOT_YET;
    case SENSORS_ITEM: {
      const int16_t hx = r.hx_c10, board = r.board_c10;
      if (hx == INT16_MIN || board == INT16_MIN || (hx < 0 && hx < board - BELOW_BOARD_C10))
        return LOOK;
      if (hx < COOL_C10 || std::abs(int(hx) - int(board)) <= NEAR_BOARD_C10)
        return FINE;
      return hx - board > NEAR_BOARD_C10 ? CANNOT : LOOK;
    }
    case PUMP_ITEM:
      if (ended && r.fault == uint8_t(Fault::PUMP))
        return LOOK;
      if (this->past_(PUMP))
        return r.strokes == 1 && r.stroke_ma != U16_UNKNOWN && r.stroke_ma >= r.rise_ma ? FINE : LOOK;  // PMP-15
      return ended ? CANNOT : NOT_YET;
    default:
      return NOT_YET;
  }
}

void Checkup::encode(uint8_t *out) const {
  const CheckupReading &r = this->r_;  // all unknown before the first record
  out[0] = this->step_();
  out[1] = this->why_();
  out[2] = this->refused_ ? this->refused_why_ : this->why_() == FAULT ? r.fault : 0;
  for (uint8_t i = 0; i < ITEMS; i++)
    out[3 + i] = this->verdict(Item(i));
  put16(out + 8, r.self_test_failed);
  put16(out + 10, r.fan_min_target);
  put16(out + 12, r.fan_min_rpm);
  put16(out + 14, r.fan_max_target);
  put16(out + 16, r.fan_max_rpm);
  put16(out + 18, r.fan_max_ca);
  put16(out + 20, r.plug_mohm);
  put16(out + 22, r.glow_ca);
  put16(out + 24, r.glow_cv);
  out[26] = r.plug_type == 12 ? 1 : r.plug_type == 24 ? 2 : 0;
  out[27] = r.plug_verdict == 1 ? 1 : 0;  // the GLW-13 warning
  put16(out + 28, uint16_t(r.hx_c10));
  put16(out + 30, uint16_t(r.board_c10));
  put16(out + 32, r.stroke_ma);
  put16(out + 34, r.supply_min_cv);
  put16(out + 36, r.rise_ma);
  out[38] = FAN_LINE_PCT;
  out[39] = 0;
}

}  // namespace flamekeeper
}  // namespace esphome
