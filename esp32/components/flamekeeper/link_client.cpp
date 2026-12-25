#include "link_client.h"
#include "bytes.h"
#include "check_names.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#ifdef USE_ESP32
#include "esphome/core/log.h"
#endif

namespace esphome {
namespace flamekeeper {

namespace {
#ifdef USE_ESP32
const char *const TAG = "flamekeeper.link";
#endif
float fixed(int32_t raw, int32_t unknown, float scale) { return raw == unknown ? NAN : float(raw) / scale; }
const char *const QUEUE_FULL_TEXT = "too many changes waiting";
}  // namespace

LinkClient::LinkClient(LinkTransport *transport) : transport_(transport) {
  link_parser_init(&this->parser_, LINK_REPLY);
  link_status_unknown(&this->status_);
  link_detail_unknown(&this->detail_);
  this->status_.state = 0;
}

// ---------------------------------------------------------------- the link

void LinkClient::loop(uint32_t now) {
  this->now_ = now;
  if (!this->started_) {
    this->started_ = true;
    this->heard_ms_ = now;  // silence counts from the start
    // WDG-17: before the first frame, one 0x7F with no pin driven. Only a ROM loader answers.
    if (this->probe_ && this->mcu_available_())
      this->mcu_->begin(McuJob::FIRST_INSTALL, false, now);
  }
  if (this->install_unfinished_)
    return;  // WDG-17: silent until a power-on
  // The safety MCU updater has the UART. The link waits, and starts again when it gets the UART back.
  if (this->mcu_ != nullptr) {
    this->mcu_->loop(now);
    if (this->mcu_->owns_uart()) {
      if (!this->lent_) {
        this->lent_ = true;
        this->down_();
        this->outstanding_ = false;
      }
      return;
    }
    if (this->lent_) {
      this->lent_ = false;
      this->relink_();
    }
  }
  for (int c; (c = this->transport_->read()) >= 0;) {
    if (link_parser_feed(&this->parser_, uint8_t(c)))
      this->on_reply_(this->parser_.buf);
    if (this->mcu_ != nullptr && this->mcu_->owns_uart())
      return;  // the MCU accepted UPDATE_PREPARE: nothing more on the link
  }
  if (this->outstanding_ && now - this->out_ms_ >= REPLY_TIMEOUT_MS) {
    this->outstanding_ = false;
    if (this->up_ && ++this->misses_ >= MISSES_DOWN)
      this->down_();
  }
  if (!this->outstanding_)
    this->send_next_(now);
  if (this->mcu_ != nullptr)
    this->mcu_->on_link(this->up_, this->info_.version);
  // OVH-18: no result from the restarted MCU (its power-up test waits while the sensor reads hot).
  if (this->latch_phase_ == LatchPhase::SELF_TEST && now - this->latch_ms_ >= LATCH_SELF_TEST_MS)
    this->latch_fail_(1u << 11, 0);  // CHECK_FAIL_TIMEOUT
  this->auto_step_(now);
}

// After the updater: the MCU did a reset, so the link starts again with HELLO.
void LinkClient::relink_() {
  link_parser_init(&this->parser_, LINK_REPLY);
  this->down_();
  this->outstanding_ = false;
  this->polled_once_ = false;
  this->heard_ms_ = this->now_;
  this->latch_phase_ = LatchPhase::IDLE;
  this->latch_ = LatchTestReading{};
  link_detail_unknown(&this->detail_);  // the restarted MCU judges its CO sensor again
}

void LinkClient::send_(uint8_t op, const uint8_t *payload, size_t len, uint16_t id, uint32_t now) {
  uint8_t frame[LINK_FRAME_MAX];
  if (++this->seq_ == 0)
    this->seq_ = 1;
  size_t n = link_build_request(this->seq_, op, payload, len, frame);
  if (n == 0)
    return;
  this->outstanding_ = true;
  this->out_seq_ = this->seq_;
  this->out_op_ = op;
  this->out_id_ = id;
  this->out_ms_ = now;
  this->transport_->send(frame, n);
}

void LinkClient::send_next_(uint32_t now) {
  if (!this->up_) {
    if (!this->polled_once_ || now - this->last_hello_ms_ >= HELLO_MS) {
      this->polled_once_ = true;
      this->last_hello_ms_ = now;
      const uint8_t major = LINK_MAJOR;
      this->send_(LINK_OP_HELLO, &major, 1, 0, now);
    }
    return;
  }
  // The poll keeps its 10 Hz rate: it is the dead-man heartbeat.
  if (now - this->last_poll_ms_ >= POLL_MS) {
    this->last_poll_ms_ = now;
    link_desired want{};
    want.start = this->start_;
    want.mode = this->heat_after_stop_ ? LINK_MODE_OFF : this->mode_;
    want.power = power_to_level(this->power_);
    want.fuel_trim = this->fuel_trim_;
    want.fan_trim = this->fan_trim_;
    want.flags = this->board_updating_ ? LINK_WANT_UPDATING : 0;  // the MCU also refuses starts
    uint8_t p[LINK_DESIRED_SIZE];
    link_encode_desired(&want, p);
    this->send_(LINK_OP_POLL, p, sizeof(p), 0, now);
    return;
  }
  if (!this->queue_cmds_.empty()) {
    Request r = this->queue_cmds_.front();
    this->queue_cmds_.pop_front();
    this->send_(r.op, r.payload, r.len, r.id, now);
    return;
  }
  if (this->latch_send_(now))
    return;
  // Read the full fault log, one page at a time, when it is not known or Status gives a newer number.
  if (this->has_log_() && this->have_status_ &&
      (this->log_busy_ || !this->log_known_ || this->status_.log_seq != this->log_newest_())) {
    if (!this->log_busy_) {
      this->log_busy_ = true;
      this->log_reading_.clear();
    }
    uint8_t from = uint8_t(this->log_reading_.size());
    this->send_(LINK_OP_FAULT_LOG, &from, 1, 0, now);
    return;
  }
  // LNK-14: the snapshot of a new latched fault or a failed power-up test, once.
  if (this->snap_want_ != 0 && !this->snap_unsupported_) {
    const uint8_t which = (this->snap_want_ & (1u << LINK_SNAPSHOT_RUN)) ? LINK_SNAPSHOT_RUN : LINK_SNAPSHOT_TEST;
    this->send_(LINK_OP_SNAPSHOT, &which, 1, which, now);
    return;
  }
  // CHK-5: the check up's record, each second from its start until the record shows its end.
  const bool checkup_open = this->mode_ == LINK_MODE_CHECKUP ||
                            (this->have_checkup_ && this->checkup_.step != LINK_CHECKUP_NONE &&
                             this->checkup_.step < LINK_CHECKUP_DONE);
  if (checkup_open && now - this->last_checkup_ms_ >= DETAIL_MS) {
    this->last_checkup_ms_ = now;
    this->send_(LINK_OP_CHECKUP, nullptr, 0, 0, now);
    return;
  }
  // Describe the parameter table once.
  if (this->param_count_ != 0 && !this->params_ready_()) {
    for (size_t i = 0; i < this->param_count_; i++) {
      if (i >= this->params_.size() || !this->params_[i].described) {
        uint8_t index = uint8_t(i);
        this->send_(LINK_OP_PARAM_DESCRIBE, &index, 1, 0, now);
        return;
      }
    }
  }
  // Then the description of each parameter, once. An MCU without PARAM_HELP answers NOT_SUPPORTED,
  // and the parameter gets an empty description.
  if (this->params_ready_()) {
    for (const Param &p : this->params_) {
      if (!p.help_done) {
        uint8_t q[3];
        put_u16(q, p.desc.id);
        q[2] = uint8_t(p.help.size());
        this->send_(LINK_OP_PARAM_HELP, q, 3, p.desc.id, now);
        return;
      }
    }
  }
  // Send HELLO again at intervals: the MCU's description can change (its firmware text, a firmware
  // update, a different parameter table).
  if (now - this->last_hello_ms_ >= INFO_REFRESH_MS) {
    this->last_hello_ms_ = now;
    const uint8_t major = LINK_MAJOR;
    this->send_(LINK_OP_HELLO, &major, 1, 0, now);
    return;
  }
  if (now - this->last_detail_ms_ >= DETAIL_MS) {
    this->last_detail_ms_ = now;
    this->send_(LINK_OP_DETAIL, nullptr, 0, 0, now);
    return;
  }
  // Keep the parameter values fresh, one at a time.
  if (this->params_ready_() && !this->params_.empty() && now - this->last_param_ms_ >= PARAM_REFRESH_MS) {
    this->last_param_ms_ = now;
    this->refresh_index_ = (this->refresh_index_ + 1) % this->params_.size();
    uint8_t p[2];
    put_u16(p, this->params_[this->refresh_index_].desc.id);
    this->send_(LINK_OP_PARAM_GET, p, 2, this->params_[this->refresh_index_].desc.id, now);
  }
}

void LinkClient::down_() {
  this->up_ = false;
  this->have_status_ = false;
  this->status_unread_ = false;
  this->need_baseline_ = true;
  this->misses_ = 0;
  this->queue_cmds_.clear();
  this->log_known_ = false;  // read again when the link is up: the MCU can reset or change
  this->log_busy_ = false;
  this->snap_want_ = 0;
  this->snap_unsupported_ = false;  // the MCU can be another build when the link is up again
  this->snap_log_known_ = false;
}

void LinkClient::on_reply_(const uint8_t *f) {
  if (!this->outstanding_ || link_frame_seq(f) != this->out_seq_ || link_frame_op(f) != this->out_op_)
    return;  // late or unrelated: dropped
  this->outstanding_ = false;
  this->misses_ = 0;
  this->heard_ms_ = this->now_;
  const uint8_t op = link_frame_op(f), result = link_reply_result(f);
  const uint8_t *p = link_reply_payload(f);
  const size_t n = link_reply_payload_len(f);
  switch (op) {
    case LINK_OP_HELLO: {
      link_info info;
      if (result != LINK_OK || !link_decode_info(p, n, &info))
        return;
      if (info.major != LINK_MAJOR) {
        // Never control a heater with an unknown link version. The link goes down, also when a HELLO
        // refresh reports another major. The polls stop, so the MCU's dead-man stops a run.
        this->incompatible_ = true;
        this->up_ = false;
        this->have_status_ = false;
        this->info_ = info;
        return;
      }
      this->incompatible_ = false;
      this->hello_count_++;
      if (info.self_test_failed == 0)
        this->snap_test_seen_ = 0;  // a passed test, or one that still runs after an MCU reset
      else if (info.self_test_failed != this->snap_test_seen_) {
        this->snap_test_seen_ = info.self_test_failed;
        this->snap_want_ |= 1u << LINK_SNAPSHOT_TEST;
      }
      bool table_changed = info.param_count != this->param_count_ || info.kind != this->info_.kind;
      this->info_ = info;
      this->latch_read_ = (info.capabilities & LINK_CAP_LATCH_TEST) != 0;
      this->param_count_ = (info.capabilities & LINK_CAP_PARAMETERS) ? info.param_count : 0;
      if (table_changed)
        this->params_.clear();
      if (!this->up_) {
        this->up_ = true;
        this->need_baseline_ = true;
        this->last_poll_ms_ = this->now_ - POLL_MS;  // poll at once
      }
      break;
    }
    case LINK_OP_POLL: {
      link_status st;
      if (result == LINK_NOT_SUPPORTED) {
        // The MCU has no HELLO from this client (it restarted): send HELLO again at once.
        this->up_ = false;
        this->polled_once_ = false;
        return;
      }
      if (result != LINK_OK)
        return;
      // A status this build cannot read comes from an MCU of another build (a status of another
      // length, same link major): no control, only its update (auto_step_).
      this->status_unread_ = !link_decode_status(p, n, &st);
      if (this->status_unread_) {
        this->have_status_ = false;
        return;
      }
      this->status_ = st;
      this->have_status_ = true;
      // A new fault log entry with a latched fault: its snapshot. The first status only sets the
      // baseline (a fault from before this link came up is not this client's to read).
      if (this->snap_log_known_ && st.log_seq != this->snap_log_seq_ && (st.flags & LINK_STATUS_FAULT_LATCHED))
        this->snap_want_ |= 1u << LINK_SNAPSHOT_RUN;
      this->snap_log_seq_ = st.log_seq;
      this->snap_log_known_ = true;
      if (st.state != uint8_t(HeaterState::UNKNOWN))
        this->stop_waiting_ = false;  // this POLL carried the stop, and the heater answers
      if (this->need_baseline_) {
        // Continue from the last number that the MCU acted on. Thus the next start from this client
        // is a new one, and an unchanged number never starts anything (DESIGN.md).
        this->start_ = st.start_ack;
        this->need_baseline_ = false;
      }
      // The start from this client, as the MCU handled it. The MCU reports a run from the reply that
      // acts on its number, so off with this number acknowledged means that no run goes on: the MCU
      // refused the start, ran it and went back to off (fault, flame-out, dead-man, priming done), or
      // reset and took the number as acted on. Then the requested mode also goes to off, and the
      // user sees the heater as off.
      if (this->heat_after_stop_) {
        // Heat asked during fan only: the fan stops first, and the heat start goes out once the
        // heater reports off. The MCU then checks it as any start from off.
        if (st.state == uint8_t(HeaterState::OFF)) {
          this->heat_after_stop_ = false;
          this->start_ = uint8_t(this->start_ + 1);
          this->seen_running_ = false;
          this->last_poll_ms_ = this->now_ - POLL_MS;  // ask at once
        }
      } else if (this->mode_ != LINK_MODE_OFF && st.start_ack == this->start_) {
        if (st.state != uint8_t(HeaterState::OFF))
          this->seen_running_ = true;
        if (st.start_result != LINK_OK || st.state == uint8_t(HeaterState::OFF))
          this->mode_ = LINK_MODE_OFF;
        if (st.start_result != LINK_OK)  // the MCU's reason (or its fault's) says why
          this->emit_(Event::START_REFUSED, Result::REFUSED, st.fault_detail, "");
      }
      break;
    }
    case LINK_OP_DETAIL:
      if (result != LINK_OK)
        break;
      if (!link_decode_detail(p, n, &this->detail_)) {
        // A record of another size (an MCU of another build): no old values stay.
        link_detail_unknown(&this->detail_);
#ifdef USE_ESP32
        if (!this->detail_bad_logged_)
          ESP_LOGW(TAG, "Detail record of %u bytes, %u expected: its values are unknown", unsigned(n),
                   unsigned(LINK_DETAIL_SIZE));
#endif
        this->detail_bad_logged_ = true;
      }
      break;
    case LINK_OP_CHECKUP:
      if (result == LINK_OK && link_decode_checkup(p, n, &this->checkup_))
        this->have_checkup_ = true;
      break;
    case LINK_OP_LATCH_TEST:
      this->latch_reply_(result, p, n);
      break;
    case LINK_OP_PARAM_DESCRIBE: {
      link_param_desc d;
      if (result != LINK_OK || !link_decode_param_desc(p, n, &d) || d.index >= this->param_count_)
        return;
      if (this->params_.size() < this->param_count_)
        this->params_.resize(this->param_count_);
      this->params_[d.index].desc = d;
      this->params_[d.index].described = true;
      break;
    }
    case LINK_OP_PARAM_HELP: {
      Param *pp = this->param_(this->out_id_);
      if (pp == nullptr || pp->help_done)
        return;
      if (result != LINK_OK || n < LINK_PARAM_HELP_FIXED || get_u16(p) != this->out_id_ || p[2] != pp->help.size() ||
          p[3] < p[2]) {
        pp->help.clear();
        pp->help_done = true;  // no help text, or a bad reply: the parameter gets none
        return;
      }
      const size_t total = p[3] > LINK_PARAM_HELP_MAX ? LINK_PARAM_HELP_MAX : p[3];
      size_t chunk = n - LINK_PARAM_HELP_FIXED;
      if (pp->help.size() + chunk > total)
        chunk = total - pp->help.size();
      pp->help.append(reinterpret_cast<const char *>(p + LINK_PARAM_HELP_FIXED), chunk);
      // Done at the full length, or when a piece is empty (the MCU's text became shorter).
      if (pp->help.size() >= total || chunk == 0)
        pp->help_done = true;
      break;
    }
    case LINK_OP_PARAM_GET: {
      link_param_value v;
      if (result != LINK_OK || !link_decode_param_value(p, n, &v))
        return;
      Param *pp = this->param_(v.id);
      if (pp == nullptr)
        return;
      bool changed = pp->value.value != v.value || pp->value.flags != v.flags;
      pp->value = v;
      // A PARAM_SET still in the queue is newer than this answer: its value stays staged.
      bool set_queued = false;
      for (const Request &q : this->queue_cmds_)
        set_queued |= q.op == LINK_OP_PARAM_SET && q.id == v.id;
      if (!set_queued)
        pp->staged_here = false;
      if (changed)
        this->emit_(Event::PARAM_CHANGED, Result::OK, v.id, "");
      break;
    }
    case LINK_OP_PARAM_SET:
      // The MCU answers "stored": the value is staged until PARAM_APPLY.
      if (result != LINK_OK && result != LINK_STORED) {
        Param *pp = this->param_(this->out_id_);
        if (pp != nullptr)
          pp->staged_here = false;
        this->emit_(Event::PARAM_CHANGED, Result(result), this->out_id_, "the heater refused the value");
      }
      break;
    case LINK_OP_FAULT_LOG: {
      if (!this->log_busy_)
        return;
      if (result != LINK_OK || n < 1) {
        // A bad answer: keep the entries read, and ask nothing more until the log changes.
        this->log_busy_ = false;
        this->log_known_ = true;
        return;
      }
      const size_t total = p[0] > HEATER_LOG_MAX ? HEATER_LOG_MAX : p[0];
      size_t got = 0;
      for (size_t k = 1; k + LINK_FAULT_ENTRY_SIZE <= n && this->log_reading_.size() < total; k += LINK_FAULT_ENTRY_SIZE) {
        link_fault_entry e;
        link_decode_fault_entry(p + k, LINK_FAULT_ENTRY_SIZE, &e);
        this->log_reading_.push_back(e);
        got++;
      }
      if (got == 0 || this->log_reading_.size() >= total) {
        // Done. If a new entry came in during the read, the Status number differs and the client
        // reads the log again.
        this->log_ = this->log_reading_;
        this->log_busy_ = false;
        this->log_known_ = true;
      }
      break;
    }
    case LINK_OP_SNAPSHOT: {
      const uint8_t which = uint8_t(this->out_id_);
      this->snap_want_ &= uint8_t(~(1u << which));
      if (result == LINK_UNKNOWN_OP || result == LINK_NOT_SUPPORTED) {
        this->snap_unsupported_ = true;  // an older MCU build: its behaviour does not change
        this->snap_want_ = 0;
        return;
      }
      link_snapshot r;
      if (result != LINK_OK || !link_decode_snapshot(p, n, &r))
        return;
      // A run fault's record belongs to the newest log entry; an older one is a fault already read.
      if (which == LINK_SNAPSHOT_RUN && r.log_seq != this->snap_log_seq_)
        return;
      std::memcpy(this->snap_rec_[which], p, LINK_SNAPSHOT_SIZE);
      this->snap_ready_ |= uint8_t(1u << which);
      break;
    }
    case LINK_OP_FAULT_RESET:
      this->emit_(Event::FAULT_RESET, Result(result), 0,
                  result == LINK_OK ? "fault cleared" : "the heater kept the fault (its cause may still be there)");
      break;
    case LINK_OP_UPDATE_PREPARE:
      if (this->auto_ours_ && result == LINK_NOT_OFF)
        this->auto_refused_ = true;
      if (this->mcu_ != nullptr)
        this->mcu_->prepared(result, p, n);
      break;
    case LINK_OP_PARAM_DEFAULTS:
      this->emit_(Event::PARAMS_DEFAULTS, Result(result), 0,
                  result == LINK_OK ? "the heater's parameters are back to their defaults"
                                    : "the heater did not reset its parameters");
      break;
    case LINK_OP_PARAM_APPLY:
      // The PARAM_GET sweep picks up the new values.
      this->emit_(Event::PARAMS_APPLIED,
                  result == LINK_OK ? Result::OK : result == LINK_NOT_OFF ? Result::NOT_OFF : Result::REFUSED, 0,
                  result == LINK_OK       ? "saved in the heater"
                  : result == LINK_NOT_OFF ? "wait until the heater runs or is off: Pump min and max and Fan min and max apply while it runs, the rest need it off"
                                           : "the heater refused the changes");
      break;
    default:
      break;
  }
}

// ---------------------------------------------------------------- Heater

// ---------------------------------------------------------------- the fault log

size_t LinkClient::fault_log(size_t from, HeaterLogEntry *out, size_t max) const {
  size_t n = 0;
  for (size_t i = from; i < this->log_.size() && n < max; i++, n++) {
    const link_fault_entry &e = this->log_[i];
    HeaterLogEntry &o = out[n];
    o.kind = e.kind;
    o.code = e.code;
    o.why = e.why;
    o.step = e.step;
    o.seq = e.seq;
    o.board_c = e.board_c;
    o.hx_c10 = e.hx;
    o.supply_cv = e.supply;
    o.uptime_s = e.uptime_s;
  }
  return n;
}

Outcome LinkClient::clear_fault_log() {
  if (!this->up_)
    return Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  if (!this->has_log_())
    return Outcome::refuse(Result::NOT_SUPPORTED, "this heater has no fault log");
  const uint8_t cl[2] = {'C', 'L'};
  return this->queue_(LINK_OP_FAULT_LOG_CLEAR, cl, 2);
}

uint32_t LinkClient::capabilities() const {
  // The safety MCU update also works on an MCU that does not answer (an incomplete update).
  uint32_t c = this->mcu_available_() ? cap::FIRMWARE_UPDATE : 0;
  if (!this->up_)
    return c;
  const uint32_t l = this->info_.capabilities;
  if (l & LINK_CAP_FAN_ONLY)
    c |= cap::FAN_ONLY;
  if (l & LINK_CAP_PRIME)
    c |= cap::PRIME;
  if (l & LINK_CAP_PRIME_STOP)
    c |= cap::PRIME_STOP;
  if ((l & LINK_CAP_PARAMETERS) && this->params_ready_() && !this->params_.empty())
    c |= cap::PARAMETERS;
  if (l & LINK_CAP_FAULT_LOG)
    c |= cap::FAULT_LOG;
  return c;
}

void LinkClient::read_status(HeaterStatus &out) const {
  out = HeaterStatus();
  const link_status &s = this->status_;
  out.mode = Mode(this->mode_);
  out.heat_mode = HeatMode::POWER;
  out.power = this->power_;
  out.target_c = this->target_c_;
  out.answering = this->up_ && this->have_status_;
  out.state = out.answering && s.state <= uint8_t(HeaterState::UPDATING) ? HeaterState(s.state) : HeaterState::UNKNOWN;
  out.stop_waiting = this->stop_waiting_;
  out.mcu_known = this->hello_count_ > 0;
  if (out.mcu_known)
    memcpy(out.mcu_version, this->info_.version, 3);
  out.power_reason = uint8_t(PowerReason::NOT_HEATING);
  out.mcu_checks = this->info_.checks;
  out.mcu_reset = this->info_.reset_reason;
  out.mcu_hellos = this->hello_count_;
  out.self_test_failed = this->info_.self_test_failed;
  out.self_test_peak_ma = this->info_.self_test_peak_ma;
  if (out.state == HeaterState::UNKNOWN)
    out.control = ControlStatus::NO_REPLY;
  else {
    switch (out.state) {
      case HeaterState::STARTING: out.control = ControlStatus::STARTING; break;
      case HeaterState::HEATING:
      case HeaterState::FAN_ONLY: out.control = ControlStatus::RUNNING; break;
      case HeaterState::PRIMING: out.control = ControlStatus::PRIMING; break;
      case HeaterState::STOPPING:
      case HeaterState::COOLING: out.control = ControlStatus::STOPPING; break;
      default:
        // A start is sent but not reported yet: starting, not idle (the heater still reports off).
        out.control = this->mode_ != LINK_MODE_OFF && !this->seen_running_ ? ControlStatus::STARTING
                                                                             : ControlStatus::IDLE;
        break;
    }
  }
  out.fault_log_seq = this->log_newest_();  // from the last read, also when the heater does not answer
  out.fault_log_count = uint8_t(this->log_.size());
  out.update_failed = this->auto_failed_;
  out.install_unfinished = this->install_unfinished_;
  out.update_pending = this->mcu_ != nullptr && this->mcu_->pending();
  if (this->mcu_running_()) {
    out.update_running = true;
    out.update_progress = this->mcu_->progress();
    out.state = HeaterState::UPDATING;
  }
  if (!out.answering)
    return;
  out.fault = Fault(s.fault);
  out.fault_reason = s.fault_detail;
  out.prime_left_s = s.prime_left_s;
  uint8_t staged = 0;
  for (const Param &p : this->params_)
    staged += (p.staged_here || (p.value.flags & LINK_PARAM_STAGED)) ? 1 : 0;
  out.params_pending = staged;
  out.plug_warning = this->have_status_ && (this->status_.flags & LINK_STATUS_PLUG_WARNING) != 0;
  out.heat_exchanger_c = fixed(s.heat_exchanger, LINK_UNKNOWN_I16, 10.0f);
  out.supply_v = fixed(s.supply, LINK_UNKNOWN_U16, 100.0f);
  out.fan_rpm = fixed(s.fan_rpm, LINK_UNKNOWN_U16, 1.0f);
  out.pump_hz = fixed(s.pump, LINK_UNKNOWN_U16, 100.0f);
  out.glow_target_w = fixed(s.glow_w, LINK_UNKNOWN_U16, 1.0f);
  out.power_pct = s.power == LINK_UNKNOWN_U8 ? NAN : float(s.power);
  out.target_pct = this->mode_ == LINK_MODE_HEAT || this->mode_ == LINK_MODE_FAN ? this->power_ : 0;
  out.power_reason = s.power_reason;
  // The target by phase: the Ignition power until the flame; the Fan cooldown while it stops.
  const bool lighting = out.state == HeaterState::STARTING && before_flame(s.power_reason);
  const bool stopping = out.state == HeaterState::STOPPING || out.state == HeaterState::COOLING;
  const Param *phase = lighting ? this->param_(IGNITION_POWER_ID) : stopping ? this->param_(FAN_COOLDOWN_ID) : nullptr;
  if (phase != nullptr && (phase->value.flags & LINK_PARAM_KNOWN))
    out.target_pct = uint8_t(phase->value.value);
  out.overheat_trim_pct = s.overheat_trim;
  out.pump_fuel_trim_pct = s.fuel_trim;
  out.run_time_s = s.run_time_s == LINK_UNKNOWN_U32 ? NAN : float(s.run_time_s);
  const link_detail &d = this->detail_;
  out.glow_w = fixed(d.glow_w, LINK_UNKNOWN_U16, 1.0f);
  out.glow_v = fixed(d.glow_v, LINK_UNKNOWN_U16, 100.0f);
  out.glow_a = fixed(d.glow_a, LINK_UNKNOWN_U16, 100.0f);
  out.fan_v = fixed(d.fan_v, LINK_UNKNOWN_U16, 100.0f);
  out.fan_a = fixed(d.fan_a, LINK_UNKNOWN_U16, 100.0f);
  out.pump_a = fixed(d.pump_ma, LINK_UNKNOWN_U16, 1000.0f);
  out.hall_edges = fixed(d.hall_edges, LINK_UNKNOWN_U16, 1.0f);
  out.fan_target_rpm = fixed(d.fan_target, LINK_UNKNOWN_U16, 1.0f);
  out.pump_fault = d.pump_fault;
  out.pump_end_ma = fixed(d.pump_end_ma, LINK_UNKNOWN_U16, 1.0f);
  out.pump_mid_ma = fixed(d.pump_mid_ma, LINK_UNKNOWN_U16, 1.0f);
  out.pump_decay_ma = fixed(d.pump_decay_ma, LINK_UNKNOWN_U16, 1.0f);
  out.pump_low_strokes = fixed(d.pump_low_strokes, LINK_UNKNOWN_U16, 1.0f);
  out.pump_low_v = fixed(d.pump_low_v, LINK_UNKNOWN_U16, 100.0f);
  out.board_temp_c = fixed(d.board, LINK_UNKNOWN_I16, 10.0f);
  out.co_state = d.co_state;
  out.co_known = d.vdda_mv != LINK_UNKNOWN_U16;
  out.co_check_try = d.co_check_try;
  out.co_check_passed = d.co_check_passed != 0;
  out.co_check_before = d.co_check_before;
  out.co_check_after = d.co_check_after;
  out.co_check_board_c = fixed(d.co_check_board, LINK_UNKNOWN_I16, 10.0f);
  out.co_check_recover = d.co_check_recover;
  out.co_ppm = fixed(d.co_ppm, LINK_UNKNOWN_U16, 1.0f);
}

Outcome LinkClient::set_mode(Mode mode) {
  if (mode == Mode::OFF) {
    this->mode_ = LINK_MODE_OFF;
    this->heat_after_stop_ = false;
    // A heater that does not answer (the link is down, or the MCU reports the heater state unknown)
    // gets the stop in the first POLL when it answers again. Until then the stop is not done: the
    // status shows it waiting, and the MCU's dead-man stops a run when the POLLs stop.
    const bool answers = this->up_ && this->have_status_ && this->status_.state != uint8_t(HeaterState::UNKNOWN);
    this->stop_waiting_ = !answers && !this->mcu_running_();
    if (this->stop_waiting_)
      return Outcome::stored("the heater does not answer: it gets the stop when it answers");
    return Outcome::ok();
  }
  if (this->mcu_running_())
    return Outcome::refuse(Result::BUSY, McuUpdater::BUSY_TEXT);
  if (!this->up_ || !this->have_status_)
    return Outcome::refuse(Result::NO_REPLY, this->incompatible_ ? "the safety chip speaks an unknown link version"
                                                                  : "the heater does not answer");
  if (this->latch_phase_ != LatchPhase::IDLE)
    return Outcome::refuse(Result::BUSY, "a latch test runs: wait for its end");
  if (this->info_.checks & LINK_CHECK_SELF_TEST) {  // no starts until the MCU resets
    if (this->info_.self_test_failed == SELF_TEST_HX_OPEN)
      return Outcome::refuse(Result::REFUSED, HX_OPEN_TEXT);
    char failed[64];
    self_test_text(this->info_.self_test_failed, failed, sizeof(failed));
    std::snprintf(this->refusal_text_, sizeof(this->refusal_text_),
                  "the start-up self-test failed (%s, peak %u mA): the board needs checking", failed,
                  unsigned(this->info_.self_test_peak_ma));
    return Outcome::refuse(Result::REFUSED, this->refusal_text_);
  }
  if ((this->status_.flags & LINK_STATUS_NO_STARTS) && this->latch_.step == LINK_LATCH_FAILED)
    return Outcome::refuse(Result::REFUSED,
                           "the latch test did not pass: run it again, or remove all power from the board");
  if (this->status_.flags & LINK_STATUS_NO_STARTS)
    return Outcome::refuse(Result::BUSY, "the heater refuses starts (update or start-up check)");
  const uint8_t want = uint8_t(mode);
  if (this->mode_ != LINK_MODE_OFF) {
    // Running: priming starts only from off. Heat during fan only stops the fan, then starts as from
    // off (the POLL reply above). Fan only during heat needs off first.
    if (this->mode_ == LINK_MODE_CHECKUP)
      return Outcome::refuse(Result::NOT_OFF, "a check up runs: wait for its end, or stop it");
    if (mode == Mode::PRIME || mode == Mode::CHECKUP || this->mode_ == LINK_MODE_PRIME)
      return Outcome::refuse(Result::NOT_OFF, "the heater must be off");
    if (want == this->mode_)
      return Outcome::ok();
    if (this->mode_ != LINK_MODE_FAN || mode != Mode::HEAT)
      return Outcome::refuse(Result::NOT_OFF, "set the heater to off first, then start it in the other mode");
    this->mode_ = want;
    this->heat_after_stop_ = true;
    this->last_poll_ms_ = this->now_ - POLL_MS;  // stop the fan at once
    return Outcome::ok();
  }
  if (this->status_.state != uint8_t(HeaterState::OFF))
    return Outcome::refuse(Result::NOT_OFF, "the heater is not off yet (wait for the cooldown)");
  this->start_ = uint8_t(this->start_ + 1);  // a new start (DESIGN.md)
  this->mode_ = want;
  this->seen_running_ = false;
  if (mode == Mode::CHECKUP)
    this->have_checkup_ = false;  // the record of the last one is not this one's
  this->last_poll_ms_ = this->now_ - POLL_MS;  // ask at once
  return Outcome::ok();
}

uint8_t LinkClient::ignition_power() const {
  const Param *p = this->param_(IGNITION_POWER_ID);
  return p != nullptr && (p->value.flags & LINK_PARAM_KNOWN) ? uint8_t(p->value.value) : Heater::ignition_power();
}

Outcome LinkClient::set_power_demand(uint8_t percent) {
  this->power_ = percent < 1 ? 1 : (percent > 100 ? 100 : percent);
  return Outcome::ok();
}

Outcome LinkClient::set_target(float celsius) {
  this->target_c_ = celsius;
  return Outcome::ok();
}

Outcome LinkClient::stop_prime() {
  if (this->mode_ == LINK_MODE_PRIME)
    this->mode_ = LINK_MODE_OFF;
  return Outcome::ok();
}

void LinkClient::set_trims(int fuel_pct, int fan_pct) {
  const int m = LINK_TRIM_MAX_PCT;
  this->fuel_trim_ = int8_t(fuel_pct < -m ? -m : (fuel_pct > m ? m : fuel_pct));
  this->fan_trim_ = int16_t(fan_pct < -m ? -m : (fan_pct > m ? m : fan_pct));
}

Outcome LinkClient::queue_(uint8_t op, const uint8_t *payload, size_t len, uint16_t id) {
  if (!this->up_)
    return Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  if (this->queue_full_())
    return Outcome::refuse(Result::BUSY, QUEUE_FULL_TEXT);
  Request r{};
  r.op = op;
  r.len = uint8_t(len);
  r.id = id;
  if (len != 0)
    memcpy(r.payload, payload, len);
  this->queue_cmds_.push_back(r);
  return Outcome::ok();
}

// Event 06 gives the answer later, with the heater's own result.
static_assert(MCU_SNAPSHOT_SIZE == LINK_SNAPSHOT_SIZE, "the MCU snapshot's size");

bool LinkClient::checkup(CheckupReading &out) const {
  if (!this->have_checkup_)
    return false;
  const link_checkup &k = this->checkup_;
  out.step = k.step, out.at = k.at, out.fault = k.fault, out.why = k.why;
  out.plug_type = k.plug_type, out.plug_verdict = k.plug_verdict, out.strokes = k.strokes;
  out.self_test_failed = k.self_test_failed;
  out.fan_min_target = k.fan_min_target, out.fan_min_rpm = k.fan_min_rpm;
  out.fan_max_target = k.fan_max_target, out.fan_max_rpm = k.fan_max_rpm, out.fan_max_ca = k.fan_max_ca;
  out.plug_mohm = k.plug_mohm, out.glow_cv = k.glow_cv, out.glow_ca = k.glow_ca;
  out.stroke_ma = k.stroke_ma, out.rise_ma = k.rise_ma, out.supply_min_cv = k.supply_min_cv;
  out.hx_c10 = k.hx_c10, out.board_c10 = k.board_c10;
  return true;
}

bool LinkClient::take_mcu_snapshot(uint8_t which, uint8_t *out) {
  if (which > LINK_SNAPSHOT_TEST || !(this->snap_ready_ & (1u << which)))
    return false;
  this->snap_ready_ &= uint8_t(~(1u << which));
  std::memcpy(out, this->snap_rec_[which], LINK_SNAPSHOT_SIZE);
  return true;
}

Outcome LinkClient::reset_fault() {
  if (!this->up_ || !this->have_status_)
    return Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  // A failed power-up self-test refuses all starts until the MCU resets (a pump unplugged at power-up,
  // OVH-2's open exchanger sensor). With the heater off, a pulse on STM_NRST runs the whole test again:
  // it passes, or it fails and refuses as before. An open sensor must read again first.
  if (this->info_.checks & LINK_CHECK_SELF_TEST) {
    if (this->info_.self_test_failed == SELF_TEST_HX_OPEN && int16_t(this->status_.heat_exchanger) == LINK_UNKNOWN_I16)
      return Outcome::refuse(Result::REFUSED, HX_OPEN_TEXT);
    if (this->mcu_ != nullptr && !this->mcu_running_() && this->status_.state == uint8_t(HeaterState::OFF)) {
      this->mcu_->restart(this->now_);
      this->relink_();
      return Outcome::ok();
    }
  }
  // A fault that is not latched (a refused start) clears too. A CO sensor fault latches in the MCU's
  // CO alarm only, not as a heater fault (CO-2).
  if (!(this->status_.flags & LINK_STATUS_FAULT_LATCHED) && this->status_.fault == 0 &&
      this->detail_.co_state != uint8_t(CoState::SENSOR_FAULT))
    return Outcome::refuse(Result::REFUSED, "the heater has no fault to reset");
  return this->queue_(LINK_OP_FAULT_RESET, nullptr, 0);
}

// OVH-18. The MCU restarts first: its power-up test proves the pump and its supply, arms the latch,
// and ends an earlier latch test that did not pass.
Outcome LinkClient::start_latch_test() {
  if (!this->up_ || !this->have_status_)
    return Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  if (this->mcu_ == nullptr || !(this->info_.capabilities & LINK_CAP_LATCH_TEST))
    return Outcome::refuse(Result::NOT_SUPPORTED, "the safety chip's firmware has no latch test");
  if (this->mcu_running_() || this->board_updating_ || this->latch_phase_ != LatchPhase::IDLE)
    return Outcome::refuse(Result::BUSY, "an update or a latch test runs");
  if (this->mode_ != LINK_MODE_OFF || this->status_.state != uint8_t(HeaterState::OFF))
    return Outcome::refuse(Result::NOT_OFF, "turn the heater off first");
  if (this->status_.supply == LINK_UNKNOWN_U16 || this->status_.supply < 900)  // PMP-13
    return Outcome::refuse(Result::REFUSED, "the test needs 12 V on the board");
  const int16_t hx = int16_t(this->status_.heat_exchanger);
  if (hx != LINK_UNKNOWN_I16 && hx >= 1000)
    return Outcome::refuse(Result::REFUSED, "the heat exchanger reads hot: open the sensor's pins first");
  if ((this->status_.flags & LINK_STATUS_FAULT_LATCHED) && this->latch_.step != LINK_LATCH_FAILED)
    return Outcome::refuse(Result::REFUSED, "reset the heater fault first");
  this->mcu_->restart(this->now_);
  this->relink_();
  this->latch_phase_ = LatchPhase::SELF_TEST;
  this->latch_ms_ = this->now_;
  this->latch_.step = this->latch_.at = LatchTestReading::SELF_TEST;
  return Outcome::ok();
}

void LinkClient::latch_fail_(uint16_t failed, uint8_t refused) {
  this->latch_phase_ = LatchPhase::IDLE;
  this->latch_.step = LINK_LATCH_FAILED;
  this->latch_.failed = failed;
  this->latch_.refused = refused;
}

// The latch test's next request. True when one went out.
bool LinkClient::latch_send_(uint32_t now) {
  if (this->latch_phase_ == LatchPhase::SELF_TEST && this->have_status_) {
    if (this->info_.checks & LINK_CHECK_SELF_TEST) {
      this->latch_fail_(this->info_.self_test_failed, 0);
    } else if (!(this->status_.flags & LINK_STATUS_NO_STARTS)) {
      this->latch_phase_ = LatchPhase::START;
    } else if (now - this->last_hello_ms_ >= HELLO_MS) {  // the test's result comes in HELLO
      this->last_hello_ms_ = now;
      const uint8_t major = LINK_MAJOR;
      this->send_(LINK_OP_HELLO, &major, 1, 0, now);
      return true;
    }
  }
  if (this->latch_phase_ == LatchPhase::START) {
    static const uint8_t LT[] = {'L', 'T'};
    this->send_(LINK_OP_LATCH_TEST, LT, sizeof(LT), 0, now);
    return true;
  }
  if (this->latch_phase_ == LatchPhase::RUN ? now - this->latch_ms_ >= LATCH_READ_MS : this->latch_read_) {
    this->latch_read_ = false;
    this->latch_ms_ = this->latch_phase_ == LatchPhase::RUN ? now : this->latch_ms_;
    this->send_(LINK_OP_LATCH_TEST, nullptr, 0, 0, now);
    return true;
  }
  return false;
}

void LinkClient::latch_reply_(uint8_t result, const uint8_t *p, size_t n) {
  if (this->latch_phase_ == LatchPhase::START) {
    // The record tells whether it runs: a start whose reply was lost runs, and the next one is refused.
    this->latch_phase_ = LatchPhase::RUN;
    this->latch_.refused = result;
  }
  link_latch_test r;
  if (result != LINK_OK || !link_decode_latch_test(p, n, &r))
    return;
  this->latch_.hold = r.hold;
  const bool runs = r.step >= LINK_LATCH_ARMED && r.step <= LINK_LATCH_POWER_UP;
  if (r.step == LINK_LATCH_NONE) {
    if (this->latch_phase_ == LatchPhase::RUN)  // refused, or the MCU restarted: nothing is proven
      this->latch_fail_(0, this->latch_.refused);
    return;
  }
  if (this->latch_phase_ == LatchPhase::SELF_TEST)
    return;
  this->latch_.step = r.step, this->latch_.at = r.at, this->latch_.failed = r.failed;
  this->latch_.refused = 0;
  this->latch_.armed_ma = r.armed_ma, this->latch_.armed_cv = r.armed_cv;
  this->latch_.stopped_cv = r.stopped_cv;
  this->latch_.tripped_ma = r.tripped_ma, this->latch_.tripped_cv = r.tripped_cv;
  if (runs)
    this->latch_phase_ = LatchPhase::RUN;  // also a test that this ESP32 did not start (it restarted)
  else
    this->latch_phase_ = LatchPhase::IDLE;
}

Outcome LinkClient::glow_plug_fitted() {
  if (!this->up_)
    return Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  // An MCU without a plug check answers "not supported": nothing to clear, and nothing to show.
  return this->queue_(LINK_OP_GLOW_NEW_PLUG, nullptr, 0);
}

// ---------------------------------------------------------------- the safety MCU updater

Outcome LinkClient::start_mcu_job(McuJob job) {
  if (this->latch_phase_ != LatchPhase::IDLE)
    return Outcome::refuse(Result::BUSY, "a latch test runs: wait for its end");
  if (this->mcu_ == nullptr || (job == McuJob::UPDATE && !this->mcu_->available()))
    return Outcome::refuse(Result::NOT_SUPPORTED, "this board cannot update the heater's firmware");
  if (this->install_unfinished_)
    return Outcome::refuse(Result::NOT_OFF, INSTALL_UNFINISHED_TEXT);
  if (this->mcu_running_())
    return Outcome::refuse(Result::BUSY, McuUpdater::BUSY_TEXT);
  if (this->mode_ != LINK_MODE_OFF)
    return Outcome::refuse(Result::NOT_OFF, "turn the heater off first");
  if (this->up_ && (this->have_status_ || this->status_unread_)) {
    // The MCU decides: UPDATE_PREPARE only with the heater off and cold.
    if (this->have_status_ && this->status_.state != uint8_t(HeaterState::OFF))
      return Outcome::refuse(Result::NOT_OFF, "the heater is not off yet (wait for the cooldown)");
    if (this->queue_full_())
      return Outcome::refuse(Result::BUSY, QUEUE_FULL_TEXT);
    Outcome o = this->mcu_->begin(job, true, this->now_);
    if (o.accepted())
      this->queue_(LINK_OP_UPDATE_PREPARE, nullptr, 0);
    return o;
  }
  // A silent MCU: the board continues only its own update that the MCU accepted and did not finish.
  if (this->mcu_->may_take(this->now_ - this->heard_ms_))
    return this->mcu_->begin(job, false, this->now_);
  return Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
}

void LinkClient::auto_step_(uint32_t now) {
  if (!this->auto_update_ || !this->mcu_available_() || this->mcu_running_())
    return;
  if (this->auto_ours_) {  // a try ended
    this->auto_ours_ = false;
    if (this->auto_refused_) {  // not off and cold: the MCU refused before the update started
      this->auto_refused_ = false;
      this->auto_tries_--;
      this->auto_next_ms_ = now + AUTO_NOT_COLD_MS;
    } else {
      this->auto_next_ms_ = now + AUTO_WAIT_MS[this->auto_tries_ - 1];
    }
    return;
  }
  if (this->runs_image_()) {
    this->auto_tries_ = 0;  // the MCU runs this build's image
    this->auto_failed_ = false;
    return;
  }
  if (this->auto_failed_ || int32_t(now - this->auto_next_ms_) < 0)
    return;
  if (this->auto_tries_ >= AUTO_TRIES) {
    this->auto_failed_ = true;
    return;
  }
  if (this->board_updating_)
    return;
  const bool due = this->up_ ? this->off_()
                             : this->mcu_->may_take(now - this->heard_ms_);  // its own incomplete update
  if (due && this->start_mcu_job(McuJob::UPDATE).accepted()) {
    this->auto_ours_ = true;
    this->auto_tries_++;
  }
}

bool LinkClient::runs_image_() const {
  return this->up_ && std::memcmp(this->info_.version, this->mcu_->image_version(), 3) == 0;
}

bool LinkClient::off_() const {
  // Cold is the MCU's own judgment ("Cooldown to"): it answers UPDATE_PREPARE with "not off" while hot.
  // An MCU whose status this build cannot read judges off and cold the same way.
  if (this->mode_ != LINK_MODE_OFF)
    return false;
  return this->have_status_ ? this->status_.state == uint8_t(HeaterState::OFF) : this->status_unread_;
}

Outcome LinkClient::retry_firmware_update() {
  if (!this->auto_update_ || !this->mcu_available_())
    return Heater::retry_firmware_update();
  if (this->mcu_running_())
    return Outcome::refuse(Result::BUSY, McuUpdater::BUSY_TEXT);
  if (this->board_updating_)
    return Outcome::refuse(Result::BUSY, "the board is installing a firmware update");
  if (this->runs_image_())
    return Outcome::refuse(Result::REFUSED, "the safety chip already runs the board's version");
  // Hot by the MCU's "Cooldown to", as read: refused at once. The MCU judges again at UPDATE_PREPARE.
  const Param *cool = this->param_(COOLDOWN_TO_ID);
  const bool hot = cool != nullptr && this->have_status_ && int16_t(this->status_.heat_exchanger) != LINK_UNKNOWN_I16 &&
                   int16_t(this->status_.heat_exchanger) >= cool->value.value;
  if (this->up_ ? !this->off_() || hot : !this->mcu_->may_take(this->now_ - this->heard_ms_))
    return this->up_ ? Outcome::refuse(Result::NOT_OFF, "turn the heater off and let it cool down first")
                     : Outcome::refuse(Result::NO_REPLY, "the heater does not answer");
  Outcome o = this->start_mcu_job(McuJob::UPDATE);
  if (o.accepted()) {
    this->auto_failed_ = false;  // a new round, and this is its first try
    this->auto_tries_ = 1;
    this->auto_ours_ = true;
  }
  return o;
}

const char *LinkClient::firmware_update_text() const {
  if (!this->mcu_available_())
    return "Not available";
  if (this->install_unfinished_)
    return INSTALL_UNFINISHED_TEXT;
  if (this->mcu_->text()[0] != 0)
    return this->mcu_->text();
  const uint8_t *v = this->mcu_->image_version();
  if (!this->up_)
    snprintf(this->update_text_, sizeof(this->update_text_), "This build carries %u.%u.%u", v[0], v[1], v[2]);
  else if (std::memcmp(v, this->info_.version, 3) == 0)
    snprintf(this->update_text_, sizeof(this->update_text_), "Up to date (%u.%u.%u)", v[0], v[1], v[2]);
  else
    snprintf(this->update_text_, sizeof(this->update_text_), "%u.%u.%u available (the heater runs %u.%u.%u)", v[0],
             v[1], v[2], this->info_.version[0], this->info_.version[1], this->info_.version[2]);
  return this->update_text_;
}

Outcome LinkClient::reset_parameters() {
  const uint8_t df[2] = {'D', 'F'};
  return this->queue_(LINK_OP_PARAM_DEFAULTS, df, 2);
}

// ---------------------------------------------------------------- parameters

bool LinkClient::params_ready_() const {
  if (this->params_.size() != this->param_count_)
    return false;
  for (const Param &p : this->params_)
    if (!p.described)
      return false;
  return true;
}

LinkClient::Param *LinkClient::param_(uint16_t id) {
  for (Param &p : this->params_)
    if (p.described && p.desc.id == id)
      return &p;
  return nullptr;
}

const LinkClient::Param *LinkClient::param_(uint16_t id) const {
  for (const Param &p : this->params_)
    if (p.described && p.desc.id == id)
      return &p;
  return nullptr;
}

size_t LinkClient::param_count() const { return this->params_ready_() ? this->params_.size() : 0; }

bool LinkClient::param_info(size_t index, ParamInfo &out) const {
  if (!this->params_ready_() || index >= this->params_.size())
    return false;
  const link_param_desc &d = this->params_[index].desc;
  out.id = d.id;
  out.flags = d.flags;
  out.unit = Unit(d.unit);
  out.decimals = d.decimals;
  out.min = d.min;
  out.max = d.max;
  out.step = d.step;
  out.def = d.def;  // with flag bit 3 (pflag::DEFAULT_KNOWN, LINK_PARAM_HAS_DEFAULT)
  out.name = d.name;
  out.group = ParamGroup(d.group);
  out.level = d.level > uint8_t(ParamLevel::EXPERT) ? ParamLevel::EXPERT : ParamLevel(d.level);
  return true;
}

const char *LinkClient::param_help(uint16_t id) const {
  const Param *p = this->param_(id);
  return p != nullptr && p->help_done ? p->help.c_str() : "";
}

bool LinkClient::param_get(uint16_t id, ParamValue &out) const {
  const Param *p = this->param_(id);
  if (p == nullptr)
    return false;
  out.known = (p->value.flags & LINK_PARAM_KNOWN) != 0;
  out.value = p->value.value;
  out.staged = p->staged_here || (p->value.flags & LINK_PARAM_STAGED);
  out.staged_value = p->staged_here ? p->staged_value : p->value.staged;
  return true;
}

Outcome LinkClient::param_set(uint16_t id, int32_t value) {
  Param *p = this->param_(id);
  if (p == nullptr)
    return Outcome::refuse(Result::OUT_OF_RANGE, "no such parameter");
  if (p->desc.flags & pflag::READ_ONLY)
    return Outcome::refuse(Result::REFUSED, "read-only");
  if (value < p->desc.min || value > p->desc.max ||
      (p->desc.step > 1 && (value - p->desc.min) % p->desc.step != 0))
    return Outcome::refuse(Result::OUT_OF_RANGE, "out of range");
  uint8_t pl[6];
  put_u16(pl, id);
  put_u32(pl + 2, uint32_t(value));
  Outcome o = this->queue_(LINK_OP_PARAM_SET, pl, 6, id);
  if (o.result == Result::OK) {
    p->staged_here = true;
    p->staged_value = value;
  }
  return o;
}

Outcome LinkClient::param_apply() {
  const uint8_t save = 1;  // the bench console uses this byte for an apply without a save
  return this->queue_(LINK_OP_PARAM_APPLY, &save, 1);
}

Outcome LinkClient::param_discard() {
  for (Param &p : this->params_)
    p.staged_here = false;
  return this->queue_(LINK_OP_PARAM_DISCARD, nullptr, 0);
}

const char *LinkClient::param_status_text() const {
  HeaterStatus s;
  this->read_status(s);
  if (!this->up_)
    snprintf(this->status_text_, sizeof(this->status_text_), "Heater not answering");
  else if (s.params_pending != 0)
    snprintf(this->status_text_, sizeof(this->status_text_), "%u change(s) not applied", unsigned(s.params_pending));
  else
    snprintf(this->status_text_, sizeof(this->status_text_), "In the heater");
  return this->status_text_;
}

}  // namespace flamekeeper
}  // namespace esphome
