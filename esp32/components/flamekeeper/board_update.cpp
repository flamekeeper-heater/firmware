#include "board_update.h"
#include "bytes.h"

#include <cstring>

namespace esphome {
namespace flamekeeper {


void BoardUpdate::load(const Saved *saved, uint32_t running_slot) {
  if (saved == nullptr || saved->check != SAVED_CHECK)
    return;
  this->saved_ = *saved;
  // The board does not run from the slot of the update: the new build did not start (rollback).
  if (this->saved_.pending && running_slot != this->saved_.new_slot)
    this->set_last_(UpdateLast::ROLLED_BACK, false);
}

void BoardUpdate::set_last_(UpdateLast last, bool pending) {
  this->saved_.check = SAVED_CHECK;
  this->saved_.last = uint8_t(last);
  this->saved_.pending = pending ? 1 : 0;
  if (this->save_cb_)
    this->save_cb_(this->saved_);
}

void BoardUpdate::loop(uint32_t now) {
  this->now_ = now;
  if (!this->booted_) {
    this->booted_ = true;
    this->boot_ms_ = now;
  }
  // A new build that runs for this time confirms itself (the ESPHome safe_mode marks it valid). In
  // INSTALLING, the build that runs is the previous one, before the restart.
  if (this->saved_.pending && this->state_ != UpdateState::INSTALLING &&
      uint32_t(now - this->boot_ms_) >= CONFIRM_MS)
    this->set_last_(UpdateLast::INSTALLED, false);
  if ((this->state_ == UpdateState::RECEIVING || this->state_ == UpdateState::RECEIVED) &&
      uint32_t(now - this->last_data_ms_) >= IDLE_DROP_MS)
    this->drop_(UpdateLast::DROPPED);
  // The delay starts here, not in update_finish(): the check of the image takes seconds.
  if (this->restart_due_ && !this->restart_timed_) {
    this->restart_timed_ = true;
    this->restart_at_ms_ = now + RESTART_DELAY_MS;
  }
  if (this->restart_due_ && int32_t(now - this->restart_at_ms_) >= 0) {
    this->restart_due_ = false;
    this->flash_.restart();
  }
}

Outcome BoardUpdate::heater_check_() const {
  HeaterStatus hs;  // the heater's own status, at this time
  this->c_.heater()->read_status(hs);
  if (hs.update_running)
    return Outcome::refuse(Result::BUSY, "the safety chip firmware is being updated");
  if (this->c_.status().mode != Mode::OFF)
    return Outcome::refuse(Result::NOT_OFF, "turn the heater off first");
  // A heater that does not answer cannot run on a command from this board: the update can continue.
  if (hs.answering && hs.state != HeaterState::OFF)
    return Outcome::refuse(Result::NOT_OFF, "the heater is not off yet (wait for the cooldown)");
  return Outcome::ok();
}

void BoardUpdate::drop_(UpdateLast last) {
  if (this->state_ == UpdateState::RECEIVING || this->state_ == UpdateState::RECEIVED)
    this->flash_.abort();
  this->state_ = UpdateState::NONE;
  this->size_ = this->received_ = 0;
  this->c_.set_board_updating(false);
  this->set_last_(last, false);
}

Outcome BoardUpdate::update_begin(uint32_t size, const uint8_t sha256[UPDATE_HASH_SIZE], uint32_t *offset) {
  *offset = 0;
  if (this->state_ == UpdateState::INSTALLING)
    return Outcome::refuse(Result::BUSY, "an update is being installed");
  const bool same = this->state_ != UpdateState::NONE && !this->stream_ && size == this->size_ &&
                    std::memcmp(sha256, this->want_, UPDATE_HASH_SIZE) == 0;
  if (same) {  // resume, from any app
    *offset = this->received_;
    this->last_data_ms_ = this->now_;
    return Outcome::ok();
  }
  return this->open_(size, sha256);
}

Outcome BoardUpdate::open_(uint32_t size, const uint8_t *sha256) {
  Outcome h = this->heater_check_();
  if (!h.accepted())
    return h;
  if (size == 0)
    return Outcome::refuse(Result::OUT_OF_RANGE, "the image is empty");
  if (size > this->flash_.slot_size())
    return Outcome::refuse(Result::TOO_BIG, "the image does not fit the board's update slot");
  // The board keeps another image until it drops it (5 minutes without data), an abort, or a restart.
  if (this->state_ != UpdateState::NONE)
    return Outcome::refuse(Result::BUSY, "another update is under way");
  if (!this->flash_.begin(size))  // refused: the last result does not change
    return Outcome::refuse(Result::REFUSED, "the update slot could not be prepared");
  this->state_ = UpdateState::RECEIVING;
  this->size_ = size;
  this->received_ = 0;
  this->stream_ = sha256 == nullptr;
  if (this->stream_)
    std::memset(this->want_, 0, UPDATE_HASH_SIZE);
  else
    std::memcpy(this->want_, sha256, UPDATE_HASH_SIZE);
  this->sha_.start();
  this->last_data_ms_ = this->now_;
  this->c_.set_board_updating(true);
  this->set_last_(UpdateLast::NOTHING, false);
  return Outcome::ok();
}

void BoardUpdate::data(const uint8_t *in, size_t len) {
  if (this->state_ != UpdateState::RECEIVING || this->stream_ || len < UPDATE_HEADER_SIZE)
    return;
  const uint32_t offset = get_u32(in);
  const size_t n = len - UPDATE_HEADER_SIZE;
  if (offset != this->received_ || n == 0 || n > this->size_ - this->received_)
    return;  // not the next bytes: ignored (the app sends again from the UPDATE_STATUS count)
  this->take_(in + UPDATE_HEADER_SIZE, n);
}

bool BoardUpdate::take_(const uint8_t *data, size_t n) {
  if (!this->flash_.write(data, n)) {
    this->drop_(UpdateLast::DROPPED);
    return false;
  }
  this->sha_.add(data, n);
  this->received_ += uint32_t(n);
  this->last_data_ms_ = this->now_;
  if (this->received_ == this->size_)
    this->state_ = UpdateState::RECEIVED;
  return true;
}

void BoardUpdate::update_status(UpdateStatus &out) const {
  out.state = this->state_;
  out.size = this->size_;
  out.received = this->received_;
  std::memcpy(out.sha256, this->want_, UPDATE_HASH_SIZE);
  if (this->state_ == UpdateState::NONE)
    std::memset(out.sha256, 0, UPDATE_HASH_SIZE);
  out.last = UpdateLast(this->saved_.last);
}

Outcome BoardUpdate::update_finish() {
  if (this->state_ == UpdateState::NONE)
    return Outcome::refuse(Result::REFUSED, "no update is under way");
  if (this->state_ == UpdateState::INSTALLING)
    return Outcome::refuse(Result::BUSY, "the update is being installed");
  if (this->state_ == UpdateState::RECEIVING)
    return Outcome::refuse(Result::HASH_MISMATCH, "not every byte has arrived yet");
  Outcome h = this->heater_check_();
  if (!h.accepted())
    return h;
  uint8_t got[UPDATE_HASH_SIZE];
  this->sha_.finish(got);
  if (!this->stream_ && std::memcmp(got, this->want_, UPDATE_HASH_SIZE) != 0) {
    this->drop_(UpdateLast::DROPPED);
    return Outcome::refuse(Result::HASH_MISMATCH, "the image received does not match its SHA-256");
  }
  this->state_ = UpdateState::INSTALLING;
  const uint32_t slot = this->flash_.update_slot();
  const UpdateFlash::End end = this->flash_.end();
  if (end != UpdateFlash::End::OK) {
    this->state_ = UpdateState::NONE;  // the writer released the slot
    this->size_ = this->received_ = 0;
    this->c_.set_board_updating(false);
    this->set_last_(UpdateLast::DROPPED, false);
    if (end == UpdateFlash::End::BAD_IMAGE)
      return Outcome::refuse(Result::BAD_IMAGE, "the image is not signed by a key this board trusts, or not valid");
    return Outcome::refuse(Result::REFUSED, "the image could not be installed");
  }
  this->saved_.new_slot = slot;
  this->set_last_(UpdateLast::NOTHING, true);
  this->restart_due_ = true;
  return Outcome::ok();  // INSTALLING (starts refused) until the restart
}

void BoardUpdate::update_abort() {
  if (this->state_ == UpdateState::RECEIVING || this->state_ == UpdateState::RECEIVED)
    this->drop_(UpdateLast::DROPPED);
}

Outcome BoardUpdate::stream_begin(uint32_t size) {
  if (this->state_ == UpdateState::INSTALLING)
    return Outcome::refuse(Result::BUSY, "an update is being installed");
  // An update in this minute would remove the previous build, the one to go back to.
  if (this->confirming())
    return Outcome::refuse(Result::BUSY, "the new board firmware is still being checked: try again in a minute");
  return this->open_(size, nullptr);
}

Outcome BoardUpdate::stream_data(const uint8_t *data, size_t len) {
  if (this->state_ != UpdateState::RECEIVING || !this->stream_)
    return Outcome::refuse(Result::REFUSED, "the update was stopped");  // UPDATE_ABORT, a factory reset
  if (len > this->size_ - this->received_ || !this->take_(data, len)) {
    this->stream_drop();
    return Outcome::refuse(Result::REFUSED, "the image could not be written (not a firmware file, or a flash error)");
  }
  if (this->state_ != UpdateState::RECEIVED)
    return Outcome::ok();
  Outcome o = this->update_finish();
  if (!o.accepted())
    this->stream_drop();
  return o;
}

void BoardUpdate::stream_drop() {
  if (this->stream_)
    this->update_abort();
}

}  // namespace flamekeeper
}  // namespace esphome
