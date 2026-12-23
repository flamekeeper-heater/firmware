// A board firmware update (PROTOCOL.md). From the app, the image arrives in chunks over Bluetooth.
// The transfer is stop and wait: the app asks UPDATE_STATUS after each block. From the HTTP API, it
// arrives as one upload (UpdateStream). The board writes each chunk to the other app slot when it
// arrives. Before the board switches to the image, it checks it. This class checks the SHA-256 (an
// upload has none), then the slot writer checks the signature and the image. An update is possible
// only with the heater off, one at a time. The board refuses every start while it runs.
//
// Plain C++ on the Controller and a slot writer (UpdateFlash). Host tests are in
// tests/test_board_update.cpp. On the board, the slot writer is the ESPHome OTA backend. It checks
// the signature (esp32: signed_ota_verification) and selects the new build. If the new build does
// not confirm itself, the ESP-IDF app rollback starts the previous build again.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "board.h"
#include "controller.h"
#include "crypto.h"

namespace esphome {
namespace flamekeeper {

// The app slot the new build goes into.
class UpdateFlash {
 public:
  enum class End : uint8_t { OK, BAD_IMAGE, FAILED };
  virtual ~UpdateFlash() = default;
  virtual uint32_t slot_size() const = 0;
  // The start address of that slot in flash. When the board runs from there, the new build ran.
  virtual uint32_t update_slot() const = 0;
  virtual bool begin(uint32_t size) = 0;
  virtual bool write(const uint8_t *data, size_t len) = 0;
  // Checks the image (and its signature) and selects it for the next start. Takes seconds.
  virtual End end() = 0;
  virtual void abort() = 0;
  virtual void restart() = 0;
};

class BoardUpdate : public BoardUpdater, public UpdateStream {
 public:
  static const uint32_t IDLE_DROP_MS = 5 * 60 * 1000;  // no data for this time: the board drops it
  static const uint32_t RESTART_DELAY_MS = 1000;       // UPDATE_FINISH's result goes out first
  static const uint32_t CONFIRM_MS = 60 * 1000;        // as ESPHome's safe_mode boot_is_good_after
  // A new build that is not confirmed yet: a restart at this time rolls it back.
  bool confirming() const override { return this->saved_.pending != 0; }

  // Kept over restarts: the result of the last update, and whether an update waits to confirm.
  struct Saved {
    uint32_t check;
    uint8_t last;       // UpdateLast
    uint8_t pending;    // 1: installed, the restart into it not yet confirmed
    uint8_t reserved[2];
    uint32_t new_slot;  // the app slot of the update (its flash address)
  };
  static const uint32_t SAVED_CHECK = 0x46575532UL;  // "FWU2"

  BoardUpdate(Controller &controller, UpdateFlash &flash) : c_(controller), flash_(flash) {}

  // At start-up: the saved record (nullptr: none), and the app slot that this build runs from. The
  // check does not use the build time: a re-install of the same build that starts and confirms also
  // counts as installed.
  void load(const Saved *saved, uint32_t running_slot);
  void on_save(std::function<void(const Saved &)> &&cb) { this->save_cb_ = std::move(cb); }
  void loop(uint32_t now);

  // State flag bit 4: from UPDATE_BEGIN until the update ends, the board drops it, or it restarts.
  bool running() const { return this->state_ != UpdateState::NONE; }

  // One data record (u32 offset, image bytes). The board takes it only in the RECEIVING state, at
  // exactly the next offset, with at least one byte and not past the size. It ignores all other
  // records. It sends no answer: the app asks UPDATE_STATUS after each block.
  void data(const uint8_t *in, size_t len);

  // BoardUpdater
  Outcome update_begin(uint32_t size, const uint8_t sha256[UPDATE_HASH_SIZE], uint32_t *offset) override;
  void update_status(UpdateStatus &out) const override;
  Outcome update_finish() override;
  void update_abort() override;

  // UpdateStream
  Outcome stream_begin(uint32_t size) override;
  Outcome stream_data(const uint8_t *data, size_t len) override;
  void stream_drop() override;

 protected:
  // Starts an update of this size; sha256 is nullptr for an upload.
  Outcome open_(uint32_t size, const uint8_t *sha256);
  bool take_(const uint8_t *data, size_t n);  // the next bytes; false: the slot write failed
  Outcome heater_check_() const;
  void drop_(UpdateLast last);
  void set_last_(UpdateLast last, bool pending);

  Controller &c_;
  UpdateFlash &flash_;
  std::function<void(const Saved &)> save_cb_;
  crypto::Sha256 sha_;
  UpdateState state_{UpdateState::NONE};
  uint32_t size_{0};
  uint32_t received_{0};
  bool stream_{false};  // the update is an upload: no SHA-256, no data from the app
  uint8_t want_[UPDATE_HASH_SIZE]{};
  uint32_t now_{0};
  uint32_t last_data_ms_{0};
  bool restart_due_{false};
  bool restart_timed_{false};
  uint32_t restart_at_ms_{0};
  bool booted_{false};
  uint32_t boot_ms_{0};
  Saved saved_{SAVED_CHECK, 0, 0, {0, 0}, 0};
};

}  // namespace flamekeeper
}  // namespace esphome
