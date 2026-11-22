// Updates the safety MCU (STM32G030K8) through its ROM bootloader on the link UART (DESIGN.md),
// with the firmware image in the board's build.
//
// The link client first asks the MCU (UPDATE_PREPARE). The MCU accepts only with the heater off and
// cold, and then refuses starts until it resets. The link client then gives the UART to this
// updater. The updater then:
//
//   enters the bootloader: STM_BOOT high, a pulse on STM_NRST, STM_BOOT released 10 ms later
//     (LNK-6), the UART at 8E1, 0x7F;
//   checks it: Get (the necessary commands), Get ID (0x466), the option bytes (no read-out
//     protection);
//   erases the pages of the image, page 0 first, never pages 30 and 31;
//   writes 256-byte blocks and reads each block back, page 0 last. Until then, the MCU has no
//     vector table and cannot run a half-written image. A reset leaves it silent or in the
//     bootloader, with all outputs off;
//   starts it (Go 0x08000000; a reset pulse if Go fails) and gives the UART back. The update is
//     done when HELLO reports the version of the image.
//
// A NACK repeats the command. A lost or bad reply makes the updater enter the bootloader again
// through the pins. The page of a block that can be half-written gets a new erase. A block that
// reads back wrong gets a new erase and write of its page. Each case has a limit. A failure before
// the first erase restarts the previous firmware. After an erase, the MCU stays in the bootloader,
// with the heater off. The next attempt can then take the MCU without UPDATE_PREPARE after 5 s of
// silence (LNK-4). This applies only to an incomplete update by this board (kept over a restart
// of the ESP32, on_save).
//
// The option bytes (WDG-1, WDG-13) are a separate, explicit job, not part of an update.
// READ_OPTIONS reads FLASH_OPTR. WRITE_OPTIONS writes the bits that WDG-1 asks for and reads them
// back. UNVERIFIED until a test on the first board: the bootloader accepts Write Memory at
// 0x1FFF7800, the layout of the area (value and complement for each double word) and its length,
// and the reset that the MCU does after the write.
//
// Plain C++. Host tests in tests/test_mcu_update.cpp use a simulated STM32 bootloader.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "link_client.h"
#include "stm32_boot.h"

namespace esphome {
namespace flamekeeper {

class McuUpdate : public McuUpdater {
 public:
  static const uint32_t PREPARE_MS = 2000;    // the answer to UPDATE_PREPARE
  static const uint32_t RESET_MS = 5;         // STM_NRST held low
  static const uint32_t BOOT_HOLD_MS = 10;    // STM_BOOT held high after STM_NRST is released (LNK-6)
  static const uint32_t OPTION_RESET_MS = 50; // after an option write: the MCU loads them and restarts
  static const uint32_t SILENT_MS = 5000;     // LNK-4
  static const uint32_t CONFIRM_MS = 5000;    // HELLO from the started firmware
  static const uint8_t SYNC_TRIES = 5;        // 0x7F per entry
  static const uint8_t ENTRY_TRIES = 3;       // pin entries in a row without a sync
  static const uint8_t COMMAND_TRIES = 3;     // NACKs in a row on one command
  static const uint8_t PAGE_TRIES = 3;        // writes of one page that read back wrong
  static const uint8_t REENTRY_MAX = 8;       // re-entries after a lost reply, per job

  explicit McuUpdate(BootPort *port) : port_(port), boot_(port) {}

  // The image in this build (the STM32's flash from 0x08000000) and the version that its HELLO
  // reports. The caller keeps the data.
  void set_image(const uint8_t *data, uint32_t size, const uint8_t version[3]);
  // The reason why the updater cannot install this image (empty, too large or not plausible), or OK.
  Outcome check_image() const;

  // Kept over restarts of the ESP32: an update erased the MCU's flash, and the new firmware is not
  // confirmed yet.
  void load(bool pending);
  void on_save(std::function<void(bool pending)> &&cb) { this->save_cb_ = std::move(cb); }
  bool pending() const { return this->pending_; }

  // The option word last read (READ_OPTIONS, WRITE_OPTIONS or an update).
  bool optr_known() const { return this->optr_known_; }
  uint32_t optr() const { return this->optr_; }
  uint16_t chip_id() const { return this->chip_id_; }

  // McuUpdater
  bool available() const override { return this->image_ != nullptr && this->size_ != 0; }
  const uint8_t *image_version() const override { return this->version_; }
  bool may_take(uint32_t silent_ms) const override;
  Outcome begin(McuJob job, bool prepare, uint32_t now) override;
  void prepared(uint8_t result, const uint8_t *payload, size_t len) override;
  void on_link(bool up, const uint8_t version[3]) override;
  void loop(uint32_t now) override;
  bool owns_uart() const override;
  bool running() const override;
  float progress() const override;
  const char *text() const override { return this->text_; }

  bool done() const { return this->phase_ == Phase::DONE; }
  bool failed() const { return this->phase_ == Phase::FAILED; }

 protected:
  enum class Phase : uint8_t {
    IDLE,
    PREPARE,    // UPDATE_PREPARE sent: waits for the answer from the link client
    ENTER,      // the pins (sub_ counts the steps)
    SYNC,
    COMMAND,    // one bootloader command (step_)
    OPTION_WAIT,  // after an option write, before the next bootloader entry
    LEAVE,      // a reset pulse into the application
    CONFIRM,    // the link has the UART again: waits for HELLO
    DONE,
    FAILED,
  };
  enum class Step : uint8_t {
    GET,
    GET_ID,
    READ_OPTIONS,
    ERASE,        // erase_order_[index_]
    WRITE,        // the block at block_
    VERIFY,       // ...read back
    WRITE_OPTIONS,
    CHECK_OPTIONS,  // the option word read back after a write
    GO,
  };

  void set_text_(const char *fmt, ...);
  void enter_(uint32_t now);
  void issue_(uint32_t now);
  void issue_(Step step, uint32_t now) {
    this->step_ = step;
    this->issue_(now);
  }
  void redo_page_();
  void command_ok_(uint32_t now);
  void command_failed_(Stm32Boot::Status st, uint32_t now);
  void next_page_(uint32_t now);
  void start_page_(uint32_t now);
  void leave_by_reset_(uint32_t now);
  void leave_by_go_(uint32_t now);
  void fail_(uint32_t now, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
  void save_pending_(bool pending);
  // The offset of the block in the image, and its address in the MCU's flash.
  uint32_t block_offset_() const {
    return uint32_t(this->page_) * g030::PAGE_SIZE + uint32_t(this->block_) * Stm32Boot::BLOCK;
  }
  uint32_t block_address_() const { return g030::FLASH_BASE + this->block_offset_(); }
  uint16_t block_len_() const;
  void block_bytes_(uint8_t *out) const;
  uint16_t pages_() const { return uint16_t((this->size_ + g030::PAGE_SIZE - 1) / g030::PAGE_SIZE); }

  BootPort *port_;
  Stm32Boot boot_;
  const uint8_t *image_{nullptr};
  uint32_t size_{0};
  uint8_t version_[3]{};
  std::function<void(bool)> save_cb_;
  bool pending_{false};
  bool agreed_{false};  // UPDATE_PREPARE answered OK, and after that the MCU did not run its firmware

  McuJob job_{McuJob::UPDATE};
  Phase phase_{Phase::IDLE};
  Step step_{Step::GET};
  uint8_t sub_{0};
  uint32_t phase_ms_{0};
  uint32_t now_{0};
  uint8_t syncs_{0};
  uint8_t entries_{0};
  uint8_t tries_{0};
  uint8_t reentries_{0};
  bool page_again_{false};  // erase the current page again, then write it from its start
  bool touched_{false};    // an erase or a write occurred: the previous firmware is gone
  bool failing_{false};    // goes to FAILED (the previous firmware restarted)
  bool reset_tried_{false};  // CONFIRM: the updater tried the reset pulse after a silent start
  uint16_t erase_index_{0};
  uint16_t page_{0};   // the page in progress: 1, 2, ... then 0
  uint16_t block_{0};  // ...and the block in it
  uint8_t page_tries_{0};
  uint32_t blocks_done_{0};
  uint8_t options_[g030::OPTION_SIZE]{};
  bool optr_known_{false};
  uint32_t optr_{0};
  uint32_t optr_wanted_{0};
  uint16_t chip_id_{0};
  char text_[96]{};
};

}  // namespace flamekeeper
}  // namespace esphome
