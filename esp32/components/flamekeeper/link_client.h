// The ESP32 side of the link to the safety MCU (DESIGN.md), as a heater backend. All parts above
// heater.h (the controller, Home Assistant, the apps) use it as they use any other heater. It talks
// to the safety MCU (the Flamekeeper STM32) over UART1.
//
// Plain C++ on the shared C codec (link.h). Host tests are in tests/test_link_client.cpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "heater.h"
#include "link.h"

namespace esphome {
namespace flamekeeper {

// Bytes to and from the safety MCU.
class LinkTransport {
 public:
  virtual ~LinkTransport() = default;
  virtual void send(const uint8_t *data, size_t len) = 0;
  // One received byte, or -1 when there is none.
  virtual int read() = 0;
};

// The jobs of the safety MCU updater (mcu_update.h).
enum class McuJob : uint8_t {
  UPDATE,         // install the firmware image this build carries
  READ_OPTIONS,   // read the option bytes
  WRITE_OPTIONS,  // write the option bits WDG-1 asks for (UNVERIFIED, WDG-13)
  FIRST_INSTALL,  // at a power-on start: an MCU in its ROM loader with page 0 erased (WDG-17)
};

// The safety MCU updater, as the link client sees it. The link client asks the MCU
// (UPDATE_PREPARE), and gives the UART to the updater while owns_uart() is true.
class McuUpdater {
 public:
  // The refusal text for all other commands while a job runs.
  static constexpr const char *BUSY_TEXT = "the safety chip firmware is being updated";

  virtual ~McuUpdater() = default;
  virtual bool available() const = 0;              // there is an image to install
  virtual const uint8_t *image_version() const = 0;  // ...and its version (major, minor, patch)
  // Whether the updater can take the MCU without a question to it: see mcu_update.h.
  virtual bool may_take(uint32_t silent_ms) const = 0;
  // prepare: UPDATE_PREPARE is in the queue, and prepared() gives its answer.
  virtual Outcome begin(McuJob job, bool prepare, uint32_t now) = 0;
  virtual void prepared(uint8_t result, const uint8_t *payload, size_t len) = 0;
  // Each loop while the link has the UART: whether the link is up, and the version from HELLO.
  virtual void on_link(bool up, const uint8_t version[3]) = 0;
  virtual void loop(uint32_t now) = 0;
  virtual bool owns_uart() const = 0;
  virtual bool running() const = 0;  // from begin() until the job is done or fails
  // An update erased the MCU's flash, and the new firmware is not confirmed yet (kept over restarts).
  virtual bool pending() const = 0;
  virtual float progress() const = 0;  // %
  virtual const char *text() const = 0;
  // FIRST_INSTALL's probe record, kept over restarts (McuUpdate::ProbeRecord): its result and text.
  static const uint8_t INSTALL_FAILED = 4;  // ProbeRecord::FAILED
  virtual uint8_t install_result() const { return 0; }
  virtual const char *install_text() const { return ""; }
  // A pulse on STM_NRST with STM_BOOT low: the MCU starts its firmware again, its power-up test too.
  virtual void restart(uint32_t now) = 0;
};

class LinkClient : public Heater {
 public:
  static const uint32_t POLL_MS = 100;
  static const uint32_t DETAIL_MS = 1000;
  static const uint32_t REPLY_TIMEOUT_MS = 50;
  static const uint32_t HELLO_MS = 500;
  static const uint32_t INFO_REFRESH_MS = 30000;  // HELLO again while up
  static const uint32_t LATCH_READ_MS = 200;      // OVH-18: the latch test's record while it runs
  static const uint32_t LATCH_SELF_TEST_MS = 8000;  // ... the MCU's restart and power-up test before it
  static const uint32_t PARAM_REFRESH_MS = 250;  // one PARAM_GET this often
  static const uint8_t MISSES_DOWN = 3;
  static_assert((POLL_MS + REPLY_TIMEOUT_MS) * MISSES_DOWN < LINK_DEADMAN_MS / 2,
                "the link is down well before the MCU's dead-man stops a burn");
  static const size_t QUEUE_MAX = 16;  // commands waiting for the link
  // The power-up test's failed check "heat exchanger sensor open" (CHECK_FAIL_HX_OPEN, stm32/core/checks.h).
  static const uint16_t SELF_TEST_HX_OPEN = 1u << 12;
  static constexpr const char *HX_OPEN_TEXT =
      "the heat exchanger sensor reads open: plug it in, then test again";

  explicit LinkClient(LinkTransport *transport);

  // Call often (every loop).
  void loop(uint32_t now);

  bool up() const { return this->up_; }
  bool incompatible() const { return this->incompatible_; }
  const link_info &info() const { return this->info_; }
  // HELLO replies taken so far: the log names the MCU's checks at each one.
  uint32_t hello_count() const { return this->hello_count_; }
  const link_status &raw_status() const { return this->status_; }
  const link_detail &raw_detail() const { return this->detail_; }
  uint32_t frames_bad() const { return this->parser_.bad; }

  // The fuel and fan trims that the ESP32 adds (altitude trim, the user's live trims).
  void set_trims(int fuel_pct, int fan_pct) override;
  // Clears a latched fault on the MCU (a user reset).
  Outcome reset_fault() override;
  Outcome glow_plug_fitted() override;
  // The MCU's fault log (LINK_CAP_FAULT_LOG). The client reads the full log when the link comes up
  // and when the log number in Status changes. Then it answers from its copy.
  size_t fault_log(size_t from, HeaterLogEntry *out, size_t max) const override;
  Outcome clear_fault_log() override;
  bool take_mcu_snapshot(uint8_t which, uint8_t *out) override;
  bool checkup(CheckupReading &out) const override;
  Outcome start_latch_test() override;
  void latch_test(LatchTestReading &out) const override { out = this->latch_; }
  // The safety MCU updater, if this board has one (the board's reset and boot lines, and an image).
  void set_mcu_updater(McuUpdater *updater) { this->mcu_ = updater; }
  // Starts a job of the updater, with the heater off, after UPDATE_PREPARE (see mcu_update.h).
  Outcome start_mcu_job(McuJob job);

  // --- Heater ---
  uint32_t capabilities() const override;
  void read_status(HeaterStatus &out) const override;
  const char *firmware_text() const override { return this->info_.text; }
  bool mcu_install(uint8_t &result, const char *&text) const override {
    if (this->mcu_ == nullptr)
      return false;
    // An install that a restart stopped: the record says RUNNING, but nothing runs until a power-on.
    result = this->install_unfinished_ ? McuUpdater::INSTALL_FAILED : this->mcu_->install_result();
    text = this->install_unfinished_ ? INSTALL_UNFINISHED_TEXT : this->mcu_->install_text();
    return true;
  }
  Outcome start_firmware_update() override { return this->start_mcu_job(McuJob::UPDATE); }
  // The board updates the safety MCU automatically (rev A2, safety_link). It does this when the MCU
  // reports a version that is not the version of the image in this build, the heater is off and
  // cold, and no board update runs. It makes AUTO_TRIES tries in a row, AUTO_WAIT_MS[] apart (the
  // last is the wait for the HELLO of the started firmware). Then it stops until the board restarts
  // (HeaterStatus.update_failed, alert bit 14). If the MCU is silent after an incomplete update by
  // the board, the board takes the MCU again (may_take). A successful update from any start clears
  // the failure. Off by default.
  void set_auto_update(bool on) { this->auto_update_ = on; }
  // The link's first bytes look for an MCU in its ROM loader (McuJob::FIRST_INSTALL, WDG-17).
  void set_first_install_probe(bool on) { this->probe_ = on; }
  // WDG-17: the first install stopped in a restart of the ESP32. The MCU's loader can wait inside a
  // command, and link bytes would go into it: the link sends nothing until a power-on.
  void set_install_unfinished(bool on) { this->install_unfinished_ = on; }
  static constexpr const char *INSTALL_UNFINISHED_TEXT =
      "The safety chip's install did not finish: switch the board off and on";
  void set_board_updating(bool on) override { this->board_updating_ = on; }
  // HEATER_UPDATE: a new round of AUTO_TRIES, the first at once. The checks are the automatic ones.
  Outcome retry_firmware_update() override;
  static const uint8_t AUTO_TRIES = 3;
  static constexpr uint32_t AUTO_WAIT_MS[AUTO_TRIES] = {60000, 600000, 60000};
  static const uint32_t AUTO_NOT_COLD_MS = 60000;  // the MCU answered "not off": not a try
  const char *firmware_update_text() const override;
  Outcome set_mode(Mode mode) override;
  uint8_t ignition_power() const override;
  Outcome set_power_demand(uint8_t percent) override;
  Outcome set_target(float celsius) override;
  Outcome stop_prime() override;
  size_t param_count() const override;
  bool param_info(size_t index, ParamInfo &out) const override;
  bool param_get(uint16_t id, ParamValue &out) const override;
  const char *param_help(uint16_t id) const override;
  Outcome param_set(uint16_t id, int32_t value) override;
  Outcome param_apply() override;
  Outcome param_discard() override;
  const char *param_status_text() const override;
  Outcome reset_parameters() override;

 protected:
  struct Request {
    uint8_t op;
    uint8_t payload[LINK_REQUEST_PAYLOAD_MAX];
    uint8_t len;
    uint16_t id;  // the parameter, for PARAM_SET
  };
  struct Param {
    link_param_desc desc;
    bool described{false};
    link_param_value value{};
    bool staged_here{false};  // set here, not confirmed by a PARAM_GET yet
    int32_t staged_value{0};
    std::string help;          // fetched in pieces after the description of the table
    bool help_done{false};
  };

  void send_(uint8_t op, const uint8_t *payload, size_t len, uint16_t id, uint32_t now);
  void send_next_(uint32_t now);
  void on_reply_(const uint8_t *frame);
  void down_();
  void relink_();
  void auto_step_(uint32_t now);
  bool off_() const;
  static const uint16_t FAN_COOLDOWN_ID = 0x15;     // the MCU's "Fan cooldown" (%): the fan's target when stopping
  static const uint16_t IGNITION_POWER_ID = 0x26;  // the MCU's "Ignition power" (%): the target until the flame
  static const uint16_t COOLDOWN_TO_ID = 0x41;  // the MCU's "Cooldown to" (0.1 C): at or above it the heater is hot
  bool runs_image_() const;
  Param *param_(uint16_t id);
  const Param *param_(uint16_t id) const;
  bool params_ready_() const;
  Outcome queue_(uint8_t op, const uint8_t *payload, size_t len, uint16_t id = 0);
  bool queue_full_() const { return this->queue_cmds_.size() >= QUEUE_MAX; }
  bool mcu_available_() const { return this->mcu_ != nullptr && this->mcu_->available(); }
  bool mcu_running_() const { return this->mcu_ != nullptr && this->mcu_->running(); }

  LinkTransport *transport_;
  link_parser parser_;

  // link state
  bool up_{false};
  bool incompatible_{false};
  bool have_status_{false};
  bool status_unread_{false};  // POLL answers with a status this build cannot read: another MCU build
  bool need_baseline_{true};
  uint8_t misses_{0};
  bool outstanding_{false};
  uint8_t out_seq_{0};
  uint8_t out_op_{0};
  uint16_t out_id_{0};
  uint32_t out_ms_{0};
  uint8_t seq_{0};
  uint32_t last_hello_ms_{0};
  uint32_t last_poll_ms_{0};
  uint32_t last_detail_ms_{0};
  uint32_t last_param_ms_{0};
  bool polled_once_{false};
  std::deque<Request> queue_cmds_;
  uint32_t heard_ms_{0};  // the last valid reply (or the first loop, before any)
  bool started_{false};

  // the safety MCU updater
  McuUpdater *mcu_{nullptr};
  bool lent_{false};  // the updater has the UART
  bool auto_update_{false};
  bool probe_{false};
  bool install_unfinished_{false};
  bool board_updating_{false};
  bool auto_ours_{false};     // the running job is an automatic try
  bool auto_refused_{false};  // ...and the MCU answered UPDATE_PREPARE "not off"
  bool auto_failed_{false};   // stopped until the board restarts
  uint8_t auto_tries_{0};
  uint32_t auto_next_ms_{0};
  mutable char update_text_[96]{};
  char refusal_text_[112]{};  // a refusal that names the failed self-test checks

  // what the MCU reported
  link_info info_{};
  uint32_t hello_count_{0};
  link_status status_{};
  link_detail detail_{};
  bool detail_bad_logged_{false};  // a Detail record of another size was logged
  std::vector<Param> params_;
  uint8_t param_count_{0};
  size_t refresh_index_{0};

  // the MCU's fault log, newest first
  std::vector<link_fault_entry> log_;
  std::vector<link_fault_entry> log_reading_;  // the read in progress
  bool log_known_{false};  // log_ is the MCU's log since this link came up
  bool log_busy_{false};   // a read is in progress
  bool has_log_() const { return this->up_ && (this->info_.capabilities & LINK_CAP_FAULT_LOG) != 0; }
  uint8_t log_newest_() const { return this->log_.empty() ? 0 : this->log_.front().seq; }

  // LNK-14: the MCU's snapshots (SNAPSHOT), each read once when it can be new
  uint8_t snap_want_{0};          // a bit per LINK_SNAPSHOT_*
  uint8_t snap_ready_{0};         // ... read, not taken yet
  bool snap_unsupported_{false};  // the MCU does not know SNAPSHOT (an older build): until the link comes up again
  bool snap_log_known_{false};
  uint8_t snap_log_seq_{0};       // Status log_seq when the client last looked
  uint16_t snap_test_seen_{0};    // the power-up test's failed checks already read
  uint8_t snap_rec_[2][LINK_SNAPSHOT_SIZE]{};

  // what the client requests
  uint8_t start_{0};
  bool stop_waiting_{false};  // a stop asked while the heater did not answer (HeaterStatus::stop_waiting)
  bool seen_running_{false};  // the MCU reported the start from this client as in progress
  bool heat_after_stop_{false};  // heat asked during fan only: POLLs send off until the heater is off
  uint8_t mode_{LINK_MODE_OFF};
  // CHK-5: the check up's record, read each second from its start until the record shows its end.
  uint32_t last_checkup_ms_{0};
  bool have_checkup_{false};
  link_checkup checkup_{};
  // OVH-18: the latch test. SELF_TEST: the restarted MCU runs its power-up test. START: the start goes
  // out. RUN: the MCU runs the test.
  enum class LatchPhase : uint8_t { IDLE, SELF_TEST, START, RUN };
  LatchPhase latch_phase_{LatchPhase::IDLE};
  bool latch_read_{false};  // read the record once (a new HELLO)
  uint32_t latch_ms_{0};    // SELF_TEST: its begin. RUN: the last read
  LatchTestReading latch_{};
  bool latch_send_(uint32_t now);
  void latch_reply_(uint8_t result, const uint8_t *p, size_t n);
  void latch_fail_(uint16_t failed, uint8_t refused);
  uint8_t power_{1};  // 1..100 %
  int8_t fuel_trim_{0};
  int16_t fan_trim_{0};
  float target_c_{DEFAULT_TARGET_C};
  uint32_t now_{0};
  mutable char status_text_[48]{};
};

}  // namespace flamekeeper
}  // namespace esphome
