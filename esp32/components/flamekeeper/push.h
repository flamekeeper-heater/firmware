// Push notifications, board side (PROTOCOL.md). This file decides what to notify (new alerts and
// the events in the board's log). It has the preferences of each phone, coalescing, hold-off, CO alarm
// repeats, and the pushes held while the relay is down. It sends an encrypted blob for each phone to
// the relay as PUSH.
//
// Plain C++ on the controller, the automation (its event log and alerts), the key table and the relay
// client. The host tests are in tests/test_push.cpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "access.h"
#include "automation.h"
#include "board.h"
#include "controller.h"
#include "relay.h"

namespace esphome {
namespace flamekeeper {

class RelayClient;

namespace push {
static const uint8_t CO_BIT = 10;

// Event mask bits.
static const uint8_t EV_FROST_STARTED = 0;
static const uint8_t EV_FROST_ENDED = 1;
static const uint8_t EV_TIMER_STARTED = 2;
static const uint8_t EV_TIMER_ENDED = 3;
static const uint8_t EV_STARTED_BY_OTHER = 4;
static const uint8_t EV_STOPPED_BY_OTHER = 5;
static const uint8_t EV_BOARD_RESTARTED = 6;
// A support session signed in: every phone with notifications on gets it, whatever its event mask.
static const uint8_t EV_SUPPORT_CONNECTED = 7;
static const uint8_t SUPPORT_CLASS = 1;  // notice

static const size_t PAYLOAD_FIXED = 27;  // up to and including the text length byte
static const size_t TEXT_MAX = 48;
static const size_t NONCE_SIZE = 12;
static const size_t TAG_SIZE = 16;

// The live card (LIVE, PROTOCOL.md).
static const size_t LIVE_RECORD_SIZE = 37;
// REL-34: the record, then the relay key's signature over "fk1 live" || the board id || the record.
static const size_t LIVE_SIGNED_SIZE = LIVE_RECORD_SIZE + relay::SIGNATURE_SIZE;
// The "asked" byte of the record: off is asked (the run ends), and the thermostat paused the
// heater (heat is still asked; the heater starts again).
static const uint8_t LIVE_ASKED_OFF = 0x01, LIVE_ASKED_PAUSE = 0x02;
static const uint8_t LIVE_START = 0, LIVE_UPDATE = 1, LIVE_END = 2;
static const uint8_t LIVE_IMPORTANT = 0x01, LIVE_FAULT_END = 0x02;  // LIVE flags
static const uint16_t LIVE_FAULT_ALERTS = (1u << 1) | (1u << 2) | (1u << 7) | (1u << 10) | (1u << 13);

// The urgency class of an alert bit (3 alarm, 2 urgent, 1 notice, 0 quiet). Events are 0.
uint8_t alert_class(uint8_t bit);
}  // namespace push

class PushEngine : public PushControl {
 public:
  static const uint32_t COALESCE_MS = 3000;
  static const uint32_t HOLD_MS = 60u * 60u * 1000u;
  static const uint32_t HOLD_BIT4_MS = 6u * 60u * 60u * 1000u;
  static const uint32_t CO_REPEAT_MS = 5u * 60u * 1000u;
  static const uint8_t CO_REPEATS = 2;  // after the first: 3 in total
  static const uint32_t LIVE_GAP_MS = 20000;        // at most one LIVE per 20 s (an end never waits)...
  static const uint32_t LIVE_PROMPT_GAP_MS = 5000;  // ...or 5 s for a start, an important change, or a
                                                    // change of target, power, kind or run end
  static const uint32_t LIVE_HEARTBEAT_MS = 120000;  // the longest gap between updates of a card
  static const int LIVE_ROOM_C10 = 5;                // the smallest room change that counts as a change

  // Kept through restarts: the preferences, each bound to the key of its phone.
  struct Saved {
    uint32_t check;
    struct Slot {
      uint8_t key_id[KEY_ID_SIZE];
      uint16_t alerts;
      uint8_t events;
      uint8_t flags;
      uint8_t used;
      uint8_t reserved[3];
    } slots[relay::SLOTS];
  };
  // Change this value with the layout of the record. Thus the board never reads a record in another
  // layout as this one.
  static const uint32_t SAVED_CHECK = 0x50534833UL;  // "PSH3"

  PushEngine(Controller &c, Automation &a, Access &access, RelayClient &relay, relay::Random random);

  void load(const Saved &in);
  void on_save(std::function<void(const Saved &)> &&cb) { this->save_cb_ = std::move(cb); }
  // Start to read the event log after this sequence number. The hub gives the record before its own
  // "board started", so the engine can notify a restart.
  void begin(uint32_t after_seq) {
    this->last_seq_ = after_seq;
    this->begun_ = true;
  }
  void loop(uint32_t now);
  // An app signed in (any transport): a person saw the board, so the CO repeats stop.
  void app_seen() { this->app_seen_ = true; }

  // PushControl
  bool prefs_get(int slot, PushPrefs &out) const override;
  Outcome prefs_set(int slot, const PushPrefs &p) override;

  // The number of PUSH messages sent (tests).
  uint32_t sent() const { return this->sent_; }
  // The number of LIVE messages sent (tests).
  uint32_t live_sent() const { return this->live_sent_; }

  // The live card's content (PROTOCOL.md "Live card").
  struct LiveContent {
    uint8_t state{0}, kind{0}, source{0}, fault{0};
    uint16_t alerts{0};
    int16_t room_c10{INT16_MIN}, target_c10{INT16_MIN};
    uint8_t power{0xFF};
    uint32_t run_end_utc{0}, started_utc{0};
    uint8_t fuel_left{0xFF};
    uint8_t asked{0};  // LIVE_ASKED_*
  };
  // run_id: the LIVE header's; seq: this run's LIVE count (1 for the start, then 1 more for each LIVE).
  static size_t encode_live_record(uint32_t utc, const LiveContent &c, uint32_t run_id, uint32_t seq,
                                   uint8_t out[push::LIVE_RECORD_SIZE]);
  // The signature after the record (out + LIVE_RECORD_SIZE). False if the key cannot sign.
  static bool sign_live_record(const relay::Identity &id, const relay::Random &random, uint8_t rec[push::LIVE_SIGNED_SIZE]);
  // The card kept through a restart (RTC memory). Thus the end of a run goes out after a restart, or
  // the card continues if the heater still runs. Words, because that memory needs 32-bit accesses.
  struct LiveKeep {
    uint32_t magic;
    uint32_t card;  // the run id of the card (from its header), 0 none
    uint32_t seq;   // the seq of its last LIVE (record bytes 33-36)
    uint8_t starter;
    uint8_t ended;  // the run ended and its end is not sent yet
    uint8_t end_flags;
    uint8_t reserved;
    LiveContent last;  // the content sent last, or the final content after the end
    uint32_t check;
  };
  static const size_t LIVE_KEEP_WORDS = (sizeof(LiveKeep) + 3) / 4;
  // Before the first loop: the words that a restart does not change. The engine uses their contents
  // when the heater answers (or after 30 s). After that, the words follow the card.
  void keep_live(uint32_t *words);
  static const uint32_t LIVE_RESTORE_WAIT_MS = 30000;
  // 00 07 || event || flags || run id (u32, never 0) || slots (a bit per key slot: the phones that get
  // it). The plain record follows.
  static const size_t LIVE_HEADER_SIZE = 9;
  static size_t encode_live_header(uint8_t event, uint8_t flags, uint32_t run_id, uint8_t slots,
                                   uint8_t out[LIVE_HEADER_SIZE]);

  // One payload (PROTOCOL.md); public for the golden vectors.
  struct Item {
    uint8_t what;  // 0 alert, 1 event
    uint8_t code;  // alert bit, or event bit
    uint8_t source;
    uint32_t seq;
    uint32_t utc;
  };
  static size_t encode_payload(const Item &lead, uint8_t flags, const Status &s, const char *text, uint8_t *out,
                               size_t cap);
  // nonce || AES-128-GCM(P, nonce, payload, AD = board id || class) || tag.
  static size_t seal_blob(const uint8_t key[relay::PUSH_KEY_SIZE], const uint8_t nonce[push::NONCE_SIZE],
                          const uint8_t board_id[relay::ID_SIZE], uint8_t cls, const uint8_t *payload, size_t len,
                          uint8_t *out, size_t cap);

 protected:
  struct Pending {
    Item item;
    uint8_t cls;
  };
  void read_log_(uint32_t now);
  void add_(const Item &it, uint32_t now);
  bool send_(const std::vector<Pending> &items, uint8_t flags, uint32_t now);
  bool wants_(int slot, const std::vector<Pending> &items) const;
  PushPrefs prefs_(int slot) const;
  void save_();
  // The live card: its current content, the send decision, and the send.
  void live_loop_(uint32_t now, bool ready);
  LiveContent live_content_(uint32_t now, const Status &s);
  bool live_wants_(int slot, uint8_t source, uint8_t starter) const;
  bool live_send_(uint8_t event, uint8_t flags, uint32_t run_id, const LiveContent &c, uint32_t now);

  Controller &c_;
  Automation &a_;
  Access &access_;
  RelayClient &relay_;
  relay::Random random_;
  std::function<void(const Saved &)> save_cb_;
  Saved saved_{};
  bool begun_{false};
  uint32_t last_seq_{0};
  std::vector<Pending> pending_;
  uint32_t window_start_ms_{0};
  std::vector<Pending> held_;         // alerts that came while the relay was down (latest per bit)
  uint32_t last_push_ms_[16]{};
  bool pushed_once_[16]{};
  char texts_[16][push::TEXT_MAX + 1]{};  // the latest event 08 text for each alert bit
  bool co_active_{false};
  uint32_t co_first_ms_{0};
  uint8_t co_repeats_{0};
  Item co_item_{};
  bool app_seen_{false};
  uint32_t sent_{0};

  // live card
  void live_keep_save_();
  uint32_t live_card_{0};        // the run id of the card (from its header), 0 no card
  uint32_t live_run_{0};         // the run the card follows (State's run id)
  bool live_adopted_{false};     // ...a run from before a restart, without an id in State
  uint32_t *live_keep_{nullptr};
  bool live_restoring_{false};
  LiveKeep live_kept_{};
  uint32_t live_restore_from_{0};
  uint8_t live_starter_{0xFF};
  bool live_started_{false};     // its start was sent
  bool live_end_owed_{false};    // it ended while the relay was down
  uint32_t live_seq_{0};         // the seq of the card's last LIVE
  uint32_t live_end_seq_{0};     // ...and of the card whose end is not sent
  uint32_t live_timed_run_{0};   // the run whose signature time is logged (one log line for each run)
  LiveContent live_last_{};      // the content sent last
  LiveContent live_end_{};       // the final content, while the end is not sent
  uint8_t live_end_flags_{0};
  uint32_t live_end_run_{0};  // the run of the end that is not sent
  uint8_t live_end_starter_{0xFF};  // ...and the phone that started it
  uint32_t live_sent_ms_{0};
  bool live_dirty_{false};       // changed since the last send
  bool live_important_{false};   // ...and the change gets priority
  bool live_prompt_{false};      // ...or the change goes out soon (LIVE_PROMPT_GAP_MS)
  bool live_was_ready_{false};
  uint32_t live_sent_{0};
};

}  // namespace flamekeeper
}  // namespace esphome
