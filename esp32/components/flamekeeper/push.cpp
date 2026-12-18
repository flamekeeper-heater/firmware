#include "push.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

#include "crypto.h"
#include "event_log.h"
#include "relay_client.h"
#include "bytes.h"
#include <cstdlib>

#ifdef USE_ESP32
#include <esp_timer.h>
#include "esphome/core/log.h"
#endif

namespace esphome {
namespace flamekeeper {

namespace push {
uint8_t alert_class(uint8_t bit) {
  switch (bit) {
    case 10: return 3;                                           // CO alarm
    case 11: case 7: case 1: case 2: case 3: case 6: case 13: case 14:  // stopped, cannot start, frost blind
      return 2;
    case 0: case 5: return 1;                                    // fuel low, no clock
    default: return 0;                                           // reminders (8, 9, 12) and bit 4
  }
}
}  // namespace push

#ifdef USE_ESP32
namespace {
const char *const TAG = "flamekeeper.push";
}  // namespace
#endif

PushEngine::PushEngine(Controller &c, Automation &a, Access &access, RelayClient &relay, relay::Random random)
    : c_(c), a_(a), access_(access), relay_(relay), random_(std::move(random)) {
  this->saved_.check = SAVED_CHECK;
  // The latest text of each alert (event 08), for the payload.
  this->c_.on_event([this](Event e, Result, uint16_t id, const char *text) {
    if (e != Event::ALERT || id >= 16 || text == nullptr)
      return;
    // Fault with the burner off (13): the title of the notification tells this. Thus the text is
    // only the reason or the fault: the part after the first ": " ("heater fault: ..."), else the part
    // in the brackets ("fan only stopped by itself (...)"). A long text stops at its last fit space.
    size_t n = std::strlen(text);
    if (id == 13) {
      const char *after = std::strstr(text, ": ");
      const char *open = std::strchr(text, '(');
      if (after != nullptr) {
        text = after + 2;
        n = std::strlen(text);
      } else if (open != nullptr && n > 0 && text[n - 1] == ')') {
        n = size_t(text + n - 1 - (open + 1));
        text = open + 1;
      }
    }
    if (n > push::TEXT_MAX) {
      n = push::TEXT_MAX;
      while (n > 0 && text[n] != ' ')
        n--;
      if (n == 0)
        n = push::TEXT_MAX;
    }
    std::memcpy(this->texts_[id], text, n);
    this->texts_[id][n] = '\0';
  });
}

void PushEngine::load(const Saved &in) {
  if (in.check == SAVED_CHECK)
    this->saved_ = in;
}

void PushEngine::save_() {
  if (this->save_cb_)
    this->save_cb_(this->saved_);
}

PushPrefs PushEngine::prefs_(int slot) const {
  PushPrefs p;
  const WifiKey *k = this->access_.app_key(size_t(slot));
  const Saved::Slot &s = this->saved_.slots[slot];
  // Preferences belong to the key of their phone: a new key starts from the defaults.
  if (k != nullptr && s.used && std::memcmp(s.key_id, k->id, KEY_ID_SIZE) == 0) {
    p.alerts = s.alerts;
    p.events = s.events;
    p.flags = s.flags;
  }
  return p;
}

bool PushEngine::prefs_get(int slot, PushPrefs &out) const {
  if (slot < 0 || slot >= int(relay::SLOTS) || this->access_.app_key(size_t(slot)) == nullptr)
    return false;
  out = this->prefs_(slot);  // as stored
  return true;
}

Outcome PushEngine::prefs_set(int slot, const PushPrefs &p) {
  const WifiKey *k = slot >= 0 && slot < int(relay::SLOTS) ? this->access_.app_key(size_t(slot)) : nullptr;
  if (k == nullptr)
    return Outcome::refuse(Result::KEY_UNKNOWN, "this phone has no Wi-Fi key yet: ask for one first");
  if (p.flags & ~push::FLAGS_KNOWN)
    return Outcome::refuse(Result::OUT_OF_RANGE, "flags bits 4-7 are 0");
  Saved::Slot &s = this->saved_.slots[slot];
  std::memcpy(s.key_id, k->id, KEY_ID_SIZE);
  s.alerts = p.alerts;
  s.events = p.events;
  s.flags = p.flags;
  s.used = 1;
  this->save_();
  return Outcome::ok();
}

// ---------------------------------------------------------------- what to push

void PushEngine::add_(const Item &it, uint32_t now) {
  uint8_t cls = it.what == 1 && it.code == push::EV_SUPPORT_CONNECTED ? push::SUPPORT_CLASS : 0;
  if (it.what == 0) {
    cls = push::alert_class(it.code);
    // Hold-off against flapping (never for the CO alarm or a CO sensor fault).
    if (it.code != 10 && it.code != 11 && this->pushed_once_[it.code]) {
      const uint32_t hold = it.code == 4 ? HOLD_BIT4_MS : HOLD_MS;
      if (uint32_t(now - this->last_push_ms_[it.code]) < hold)
        return;
    }
  }
  if (this->pending_.empty())
    this->window_start_ms_ = now;
  this->pending_.push_back({it, cls});
}

void PushEngine::read_log_(uint32_t now) {
  const EventLog &log = this->a_.log();
  if (log.newest() <= this->last_seq_)
    return;
  LogRecord recs[8];
  size_t n = log.read(this->last_seq_ + 1, recs, 8);
  for (size_t i = 0; i < n; i++) {
    const LogRecord &r = recs[i];
    this->last_seq_ = r.seq;
    Item it{1, 0, r.source, r.seq, r.utc};
    const Source src = Source(r.source);
    switch (LogKind(r.kind)) {
      case LogKind::ALERT:
        if (r.a >= 16)
          continue;
        it.what = 0;
        it.code = uint8_t(r.a);
        it.source = 0;
        break;
      case LogKind::RUN_STARTED:
        it.code = src == Source::FROST   ? push::EV_FROST_STARTED
                  : src == Source::TIMER ? push::EV_TIMER_STARTED
                                         : push::EV_STARTED_BY_OTHER;
        break;
      case LogKind::STOP_ASKED:
        if (src == Source::NONE || r.a != uint16_t(Mode::HEAT))
          continue;  // the board's own stop (an alert gives the reason), or no run (fan only, priming)
        it.code = src == Source::FROST   ? push::EV_FROST_ENDED
                  : src == Source::TIMER ? push::EV_TIMER_ENDED
                                         : push::EV_STOPPED_BY_OTHER;
        break;
      case LogKind::BOARD_STARTED:
        it.code = push::EV_BOARD_RESTARTED;
        break;
      case LogKind::SUPPORT:
        if (r.a != uint16_t(SupportLog::OPENED))
          continue;
        it.code = push::EV_SUPPORT_CONNECTED;
        break;
      default:
        continue;
    }
    this->add_(it, now);
  }
}

bool PushEngine::wants_(int slot, const std::vector<Pending> &items) const {
  const PushPrefs p = this->prefs_(slot);
  for (const Pending &pi : items) {
    const Item &it = pi.item;
    if (it.what == 0) {
      if ((p.flags & push::FLAG_ON) && (p.alerts & (1u << it.code)))
        return true;  // the CO alarm too: a phone can switch it off (the alarm still stops the heater)
    } else if ((p.flags & push::FLAG_ON) &&
               ((p.events & (1u << it.code)) || it.code == push::EV_SUPPORT_CONNECTED)) {
      return true;
    }
  }
  return false;
}

size_t PushEngine::encode_payload(const Item &lead, uint8_t flags, const Status &s, const char *text, uint8_t *out,
                                  size_t cap) {
  const size_t tl = text != nullptr ? std::min(std::strlen(text), push::TEXT_MAX) : 0;
  if (cap < push::PAYLOAD_FIXED + tl)
    return 0;
  put_u32(out + 0, lead.seq);
  put_u32(out + 4, lead.utc);
  out[8] = lead.what == 0                               ? push::alert_class(lead.code)
           : lead.code == push::EV_SUPPORT_CONNECTED ? push::SUPPORT_CLASS
                                                     : 0;
  out[9] = lead.what;
  out[10] = lead.code;
  out[11] = lead.source;
  put_u16(out + 12, s.alerts);
  out[14] = flags;
  out[15] = s.fuel_left;
  put_fixed_u16(out + 16, s.supply_v, 100.0f);
  put_fixed_i16(out + 18, s.room_c, 10.0f);
  put_fixed_i16(out + 20, s.target_c, 10.0f);
  put_u32(out + 22, s.run_end_utc);
  out[26] = uint8_t(tl);
  std::memcpy(out + 27, text, tl);
  return push::PAYLOAD_FIXED + tl;
}

size_t PushEngine::seal_blob(const uint8_t key[relay::PUSH_KEY_SIZE], const uint8_t nonce[push::NONCE_SIZE],
                             const uint8_t board_id[relay::ID_SIZE], uint8_t cls, const uint8_t *payload, size_t len,
                             uint8_t *out, size_t cap) {
  const size_t total = push::NONCE_SIZE + len + push::TAG_SIZE;
  if (cap < total)
    return 0;
  uint8_t ad[relay::ID_SIZE + 1];
  std::memcpy(ad, board_id, relay::ID_SIZE);
  ad[relay::ID_SIZE] = cls;
  std::memcpy(out, nonce, push::NONCE_SIZE);
  // crypto::gcm_seal takes a 16-byte key: P is 16 bytes.
  if (!crypto::gcm_seal(key, nonce, ad, sizeof(ad), payload, len, out + push::NONCE_SIZE))
    return 0;
  return total;
}

bool PushEngine::send_(const std::vector<Pending> &items, uint8_t flags, uint32_t now) {
  if (items.empty())
    return true;
  // The lead: the most urgent, the first of equals.
  size_t lead = 0;
  for (size_t i = 1; i < items.size(); i++)
    if (items[i].cls > items[lead].cls)
      lead = i;
  const Item &li = items[lead].item;
  const uint8_t cls = items[lead].cls;
  uint8_t payload[push::PAYLOAD_FIXED + push::TEXT_MAX];
  const char *text = li.what == 0 ? this->texts_[li.code] : nullptr;
  const size_t plen = encode_payload(li, flags, this->c_.status(), text, payload, sizeof(payload));
  if (plen == 0)
    return false;

  std::vector<uint8_t> m = {0, relay::op::PUSH, cls, 0};
  uint8_t n = 0;
  for (int slot = 0; slot < int(relay::SLOTS); slot++) {
    const WifiKey *k = this->access_.app_key(size_t(slot));
    if (k == nullptr || !this->wants_(slot, items))
      continue;
    uint8_t key[relay::PUSH_KEY_SIZE];
    uint8_t nonce[push::NONCE_SIZE];
    uint8_t blob[push::NONCE_SIZE + sizeof(payload) + push::TAG_SIZE];
    this->random_(nonce, sizeof(nonce));
    size_t bl = 0;
    if (relay::push_key(k->secret, KEY_SECRET_SIZE, key))
      bl = seal_blob(key, nonce, this->relay_.identity().id(), cls, payload, plen, blob, sizeof(blob));
    crypto::wipe(key, sizeof(key));
    if (bl == 0 || bl > 255)
      continue;
    m.push_back(uint8_t(slot));
    m.push_back(uint8_t(bl));
    m.insert(m.end(), blob, blob + bl);
    n++;
  }
  // Delivered, for the board: hold-off and CO timing count from this time.
  for (const Pending &pi : items) {
    if (pi.item.what != 0)
      continue;
    this->pushed_once_[pi.item.code] = true;
    this->last_push_ms_[pi.item.code] = now;
  }
  if (n == 0)
    return true;  // no phone wants it: nothing to send
  m[3] = n;
  if (!this->relay_.send_control(m.data(), m.size()))
    return false;
  this->sent_++;
  return true;
}

void PushEngine::loop(uint32_t now) {
  if (!this->begun_) {
    this->begun_ = true;
    this->last_seq_ = this->a_.log().newest();
  }
  this->read_log_(now);

  // The relay is ready when it took the sign-in (READY). Before that, a refused AUTH closes the
  // socket at once, and loses what was sent.
  const bool ready = this->relay_.accepted();

  this->live_loop_(now, ready);
  this->live_keep_save_();

  // A coalescing window closed: send, or hold the alerts until the relay is available again.
  if (!this->pending_.empty() && uint32_t(now - this->window_start_ms_) >= COALESCE_MS) {
    std::vector<Pending> items;
    items.swap(this->pending_);
    for (const Pending &pi : items) {
      if (pi.item.what == 0 && pi.item.code == push::CO_BIT && !this->co_active_) {
        this->co_active_ = true;
        this->co_first_ms_ = now;
        this->co_repeats_ = 0;
        this->co_item_ = pi.item;
        this->app_seen_ = false;
      }
    }
    if (!(ready && this->send_(items, 0, now))) {
      for (const Pending &pi : items) {
        if (pi.item.what != 0)
          continue;  // events are not kept
        auto it = std::find_if(this->held_.begin(), this->held_.end(),
                               [&](const Pending &h) { return h.item.code == pi.item.code; });
        if (it != this->held_.end())
          *it = pi;
        else
          this->held_.push_back(pi);
      }
    }
  }

  // Held alerts that are still on, when the relay is available again: flagged delayed, with their own time.
  if (ready && !this->held_.empty()) {
    std::vector<Pending> still;
    for (const Pending &h : this->held_)
      if (this->c_.status().alerts & (1u << h.item.code))
        still.push_back(h);
    if (still.empty() || this->send_(still, 0x01, now))
      this->held_.clear();
  }

  // The CO alarm again after 5 and 10 minutes while it continues, unless an app signed in during that time.
  if (this->co_active_) {
    if (!(this->c_.status().alerts & (1u << push::CO_BIT)) || this->app_seen_) {
      this->co_active_ = false;
    } else if (this->co_repeats_ < CO_REPEATS &&
               uint32_t(now - this->co_first_ms_) >= uint32_t(this->co_repeats_ + 1) * CO_REPEAT_MS) {
      if (ready) {
        std::vector<Pending> again = {{this->co_item_, 3}};
        this->co_repeats_++;
        this->send_(again, uint8_t(this->co_repeats_ << 1), now);
      }
    }
  }
}

// ---------------------------------------------------------------- the live card

size_t PushEngine::encode_live_record(uint32_t utc, const LiveContent &c, uint32_t run_id, uint32_t seq,
                                      uint8_t out[push::LIVE_RECORD_SIZE]) {
  put_u32(out + 0, utc);
  out[4] = c.state;
  out[5] = c.kind;
  out[6] = c.source;
  out[7] = c.fault;
  put_u16(out + 8, c.alerts);
  put_u16(out + 10, uint16_t(c.room_c10));
  put_u16(out + 12, uint16_t(c.target_c10));
  out[14] = c.power;
  put_u32(out + 15, c.run_end_utc);
  put_u32(out + 19, 0);  // always 0: the board has no carbon burn-off run
  put_u32(out + 23, c.started_utc);
  out[27] = c.fuel_left;
  out[28] = c.asked;
  put_u32(out + 29, run_id);
  put_u32(out + 33, seq);
  return push::LIVE_RECORD_SIZE;
}

bool PushEngine::sign_live_record(const relay::Identity &id, const relay::Random &random,
                                  uint8_t rec[push::LIVE_SIGNED_SIZE]) {
  static const char TAG_TEXT[] = "fk1 live";
  uint8_t msg[sizeof(TAG_TEXT) - 1 + relay::ID_SIZE + push::LIVE_RECORD_SIZE];
  std::memcpy(msg, TAG_TEXT, sizeof(TAG_TEXT) - 1);
  std::memcpy(msg + sizeof(TAG_TEXT) - 1, id.id(), relay::ID_SIZE);
  std::memcpy(msg + sizeof(TAG_TEXT) - 1 + relay::ID_SIZE, rec, push::LIVE_RECORD_SIZE);
  return id.sign(msg, sizeof(msg), random, rec + push::LIVE_RECORD_SIZE);
}

size_t PushEngine::encode_live_header(uint8_t event, uint8_t flags, uint32_t run_id, uint8_t slots,
                                      uint8_t out[LIVE_HEADER_SIZE]) {
  out[0] = 0;
  out[1] = relay::op::LIVE;
  out[2] = event;
  out[3] = flags;
  put_u32(out + 4, run_id);
  out[8] = slots;
  return LIVE_HEADER_SIZE;
}

namespace {
int16_t c10(float v) {
  if (!std::isfinite(v))
    return INT16_MIN;
  const long x = std::lround(v * 10.0f);
  return int16_t(x < -32767 ? -32767 : (x > 32767 ? 32767 : x));
}
bool card_state(HeaterState s) {
  return s == HeaterState::STARTING || s == HeaterState::HEATING || s == HeaterState::FAN_ONLY;
}
}  // namespace

PushEngine::LiveContent PushEngine::live_content_(uint32_t now, const Status &s) {
  LiveContent c;
  const uint32_t utc = this->a_.utc(now);
  c.state = uint8_t(s.state);
  // A card follows a heat run: a stop or a switch to fan only (which ends the run) keeps its kind.
  if (s.mode == Mode::HEAT)
    c.kind = s.heat_mode == HeatMode::TEMPERATURE ? 0 : 1;
  else
    c.kind = this->live_last_.kind;
  c.source = uint8_t(s.heat_source != Source::NONE ? s.heat_source : s.ending_source);
  if (c.source == 0)
    c.source = this->live_last_.source;  // off: the source that started it
  c.fault = uint8_t(s.fault);
  c.alerts = s.alerts;
  c.room_c10 = c10(s.room_c);
  c.target_c10 = c10(s.target_c);
  c.power = s.power;
  c.run_end_utc = s.run_end_utc;
  // Run start: fixed when known (a new calculation can move it by a second).
  c.started_utc = this->live_last_.started_utc != 0 ? this->live_last_.started_utc
                                                    : (utc != 0 && utc > s.run_s ? utc - s.run_s : 0);
  c.fuel_left = s.fuel_left;
  c.asked = uint8_t((s.mode == Mode::OFF ? push::LIVE_ASKED_OFF : 0) | (s.thermo_paused ? push::LIVE_ASKED_PAUSE : 0));
  return c;
}

bool PushEngine::live_wants_(int slot, uint8_t source, uint8_t starter) const {
  const PushPrefs p = this->prefs_(slot);
  if (!(p.flags & push::FLAG_LIVE))
    return false;
  if (slot == int(starter))
    return true;  // the phone that started the run
  const Source src = Source(source);
  return (p.flags & (is_automatic(src) ? push::FLAG_LIVE_BOARD : push::FLAG_LIVE_OTHERS)) != 0;
}

bool PushEngine::live_send_(uint8_t event, uint8_t flags, uint32_t run_id, const LiveContent &c, uint32_t now) {
  // One plain record for all phones that get it (the relay sends it to their cards without reading it).
  // The relay itself drops the slots without a card token.
  uint8_t slots = 0;
  const uint8_t starter = run_id == this->live_card_ ? this->live_starter_ : this->live_end_starter_;
  uint32_t &seq = run_id == this->live_card_ ? this->live_seq_ : this->live_end_seq_;
  for (int slot = 0; slot < int(relay::SLOTS); slot++)
    if (this->access_.app_key(size_t(slot)) != nullptr && this->live_wants_(slot, c.source, starter))
      slots |= uint8_t(1u << slot);
  if (slots != 0) {
    uint8_t m[LIVE_HEADER_SIZE + push::LIVE_SIGNED_SIZE];
    encode_live_header(event, flags, run_id, slots, m);
    // The seq counts only the LIVEs the relay took: a send that fails goes again with the same seq.
    encode_live_record(this->a_.utc(now), c, run_id, seq + 1, m + LIVE_HEADER_SIZE);
    // The time of one signature in the main loop, logged once for each run.
#ifdef USE_ESP32
    const int64_t sign_from = esp_timer_get_time();
#endif
    if (!sign_live_record(this->relay_.identity(), this->random_, m + LIVE_HEADER_SIZE))
      return false;
#ifdef USE_ESP32
    if (run_id != this->live_timed_run_)
      ESP_LOGI(TAG, "Live card: one signature took %u us", unsigned(esp_timer_get_time() - sign_from));
#endif
    this->live_timed_run_ = run_id;
    if (!this->relay_.send_control(m, sizeof(m)))
      return false;
    seq++;
    this->live_sent_++;
  }
  this->live_sent_ms_ = now == 0 ? 1 : now;
  if (run_id == this->live_card_) {  // not the unsent end of an earlier card
    this->live_last_ = c;
    this->live_dirty_ = this->live_important_ = this->live_prompt_ = false;
  }
  return true;
}

namespace {
const uint32_t LIVE_KEEP_MAGIC = 0x4C4B4632;  // "LKF2" read as big-endian: change it with the layout of LiveKeep
uint32_t keep_check(const uint32_t *w, size_t n) {
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < n; i++)
    h = (h ^ w[i]) * 16777619u;
  return h;
}
}  // namespace

void PushEngine::keep_live(uint32_t *words) {
  this->live_keep_ = words;
  uint32_t w[LIVE_KEEP_WORDS];
  for (size_t i = 0; i < LIVE_KEEP_WORDS; i++)
    w[i] = words[i];
  std::memcpy(&this->live_kept_, w, sizeof(LiveKeep));
  const size_t check_at = offsetof(LiveKeep, check) / 4;
  this->live_restoring_ = this->live_kept_.magic == LIVE_KEEP_MAGIC && this->live_kept_.card != 0 &&
                          this->live_kept_.check == keep_check(w, check_at);
  this->live_restore_from_ = 0;
}

void PushEngine::live_keep_save_() {
  if (this->live_keep_ == nullptr || this->live_restoring_)
    return;
  LiveKeep k{};
  k.magic = LIVE_KEEP_MAGIC;
  if (this->live_end_owed_) {  // an unsent end first: a running card after it starts again
    k.card = this->live_end_run_;
    k.seq = this->live_end_seq_;
    k.starter = this->live_end_starter_;
    k.ended = 1;
    k.end_flags = this->live_end_flags_;
    k.last = this->live_end_;
  } else if (this->live_card_ != 0 && this->live_started_) {
    k.card = this->live_card_;
    k.seq = this->live_seq_;
    k.starter = this->live_starter_;
    k.last = this->live_last_;
  }
  uint32_t w[LIVE_KEEP_WORDS] = {};
  std::memcpy(w, &k, sizeof(LiveKeep));
  const size_t check_at = offsetof(LiveKeep, check) / 4;
  w[check_at] = keep_check(w, check_at);
  for (size_t i = 0; i < LIVE_KEEP_WORDS; i++)
    if (this->live_keep_[i] != w[i])
      this->live_keep_[i] = w[i];
}

void PushEngine::live_loop_(uint32_t now, bool ready) {
  const Status &s = this->c_.status();
  const bool reconnected = ready && !this->live_was_ready_;
  this->live_was_ready_ = ready;

  // The card from before a restart, after the heater answers: continue if it still runs, else its end.
  if (this->live_restoring_) {
    if (this->live_restore_from_ == 0)
      this->live_restore_from_ = now == 0 ? 1 : now;
    if (!s.answering && uint32_t(now - this->live_restore_from_) < LIVE_RESTORE_WAIT_MS)
      return;
    this->live_restoring_ = false;
    const LiveKeep &k = this->live_kept_;
    const bool running = s.answering && s.state != HeaterState::OFF && s.state != HeaterState::UNKNOWN &&
                         s.state != HeaterState::UPDATING;
    if (k.ended) {
      this->live_end_owed_ = true;
      this->live_end_run_ = k.card;
      this->live_end_seq_ = k.seq;
      this->live_end_starter_ = k.starter;
      this->live_end_ = k.last;
      this->live_end_flags_ = k.end_flags;
    } else if (running) {
      this->live_card_ = k.card;
      this->live_seq_ = k.seq;
      this->live_run_ = s.run_id;
      this->live_adopted_ = s.run_id == 0;  // the run started before the restart: no id
      this->live_starter_ = k.starter;
      this->live_started_ = true;
      this->live_last_ = k.last;
      this->live_dirty_ = this->live_important_ = this->live_prompt_ = true;
    } else {
      this->live_last_ = k.last;  // the source that started it, and the time
      LiveContent c = this->live_content_(now, s);
      if (!s.answering)
        c.state = uint8_t(HeaterState::OFF);  // ended with the restart; the heater does not answer
      const bool bad = s.fault != Fault::NONE || (s.alerts & push::LIVE_FAULT_ALERTS);
      this->live_end_owed_ = true;
      this->live_end_run_ = k.card;
      this->live_end_seq_ = k.seq;
      this->live_end_starter_ = k.starter;
      this->live_end_ = c;
      this->live_end_flags_ = uint8_t(push::LIVE_IMPORTANT | (bad ? push::LIVE_FAULT_END : 0));
      this->live_last_ = LiveContent{};
    }
  }

  // An unsent end from a time when the relay was down (or from before a restart): before a new card.
  if (this->live_end_owed_ && ready) {
    if (this->live_send_(push::LIVE_END, this->live_end_flags_, this->live_end_run_, this->live_end_, now))
      this->live_end_owed_ = false;
  }

  // The heater off ends the run only when nothing is asked of it. A thermostat pause keeps the card
  // (heat asked, asked bit 1). The short time before the heater leaves off after a new start also
  // keeps it. A run adopted after a restart has no pause (the controller did not start it).
  const bool off = s.state == HeaterState::OFF;
  const bool over = this->live_adopted_ ? (off || s.run_id != 0)
                                        : (s.run_id != this->live_run_ || (off && s.mode == Mode::OFF));
  if (this->live_card_ != 0 && over) {
    // The run is complete: the end of the card, with its final content.
    const LiveContent c = this->live_content_(now, s);
    const bool bad = s.fault != Fault::NONE || (s.alerts & push::LIVE_FAULT_ALERTS);
    const uint8_t flags = uint8_t(push::LIVE_IMPORTANT | (bad ? push::LIVE_FAULT_END : 0));
    if (this->live_started_ && !(ready && this->live_send_(push::LIVE_END, flags, this->live_card_, c, now))) {
      this->live_end_owed_ = true;
      this->live_end_run_ = this->live_card_;
      this->live_end_seq_ = this->live_seq_;
      this->live_end_starter_ = this->live_starter_;
      this->live_end_ = c;
      this->live_end_flags_ = flags;
    }
    this->live_card_ = 0;
    this->live_seq_ = 0;
    this->live_run_ = 0;
    this->live_adopted_ = false;
    this->live_started_ = false;
    this->live_last_ = LiveContent{};
  }

  if (this->live_card_ == 0) {
    // A card starts with a heat run (State's run id), when the heater is starting or heating.
    if (s.run_id == 0 || !card_state(s.state))
      return;
    this->live_card_ = this->live_run_ = s.run_id;
    this->live_seq_ = 0;
    this->live_starter_ = s.starter_slot;
    this->live_started_ = false;
    this->live_last_ = LiveContent{};
    this->live_last_ = this->live_content_(now, s);
    this->live_dirty_ = this->live_important_ = true;
  } else {
    const LiveContent c = this->live_content_(now, s);
    const LiveContent &l = this->live_last_;
    const bool room_moved = (c.room_c10 == INT16_MIN) != (l.room_c10 == INT16_MIN) ||
                            (c.room_c10 != INT16_MIN && std::abs(int(c.room_c10) - int(l.room_c10)) >= LIVE_ROOM_C10);
    if (c.state != l.state || c.asked != l.asked || (c.alerts & ~l.alerts) || (c.fault != l.fault && c.fault != 0) || reconnected)
      this->live_important_ = true;  // a reconnect: possibly the relay lost the card
    // A request of the user shows soon, without the priority of a push.
    if (this->live_important_ || c.kind != l.kind || c.target_c10 != l.target_c10 || c.power != l.power ||
        c.run_end_utc != l.run_end_utc)
      this->live_prompt_ = true;
    if (this->live_prompt_ || c.source != l.source || c.fault != l.fault || c.alerts != l.alerts || room_moved)
      this->live_dirty_ = true;
  }

  if (!ready)
    return;
  const uint32_t gap = uint32_t(now - this->live_sent_ms_);
  const bool prompt = !this->live_started_ || this->live_prompt_;
  const bool may = this->live_sent_ms_ == 0 || gap >= (prompt ? LIVE_PROMPT_GAP_MS : LIVE_GAP_MS);
  const LiveContent c = this->live_content_(now, s);
  if (!this->live_started_) {
    if (may && !this->live_end_owed_ && this->live_send_(push::LIVE_START, push::LIVE_IMPORTANT, this->live_card_, c, now))
      this->live_started_ = true;
  } else if (may && (this->live_dirty_ || gap >= LIVE_HEARTBEAT_MS)) {
    this->live_send_(push::LIVE_UPDATE, this->live_important_ ? push::LIVE_IMPORTANT : 0, this->live_card_, c, now);
  }
}

}  // namespace flamekeeper
}  // namespace esphome
