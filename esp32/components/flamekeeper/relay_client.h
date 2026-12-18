// The board side of the internet relay connection (PROTOCOL.md), without the socket: when to
// connect and back off, the sign-in (CHALLENGE -> AUTH), the roster, and the app channels
// (OPEN / CLOSE / frames). It gives the channels to the part that runs the sessions. The ESPHome
// glue owns the TLS WebSocket and calls connected() / message() / closed(). This class asks the
// glue to connect, disconnect and send.
//
// Plain C++. Host tests are in tests/test_relay.cpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>

#include "access.h"
#include "relay.h"

namespace esphome {
namespace flamekeeper {

const char *relay_state_name(RelayState s);

class RelayClient : public RelayControl {
 public:
  static const uint32_t AUTH_TIMEOUT_MS = 10000;   // the relay's CHALLENGE, the board's AUTH, the relay's READY
  static const uint32_t BACKOFF_FIRST_MS = 2000;
  static const uint32_t BACKOFF_MAX_MS = 300000;
  static const uint32_t BACKOFF_RESET_MS = 600000;  // connected for this time: start again at 2 s
  static const uint32_t REPLACED_WAIT_MS = 60000;   // close 4001: another board took this id
  static const uint16_t CLOSE_RELAY_OFF = 4007;     // the relay's close of each phone after LEAVE

  // The functions of the socket side.
  struct Io {
    std::function<void(const char *host, const char *path)> connect;  // wss://host + path, subprotocol
    std::function<void()> disconnect;
    std::function<bool(const uint8_t *, size_t)> send;  // one binary message; false if not sent
    std::function<void()> close_after_send;  // sends what is queued, then closes (1000)
  };
  // The functions of the session side.
  struct Channels {
    std::function<void(uint8_t channel, int slot)> open;  // a phone on a channel, its key slot
    std::function<void(uint8_t channel, uint16_t code)> close;
    std::function<void(uint8_t channel, const uint8_t *frame, size_t len)> frame;
  };

  RelayClient(Access &access, relay::Random random) : access_(access), random_(std::move(random)) {}
  void set_io(Io io) { this->io_ = std::move(io); }
  void set_channels(Channels ch) { this->ch_ = std::move(ch); }

  // Settings (the glue keeps them in flash). The host "" means the default host.
  void configure(bool on, const char *host, const uint8_t *private_key);
  bool on() const { return this->on_; }
  const char *host() const { return this->host_[0] != 0 ? this->host_ : relay::DEFAULT_HOST; }
  const char *custom_host() const { return this->host_; }
  const relay::Identity &identity() const { return this->id_; }
  // RELAY_SET: makes the key pair at the first "on". False: the key pair generation failed.
  bool set(bool on, const uint8_t *host, size_t host_len);
  // A factory reset: off until the restart, with LEAVE if signed in. The settings are not saved.
  void leave();
  // The settings changed (on, host, a new key pair): the glue saves them.
  void on_settings(std::function<void()> &&cb) { this->settings_cb_ = std::move(cb); }

  // From the glue.
  void loop(uint32_t now, bool wifi_up);
  void connected(uint32_t now);
  void message(const uint8_t *data, size_t len, uint32_t now);
  void closed(uint16_t code, uint32_t now);  // 0: the connection failed or dropped without a code
  // The board ends a session on a channel.
  void close_channel(uint8_t channel, uint16_t code);
  // A frame for a phone on a channel.
  bool send_frame(uint8_t channel, const uint8_t *frame, size_t len);
  // The push to the relay (built by the push engine), channel 0.
  bool send_control(const uint8_t *msg, size_t len);

  // RelayControl (RELAY_STATUS, RELAY_SET).
  void relay_status(RelayStatus &out, uint32_t now) const override;
  Outcome relay_set(bool on, const uint8_t *host, size_t n) override;

  // RELAY_STATUS and the Home Assistant sensor.
  RelayState state() const { return this->state_; }
  bool authed() const { return this->authed_; }
  // READY came: the relay took the sign-in. Then the board can send the messages that it must not
  // lose (held pushes, a pending card end).
  bool accepted() const { return this->accepted_; }
  uint32_t seconds_since_connected(uint32_t now) const;
  uint8_t open_channels() const;

 protected:
  void fail_(uint32_t now, uint32_t wait_ms);
  // Ends the link: LEAVE first when leave is true and the board is signed in (READY came).
  void drop_link_(bool leave);
  void send_roster_();
  bool roster_changed_() const;
  void close_all_channels_(uint16_t code);

  Access &access_;
  relay::Random random_;
  Io io_;
  Channels ch_;
  std::function<void()> settings_cb_;
  relay::Identity id_;
  bool on_{false};
  char host_[relay::HOST_MAX + 1]{};

  RelayState state_{RelayState::OFF};
  bool linked_{false};     // the socket is up (between connected() and closed())
  bool authed_{false};     // AUTH is sent and the relay did not close
  bool trying_{false};     // connect() called, waits for connected() or closed()
  bool no_answer_{false};  // the last try got no connection (state 4 during the next tries)
  uint32_t linked_ms_{0};
  bool accepted_{false};   // READY came after AUTH
  bool ever_connected_{false};
  uint32_t last_connected_ms_{0};
  uint32_t next_try_ms_{0};
  uint32_t backoff_ms_{BACKOFF_FIRST_MS};
  uint8_t sent_roster_[relay::SLOTS][KEY_ID_SIZE]{};  // the key ids in the last ROSTER
  bool roster_sent_{false};
  int8_t channel_slot_[relay::CHANNELS + 1]{-1, -1, -1, -1};
};

}  // namespace flamekeeper
}  // namespace esphome
