// The apps over Wi-Fi (PROTOCOL.md): one WebSocket on ESP-IDF's HTTP server. While "Web page and
// API" is on in the app, also the board's own page and the HTTP API (flamekeeper/http_api.*).
// This component only moves frames. The sign-in and the encryption are in flamekeeper/wifi_session.*.
// The records and commands are in flamekeeper/ble_protocol.*. The board settings are in the hub's
// BoardServices. The Bluetooth service uses the same code.
//
// The HTTP server runs its own task. It only queues what comes in. Everything else (the sessions,
// the controller, the answers) runs in ESPHome's main loop, like every entity change.
#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "esphome/components/flamekeeper/ble_protocol.h"
#include "esphome/components/flamekeeper/flamekeeper.h"
#include "esphome/components/flamekeeper/http_api.h"
#include "esphome/components/flamekeeper/wifi_session.h"
#include "esphome/core/component.h"

#include "relay_socket.h"

namespace esphome {
namespace flamekeeper_net {

namespace fk = ::esphome::flamekeeper;

class FlamekeeperNet : public Component {
 public:
  void set_hub(fk::FlamekeeperHub *hub) { this->hub_ = hub; }
  void set_port(uint16_t port) { this->port_ = port; }
  void set_limits(uint8_t max_sessions, uint8_t http_sockets) {
    this->max_sessions_ = max_sessions;
    this->http_sockets_ = http_sockets;
  }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

 protected:
  // What the server task gives to the main loop.
  struct Inbox {
    enum Kind : uint8_t { OPEN, FRAME, CLOSED } kind;
    int fd;
    std::vector<uint8_t> data;
  };
  // A local WebSocket (fd >= 0) or a phone on a relay channel (fd = -channel).
  struct Client {
    int fd;
    int8_t slot{-1};  // relay: the phone key slot the relay matched
    bool support{false};  // relay: the slot holds the support key
    uint32_t since_ms;
    std::unique_ptr<fk::WifiSession> session;
    uint8_t last_state[fk::ble::STATE_SIZE]{};
    uint8_t last_telemetry[fk::ble::TELEMETRY_SIZE]{};
    uint8_t last_info[fk::ble::INFO_MAX]{};
    size_t last_info_len{0};
    uint32_t state_ms{0}, telemetry_ms{0}, info_ms{0}, ping_ms{0};
    bool closing{false};
  };
  // POST /update: a task of its own reads the body, so the server continues with the other
  // connections. It gives each part to the main loop, which writes it to flash.
  struct Upload {
    enum Step : uint8_t { BEGIN, DATA, STALLED } step;
    fk::HttpApi::Request request;
    fk::HttpApi::Reply reply;
    httpd_req_t *http{nullptr};
    size_t len{0};
    uint8_t buf[4096];  // one flash sector
  };

  bool start_server_();
  void handle_(Inbox &in, uint32_t now);
  void update_(Client &c, uint32_t now);
  Client *client_(int fd);
  void send_(int fd, const uint8_t *data, size_t len, httpd_ws_type_t type = HTTPD_WS_TYPE_BINARY);
  void send_sealed_(Client &c, uint8_t type, const uint8_t *record, size_t len);
  void close_(Client &c, const char *why, uint16_t relay_code = fk::relay::CLOSE_PROTOCOL);
  void relay_loop_(uint32_t now, bool online);
  void sweep_relay_();
  void relay_open_(uint8_t channel, uint8_t slot, uint32_t now);
  void send_info_(Client &c, const uint8_t *rec, size_t len);
  void drop_(int fd);
  void broadcast_(const uint8_t *record, size_t len);
  void push_(Inbox &&in);

  static esp_err_t page_handler_(httpd_req_t *req);
  static esp_err_t api_handler_(httpd_req_t *req);
  static bool api_origin_ok_(httpd_req_t *req);
  static esp_err_t api_send_(httpd_req_t *req, int status, const std::string &body);
  void api_loop_();
  static esp_err_t upload_start_(httpd_req_t *req, fk::HttpApi::Request &&r);
  static void upload_task_(void *arg);
  static void upload_run_(Upload &u);
  static void upload_step_(Upload &u, Upload::Step step);  // to the main loop, and waits for its answer
  void upload_loop_();
  static esp_err_t ws_handler_(httpd_req_t *req);
  static esp_err_t ws_pre_handshake_(httpd_req_t *req);
  static esp_err_t ws_post_handshake_(httpd_req_t *req);
  static void close_fn_(httpd_handle_t hd, int fd);
  static bool host_match_(const char *host);
  static bool host_ok_(httpd_req_t *req);
  static bool origin_ok_(httpd_req_t *req);

  fk::FlamekeeperHub *hub_{nullptr};
  uint16_t port_{80};
  uint8_t max_sessions_{4};  // local WebSockets at once
  uint8_t http_sockets_{8};  // the HTTP server's connections: the WebSockets and the page's files
  httpd_handle_t server_{nullptr};
  bool mdns_added_{false};
  bool relay_released_{false};  // the boot hold is over (relay_loop_)
  SemaphoreHandle_t lock_{nullptr};
  // The Host header values that the board answers (its mDNS name, its address). The main loop
  // keeps them.
  char host_name_[72]{};
  char host_ip_[16]{};
  std::deque<Inbox> inbox_;
  std::deque<Inbox> deferred_;  // loop side only: sign-in steps that wait for the next pass
  std::vector<Client> clients_;
  RelaySocket relay_sock_;
  std::deque<Inbox> relay_inbox_;  // frames from relay channels; the loop handles them like the server's
  // The loop's work queues, kept between passes: a std::deque allocates a block when it is made.
  std::deque<Inbox> work_;
  std::deque<RelaySocket::Event> relay_events_;
  uint32_t loop_ms_{0};            // the clock of the current loop pass
  // The HTTP API: the server task gives one request at a time to the main loop and waits for its
  // answer (under lock_, then api_done_). api_on_ is a copy of the switch for the page handler.
  bool api_on_{false};
  bool api_pending_{false};
  uint32_t api_id_{0};
  uint32_t api_answered_{0};
  fk::HttpApi::Request api_req_;
  fk::HttpApi::Reply api_reply_;
  SemaphoreHandle_t api_done_{nullptr};
  bool upload_busy_{false};           // one upload at a time (under lock_)
  Upload *upload_pending_{nullptr};   // the part that waits for the main loop (under lock_)
  SemaphoreHandle_t upload_done_{nullptr};
};

}  // namespace flamekeeper_net
}  // namespace esphome

#endif  // USE_ESP32
