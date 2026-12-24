// The HTTP API and the switch of the board's page (PROTOCOL.md, "HTTP API and the board's page"):
// one token, and the requests. The single table (http_api_table.h) sets the checks and the routes.
// Each write becomes the same command that an app sends, through the command handler. Thus it gets
// the same checks.
//
// Plain C++, no ESPHome or ESP-IDF headers. The host tests are in tests/test_http_api.cpp. The
// board glue (flamekeeper_net) receives the HTTP request and checks Host and Origin. When dirty()
// is set, it saves the output of serialize().
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

#include "board.h"
#include "controller.h"
#include "http_api_table.h"

namespace esphome {
namespace flamekeeper {

class HttpApi {
 public:
  static const size_t SECRET_SIZE = 16;
  static const size_t TEXT_SIZE = 22;               // base64url of 16 bytes, no padding
  static const uint8_t WRONG_PER_SECOND = 5;         // wrong tokens, board-wide
  static const size_t SERIALIZED_SIZE = 1 + SECRET_SIZE;

  using Random = std::function<void(uint8_t *, size_t)>;
  // Runs one command record (request id, opcode, arguments) as an app's command from this API.
  // Writes the result record (request id, opcode, result, text) to out and returns its length.
  using Command = std::function<size_t(const uint8_t *in, size_t len, uint8_t *out, size_t cap)>;
  // The board's clock, UTC Unix seconds (0 while the board does not know the time).
  using Clock = std::function<uint32_t()>;

  HttpApi(Controller &controller, Random random, Command command, Clock clock)
      : controller_(controller), random_(std::move(random)), command_(std::move(command)), clock_(std::move(clock)) {
    controller.set_web_room(true);
  }

  // --- the switch and the token (from the apps: HTTP_API_* opcodes) ---
  bool on() const { return this->on_; }
  // Off deletes the token and requires a token again.
  void set_on(bool on);
  bool has_token() const { return this->has_token_; }
  // A new token that replaces the current token, as text: TEXT_SIZE characters and a terminating 0.
  void new_token(char out[TEXT_SIZE + 1]);
  void revoke_token();
  // With no token required, each client on the network can read and control the heater. Only the
  // Host and Origin checks and the JSON content type stop a page from another website.
  bool token_required() const { return !this->open_; }
  void set_token_required(bool required);
  // The flags in the HTTP_API_STATUS answer: bit 0 on, bit 1 a token exists, bit 2 no token is
  // required, bit 3 the board has HTTP_API_TOKEN_REQUIRED.
  uint8_t status_flags() const;

  // --- storage: the switch and the token ---
  void serialize(uint8_t out[SERIALIZED_SIZE]) const;
  bool deserialize(const uint8_t *in, size_t len);
  bool dirty() const { return this->dirty_; }
  void clean() { this->dirty_ = false; }
  void clear();  // factory reset: off, no token, a token required

  // --- a request (its path relative to the server root, a query string permitted) ---
  struct Request {
    webapi::Method method{webapi::Method::GET};
    std::string path;
    std::string body;
    std::string authorization;  // the Authorization header, "" if none
    std::string content_type;   // the Content-Type header, "" if none
    uint32_t now_ms{0};
  };
  struct Reply {
    int status{200};
    std::string body;  // JSON
  };
  // True for a path of the API (all paths under webapi::PREFIX).
  static bool is_api_path(const std::string &path);
  Reply handle(const Request &request);

  // --- POST /update: the board glue gives the body in parts, not in a Request ---
  static bool is_update(const Request &request);
  // The checks of the request, then of the update. 200: send the body with update_data().
  Reply update_begin(const Request &request, uint32_t size);
  // 200 for each part. The last part installs the image. After any other answer the update is gone.
  Reply update_data(const uint8_t *data, size_t len);
  Reply update_stalled();  // the body stopped: drops the update

  // The status answer alone (the tests and the example in the description also use it).
  std::string status_json() const;
  // The heater's name in use (the board keeps it; status shows it).
  void set_name(const char *name) { this->name_ = name; }
  // The build that runs, for status.
  void set_firmware(const uint8_t version[3], uint32_t build_utc);
  // Board firmware updates; nullptr: this build takes none.
  void set_updates(UpdateStream *updates) { this->updates_ = updates; }

 protected:
  Reply error_(int status, const char *name, const std::string &text, int result = -1) const;
  bool token_ok_(const std::string &authorization) const;
  // The checks before every endpoint: the switch, the path, the token, the content type. nullptr:
  // refused, with the answer in refusal.
  const webapi::Endpoint *admit_(const Request &request, Reply &refusal);
  Reply outcome_reply_(Result result, const std::string &text) const;
  bool pace_wrong_(uint32_t now_ms);  // a wrong token or code: false when over the rate limit
  Reply run_(const webapi::Endpoint &e, const std::string &body);
  Reply command_reply_(const uint8_t *cmd, size_t len, int *result_out = nullptr);

  Controller &controller_;
  Random random_;
  Command command_;
  Clock clock_;
  std::string name_;
  std::string firmware_;
  uint32_t build_utc_{0};
  UpdateStream *updates_{nullptr};
  bool on_{false};
  bool has_token_{false};
  bool open_{false};  // no token is required
  uint8_t token_[SECRET_SIZE]{};
  uint32_t wrong_second_{0};
  uint8_t wrong_count_{0};
  bool dirty_{false};
};

// The checks before a request reaches the API. They stop a page from another website, also when no
// token is required. name and ip are the board's own ("" when it has none); the port has no effect.
// The Host header is the board's name or address (against DNS rebinding).
bool host_is_board(std::string host, const char *name, const char *ip);
// The Origin header is the board's own page: http://<its name or address>.
bool origin_is_board(const std::string &origin, const char *name, const char *ip);

// base64url without padding: 16 bytes <-> 22 characters.
void base64url_encode16(const uint8_t in[16], char out[23]);
bool base64url_decode16(const char *in, size_t len, uint8_t out[16]);

}  // namespace flamekeeper
}  // namespace esphome
