// The HTTP API and the board's page switch (PROTOCOL.md, "HTTP API and the board's page"): one
// token, a one-time link code for the page, and the requests themselves, checked and routed from
// the one table (http_api_table.h). Every write becomes the same command an app sends, through
// the command handler, so it meets the same checks.
//
// Plain C++, no ESPHome or ESP-IDF headers. The host tests are in tests/test_http_api.cpp. The
// board glue (flamekeeper_net) receives the HTTP request and checks Host and Origin. When dirty()
// is set, it saves the output of serialize().
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

#include "controller.h"
#include "http_api_table.h"

namespace esphome {
namespace flamekeeper {

class HttpApi {
 public:
  static const size_t SECRET_SIZE = 16;
  static const size_t TEXT_SIZE = 22;               // base64url of 16 bytes, no padding
  static const uint32_t LINK_CODE_MS = 10 * 60 * 1000;  // a link code lasts 10 minutes, one use
  static const uint8_t WRONG_PER_SECOND = 5;         // wrong tokens or codes, board-wide
  static const size_t SERIALIZED_SIZE = 1 + SECRET_SIZE;

  using Random = std::function<void(uint8_t *, size_t)>;
  // Runs one command record (request id, opcode, arguments) as an app's command from this API.
  // Writes the result record (request id, opcode, result, text) to out and returns its length.
  using Command = std::function<size_t(const uint8_t *in, size_t len, uint8_t *out, size_t cap)>;
  // The board's clock, UTC Unix seconds (0 while the board does not know the time).
  using Clock = std::function<uint32_t()>;

  HttpApi(Controller &controller, Random random, Command command, Clock clock)
      : controller_(controller), random_(std::move(random)), command_(std::move(command)), clock_(std::move(clock)) {}

  // --- the switch and the token (from the apps: HTTP_API_* opcodes) ---
  bool on() const { return this->on_; }
  // Switching off deletes the token and any waiting link code.
  void set_on(bool on);
  bool has_token() const { return this->has_token_; }
  // A new token that replaces the current token, as text: TEXT_SIZE characters and a terminating 0.
  void new_token(char out[TEXT_SIZE + 1]);
  void revoke_token();
  // A new one-time link code (replacing any waiting one); false while off or without a token.
  bool new_link_code(uint32_t now_ms, char out[TEXT_SIZE + 1]);
  bool link_waiting(uint32_t now_ms) const;
  // The flags HTTP_API_STATUS answers: bit 0 on, bit 1 a token exists, bit 2 a link code waits.
  uint8_t status_flags(uint32_t now_ms) const;

  // --- persistence: the switch and the token (the link code is never stored) ---
  void serialize(uint8_t out[SERIALIZED_SIZE]) const;
  bool deserialize(const uint8_t *in, size_t len);
  bool dirty() const { return this->dirty_; }
  void clean() { this->dirty_ = false; }
  void clear();  // factory reset: off, no token

  // --- a request (its path relative to the server root, a query string permitted) ---
  struct Request {
    webapi::Method method{webapi::Method::GET};
    std::string path;
    std::string body;
    std::string authorization;  // the Authorization header, "" if none
    uint32_t now_ms{0};
  };
  struct Reply {
    int status{200};
    std::string body;  // JSON
  };
  // True for a path of the API (all paths under webapi::PREFIX).
  static bool is_api_path(const std::string &path);
  Reply handle(const Request &request);

  // The status answer alone (the tests and the example in the description also use it).
  std::string status_json() const;
  // The heater's name in use (the board keeps it; status shows it).
  void set_name(const char *name) { this->name_ = name; }

 protected:
  Reply error_(int status, const char *name, const std::string &text, int result = -1) const;
  bool token_ok_(const std::string &authorization) const;
  bool pace_wrong_(uint32_t now_ms);  // a wrong token or code: false when over the rate limit
  Reply run_(const webapi::Endpoint &e, const std::string &body);
  Reply command_reply_(const uint8_t *cmd, size_t len, int *result_out = nullptr);

  Controller &controller_;
  Random random_;
  Command command_;
  Clock clock_;
  std::string name_;
  bool on_{false};
  bool has_token_{false};
  uint8_t token_[SECRET_SIZE]{};
  bool link_set_{false};
  uint8_t link_[SECRET_SIZE]{};
  uint32_t link_ms_{0};
  uint32_t wrong_second_{0};
  uint8_t wrong_count_{0};
  bool dirty_{false};
};

// base64url without padding: 16 bytes <-> 22 characters.
void base64url_encode16(const uint8_t in[16], char out[23]);
bool base64url_decode16(const char *in, size_t len, uint8_t out[16]);

}  // namespace flamekeeper
}  // namespace esphome
