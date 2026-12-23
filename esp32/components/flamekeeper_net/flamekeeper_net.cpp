#include "flamekeeper_net.h"

#ifdef USE_ESP32

#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <new>

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif
#ifdef USE_MDNS
#include <mdns.h>
#endif

#include "esphome/components/flamekeeper/web_files.h"
#include "flamekeeper_web_files.h"  // __init__.py generates it in src/ from esp32/web/

namespace esphome {
namespace flamekeeper_net {

static const char *const TAG = "flamekeeper_net";
static const char *const SUBPROTOCOL = "flamekeeper.v1";
static const uint32_t STATE_MIN_MS = 250;
// At boot the relay waits this long at most for Bluetooth's service to start (relay_loop_).
static const uint32_t RELAY_BOOT_HOLD_MS = 20000;
static const uint32_t TELEMETRY_RUN_MS = 1000;
static const uint32_t TELEMETRY_IDLE_MS = 10000;
static const uint32_t PING_MS = 20000;
// The board's settings set the number of local WebSockets (relay channels are in addition) and the
// server's connections (the WebSockets and the page's files): max_sessions, http_sockets in
// __init__.py.

static FlamekeeperNet *g_net = nullptr;  // the HTTP server's handlers reach the component through it

// While "Web page and API" is off, the board sends one line in place of the page. The line tells a
// person who types the board's address where to switch it on. Nothing else (PROTOCOL.md).
static const char POINTER[] =
    "This board's web page is off. Switch it on in the Flamekeeper app: Settings \xe2\x80\xba API.\n";
static const uint32_t API_WAIT_MS = 2000;  // the main loop answers an API request in this time, or 503 busy
static const size_t API_BODY_MAX = 512;
static const uint32_t UPLOAD_STALL_MS = 15000;     // POST /update: no data for this time ends it
static const uint32_t UPLOAD_MAX_MS = 5 * 60000;   // its longest time: starts are refused while it runs
static const uint32_t UPLOAD_DRAIN_MS = 5000;

// ---------------------------------------------------------------- server task side

// A host as a Host header or an Origin gives it ("name.local", "10.0.0.5", with or without ":80").
bool FlamekeeperNet::host_match_(const char *host) {
  bool ok = false;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    ok = fk::host_is_board(host, g_net->host_name_, g_net->host_ip_);
    xSemaphoreGive(g_net->lock_);
  }
  return ok;
}

bool FlamekeeperNet::host_ok_(httpd_req_t *req) {
  char host[96] = {};
  if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK)
    return false;
  return host_match_(host);
}

// The same-origin rule does not apply to WebSockets: a page from any site can open one to the
// board. The board accepts no Origin (a native client) and the phone apps' own web views (Capacitor:
// "capacitor://localhost" on iOS, "https://localhost" / "http://localhost" on Android). It refuses
// all other origins, because they are web pages. This includes the board's own page.
bool FlamekeeperNet::origin_ok_(httpd_req_t *req) {
  size_t len = httpd_req_get_hdr_value_len(req, "Origin");
  if (len == 0)
    return true;
  char origin[32] = {};
  if (len >= sizeof(origin) || httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) != ESP_OK)
    return false;
  static const char *const APPS[] = {"capacitor://localhost", "https://localhost", "http://localhost"};
  for (const char *app : APPS)
    if (strcasecmp(origin, app) == 0)
      return true;
  return false;
}

esp_err_t FlamekeeperNet::page_handler_(httpd_req_t *req) {
  char host[96] = {};
  if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) {
    httpd_resp_set_status(req, "421 Misdirected Request");
    return httpd_resp_send(req, nullptr, 0);
  }
  if (!host_match_(host)) {
    httpd_resp_set_status(req, "421 Misdirected Request");
    return httpd_resp_send(req, nullptr, 0);
  }
  bool on = false;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    on = g_net->api_on_;
    xSemaphoreGive(g_net->lock_);
  }
  httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
  httpd_resp_set_hdr(req, "Referrer-Policy", "no-referrer");
  if (!on) {
    httpd_resp_set_status(req, "404 Not Found");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (strcmp(req->uri, "/") != 0 && strncmp(req->uri, "/?", 2) != 0)
      return httpd_resp_send(req, nullptr, 0);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_send(req, POINTER, sizeof(POINTER) - 1);
  }
  // The page's own inline scripts run by their sha256 (web_page.py). The policy allows inline styles.
  static std::string csp = std::string("default-src 'self'; connect-src 'self'; script-src 'self' ") +
                           WEB_SCRIPT_HASHES +
                           "; style-src 'self' 'unsafe-inline'; img-src 'self' data:; frame-ancestors 'none'";
  const char *CSP = csp.c_str();
  const fk::web::File *f = fk::web::find(WEB_FILES, WEB_FILE_COUNT, req->uri);
  if (f == nullptr) {
    httpd_resp_send_404(req);
    return ESP_OK;
  }
  httpd_resp_set_hdr(req, "Content-Security-Policy", CSP);
  httpd_resp_set_hdr(req, "ETag", f->etag);
  httpd_resp_set_hdr(req, "Cache-Control", f->immutable ? "public, max-age=31536000, immutable" : "no-cache");
  char inm[160] = {};
  if (httpd_req_get_hdr_value_str(req, "If-None-Match", inm, sizeof(inm)) == ESP_OK &&
      fk::web::etag_matches(inm, f->etag)) {
    httpd_resp_set_status(req, "304 Not Modified");
    return httpd_resp_send(req, nullptr, 0);
  }
  // Always gzipped: every browser accepts gzip, and the board keeps no other copy.
  httpd_resp_set_type(req, f->type);
  httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
  return httpd_resp_send(req, reinterpret_cast<const char *>(f->gz), f->gz_size);
}

// ---------------------------------------------------------------- the HTTP API (server task side)

// A page from another website must not call the API. The board accepts no Origin (curl, Shortcuts,
// Node-RED), or the board's own page (http://<its name or address>).
bool FlamekeeperNet::api_origin_ok_(httpd_req_t *req) {
  size_t len = httpd_req_get_hdr_value_len(req, "Origin");
  if (len == 0)
    return true;
  char origin[104] = {};
  if (len >= sizeof(origin) || httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) != ESP_OK)
    return false;
  bool ok = false;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    ok = fk::origin_is_board(origin, g_net->host_name_, g_net->host_ip_);
    xSemaphoreGive(g_net->lock_);
  }
  return ok;
}

esp_err_t FlamekeeperNet::api_send_(httpd_req_t *req, int status, const std::string &body) {
  char line[40];
  const char *text = status == 200 ? "OK" : status == 400 ? "Bad Request" : status == 401 ? "Unauthorized"
                   : status == 403 ? "Forbidden" : status == 404 ? "Not Found" : status == 408 ? "Request Timeout"
                   : status == 409 ? "Conflict"
                   : status == 421 ? "Misdirected Request" : status == 429 ? "Too Many Requests"
                   : "Service Unavailable";
  snprintf(line, sizeof(line), "%d %s", status, text);
  httpd_resp_set_status(req, line);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
  httpd_resp_set_hdr(req, "Cross-Origin-Resource-Policy", "same-origin");
  return httpd_resp_send(req, body.data(), body.size());
}

esp_err_t FlamekeeperNet::api_handler_(httpd_req_t *req) {
  if (!host_ok_(req))
    return api_send_(req, 421, "{\"error\":\"wrong_host\",\"text\":\"Use the board's name or address.\"}");
  if (!api_origin_ok_(req))
    return api_send_(req, 403, "{\"error\":\"other_origin\",\"text\":\"Not from another website's page.\"}");
  fk::HttpApi::Request r;
  r.method = req->method == HTTP_POST ? fk::webapi::Method::POST : fk::webapi::Method::GET;
  r.path = req->uri;
  size_t alen = httpd_req_get_hdr_value_len(req, "Authorization");
  if (alen > 0 && alen < 80) {
    char auth[80] = {};
    if (httpd_req_get_hdr_value_str(req, "Authorization", auth, sizeof(auth)) == ESP_OK)
      r.authorization = auth;
  }
  char type[48] = {};
  if (httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type)) == ESP_OK)
    r.content_type = type;
  if (fk::HttpApi::is_api_path(r.path) && fk::HttpApi::is_update(r))
    return upload_start_(req, std::move(r));
  if (req->content_len > API_BODY_MAX)
    return api_send_(req, 400, "{\"error\":\"bad_parameter\",\"text\":\"The body is too long.\"}");
  r.body.resize(req->content_len);
  size_t got = 0;
  while (got < r.body.size()) {
    int n = httpd_req_recv(req, &r.body[got], r.body.size() - got);
    if (n == HTTPD_SOCK_ERR_TIMEOUT)
      continue;
    if (n <= 0)
      return ESP_FAIL;
    got += size_t(n);
  }
  // To the main loop, one request at a time (this server task handles only one at a time).
  uint32_t id = 0;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    id = ++g_net->api_id_;
    g_net->api_req_ = std::move(r);
    g_net->api_pending_ = true;
    xSemaphoreGive(g_net->lock_);
  }
  xSemaphoreTake(g_net->api_done_, 0);  // a stale signal from a request that timed out
  App.wake_loop_threadsafe();
  fk::HttpApi::Reply reply{503, "{\"error\":\"busy\",\"text\":\"The board did not answer in time; try again.\"}"};
  uint32_t start = millis();
  while (millis() - start < API_WAIT_MS) {
    if (xSemaphoreTake(g_net->api_done_, pdMS_TO_TICKS(API_WAIT_MS)) != pdTRUE)
      break;
    bool mine = false;
    if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
      mine = g_net->api_answered_ == id;
      if (mine)
        reply = std::move(g_net->api_reply_);
      xSemaphoreGive(g_net->lock_);
    }
    if (mine)
      break;
  }
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    if (g_net->api_id_ == id)
      g_net->api_pending_ = false;  // the main loop did not take it in time: drop it
    xSemaphoreGive(g_net->lock_);
  }
  return api_send_(req, reply.status, reply.body);
}

// ---------------------------------------------------------------- POST /update (its own task)

esp_err_t FlamekeeperNet::upload_start_(httpd_req_t *req, fk::HttpApi::Request &&r) {
  static const char BUSY[] = "{\"error\":\"busy\",\"text\":\"The board takes no upload now; try again.\"}";
  bool mine = false;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    mine = !g_net->upload_busy_;
    g_net->upload_busy_ = true;
    xSemaphoreGive(g_net->lock_);
  }
  if (!mine)
    return api_send_(req, 503, BUSY);
  Upload *u = new (std::nothrow) Upload();
  if (u != nullptr && httpd_req_async_handler_begin(req, &u->http) == ESP_OK) {
    u->request = std::move(r);
    if (xTaskCreate(upload_task_, "fk_upload", 4096, u, tskIDLE_PRIORITY + 5, nullptr) == pdPASS)
      return ESP_OK;
    httpd_req_async_handler_complete(u->http);
  }
  delete u;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    g_net->upload_busy_ = false;
    xSemaphoreGive(g_net->lock_);
  }
  api_send_(req, 503, BUSY);
  return ESP_FAIL;  // closes the connection: the body is not read
}

void FlamekeeperNet::upload_step_(Upload &u, Upload::Step step) {
  u.step = step;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    g_net->upload_pending_ = &u;
    xSemaphoreGive(g_net->lock_);
  }
  App.wake_loop_threadsafe();
  xSemaphoreTake(g_net->upload_done_, portMAX_DELAY);  // the check of the image takes seconds
}

void FlamekeeperNet::upload_run_(Upload &u) {
  const uint32_t start = millis();
  upload_step_(u, Upload::BEGIN);
  size_t left = u.http->content_len;
  while (u.reply.status == 200 && left > 0) {
    const size_t want = std::min(left, sizeof(u.buf));
    uint32_t last = millis();
    u.len = 0;
    while (u.len < want) {
      const int n = httpd_req_recv(u.http, reinterpret_cast<char *>(u.buf) + u.len, want - u.len);
      const uint32_t now = millis();
      if (n > 0) {
        u.len += size_t(n);
        last = now;
      }
      if ((n <= 0 && n != HTTPD_SOCK_ERR_TIMEOUT) || now - last >= UPLOAD_STALL_MS || now - start >= UPLOAD_MAX_MS) {
        upload_step_(u, Upload::STALLED);
        return;
      }
    }
    upload_step_(u, Upload::DATA);
    left -= want;
  }
}

void FlamekeeperNet::upload_task_(void *arg) {
  Upload *u = static_cast<Upload *>(arg);
  upload_run_(*u);
  httpd_resp_set_hdr(u->http, "Connection", "close");
  api_send_(u->http, u->reply.status, u->reply.body);
  // A client that still sends reads the answer only if the board takes its data for a moment: a
  // close with unread data resets the connection.
  const uint32_t start = millis();
  while (u->reply.status != 200 && millis() - start < UPLOAD_DRAIN_MS &&
         httpd_req_recv(u->http, reinterpret_cast<char *>(u->buf), sizeof(u->buf)) > 0) {
  }
  shutdown(httpd_req_to_sockfd(u->http), SHUT_RDWR);  // the server then closes the connection
  httpd_req_async_handler_complete(u->http);
  delete u;
  if (xSemaphoreTake(g_net->lock_, portMAX_DELAY) == pdTRUE) {
    g_net->upload_busy_ = false;
    xSemaphoreGive(g_net->lock_);
  }
  vTaskDelete(nullptr);
}

// ESP-IDF 5.x answers the handshake itself and does not call the handler for it (httpd_uri.c:
// "If the request is websocket handshake, then do not call the uri->handler"). The checks run
// before the server answers the handshake. After the answer, the loop gets the new connection.
esp_err_t FlamekeeperNet::ws_pre_handshake_(httpd_req_t *req) {
  if (!host_ok_(req)) {
    ESP_LOGW(TAG, "WebSocket refused: wrong Host");
    return ESP_FAIL;  // no 101: the socket closes
  }
  if (!origin_ok_(req)) {
    ESP_LOGW(TAG, "WebSocket refused: opened from another site's page");
    return ESP_FAIL;
  }
  return ESP_OK;
}

esp_err_t FlamekeeperNet::ws_post_handshake_(httpd_req_t *req) {
  g_net->push_({Inbox::OPEN, httpd_req_to_sockfd(req), {}});
  return ESP_OK;
}

esp_err_t FlamekeeperNet::ws_handler_(httpd_req_t *req) {
  int fd = httpd_req_to_sockfd(req);
  if (req->method == HTTP_GET)
    return ESP_OK;  // not called for the handshake on ESP-IDF 5 (see above); harmless if it is
  httpd_ws_frame_t pkt{};
  pkt.type = HTTPD_WS_TYPE_BINARY;
  if (httpd_ws_recv_frame(req, &pkt, 0) != ESP_OK)
    return ESP_FAIL;
  if (pkt.len > fk::wire::FRAME_MAX)
    return ESP_FAIL;
  std::vector<uint8_t> data(pkt.len);
  pkt.payload = data.data();
  if (pkt.len != 0 && httpd_ws_recv_frame(req, &pkt, pkt.len) != ESP_OK)
    return ESP_FAIL;
  if (pkt.type == HTTPD_WS_TYPE_BINARY)
    g_net->push_({Inbox::FRAME, fd, std::move(data)});
  else if (pkt.type == HTTPD_WS_TYPE_TEXT)
    g_net->push_({Inbox::FRAME, fd, {}});  // an empty frame: the session closes the connection
  return ESP_OK;
}

void FlamekeeperNet::close_fn_(httpd_handle_t hd, int fd) {
  (void) hd;
  if (g_net != nullptr)
    g_net->push_({Inbox::CLOSED, fd, {}});
  close(fd);
}

void FlamekeeperNet::push_(Inbox &&in) {
  if (xSemaphoreTake(this->lock_, portMAX_DELAY) != pdTRUE)
    return;
  if (this->inbox_.size() < 32 || in.kind == Inbox::CLOSED)
    this->inbox_.push_back(std::move(in));
  xSemaphoreGive(this->lock_);
}

namespace {
struct SendJob {
  httpd_handle_t server;
  int fd;
  httpd_ws_type_t type;
  std::vector<uint8_t> data;
};
void send_job(void *arg) {
  std::unique_ptr<SendJob> job(static_cast<SendJob *>(arg));
  httpd_ws_frame_t pkt{};
  pkt.type = job->type;
  pkt.final = true;
  pkt.payload = job->data.data();
  pkt.len = job->data.size();
  httpd_ws_send_frame_async(job->server, job->fd, &pkt);
}
}  // namespace

// ---------------------------------------------------------------- main loop side

void FlamekeeperNet::setup() {
  g_net = this;
  this->lock_ = xSemaphoreCreateMutex();
  this->api_done_ = xSemaphoreCreateBinary();
  this->upload_done_ = xSemaphoreCreateBinary();
  fk::Controller &c = this->hub_->controller();
  c.on_event([this](fk::Event e, fk::Result r, uint16_t id, const char *text) {
    uint8_t out[fk::ble::RESULT_MAX];
    size_t n = fk::ble::encode_event(e, r, id, text, out, sizeof(out));
    if (n != 0)
      this->broadcast_(out, n);
  });
  this->hub_->board().on_record([this](const uint8_t *data, size_t len) { this->broadcast_(data, len); });

  // The internet relay: the socket is here, the logic is in the hub's board services. Each phone on
  // a relay channel is one more session, like a local WebSocket.
  fk::RelayClient *rc = this->hub_->board().relay_client();
  if (rc != nullptr) {
    rc->set_io({[this](const char *host, const char *path) {
                  this->relay_sock_.connect(host, path, fk::relay::SUBPROTOCOL);
                },
                [this]() { this->relay_sock_.disconnect(); },
                [this](const uint8_t *data, size_t len) { return this->relay_sock_.send(data, len); },
                [this]() { this->relay_sock_.close_after_send(); }});
    // A channel opens inside relay_loop_: stamp it with the clock of that pass, which update_ then
    // compares against. A fresh millis() here can be later than that clock. Then the sign-in
    // deadline check underflows and closes every relay phone at once.
    rc->set_channels({[this](uint8_t ch, int slot) { this->relay_open_(ch, uint8_t(slot), this->loop_ms_); },
                      [this](uint8_t ch, uint16_t) { this->drop_(-int(ch)); },
                      [this](uint8_t ch, const uint8_t *data, size_t len) {
                        this->relay_inbox_.push_back({Inbox::FRAME, -int(ch), std::vector<uint8_t>(data, data + len)});
                      }});
    c.on_refresh([this](fk::Status &s) {
      uint8_t n = 0;
      for (const Client &x : this->clients_)
        n += x.fd < 0 && !x.closing && !x.support && x.session->signed_in() ? 1 : 0;  // phones only
      s.relay_phones = n;
    });
  }
}

void FlamekeeperNet::relay_loop_(uint32_t now, bool online) {
  fk::RelayClient *rc = this->hub_->board().relay_client();
  if (rc == nullptr)
    return;
  // The relay's TLS handshake takes most of the free heap for a moment. If Bluetooth builds its
  // service at the same time, the build can fail, and then no phone sees the board over Bluetooth.
  // So at boot the relay waits until that service settles (started or failed), or RELAY_BOOT_HOLD_MS.
  if (!this->relay_released_) {
    const bool settled = this->hub_->board().bluetooth_settled();
    if (!settled && now < RELAY_BOOT_HOLD_MS)
      return;
    this->relay_released_ = true;
    ESP_LOGI(TAG, "Relay may connect (Bluetooth service %s)", settled ? "settled" : "not settled after 20 s");
  }
  std::deque<RelaySocket::Event> &events = this->relay_events_;
  this->relay_sock_.poll(events);
  for (RelaySocket::Event &e : events) {
    switch (e.kind) {
      case RelaySocket::Event::CONNECTED:
        ESP_LOGI(TAG, "Relay connected");
        rc->connected(now);
        break;
      case RelaySocket::Event::MESSAGE:
        rc->message(e.data.data(), e.data.size(), now);
        break;
      case RelaySocket::Event::CLOSED:
        ESP_LOGI(TAG, "Relay connection closed (code %u)", unsigned(e.code));
        rc->closed(e.code, now);
        break;
    }
  }
  events.clear();
  rc->loop(now, online);
}

void FlamekeeperNet::relay_open_(uint8_t channel, uint8_t slot, uint32_t now) {
  fk::RelayClient *rc = this->hub_->board().relay_client();
  this->drop_(-int(channel));
  const fk::WifiKey *key = this->hub_->board().access().relay_key(slot);
  if (key == nullptr) {
    rc->close_channel(channel, fk::relay::CLOSE_KEY_REMOVED);
    return;
  }
  Client c{};
  c.fd = -int(channel);
  c.slot = int8_t(slot);
  c.support = key->kind == fk::KeyKind::SUPPORT;
  c.since_ms = now;
  c.ping_ms = now;
  c.session.reset(new fk::WifiSession(this->hub_->board().access()));
  this->clients_.push_back(std::move(c));
  Client &added = this->clients_.back();
  int fd = added.fd;
  // Hello at once: no Info in the clear over the relay.
  added.session->start_relay(key->id, [this, fd](const uint8_t *p, size_t n) { this->send_(fd, p, n); });
  ESP_LOGI(TAG, "%s (key slot %u) on relay channel %u", added.support ? "The support tool" : "A phone", unsigned(slot),
           unsigned(channel));
}

void FlamekeeperNet::dump_config() {
  ESP_LOGCONFIG(TAG, "Flamekeeper Wi-Fi transport: port %u, WebSocket /api/v1 (%s)", this->port_, SUBPROTOCOL);
  size_t gz = 0;
  for (size_t i = 0; i < WEB_FILE_COUNT; i++)
    gz += WEB_FILES[i].gz_size;
  fk::HttpApi *api = this->hub_->board().web_api();
  ESP_LOGCONFIG(TAG, "  Web page and HTTP API (%s): %s; the page %u files, %u bytes gzipped", fk::webapi::PREFIX,
                api != nullptr && api->on() ? "on" : "off", unsigned(WEB_FILE_COUNT), unsigned(gz));
}

bool FlamekeeperNet::start_server_() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = this->port_;
  cfg.ctrl_port = 32770;
  cfg.max_open_sockets = this->http_sockets_;
  cfg.lru_purge_enable = true;
  cfg.close_fn = close_fn_;
  cfg.uri_match_fn = httpd_uri_match_wildcard;
  cfg.stack_size = 6144;
  if (httpd_start(&this->server_, &cfg) != ESP_OK) {
    ESP_LOGE(TAG, "HTTP server did not start");
    this->server_ = nullptr;
    return false;
  }
  httpd_uri_t ws{};
  ws.uri = "/api/v1";
  ws.method = HTTP_GET;
  ws.handler = ws_handler_;
  ws.is_websocket = true;
  ws.supported_subprotocol = SUBPROTOCOL;
  ws.ws_pre_handshake_cb = ws_pre_handshake_;
  ws.ws_post_handshake_cb = ws_post_handshake_;
  httpd_register_uri_handler(this->server_, &ws);
  // The HTTP API before the page: the server takes the first handler that matches.
  for (httpd_method_t m : {HTTP_GET, HTTP_POST}) {
    httpd_uri_t api{};
    api.uri = "/api/http/v1*";
    api.method = m;
    api.handler = api_handler_;
    httpd_register_uri_handler(this->server_, &api);
  }
  httpd_uri_t page{};
  page.uri = "/*";
  page.method = HTTP_GET;
  page.handler = page_handler_;
  httpd_register_uri_handler(this->server_, &page);
  ESP_LOGI(TAG, "Listening on port %u", this->port_);
  return true;
}

// The HTTP API (main loop side): the main loop answers the waiting request, like every other command.
void FlamekeeperNet::api_loop_() {
  fk::HttpApi *api = this->hub_->board().web_api();
  bool on = api != nullptr && api->on();
  fk::HttpApi::Request req;
  uint32_t id = 0;
  bool have = false;
  if (xSemaphoreTake(this->lock_, 0) != pdTRUE)
    return;
  this->api_on_ = on;
  if (this->api_pending_) {
    this->api_pending_ = false;
    req = std::move(this->api_req_);
    id = this->api_id_;
    have = true;
  }
  xSemaphoreGive(this->lock_);
  if (!have)
    return;
  fk::HttpApi::Reply reply;
  if (api == nullptr) {
    reply = {503, "{\"error\":\"off\",\"text\":\"This board has no web page and API.\"}"};
  } else {
    req.now_ms = millis();
    reply = api->handle(req);
  }
  if (xSemaphoreTake(this->lock_, portMAX_DELAY) == pdTRUE) {
    this->api_reply_ = std::move(reply);
    this->api_answered_ = id;
    xSemaphoreGive(this->lock_);
  }
  xSemaphoreGive(this->api_done_);
}

// POST /update (main loop side): one part of the image in each pass.
void FlamekeeperNet::upload_loop_() {
  Upload *u = nullptr;
  if (xSemaphoreTake(this->lock_, 0) != pdTRUE)
    return;
  std::swap(u, this->upload_pending_);
  xSemaphoreGive(this->lock_);
  if (u == nullptr)
    return;
  fk::HttpApi &api = *this->hub_->board().web_api();
  switch (u->step) {
    case Upload::BEGIN:
      u->request.now_ms = millis();
      u->reply = api.update_begin(u->request, u->http->content_len);
      ESP_LOGI(TAG, "Firmware upload over the HTTP API, %u bytes: %s", unsigned(u->http->content_len),
               u->reply.body.c_str());
      break;
    case Upload::DATA:
      u->reply = api.update_data(u->buf, u->len);
      if (u->reply.status != 200)
        ESP_LOGW(TAG, "Firmware upload ended: %s", u->reply.body.c_str());
      break;
    case Upload::STALLED:
      u->reply = api.update_stalled();
      ESP_LOGW(TAG, "Firmware upload stopped before its end: dropped");
      break;
  }
  xSemaphoreGive(this->upload_done_);
}

void FlamekeeperNet::loop() {
  uint32_t now = millis();
  this->loop_ms_ = now;
  this->api_loop_();
  this->upload_loop_();
#ifdef USE_WIFI
  bool online = wifi::global_wifi_component != nullptr && wifi::global_wifi_component->is_connected();
#else
  bool online = false;
#endif
  if (online) {
    // Keep the accepted Host values current (the address can change).
    char ip[16] = {};
#ifdef USE_WIFI
    for (auto &a : wifi::global_wifi_component->wifi_sta_ip_addresses()) {
      if (a.is_ip4()) {
        char buf[network::IP_ADDRESS_BUFFER_SIZE];
        strncpy(ip, a.str_to(buf), sizeof(ip) - 1);
        break;
      }
    }
#endif
    if (xSemaphoreTake(this->lock_, 0) == pdTRUE) {
      snprintf(this->host_name_, sizeof(this->host_name_), "%s.local", App.get_name().c_str());
      memcpy(this->host_ip_, ip, sizeof(this->host_ip_));
      xSemaphoreGive(this->lock_);
    }
    if (this->server_ == nullptr && !this->start_server_())
      return;
#ifdef USE_MDNS
    if (!this->mdns_added_) {
      // The protocol major, as Info byte 0.
      static const char PROTOCOL[] = {char('0' + fk::ble::PROTOCOL_MAJOR), 0};
      static_assert(fk::ble::PROTOCOL_MAJOR < 10, "one digit");
      static const char board[] = {char('0' + fk::ble::BOARD_FLAMEKEEPER_REV_A2), 0};  // Info byte 1
      mdns_txt_item_t txt[2] = {{"protocol", PROTOCOL}, {"board", board}};
      if (mdns_service_add(nullptr, "_flamekeeper", "_tcp", this->port_, txt, 2) == ESP_OK)
        this->mdns_added_ = true;
    }
#endif
  }
  this->relay_loop_(now, online);
  std::deque<Inbox> &work = this->work_;  // empty here; kept, so no pass allocates its own
  work.swap(this->deferred_);
  for (Inbox &in : this->relay_inbox_)
    work.push_back(std::move(in));
  this->relay_inbox_.clear();
  if (this->server_ == nullptr && work.empty()) {
    work.clear();
    for (Client &c : this->clients_)
      this->update_(c, now);
    this->sweep_relay_();
    return;
  }
  if (xSemaphoreTake(this->lock_, 0) == pdTRUE) {
    for (Inbox &in : this->inbox_)
      work.push_back(std::move(in));
    this->inbox_.clear();
    xSemaphoreGive(this->lock_);
  }
  // Sign-in steps run elliptic-curve maths in this loop: at most one per pass, so a crowd of
  // connections cannot stall the loop (and the heater link) for long. The rest wait, in order.
  bool sign_in_step = false;
  for (Inbox &in : work) {
    bool waits = std::any_of(this->deferred_.begin(), this->deferred_.end(), [&](const Inbox &d) { return d.fd == in.fd; });
    if (!waits && in.kind == Inbox::FRAME) {
      Client *c = this->client_(in.fd);
      if (c != nullptr && !c->closing && !c->session->signed_in()) {
        waits = sign_in_step;
        sign_in_step = true;
      }
    }
    if (waits)
      this->deferred_.push_back(std::move(in));
    else
      this->handle_(in, now);
  }
  work.clear();
  for (Client &c : this->clients_)
    this->update_(c, now);
  this->sweep_relay_();
}

void FlamekeeperNet::sweep_relay_() {
  std::vector<int> gone;
  for (const Client &c : this->clients_)
    if (c.fd < 0 && c.closing)
      gone.push_back(c.fd);
  for (int fd : gone)
    this->drop_(fd);
}

FlamekeeperNet::Client *FlamekeeperNet::client_(int fd) {
  for (Client &c : this->clients_)
    if (c.fd == fd)
      return &c;
  return nullptr;
}

void FlamekeeperNet::send_(int fd, const uint8_t *data, size_t len, httpd_ws_type_t type) {
  if (fd < 0) {  // a relay channel: the relay's own socket pings
    fk::RelayClient *rc = this->hub_->board().relay_client();
    if (rc != nullptr && type == HTTPD_WS_TYPE_BINARY)
      rc->send_frame(uint8_t(-fd), data, len);
    return;
  }
  if (this->server_ == nullptr)
    return;
  auto *job = new SendJob{this->server_, fd, type, std::vector<uint8_t>(data, data + len)};
  if (httpd_queue_work(this->server_, send_job, job) != ESP_OK)
    delete job;
}

void FlamekeeperNet::send_sealed_(Client &c, uint8_t type, const uint8_t *record, size_t len) {
  uint8_t out[fk::ble::RESULT_MAX + fk::wire::SEAL_OVERHEAD];
  size_t n = c.session->seal(type, record, len, out, sizeof(out));
  if (n != 0)
    this->send_(c.fd, out, n);
}

void FlamekeeperNet::close_(Client &c, const char *why, uint16_t relay_code) {
  if (c.closing)
    return;
  c.closing = true;
  if (c.fd < 0) {
    ESP_LOGI(TAG, "Closing relay channel %d: %s", -c.fd, why);
    fk::RelayClient *rc = this->hub_->board().relay_client();
    if (rc != nullptr)
      rc->close_channel(uint8_t(-c.fd), relay_code);
    return;  // removed at the end of this loop pass (the caller can be in a loop over clients_)
  }
  ESP_LOGI(TAG, "Closing a Wi-Fi connection: %s", why);
  httpd_sess_trigger_close(this->server_, c.fd);
}

void FlamekeeperNet::drop_(int fd) {
  Client *c = this->client_(fd);
  if (c == nullptr)
    return;
  if (c->fd < 0 && c->session->signed_in()) {
    if (c->support)
      this->hub_->board().support_session(false);
    else
      this->hub_->automation().log_event(fk::LogKind::RELAY_SESSION, fk::Source::RELAY_APP, uint16_t(c->slot), 1);
  }
  this->clients_.erase(std::remove_if(this->clients_.begin(), this->clients_.end(),
                                      [fd](const Client &x) { return x.fd == fd; }),
                       this->clients_.end());
}

// The connection a command came in on, as the command handler sees it.
class WsLink : public fk::Link {
 public:
  WsLink(fk::BoardServices &board, const uint8_t *key_id, bool *forget, bool relay = false)
      : board_(board), key_id_(key_id), forget_(forget), relay_(relay) {}
  fk::Transport transport() const override { return this->relay_ ? fk::Transport::RELAY : fk::Transport::WIFI; }
  int phone_slot() const override { return this->board_.access().app_slot(this->key_id_); }
  bool support() const override { return this->relay_ && this->board_.access().is_support(this->key_id_); }
  fk::Outcome forget_me(bool) override {  // the command handler refuses a bond over Wi-Fi
    // The board revokes the phone app's keys (Wi-Fi, relay and push all use them). Its Bluetooth bond
    // stays, so the phone can come back with or without its own copy of the bond (PROTOCOL.md,
    // FORGET_ME).
    fk::Access &access = this->board_.access();
    const fk::WifiKey *key = access.find_key(this->key_id_);
    uint8_t owner[6] = {};
    if (key != nullptr) {
      memcpy(owner, key->owner, sizeof(owner));
      size_t n = access.revoke(this->key_id_) ? 1 : 0;
      n += access.revoke_owner(owner);
      ESP_LOGI(TAG, "A phone (%02X:%02X:%02X:%02X:%02X:%02X) removed this board over %s: %u app key(s) revoked, "
                    "its Bluetooth bond kept",
               owner[0], owner[1], owner[2], owner[3], owner[4], owner[5], this->relay_ ? "the relay" : "Wi-Fi",
               unsigned(n));
    }
    *this->forget_ = true;  // the connection closes after the result goes out
    return fk::Outcome::ok();
  }

 protected:
  fk::BoardServices &board_;
  const uint8_t *key_id_;
  bool *forget_;
  bool relay_;
};

void FlamekeeperNet::handle_(Inbox &in, uint32_t now) {
  switch (in.kind) {
    case Inbox::OPEN: {
      if (this->client_(in.fd) != nullptr)
        return;
      if (std::count_if(this->clients_.begin(), this->clients_.end(), [](const Client &x) { return x.fd >= 0; }) >=
          long(this->max_sessions_)) {
        httpd_sess_trigger_close(this->server_, in.fd);
        return;
      }
      Client c{};
      c.fd = in.fd;
      c.since_ms = now;
      c.ping_ms = now;
      c.session.reset(new fk::WifiSession(this->hub_->board().access()));
      this->clients_.push_back(std::move(c));
      Client &added = this->clients_.back();
      // Info in the clear, then Hello.
      fk::BoardInfo info;
      this->hub_->board().info(info);
      uint8_t frame[1 + fk::ble::INFO_MAX];
      frame[0] = fk::wire::INFO;
      size_t n = fk::ble::encode_info(this->hub_->status().capabilities, info, frame + 1);
      memcpy(added.last_info, frame + 1, n);
      added.last_info_len = n;
      added.info_ms = now;
      this->send_(added.fd, frame, 1 + n);
      int fd = added.fd;
      added.session->start([this, fd](const uint8_t *p, size_t n) { this->send_(fd, p, n); });
      ESP_LOGI(TAG, "Wi-Fi connection opened (%u)", (unsigned) this->clients_.size());
      return;
    }
    case Inbox::CLOSED:
      this->drop_(in.fd);
      return;
    case Inbox::FRAME: {
      Client *c = this->client_(in.fd);
      if (c == nullptr || c->closing)
        return;
      int fd = c->fd;
      bool was_signed_in = c->session->signed_in();
      uint8_t cmd[fk::wire::FRAME_MAX];
      size_t cmd_len = 0;
      auto step = c->session->receive(in.data.data(), in.data.size(),
                                      [this, fd](const uint8_t *p, size_t n) { this->send_(fd, p, n); }, cmd,
                                      &cmd_len, sizeof(cmd));
      if (step == fk::WifiSession::Step::CLOSE) {
        this->close_(*c, c->session->close_reason());
        return;
      }
      if (!was_signed_in && c->session->signed_in()) {
        // A person at the heater's phone saw it (the CO repeats stop); the support tool is not one.
        if (this->hub_->board().push_engine() != nullptr && !c->support)
          this->hub_->board().push_engine()->app_seen();
        if (c->fd < 0)
          ESP_LOGI(TAG, "Signed in over the internet relay (phone app, channel %d)", -c->fd);
        else
          ESP_LOGI(TAG, "Signed in over Wi-Fi (phone app)");
        if (c->fd < 0) {
          // Over the relay Info comes now, sealed (PROTOCOL.md).
          if (c->support)
            this->hub_->board().support_session(true);
          else
            this->hub_->automation().log_event(fk::LogKind::RELAY_SESSION, fk::Source::RELAY_APP, uint16_t(c->slot), 0);
          memset(c->last_info, 0, sizeof(c->last_info));
          c->info_ms = 0;
        }
        memset(c->last_state, 0, sizeof(c->last_state));  // send the first State and Telemetry now
        c->state_ms = c->telemetry_ms = 0;
        c->last_telemetry[0] ^= 0xFF;
      }
      if (step == fk::WifiSession::Step::COMMAND && !this->hub_->board().access().has_key(c->session->key_id())) {
        this->close_(*c, "its Wi-Fi key was removed", fk::relay::CLOSE_KEY_REMOVED);
        return;
      }
      if (step == fk::WifiSession::Step::COMMAND) {
        bool forget = false;
        WsLink link(this->hub_->board(), c->session->key_id(), &forget, c->fd < 0);
        uint8_t out[fk::ble::RESULT_MAX];
        size_t n = fk::ble::handle_command(cmd, cmd_len, this->hub_->controller(), link, this->hub_->board(), out,
                                           sizeof(out));
        c = this->client_(fd);
        if (c == nullptr)
          return;
        if (n != 0)
          this->send_sealed_(*c, fk::wire::RESULT, out, n);
        memset(cmd, 0, sizeof(cmd));
        if (forget)
          this->close_(*c, "the app removed its key", fk::relay::CLOSE_KEY_REMOVED);
      }
      return;
    }
  }
}

void FlamekeeperNet::update_(Client &c, uint32_t now) {
  if (c.closing)
    return;
  if (!c.session->signed_in()) {
    static_assert(fk::wire::SIGN_IN_TIMEOUT_MS == 30000, "the text says 30 s");
    if (fk::wire::sign_in_expired(now, c.since_ms))
      this->close_(c, "no sign-in within 30 s");
    return;
  }
  // When the board removes the key of a signed-in connection (the phone is forgotten, its bond is
  // removed, a factory reset), that connection signs out at once.
  if (!this->hub_->board().access().has_key(c.session->key_id())) {
    this->close_(c, "its Wi-Fi key was removed", fk::relay::CLOSE_KEY_REMOVED);
    return;
  }
  if (c.fd >= 0 && now - c.ping_ms >= PING_MS) {
    c.ping_ms = now;
    this->send_(c.fd, nullptr, 0, HTTPD_WS_TYPE_PING);
  }
  fk::BoardInfo info;
  this->hub_->board().info(info);
  uint8_t rec[fk::ble::INFO_MAX];
  size_t rec_len = fk::ble::encode_info(this->hub_->status().capabilities, info, rec);
  if ((rec_len != c.last_info_len || memcmp(rec, c.last_info, rec_len) != 0) && now - c.info_ms >= 1000) {
    memcpy(c.last_info, rec, rec_len);
    c.last_info_len = rec_len;
    c.info_ms = now;
    this->send_info_(c, rec, rec_len);
  }
  const fk::Status &s = this->hub_->status();
  uint8_t state[fk::ble::STATE_SIZE];
  fk::ble::encode_state(s, state);
  if (memcmp(state, c.last_state, sizeof(state)) != 0 && now - c.state_ms >= STATE_MIN_MS) {
    memcpy(c.last_state, state, sizeof(state));
    c.state_ms = now;
    this->send_sealed_(c, fk::wire::STATE, state, sizeof(state));
  }
  uint8_t tel[fk::ble::TELEMETRY_SIZE];
  fk::ble::encode_telemetry(s, tel);
  uint32_t every = s.state == fk::HeaterState::OFF ? TELEMETRY_IDLE_MS : TELEMETRY_RUN_MS;
  if (memcmp(tel, c.last_telemetry, sizeof(tel)) != 0 && (c.telemetry_ms == 0 || now - c.telemetry_ms >= every)) {
    memcpy(c.last_telemetry, tel, sizeof(tel));
    c.telemetry_ms = now;
    this->send_sealed_(c, fk::wire::TELEMETRY, tel, sizeof(tel));
  }
}

void FlamekeeperNet::send_info_(Client &c, const uint8_t *rec, size_t len) {
  if (c.fd < 0) {  // over the relay: sealed, and only after the sign-in
    this->send_sealed_(c, fk::wire::INFO, rec, len);
    return;
  }
  uint8_t frame[1 + fk::ble::INFO_MAX];
  frame[0] = fk::wire::INFO;
  memcpy(frame + 1, rec, len);
  this->send_(c.fd, frame, 1 + len);  // Info stays in the clear, as on Bluetooth
}

void FlamekeeperNet::broadcast_(const uint8_t *record, size_t len) {
  for (Client &c : this->clients_)
    if (!c.closing && c.session->signed_in())
      this->send_sealed_(c, fk::wire::RESULT, record, len);
}

}  // namespace flamekeeper_net
}  // namespace esphome

#endif  // USE_ESP32
