// The board's outbound WebSocket to the internet relay (PROTOCOL.md), over TLS (esp-tls on
// mbedTLS; the board checks the server against the roots in relay_roots.pem). It runs in its own
// task. The first connect() makes the task with a static stack. The task stays, and sleeps while
// there is no connection. A stack made and freed at each new connection goes to a different place
// each time, and splits the large heap blocks over the hours. The TLS buffers go back to the heap
// between connections. The main loop tells it to connect, disconnect and send, and gets the events
// with poll(). The relay logic (flamekeeper/relay_client.*) never touches the socket.
#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <deque>
#include <string>
#include <vector>

namespace esphome {
namespace flamekeeper_net {

class RelaySocket {
 public:
  static const size_t MESSAGE_MAX = 2048;
  // The keepalive: a text message "ping" this often. The relay answers "pong" (it cannot see
  // WebSocket pings, and closes a board that is silent for 120 s). Two pings with no answer: the
  // connection is dead.
  static const uint32_t PING_MS = 45000;
  // In a measurement on the classic ESP32, the handshake used 3.96 KB of a 7 KB stack: 1.6 KB to spare.
  static const uint32_t STACK_SIZE = 5632;

  struct Event {
    enum Kind : uint8_t { CONNECTED, MESSAGE, CLOSED } kind;
    uint16_t code;  // CLOSED: the relay's close code, 0 when the connection failed or dropped
    std::vector<uint8_t> data;
  };

  RelaySocket();
  // wss://host + path with the given subprotocol. This drops a connection that is up or in progress.
  void connect(const char *host, const char *path, const char *subprotocol);
  void disconnect();
  // Sends what is queued, then closes with 1000 and stays down until connect(). send() refuses
  // from here on.
  void close_after_send();
  // One binary message; false if there is no connection or the queue is full.
  bool send(const uint8_t *data, size_t len);
  // What happened since the last call, in order, added to out.
  void poll(std::deque<Event> &out);

 protected:
  static void task_main_(void *arg);
  void run_();
  bool handshake_(void *tls, const std::string &host, const std::string &path, const std::string &proto);
  bool write_frame_(void *tls, uint8_t opcode, const uint8_t *data, size_t len);
  bool next_out_(std::vector<uint8_t> &out);  // the oldest message waiting to go, if any
  bool sent_all_and_closing_();  // close_after_send() and the outbox is empty: ends this connection
  void push_(Event &&e);

  SemaphoreHandle_t lock_;
  TaskHandle_t task_{nullptr};
  // The main loop sets these, and the task reads them (under lock_).
  std::string host_, path_, subprotocol_;
  uint32_t generation_{0};  // connect() and disconnect() increment it: a task with an older value stops
  std::deque<std::vector<uint8_t>> outbox_;
  bool close_after_send_{false};
  std::deque<Event> events_;
  // The task's buffers (reserved once for each connection when it comes up; only the task uses them).
  std::vector<uint8_t> frame_;    // an outbound frame: header and masked payload, one TLS write
  std::vector<uint8_t> rx_;       // bytes read, not yet a whole frame
  std::vector<uint8_t> message_;  // a fragmented message that the task assembles
};

}  // namespace flamekeeper_net
}  // namespace esphome

#endif  // USE_ESP32
