// The panel port, listen only: finds which control panel is on the port and decodes its frames
// for the log. Plain C++ with no ESPHome or ESP-IDF headers, so the unit tests run on the host
// (tests/test_panel_listen.cpp). The board sends nothing on the port (PNL-3: one device on it).
//
// Type A: 25000 baud. Frame: header 0x76 or 0x78, length n (the bytes before the CRC), n - 2 more
//         bytes, then CRC-16/MODBUS of the n bytes, high byte first. The panel's frame is 24 bytes.
// Type B: 4800 baud. Frame: 0xAA, direction 0x66 (from the panel), command, length n, n payload
//         bytes, then (command + length + the payload bytes) & 0xFF.
// A gap of PanelListener::GAP_MS or more between two bytes drops a part frame.
//
// Bytes from the port are untrusted. The parser checks each length before it stores a byte.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome {
namespace flamekeeper {

enum class PanelType : uint8_t { NONE = 0, A = 1, B = 2 };
// The "Panel" setting (0x180): what the board listens for.
enum class PanelSetting : uint8_t { OFF = 0, AUTOMATIC = 1, TYPE_A = 2, TYPE_B = 3 };

uint16_t panel_crc16(const uint8_t *data, size_t n);  // CRC-16/MODBUS
uint32_t panel_baud(PanelType t);                     // 25000 or 4800 (0 for NONE)

// One frame parser for one type.
class PanelFrames {
 public:
  static const size_t MAX = 64;
  explicit PanelFrames(PanelType type) : type_(type) {}
  // A byte that came at now_ms. True when it ends a frame with a good check: frame() holds it.
  // A frame with a bad check counts in bad() and is dropped.
  bool feed(uint8_t b, uint32_t now_ms);
  const uint8_t *frame() const { return this->buf_; }
  size_t size() const { return this->size_; }
  uint32_t bad() const { return this->bad_; }
  void clear() { this->len_ = 0; }

 protected:
  size_t want_() const;  // the frame's whole size once known, else 0

  PanelType type_;
  uint8_t buf_[MAX];
  size_t len_{0};   // bytes of the frame in progress
  size_t size_{0};  // the size of the last good frame
  uint32_t bad_{0};
  uint32_t last_ms_{0};
};

// The listener: which type to hear (the setting; automatic tries type A, then type B, for
// SEARCH_MS each until a good frame comes), and the frames it hears.
class PanelListener {
 public:
  static const uint32_t GAP_MS = 50;
  static const uint32_t SEARCH_MS = 3000;  // a type B panel sends about every 1.05 s
  static const uint32_t LOST_MS = 30000;   // no good frame this long: the panel is gone

  void set_setting(PanelSetting s, uint32_t now_ms);
  PanelSetting setting() const { return this->setting_; }
  // The port's 5 V: on for every setting but off.
  bool power() const { return this->setting_ != PanelSetting::OFF; }
  // The type the port listens at now (NONE: off). The caller sets the UART to panel_baud() of it.
  PanelType listening() const { return this->listening_; }
  // The type of the panel heard (a good frame in the last LOST_MS), NONE when none.
  PanelType found() const { return this->found_; }
  // Time passes: in automatic, the type to listen at may change.
  void tick(uint32_t now_ms);
  // A byte from the port. True when it ends a good frame: frame() and size() hold it.
  bool feed(uint8_t b, uint32_t now_ms);
  const uint8_t *frame() const { return this->parser_().frame(); }
  size_t size() const { return this->parser_().size(); }
  uint32_t bad() const { return this->a_.bad() + this->b_.bad(); }

 protected:
  void listen_(PanelType t, uint32_t now_ms);
  const PanelFrames &parser_() const { return this->listening_ == PanelType::B ? this->b_ : this->a_; }

  PanelSetting setting_{PanelSetting::OFF};
  PanelType listening_{PanelType::NONE};
  PanelType found_{PanelType::NONE};
  uint32_t since_ms_{0};  // listening at this type since
  uint32_t heard_ms_{0};  // the last good frame
  PanelFrames a_{PanelType::A};
  PanelFrames b_{PanelType::B};
};

// The room temperature in a type A panel's frame, whole C; false with none (byte 3 = 0: a panel with
// no sensor sends 0).
bool panel_a_room(const uint8_t *f, size_t n, int8_t *celsius);

// One line for the log that tells what a good frame asks (at most 160 bytes with the null).
void panel_describe(PanelType t, const uint8_t *f, size_t n, char *out, size_t cap);

// The listener with its counts and the last RING distinct frames, for the log and GET /status.
class PanelLog {
 public:
  static const size_t RING = 4;
  struct Entry {
    PanelType type{PanelType::NONE};
    uint8_t size{0};
    uint8_t frame[PanelFrames::MAX];
    uint32_t last_ms{0};  // when it came last
    uint32_t count{0};    // how many times in a row
  };
  PanelListener &listener() { return this->listener_; }
  const PanelListener &listener() const { return this->listener_; }
  void tick(uint32_t now_ms);
  // A byte from the port. True when it ends a good frame; fresh() tells whether that frame differs
  // from the last one.
  bool feed(uint8_t b, uint32_t now_ms);
  // A reply the board sent: the wire gives it back, and that copy is not a panel frame.
  void sent(const uint8_t *f, size_t n) {
    this->echo_size_ = uint8_t(n);
    memcpy(this->echo_, f, n);
  }
  bool fresh() const { return this->fresh_; }
  uint32_t frames() const { return this->frames_; }
  // Raw bytes from the port while it listened for this type (good frames or not).
  uint32_t bytes(PanelType t) const { return this->bytes_[size_t(t) % 3]; }
  uint32_t now_ms() const { return this->now_ms_; }
  // The i-th newest distinct frame, nullptr past the last one.
  const Entry *recent(size_t i) const;

 protected:
  PanelListener listener_;
  Entry ring_[RING];
  size_t count_{0};  // entries in the ring
  size_t head_{0};   // the newest entry
  uint32_t frames_{0};
  bool fresh_{false};
  uint8_t echo_[PanelFrames::MAX]{};
  uint8_t echo_size_{0};  // 0: no reply waits to come back
  uint32_t bytes_[3]{};
  uint32_t now_ms_{0};
};

}  // namespace flamekeeper
}  // namespace esphome
