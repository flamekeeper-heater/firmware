// Host unit test for the panel port listener. Build and run with tests/run.sh.
//
// The frames are constructed from the documented layout (panel_listen.h).
#include "../panel_listen.h"

#include <cstdio>
#include <cstring>
#include <vector>

using namespace esphome::flamekeeper;

static int checks = 0, failures = 0;

#define CHECK(cond) \
  do { \
    checks++; \
    if (!(cond)) { \
      failures++; \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    } \
  } while (0)

// A type A panel frame: start, room 18 C, target 21 C, thermostat, pump 1.4-5.0 Hz, fan 1680-4500.
static std::vector<uint8_t> frame_a() {
  std::vector<uint8_t> f = {0x76, 0x16, 0xA0, 18,   21, 14, 50, 0x06, 0x90, 0x11, 0x94, 120,
                            0x01, 0x32, 8,    35,   5,  0,  0,  0,    0,    0};
  uint16_t crc = panel_crc16(f.data(), f.size());
  f.push_back(uint8_t(crc >> 8));
  f.push_back(uint8_t(crc & 0xFF));
  return f;
}

// A type B panel frame: command 02, level 5, heat, target 21 C.
static std::vector<uint8_t> frame_b() {
  std::vector<uint8_t> f = {0xAA, 0x66, 0x02, 0x0B, 0, 0, 0, 0, 5, 0x06, 0x02, 21, 0, 0, 0};
  uint8_t sum = 0;
  for (size_t i = 2; i < f.size(); i++)
    sum = uint8_t(sum + f[i]);
  f.push_back(sum);
  return f;
}

// Feeds the bytes 1 ms apart from t; returns the good frames heard.
static int feed(PanelListener &l, const std::vector<uint8_t> &bytes, uint32_t &t) {
  int good = 0;
  for (uint8_t b : bytes)
    good += l.feed(b, t++) ? 1 : 0;
  return good;
}

static int feed_log(PanelLog &l, const std::vector<uint8_t> &bytes, uint32_t &t) {
  int fresh = 0;
  for (uint8_t b : bytes)
    fresh += l.feed(b, t++) && l.fresh() ? 1 : 0;
  return fresh;
}

int main() {
  const uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK(panel_crc16(digits, 9) == 0x4B37);  // the CRC-16/MODBUS check value

  // Off: no 5 V, nothing heard.
  PanelListener l;
  uint32_t t = 1000;
  CHECK(!l.power() && l.listening() == PanelType::NONE);
  CHECK(feed(l, frame_a(), t) == 0);

  // Type A: a good frame after noise; a bad CRC counts and is dropped; a gap drops a part frame.
  l.set_setting(PanelSetting::TYPE_A, t);
  CHECK(l.power() && l.listening() == PanelType::A && panel_baud(l.listening()) == 25000);
  std::vector<uint8_t> noisy = {0x00, 0xFF, 0x13};
  CHECK(feed(l, noisy, t) == 0);
  CHECK(feed(l, frame_a(), t) == 1);
  CHECK(l.size() == 24 && l.found() == PanelType::A);
  char line[160];
  panel_describe(PanelType::A, l.frame(), l.size(), line, sizeof(line));
  CHECK(std::strstr(line, "command start") && std::strstr(line, "room 18 C") && std::strstr(line, "thermostat") &&
        std::strstr(line, "pump 1.4-5.0 Hz") && std::strstr(line, "fan 1680-4500 rpm"));
  int8_t room;
  CHECK(panel_a_room(l.frame(), l.size(), &room) && room == 18);
  std::vector<uint8_t> none = frame_a();
  none[3] = 0;  // no sensor: no reading, never 0 C
  CHECK(!panel_a_room(none.data(), none.size(), &room));
  std::vector<uint8_t> bad = frame_a();
  bad[3] = 19;
  CHECK(feed(l, bad, t) == 0 && l.bad() == 1);
  std::vector<uint8_t> a = frame_a();
  std::vector<uint8_t> head(a.begin(), a.begin() + 10), tail(a.begin() + 10, a.end());
  feed(l, head, t);
  t += PanelListener::GAP_MS;
  CHECK(feed(l, tail, t) == 0);
  CHECK(feed(l, frame_a(), t) == 1);

  // Automatic: type A first, then type B after SEARCH_MS; a type B frame locks it; lost after LOST_MS.
  PanelListener au;
  t = 5000;
  au.set_setting(PanelSetting::AUTOMATIC, t);
  CHECK(au.listening() == PanelType::A && au.found() == PanelType::NONE);
  au.tick(t + PanelListener::SEARCH_MS);
  t += PanelListener::SEARCH_MS;
  CHECK(au.listening() == PanelType::B && panel_baud(au.listening()) == 4800);
  CHECK(feed(au, frame_b(), t) == 1 && au.found() == PanelType::B);
  panel_describe(PanelType::B, au.frame(), au.size(), line, sizeof(line));
  CHECK(std::strstr(line, "level 5") && std::strstr(line, "mode heat") && std::strstr(line, "target 21 C"));
  au.tick(t + 5 * PanelListener::SEARCH_MS);
  CHECK(au.listening() == PanelType::B && au.found() == PanelType::B);  // found: it stays
  t += PanelListener::LOST_MS;
  au.tick(t);
  CHECK(au.found() == PanelType::NONE && au.listening() == PanelType::B);
  au.tick(t + PanelListener::SEARCH_MS);
  CHECK(au.listening() == PanelType::A);  // searching again

  // The ring: a repeat counts on the newest entry; a different frame is a new entry, newest first.
  PanelLog pl;
  t = 100000;
  pl.listener().set_setting(PanelSetting::TYPE_A, t);
  CHECK(feed_log(pl, frame_a(), t) == 1);
  CHECK(feed_log(pl, frame_a(), t) == 0);
  std::vector<uint8_t> other = frame_a();
  other[2] = 0x05;  // stop
  uint16_t crc = panel_crc16(other.data(), 22);
  other[22] = uint8_t(crc >> 8), other[23] = uint8_t(crc & 0xFF);
  CHECK(feed_log(pl, other, t) == 1);
  CHECK(pl.frames() == 3 && pl.recent(0)->count == 1 && pl.recent(0)->frame[2] == 0x05);
  CHECK(pl.recent(1)->count == 2 && pl.recent(1)->frame[2] == 0xA0 && pl.recent(2) == nullptr);
  // The board's own reply comes back on the wire: not a panel frame, once.
  pl.sent(frame_a().data(), frame_a().size());
  feed_log(pl, frame_a(), t);
  CHECK(pl.frames() == 3 && pl.recent(0)->frame[2] == 0x05);
  feed_log(pl, frame_a(), t);
  CHECK(pl.frames() == 4);
  for (int i = 0; i < 6; i++) {
    other[3] = uint8_t(i);
    crc = panel_crc16(other.data(), 22);
    other[22] = uint8_t(crc >> 8), other[23] = uint8_t(crc & 0xFF);
    feed_log(pl, other, t);
  }
  CHECK(pl.recent(PanelLog::RING - 1) != nullptr && pl.recent(PanelLog::RING) == nullptr);
  CHECK(pl.recent(0)->frame[3] == 5 && pl.recent(3)->frame[3] == 2);

  printf("panel_listen: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
