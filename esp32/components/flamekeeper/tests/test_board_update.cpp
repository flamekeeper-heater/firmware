// Board firmware updates from the app (PROTOCOL.md): offsets, resume,
// progress reports, the heater-off rule, the checks at the end, timeouts and rollback detection.
#include "fake_heater.h"

#include "../board_update.h"
#include "../http_api.h"

using fk::Mode;
using fk::Result;
using fk::UpdateLast;
using fk::UpdateState;

// Two app slots by their flash address: the board runs from A, an update goes to B.
static const uint32_t SLOT_A = 0x10000, SLOT_B = 0x1D0000;

struct FakeFlash : fk::UpdateFlash {
  uint32_t slot = 1 << 20;
  std::vector<uint8_t> written;
  bool began = false, aborted = false, restarted = false, fail_write = false;
  End end_result = End::OK;
  int ends = 0;
  uint32_t next = SLOT_B;  // the slot that receives an update
  uint32_t slot_size() const override { return slot; }
  uint32_t update_slot() const override { return next; }
  bool begin(uint32_t) override {
    began = true;
    written.clear();
    return true;
  }
  bool write(const uint8_t *d, size_t n) override {
    if (fail_write)
      return false;
    written.insert(written.end(), d, d + n);
    return true;
  }
  End end() override {
    ends++;
    return end_result;
  }
  void abort() override { aborted = true; }
  void restart() override { restarted = true; }
};

struct Rig {
  FakeHeater h;
  fk::Controller c{&h};
  FakeFlash flash;
  fk::BoardUpdate u{c, flash};
  uint32_t now = 1000;
  std::vector<uint8_t> image;
  uint8_t sha[32];
  int saves = 0;
  fk::BoardUpdate::Saved saved{};

  explicit Rig(size_t size = 10000) {
    for (size_t i = 0; i < size; i++)
      image.push_back(uint8_t(i * 7 + 3));
    rehash();
    u.on_save([this](const fk::BoardUpdate::Saved &s) {
      saves++;
      saved = s;
    });
    u.load(nullptr, SLOT_A);
    step(0);
  }
  void rehash() { fk::crypto::sha256({{image.data(), image.size()}}, sha); }
  void step(uint32_t ms) {
    now += ms;
    c.tick(now, false);
    u.loop(now);
  }
  fk::Outcome begin(uint32_t *off) { return u.update_begin(uint32_t(image.size()), sha, off); }
  // Sends image[at, at + n) as one data record (the board sends no answer).
  void send(uint32_t at, size_t n) {
    std::vector<uint8_t> rec = {uint8_t(at), uint8_t(at >> 8), uint8_t(at >> 16), uint8_t(at >> 24)};
    rec.insert(rec.end(), image.begin() + at, image.begin() + at + n);
    u.data(rec.data(), rec.size());
  }
  // Everything from `from`, in 240-byte chunks.
  void send_all(uint32_t from) {
    for (uint32_t at = from; at < image.size(); at += 240)
      send(at, std::min<size_t>(240, image.size() - at));
  }
  // What UPDATE_STATUS would answer: the state and the bytes taken.
  fk::UpdateStatus status() const {
    fk::UpdateStatus st;
    u.update_status(st);
    return st;
  }
};

static void test_full_update() {
  Rig r;
  uint32_t off = 99;
  CHECK(r.begin(&off).accepted() && off == 0);
  CHECK(r.u.running() && r.c.status().board_updating);
  // While the update runs, the board refuses a start from every source.
  CHECK(r.c.set_mode(Mode::HEAT, fk::Source::HOME_ASSISTANT).result == Result::BUSY);
  CHECK(r.c.set_mode(Mode::FAN, fk::Source::PHONE).result == Result::BUSY);
  r.send_all(0);
  CHECK(r.flash.written == r.image);
  fk::UpdateStatus st;
  r.u.update_status(st);
  CHECK(st.state == UpdateState::RECEIVED && st.size == 10000 && st.received == 10000 && st.sha256[0] == r.sha[0]);
  CHECK(r.u.update_finish().accepted());
  CHECK_EQ(r.flash.ends, 1);
  CHECK(r.saved.pending == 1 && r.saved.new_slot == SLOT_B);
  CHECK(r.c.set_mode(Mode::HEAT, fk::Source::PHONE).result == Result::BUSY);  // until the restart
  r.step(4000);  // the first pass after the check of the image, which takes seconds
  CHECK(!r.flash.restarted);
  r.step(1100);
  CHECK(r.flash.restarted);
}

static void test_offsets_and_resume() {
  Rig r;
  uint32_t off;
  CHECK(r.begin(&off).accepted());
  r.send(0, 240);
  CHECK(r.status().received == 240);
  // The board ignores a repeat and a gap. UPDATE_STATUS still shows 240, and the app
  // sends again from there.
  r.send(0, 240);
  r.send(480, 240);
  CHECK(r.status().received == 240 && r.status().state == UpdateState::RECEIVING);
  r.send(240, 240);
  CHECK(r.status().received == 480);
  // The board ignores a record that is too short, empty or past the end.
  uint8_t tiny[3] = {0, 0, 0};
  r.u.data(tiny, 3);
  uint8_t empty[4] = {0xE0, 0x01, 0, 0};  // offset 480, no bytes
  r.u.data(empty, 4);
  CHECK(r.status().received == 480);
  r.send_all(480);
  CHECK(r.status().received == 10000 && r.status().state == UpdateState::RECEIVED);
  r.send(9760, 240);  // after the last byte: nothing taken
  CHECK(r.flash.written == r.image);
  CHECK(r.u.update_finish().accepted());

  // The link drops halfway: UPDATE_BEGIN again with the same image resumes, from any phone.
  Rig q;
  CHECK(q.begin(&off).accepted());
  q.send_all(0);
  q.u.update_abort();
  CHECK(q.begin(&off).accepted() && off == 0);
  q.send(0, 240);
  q.send(240, 240);
  q.step(20000);
  CHECK(q.begin(&off).accepted() && off == 480);
  q.send_all(480);
  CHECK(q.status().received == 10000);
  CHECK(q.status().state == UpdateState::RECEIVED);
}

static void test_heater_rules() {
  Rig r;
  uint32_t off;
  // The heater runs: refused.
  r.h.st.state = fk::HeaterState::HEATING;
  CHECK(r.begin(&off).result == Result::NOT_OFF);
  r.h.st.state = fk::HeaterState::COOLING;
  CHECK(r.begin(&off).result == Result::NOT_OFF);
  // The heater's own update: busy.
  r.h.st.state = fk::HeaterState::OFF;
  r.h.st.update_running = true;
  CHECK(r.begin(&off).result == Result::BUSY);
  r.h.st.update_running = false;
  // A requested run: refused (the thermostat can hold the heater off).
  CHECK(r.c.set_mode(Mode::FAN, fk::Source::PHONE).accepted());
  r.step(100);
  CHECK(r.begin(&off).result == Result::NOT_OFF);
  CHECK(r.c.set_mode(Mode::OFF, fk::Source::PHONE).accepted());
  r.step(100);
  // No reply from the heater at all: allowed.
  r.h.st.answering = false;
  r.h.st.state = fk::HeaterState::UNKNOWN;
  CHECK(r.begin(&off).accepted());
  r.u.update_abort();
  CHECK(!r.u.running() && !r.c.status().board_updating && r.flash.aborted);
  fk::UpdateStatus st;
  r.u.update_status(st);
  CHECK(st.state == UpdateState::NONE && st.last == UpdateLast::DROPPED);
  // The board allows starts again (the heater refuses for its own reasons).
  r.h.st.answering = true;
  r.h.st.state = fk::HeaterState::OFF;
  CHECK(r.c.set_mode(Mode::FAN, fk::Source::PHONE).accepted());
}

static void test_sizes_and_kept_image() {
  Rig r;
  uint32_t off;
  r.flash.slot = 5000;
  CHECK(r.begin(&off).result == Result::TOO_BIG);
  r.flash.slot = 1 << 20;
  CHECK(r.u.update_begin(0, r.sha, &off).result == Result::OUT_OF_RANGE);
  CHECK(r.begin(&off).accepted());
  r.send(0, 240);
  // A different image while the board keeps this one: busy, for any quiet time (no takeover).
  uint8_t other[32] = {1};
  CHECK(r.u.update_begin(4000, other, &off).result == Result::BUSY);
  r.step(61000);
  CHECK(r.u.update_begin(4000, other, &off).result == Result::BUSY);
  fk::UpdateStatus st;
  r.u.update_status(st);
  CHECK(st.size == 10000 && st.received == 240);
  // No data for 5 minutes: the board drops the update, allows starts, and accepts another image.
  r.step(299000 - 61000);
  CHECK(r.u.running());
  r.step(2000);
  CHECK(!r.u.running() && !r.c.status().board_updating);
  r.u.update_status(st);
  CHECK(st.last == UpdateLast::DROPPED);
}

static void test_finish_checks() {
  {
    Rig r;
    uint32_t off;
    CHECK(r.u.update_finish().result == Result::REFUSED);  // nothing under way
    CHECK(r.begin(&off).accepted());
    r.send(0, 240);
    CHECK(r.u.update_finish().result == Result::HASH_MISMATCH);  // bytes missing: kept
    CHECK(r.u.running());
    r.send_all(240);
    // The heater runs at the end (it did not answer at the start): refused, and the board
    // keeps the update.
    r.h.st.state = fk::HeaterState::HEATING;
    CHECK(r.u.update_finish().result == Result::NOT_OFF);
    CHECK(r.u.running());
    r.h.st.state = fk::HeaterState::OFF;
    // Not signed by a trusted key: dropped.
    r.flash.end_result = fk::UpdateFlash::End::BAD_IMAGE;
    CHECK(r.u.update_finish().result == Result::BAD_IMAGE);
    CHECK(!r.u.running() && !r.c.status().board_updating);
    r.step(5000);
    CHECK(!r.flash.restarted);
  }
  {
    // The bytes are not the announced image: the board drops them before the slot writer
    // gets the end.
    Rig r;
    uint32_t off;
    uint8_t announced[32];
    std::memcpy(announced, r.sha, 32);
    CHECK(r.begin(&off).accepted());
    r.image[5000] ^= 0xFF;
    r.send_all(0);
    CHECK(r.u.update_finish().result == Result::HASH_MISMATCH);
    CHECK(!r.u.running() && r.flash.ends == 0 && r.flash.aborted);
    fk::UpdateStatus st;
    r.u.update_status(st);
    CHECK(st.last == UpdateLast::DROPPED);
  }
  {
    // A flash write fails: dropped at once, reported.
    Rig r;
    uint32_t off;
    CHECK(r.begin(&off).accepted());
    r.flash.fail_write = true;
    r.send(0, 240);
    CHECK(r.status().state == UpdateState::NONE && r.status().last == UpdateLast::DROPPED && !r.u.running());
  }
}

static void test_restart_outcome() {
  // The update goes to slot B. The board starts from slot B and confirms itself after 60 s. The same
  // applies when the update installs the running build again (same version, same build time).
  {
    Rig r;
    fk::BoardUpdate::Saved s = r.saved;
    s.check = fk::BoardUpdate::SAVED_CHECK;
    s.pending = 1;
    s.new_slot = SLOT_B;
    FakeFlash f2;
    fk::BoardUpdate after{r.c, f2};
    fk::BoardUpdate::Saved got{};
    after.on_save([&](const fk::BoardUpdate::Saved &x) { got = x; });
    after.load(&s, SLOT_B);
    after.loop(5000);
    fk::UpdateStatus st;
    after.update_status(st);
    CHECK(st.last == UpdateLast::NOTHING);
    after.loop(65000);
    after.update_status(st);
    CHECK(st.last == UpdateLast::INSTALLED && got.pending == 0);
  }
  // The board ran for minutes before the update. In the second before the restart, the running build
  // does not confirm the new one: if that does not start, the result is "went back".
  {
    Rig r;
    r.step(180000);
    CHECK(r.u.stream_begin(uint32_t(r.image.size())).accepted());
    CHECK(r.u.stream_data(r.image.data(), r.image.size()).accepted());
    r.step(3000);
    r.step(1100);
    CHECK(r.flash.restarted && r.saved.pending == 1 && r.saved.last == uint8_t(UpdateLast::NOTHING));
    FakeFlash f2;
    fk::BoardUpdate after{r.c, f2};
    after.load(&r.saved, SLOT_A);
    fk::UpdateStatus st;
    after.update_status(st);
    CHECK(st.last == UpdateLast::ROLLED_BACK);
  }
  // The board runs from slot A again: the installed build did not start.
  {
    Rig r;
    fk::BoardUpdate::Saved s{};
    s.check = fk::BoardUpdate::SAVED_CHECK;
    s.pending = 1;
    s.new_slot = SLOT_B;
    FakeFlash f2;
    fk::BoardUpdate after{r.c, f2};
    fk::BoardUpdate::Saved got{};
    after.on_save([&](const fk::BoardUpdate::Saved &x) { got = x; });
    after.load(&s, SLOT_A);
    fk::UpdateStatus st;
    after.update_status(st);
    CHECK(st.last == UpdateLast::ROLLED_BACK && got.pending == 0 && got.last == uint8_t(UpdateLast::ROLLED_BACK));
    // A refused UPDATE_BEGIN leaves the last result alone; only an accepted one clears it.
    after.loop(1000);
    uint8_t sha[32] = {};
    uint32_t off;
    r.h.st.state = fk::HeaterState::HEATING;
    CHECK(after.update_begin(1000, sha, &off).result == fk::Result::NOT_OFF);
    f2.slot = 10;
    r.h.st.state = fk::HeaterState::OFF;
    CHECK(after.update_begin(1000, sha, &off).result == fk::Result::TOO_BIG);
    after.update_status(st);
    CHECK(st.last == UpdateLast::ROLLED_BACK);
    f2.slot = 1 << 20;
    CHECK(after.update_begin(1000, sha, &off).accepted());
    after.update_status(st);
    CHECK(st.last == UpdateLast::NOTHING);
  }
}

// POST /update: the same update through the HTTP API.
struct WebRig : Rig {
  fk::HttpApi api{c, [](uint8_t *out, size_t n) { std::memset(out, 7, n); }, nullptr, nullptr};
  fk::HttpApi::Request req;

  WebRig() {
    api.set_on(true);
    api.set_updates(&u);
    char token[fk::HttpApi::TEXT_SIZE + 1];
    api.new_token(token);
    req.method = fk::webapi::Method::POST;
    req.path = "/api/http/v1/update";
    req.content_type = "application/octet-stream";
    req.authorization = std::string("Bearer ") + token;
  }
  fk::HttpApi::Reply start() { return api.update_begin(req, uint32_t(image.size())); }
  // The bytes [at, end) in parts, as the board reads them; the first answer that is not 200, else the last.
  fk::HttpApi::Reply upload(size_t at, size_t end) {
    fk::HttpApi::Reply x;
    for (; at < end && x.status == 200; at += 4096)
      x = api.update_data(image.data() + at, std::min<size_t>(4096, end - at));
    return x;
  }
  bool idle() { return !u.running() && !c.status().board_updating; }
};

static bool says(const fk::HttpApi::Reply &x, int status, const char *part) {
  return x.status == status && x.body.find(part) != std::string::npos;
}

static void test_http_update() {
  {
    WebRig r;
    CHECK(fk::HttpApi::is_update(r.req));
    CHECK_EQ(r.start().status, 200);
    CHECK(r.c.set_mode(Mode::HEAT, fk::Source::HOME_ASSISTANT).result == Result::BUSY);
    CHECK_EQ(r.upload(0, 4096).status, 200);
    CHECK(r.api.status_json().find("\"update\":{\"state\":\"receiving\",\"percent\":40,") != std::string::npos);
    // One update at a time: a phone cannot start one, and its data does not enter this image.
    uint32_t off;
    CHECK(r.begin(&off).result == Result::BUSY);
    r.send(4096, 240);
    CHECK(r.status().received == 4096);
    CHECK(says(r.start(), 409, "\"result\":34"));
    CHECK_EQ(r.upload(4096, r.image.size()).status, 200);
    CHECK(r.flash.written == r.image && r.flash.ends == 1 && r.saved.pending == 1);
  }
  {
    // Not signed by a trusted key: refused, nothing selected, starts permitted again.
    WebRig r;
    r.flash.end_result = fk::UpdateFlash::End::BAD_IMAGE;
    CHECK_EQ(r.start().status, 200);
    CHECK(says(r.upload(0, r.image.size()), 409, "\"result\":44"));
    r.step(5000);
    CHECK(r.idle() && !r.flash.restarted && r.saved.pending == 0);
  }
  {
    // The heater runs: refused at the start. It runs at the end (it did not answer at the start):
    // refused, and the board drops the image.
    WebRig r;
    r.h.st.state = fk::HeaterState::COOLING;
    CHECK(says(r.start(), 409, "\"result\":32") && !r.flash.began);
    r.h.st.answering = false;
    CHECK_EQ(r.start().status, 200);
    r.h.st.answering = true;
    CHECK(says(r.upload(0, r.image.size()), 409, "\"result\":32"));
    CHECK(r.idle() && r.flash.ends == 0);
  }
  {
    // A cut upload: the running build stays, and the next upload starts from 0.
    WebRig r;
    CHECK_EQ(r.start().status, 200);
    CHECK_EQ(r.upload(0, 8192).status, 200);
    CHECK(says(r.api.update_stalled(), 408, "upload_stalled"));
    CHECK(r.idle() && r.flash.aborted && r.flash.ends == 0 && r.saved.pending == 0);
    CHECK_EQ(r.start().status, 200);
    CHECK_EQ(r.upload(0, r.image.size()).status, 200);
    CHECK(r.flash.written == r.image);
  }
  {
    // A phone stops the upload and starts its own: the rest of the upload does not touch it.
    WebRig r;
    uint32_t off;
    CHECK_EQ(r.start().status, 200);
    r.u.update_abort();
    CHECK(r.begin(&off).accepted());
    CHECK_EQ(r.upload(0, 4096).status, 409);
    r.api.update_stalled();
    CHECK(r.u.running() && r.status().received == 0);
  }
}

// Who can send an update: the token as for the rest of the API, and never a page from another
// website (a browser sends these content types, or none, without asking the board).
static void test_http_update_access() {
  WebRig r;
  const std::string token = r.req.authorization;
  r.req.authorization = "";
  CHECK_EQ(r.start().status, 401);
  r.api.set_token_required(false);
  for (const char *type : {"", "text/plain", "application/x-www-form-urlencoded", "multipart/form-data"}) {
    r.req.content_type = type;
    CHECK_EQ(r.start().status, 400);
  }
  CHECK(!r.flash.began);
  r.req.content_type = "application/octet-stream";
  CHECK_EQ(r.start().status, 200);
  r.api.update_stalled();
  r.api.set_on(false);
  r.req.authorization = token;
  CHECK_EQ(r.start().status, 503);
}

int main() {
  test_full_update();
  test_offsets_and_resume();
  test_heater_rules();
  test_sizes_and_kept_image();
  test_finish_checks();
  test_restart_outcome();
  test_http_update();
  test_http_update_access();
  return report("board_update");
}
