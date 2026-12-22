// The safety-MCU updater against a simulated STM32G030 (sim_stm32.h): the AN3155 commands, a whole
// update through the link client, the refusals, a wrong chip, blocks that read back wrong, a power
// loss mid-write and the update after it (also after a restart of the ESP32), lost and garbled
// bytes, pages 30 and 31 never touched, and the option bytes.
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "../bytes.h"
#include "../link_client.h"
#include "../mcu_update.h"
#include "../stm32_boot.h"
#include "fake_heater.h"
#include "sim_stm32.h"

using fk::McuJob;
using fk::Result;
using Boot = fk::Stm32Boot;

static std::vector<uint8_t> make_image(uint32_t size, uint8_t minor, uint32_t seed) {
  std::vector<uint8_t> v(size);
  uint32_t x = seed;
  for (auto &b : v) {
    x = x * 1103515245u + 12345u;
    b = uint8_t(x >> 16);
  }
  fk::put_u32(v.data(), 0x20002000u);      // the initial stack pointer
  fk::put_u32(v.data() + 4, 0x080000C1u);  // the reset handler (Thumb)
  v[0x100] = 0;
  v[0x101] = minor;
  v[0x102] = 0;
  return v;
}

static const uint32_t CONFIGURED_OPTR = 0xDEFEE1AAu;  // WDG-1 on the factory value

struct Rig {
  SimStm32 mcu;
  fk::McuUpdate upd{&mcu};
  fk::LinkClient client{&mcu};
  std::vector<uint8_t> old_image = make_image(12 * 1024, 1, 1);
  std::vector<uint8_t> image;
  std::vector<int> saves;
  uint32_t t = 1000;

  explicit Rig(uint32_t size = 10 * 1024 + 104, uint32_t optr = CONFIGURED_OPTR, size_t status_len = LINK_STATUS_SIZE) {
    mcu.app_status_len = status_len;
    mcu.fill_saved_pages();
    mcu.program_app(old_image);
    mcu.set_optr(optr);
    mcu.power_on();
    image = make_image(size, 2, 2);
    upd.set_image(image.data(), uint32_t(image.size()), image.data() + 0x100);
    upd.on_save([this](bool p) { saves.push_back(p ? 1 : 0); });
    client.set_mcu_updater(&upd);
    run(1000);
  }
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      t++;
      mcu.tick(t);
      client.loop(t);
    }
  }
  // Runs until the updater stops (at most ms); true when it did.
  bool finish(uint32_t ms = 120000) {
    for (uint32_t i = 0; i < ms; i++) {
      if (!upd.running())
        return true;
      run(1);
    }
    return !upd.running();
  }
  bool flash_matches() const {
    const uint32_t end = uint32_t((image.size() + 2047) / 2048 * 2048);
    for (uint32_t i = 0; i < end; i++)
      if (mcu.flash[i] != (i < image.size() ? image[i] : 0xFF))
        return false;
    return true;
  }
  fk::HeaterStatus st() {
    fk::HeaterStatus s;
    client.read_status(s);
    return s;
  }
  bool runs(uint8_t minor) const { return client.up() && client.info().version[1] == minor; }
  std::string text() const { return client.firmware_update_text(); }
};

static bool contains(const std::string &s, const char *what) { return s.find(what) != std::string::npos; }

// ---------------------------------------------------------------- the AN3155 commands

static void test_commands() {
  SimStm32 m;
  m.fill_saved_pages();
  m.set_optr(CONFIGURED_OPTR);
  m.power_on();
  Boot b(&m);
  uint32_t t = 0;
  auto wait = [&]() {
    Boot::Status s;
    for (int i = 0; i < 5000; i++) {
      t++;
      m.tick(t);
      if ((s = b.poll(t)) != Boot::Status::BUSY)
        return s;
    }
    return Boot::Status::BUSY;
  };
  CHECK(m.mode == SimStm32::BOOTLOADER);  // blank: EMPTY
  m.bootloader_framing(true);
  b.sync();
  CHECK(wait() == Boot::Status::OK);
  b.get();
  CHECK(wait() == Boot::Status::OK);
  CHECK(b.reply_len() >= 5);
  CHECK(std::memchr(b.reply() + 1, 0x44, b.reply_len() - 1) != nullptr);
  b.get_id();
  CHECK(wait() == Boot::Status::OK);
  CHECK_EQ(b.reply_len(), 2);
  CHECK_EQ(b.reply()[0] << 8 | b.reply()[1], 0x466);

  // Write, read back, erase.
  uint8_t block[256];
  for (int i = 0; i < 256; i++)
    block[i] = uint8_t(i * 7);
  CHECK(b.write(0x08000100, block, 256));
  CHECK(wait() == Boot::Status::OK);
  b.read(0x08000100, 256);
  CHECK(wait() == Boot::Status::OK);
  CHECK_EQ(b.reply_len(), 256);
  CHECK(std::memcmp(b.reply(), block, 256) == 0);
  CHECK(b.write(0x08000100, block, 256));  // not erased: the bootloader refuses
  CHECK(wait() == Boot::Status::NACK);
  uint16_t page0 = 0;
  CHECK(b.erase(&page0, 1));
  CHECK(wait() == Boot::Status::OK);
  CHECK_EQ(m.flash[0x100], 0xFF);
  // The last block below page 30 is the application's.
  CHECK(b.write(0x0800EF00, block, 256));
  CHECK(wait() == Boot::Status::OK);
  b.read(0x1FFF7800, 8);
  CHECK(wait() == Boot::Status::OK);
  CHECK_EQ(fk::get_u32(b.reply()), CONFIGURED_OPTR);
  b.read(0x40000000, 4);  // not memory
  CHECK(wait() == Boot::Status::NACK);

  // Refused before a byte goes out: pages 30 and 31, beyond the application, odd sizes.
  const int sent = m.in_count;
  uint16_t saved[2] = {30, 31};
  CHECK(!b.erase(saved, 1));
  CHECK(!b.erase(saved + 1, 1));
  uint16_t mixed[2] = {5, 30};
  CHECK(!b.erase(mixed, 2));
  CHECK(!b.erase(mixed, 0));
  CHECK(!b.write(0x0800F000, block, 8));
  CHECK(!b.write(0x0800EF08, block, 256));  // runs into page 30
  CHECK(!b.write(0x0800FFF8, block, 8));
  CHECK(!b.write(0x07FFFF00, block, 256));
  CHECK(!b.write(0x08000004, block, 8));    // not on a double word
  CHECK(!b.write(0x08000000, block, 12));
  CHECK(!b.write(0x08000000, block, 0));
  CHECK(!b.write(0x08000000, block, 264));
  CHECK(!b.write(0x1FFF7800, block, 8));    // the option bytes have their own call
  CHECK(!b.write_options(block, 8));         // ...for the whole area only
  CHECK_EQ(m.in_count, sent);
  CHECK(!b.busy());
  CHECK(m.saved_pages_intact());

  // A mangled reply: a stray byte where an ACK belongs.
  m.out.push_back({0x55, true});
  b.get_id();
  CHECK(wait() == Boot::Status::OK);  // the driver drops stale bytes before a command
  b.go(0x08000000);
  CHECK(wait() == Boot::Status::OK);
  CHECK_EQ(m.gos, 1);
}

// ---------------------------------------------------------------- a whole update

static void test_update() {
  Rig r;
  CHECK(r.runs(1));
  CHECK(contains(r.text(), "0.2.0"));  // offered
  CHECK(r.client.capabilities() & fk::cap::FIRMWARE_UPDATE);
  CHECK(r.client.start_firmware_update().accepted());
  CHECK(r.st().update_running);
  CHECK(r.st().state == fk::HeaterState::UPDATING);  // heater state 8 says so (no controller status for it)
  CHECK(r.client.start_firmware_update().result == Result::BUSY);  // one at a time
  r.run(300);
  CHECK(r.st().update_running);
  CHECK(r.st().state == fk::HeaterState::UPDATING);
  CHECK(r.finish());
  CHECK(r.upd.done());
  CHECK(r.flash_matches());
  CHECK(r.mcu.saved_pages_intact());
  CHECK(!r.mcu.saved_touched);
  CHECK(!r.mcu.mass_erased);
  CHECK_EQ(r.mcu.prepares, 1);
  CHECK_EQ(r.mcu.gos, 1);
  CHECK(r.runs(2));
  CHECK(!r.st().update_running);
  CHECK(contains(r.text(), "0.2.0"));
  r.run(300);
  CHECK(r.st().answering);
  // Page 0 erased first and written last, after every other page.
  CHECK(!r.mcu.erase_log.empty() && r.mcu.erase_log[0] == 0);
  CHECK_EQ(r.mcu.erase_log.size(), 6);
  CHECK(!r.mcu.write_log.empty() && r.mcu.write_log.back() < 0x08000800);
  CHECK(r.mcu.write_log[0] >= 0x08000800);
  // The updater sets the unfinished-update flag before the erase, and clears it when HELLO confirms
  // the update.
  CHECK(r.saves.size() == 2 && r.saves[0] == 1 && r.saves[1] == 0);
  CHECK(!r.upd.pending());
  CHECK(r.upd.optr_known());
  CHECK_EQ(r.upd.optr(), CONFIGURED_OPTR);
  CHECK(!r.mcu.reset_low);  // the lines released
  CHECK(!r.mcu.boot_high);
  CHECK(!r.mcu.host_8e1);
  // After the update the MCU refuses nothing: no update agreement stays.
  r.run(6000);
  CHECK(r.client.start_firmware_update().accepted());  // again: asks the MCU again
  CHECK(r.finish());
  CHECK_EQ(r.mcu.prepares, 2);
}

// Exactly 60 KB: every application page, and not one byte more.
static void test_whole_application() {
  Rig r(60 * 1024);
  CHECK(r.client.start_firmware_update().accepted());
  CHECK(r.finish());
  CHECK(r.upd.done());
  CHECK(r.flash_matches());
  CHECK_EQ(r.mcu.erase_log.size(), 30);
  CHECK(r.mcu.saved_pages_intact());
  CHECK(!r.mcu.saved_touched);
}

static void test_refusals() {
  {
    Rig r(60 * 1024 + 8);  // into page 30
    CHECK(r.client.start_firmware_update().result == Result::TOO_BIG);
    CHECK_EQ(r.mcu.prepares, 0);
  }
  {
    Rig r;
    r.image[4] = 0;  // no reset handler
    CHECK(r.client.start_firmware_update().result == Result::BAD_IMAGE);
  }
  {
    Rig r;
    r.mcu.app_state = 6;  // cooling down
    r.run(300);
    CHECK(r.client.start_firmware_update().result == Result::NOT_OFF);
    CHECK_EQ(r.mcu.prepares, 0);
  }
  {
    // Off, but the MCU refuses: still hot.
    Rig r;
    r.mcu.app_hot = true;
    CHECK(r.client.start_firmware_update().accepted());
    CHECK(r.finish(5000));
    CHECK(r.upd.failed());
    CHECK(contains(r.text(), "off and cold"));
    CHECK_EQ(r.mcu.prepares, 1);
    CHECK_EQ(r.mcu.boot_drives + r.mcu.reset_drives, 0);
    CHECK(r.runs(1));
    CHECK(!r.st().update_running);
  }
  {
    // A silent MCU that never agreed to an update from this board: the board does not touch it.
    Rig r;
    r.mcu.power_off();
    r.run(10000);
    CHECK(r.client.start_firmware_update().result == Result::NO_REPLY);
    CHECK_EQ(r.mcu.boot_drives + r.mcu.reset_drives, 0);
  }
  {
    // No updater, or one without an image.
    SimStm32 m;
    fk::LinkClient c(&m);
    CHECK(c.start_firmware_update().result == Result::NOT_SUPPORTED);
    CHECK(!(c.capabilities() & fk::cap::FIRMWARE_UPDATE));
    fk::McuUpdate u(&m);
    c.set_mcu_updater(&u);
    CHECK(c.start_firmware_update().result == Result::NOT_SUPPORTED);
  }
  {
    // UPDATE_PREPARE unanswered (the MCU goes quiet just then).
    Rig r;
    CHECK(r.client.start_firmware_update().accepted());
    r.mcu.power_off();
    CHECK(r.finish(10000));
    CHECK(r.upd.failed());
    CHECK_EQ(r.mcu.boot_drives + r.mcu.reset_drives, 0);
  }
}

// Not a G030: nothing erased, and the old firmware back.
static void test_wrong_chip() {
  Rig r;
  r.mcu.pid = 0x460;
  CHECK(r.client.start_firmware_update().accepted());
  CHECK(r.finish());
  CHECK(r.upd.failed());
  CHECK(contains(r.text(), "0x460"));
  CHECK_EQ(r.mcu.erases + r.mcu.writes, 0);
  CHECK(r.saves.empty());
  r.run(1000);
  CHECK(r.runs(1));
  CHECK(!r.st().update_running);
}

static void test_verify() {
  {
    // One block reads back wrong: the updater erases its page and writes it again.
    Rig r;
    r.mcu.corrupt_write_at = 3;
    CHECK(r.client.start_firmware_update().accepted());
    CHECK(r.finish());
    CHECK(r.upd.done());
    CHECK(r.flash_matches());
    CHECK_EQ(r.mcu.erase_log.size(), 7);
    CHECK(r.runs(2));
  }
  {
    // A page that never reads back right: the updater stops and leaves the heater off and silent.
    Rig r;
    r.mcu.bad_page = 2;
    CHECK(r.client.start_firmware_update().accepted());
    CHECK(r.finish());
    CHECK(r.upd.failed());
    CHECK(contains(r.text(), "0x08001"));
    CHECK(r.upd.pending());
    CHECK(!r.st().update_running);
    CHECK(!r.st().answering);
    CHECK(r.mcu.mode != SimStm32::APP);
    CHECK(!r.mcu.reset_low);
    CHECK(!r.mcu.boot_high);
    CHECK(!r.mcu.host_8e1);
    CHECK(r.mcu.saved_pages_intact());
    // Not again at once: the MCU must be silent for 5 s first.
    CHECK(r.client.start_firmware_update().result == Result::NO_REPLY);
    // The fault goes away (for example, a bad contact): the board continues its own unfinished update.
    r.mcu.bad_page = -1;
    r.run(6000);
    const int prepares = r.mcu.prepares;
    CHECK(r.client.start_firmware_update().accepted());
    CHECK(r.finish());
    CHECK(r.upd.done());
    CHECK_EQ(r.mcu.prepares, prepares);  // nothing to ask: no firmware runs
    CHECK(r.flash_matches());
    CHECK(r.runs(2));
    CHECK(!r.upd.pending());
  }
}

static void test_power_loss() {
  {
    // The MCU loses power mid-write and comes back at once: the update continues.
    Rig r;
    r.mcu.power_loss_write_at = 9;
    CHECK(r.client.start_firmware_update().accepted());
    for (int i = 0; i < 20000 && r.mcu.powered; i++)
      r.run(1);
    CHECK(!r.mcu.powered);
    r.run(50);
    r.mcu.power_on();  // page 0 is erased: EMPTY, so the bootloader runs
    CHECK(r.mcu.mode == SimStm32::BOOTLOADER);
    CHECK(r.finish());
    CHECK(r.upd.done());
    CHECK(r.flash_matches());
    CHECK(r.runs(2));
  }
  {
    // The whole board loses power mid-write: the ESP32 starts again with the update unfinished.
    Rig r;
    r.mcu.power_loss_write_at = 20;
    CHECK(r.client.start_firmware_update().accepted());
    for (int i = 0; i < 20000 && r.mcu.powered; i++)
      r.run(1);
    CHECK(!r.mcu.powered);
    CHECK(r.saves.size() == 1 && r.saves[0] == 1);
    // A new ESP32 start: the saved flag, a new link client.
    fk::McuUpdate upd(&r.mcu);
    upd.set_image(r.image.data(), uint32_t(r.image.size()), r.image.data() + 0x100);
    upd.load(true);
    fk::LinkClient client(&r.mcu);
    client.set_mcu_updater(&upd);
    r.mcu.drive_reset(false);
    r.mcu.drive_boot(false);
    r.mcu.bootloader_framing(false);
    r.mcu.power_on();
    CHECK(r.mcu.mode == SimStm32::BOOTLOADER);  // the half-written image cannot run
    uint32_t t = r.t + 100000;
    auto run = [&](uint32_t ms) {
      for (uint32_t i = 0; i < ms; i++) {
        t++;
        r.mcu.tick(t);
        client.loop(t);
      }
    };
    run(1000);
    CHECK(!client.up());
    CHECK(std::string(client.firmware_update_text()).find("unfinished") != std::string::npos);
    CHECK(client.start_firmware_update().result == Result::NO_REPLY);  // not silent 5 s yet
    run(5000);
    CHECK(client.start_firmware_update().accepted());
    for (int i = 0; i < 120000 && upd.running(); i++)
      run(1);
    CHECK(upd.done());
    CHECK(r.flash_matches());
    CHECK(client.up() && client.info().version[1] == 2);
    CHECK(!upd.pending());
    CHECK(r.mcu.saved_pages_intact());
  }
}

// Lost, garbled and refused bytes on the way: the update still completes.
static void test_link_faults() {
  struct Case {
    const char *name;
    void (*set)(SimStm32 &);
  };
  const Case cases[] = {
      {"first sync byte lost", [](SimStm32 &m) { m.drop_in_at = 1; }},
      {"byte to the MCU lost", [](SimStm32 &m) { m.drop_in_at = 60; }},
      {"byte from the MCU lost", [](SimStm32 &m) { m.drop_out_at = 80; }},
      {"write NACKed", [](SimStm32 &m) { m.nack_write_at = 4; }},
      {"bootloader hangs", [](SimStm32 &m) { m.hang_at_command = 9; }},
      {"go NACKed", [](SimStm32 &m) { m.go_nack = true; }},
  };
  for (const Case &c : cases) {
    Rig r;
    c.set(r.mcu);
    CHECK(r.client.start_firmware_update().accepted());
    CHECK(r.finish());
    if (!r.upd.done())
      std::printf("  %s: %s\n", c.name, r.text().c_str());
    CHECK(r.upd.done());
    CHECK(r.flash_matches());
    CHECK(r.runs(2));
    CHECK(r.mcu.saved_pages_intact());
  }
  {
    // Go is refused, and the EMPTY flag is stale from a power-up with page 0 erased. A reset pulse
    // starts the bootloader again, not the new firmware. The update fails, and the text tells how to
    // recover.
    Rig r;
    r.mcu.go_nack = true;
    r.mcu.empty = true;
    CHECK(r.client.start_firmware_update().accepted());
    CHECK(r.finish());
    CHECK(r.upd.failed());
    CHECK(contains(r.text(), "off and on"));
    CHECK(r.flash_matches());
    r.mcu.power_off();
    r.mcu.power_on();
    r.run(1000);
    CHECK(r.runs(2));
    CHECK(!r.upd.pending());
  }
}

// The image's version and what HELLO reports disagree.
static void test_version_mismatch() {
  Rig r;
  r.image[0x101] = 3;  // the image says 0.3.0, the build declared 0.2.0
  uint8_t declared[3] = {0, 2, 0};
  r.upd.set_image(r.image.data(), uint32_t(r.image.size()), declared);
  CHECK(r.client.start_firmware_update().accepted());
  CHECK(r.finish());
  CHECK(r.upd.failed());
  CHECK(contains(r.text(), "0.3.0"));
  CHECK(!r.upd.pending());  // a firmware runs
}

static void test_option_bytes() {
  {
    Rig r;
    CHECK(r.client.start_mcu_job(McuJob::READ_OPTIONS).accepted());
    CHECK(r.finish());
    CHECK(r.upd.done());
    CHECK_EQ(r.upd.optr(), CONFIGURED_OPTR);
    CHECK(contains(r.text(), "DEFEE1AA"));
    CHECK(contains(r.text(), "as required"));
    CHECK_EQ(r.mcu.erases + r.mcu.writes + r.mcu.option_writes, 0);
    CHECK(r.runs(1));
  }
  {
    // The watchdog in software: written, the chip resets, read back.
    Rig r(10 * 1024, CONFIGURED_OPTR | fk::g030::OPTR_IWDG_SW);
    CHECK(r.client.start_mcu_job(McuJob::WRITE_OPTIONS).accepted());
    CHECK(r.finish());
    if (!r.upd.done())
      std::printf("  options: %s\n", r.text().c_str());
    CHECK(r.upd.done());
    CHECK_EQ(r.mcu.option_writes, 1);
    CHECK_EQ(r.mcu.optr, CONFIGURED_OPTR);
    CHECK(!r.mcu.optverr);
    CHECK_EQ(fk::get_u32(r.mcu.opt + 4), ~CONFIGURED_OPTR);
    CHECK_EQ(fk::get_u32(r.mcu.opt + 0x18), 0x0000001Fu);  // no page write-protected
    CHECK(contains(r.text(), "DEFEE1AA"));
    CHECK_EQ(r.mcu.erases + r.mcu.writes, 0);
    CHECK(r.runs(1));
    CHECK(r.mcu.saved_pages_intact());
  }
  {
    // Already right: nothing written.
    Rig r;
    CHECK(r.client.start_mcu_job(McuJob::WRITE_OPTIONS).accepted());
    CHECK(r.finish());
    CHECK(r.upd.done());
    CHECK_EQ(r.mcu.option_writes, 0);
    CHECK(r.runs(1));
  }
  {
    // ACKed but not taken: the read-back says so.
    Rig r(10 * 1024, CONFIGURED_OPTR | fk::g030::OPTR_IWDG_SW);
    r.mcu.option_write_ignored = true;
    CHECK(r.client.start_mcu_job(McuJob::WRITE_OPTIONS).accepted());
    CHECK(r.finish());
    CHECK(r.upd.failed());
    CHECK(contains(r.text(), "read back"));
    r.run(1000);
    CHECK(r.runs(1));
  }
  {
    // Read-out protection: the bootloader refuses reads; the updater changes nothing.
    Rig r(10 * 1024, (CONFIGURED_OPTR & ~0xFFu) | 0xBB);
    CHECK(r.client.start_mcu_job(McuJob::WRITE_OPTIONS).accepted());
    CHECK(r.finish());
    CHECK(r.upd.failed());
    CHECK(contains(r.text(), "protect"));
    CHECK_EQ(r.mcu.option_writes, 0);
    r.run(1000);
    CHECK(r.runs(1));
  }
  {
    // Factory option bytes (nBOOT_SEL = 1): the chip ignores the BOOT0 pin, and the updater cannot
    // reach the bootloader while a firmware runs. The update fails, and the old firmware runs again.
    Rig r(10 * 1024, SimStm32::FACTORY_OPTR);
    CHECK(r.client.start_firmware_update().accepted());
    CHECK(r.finish());
    CHECK(r.upd.failed());
    CHECK(contains(r.text(), "nBOOT_SEL"));
    CHECK_EQ(r.mcu.erases + r.mcu.writes, 0);
    r.run(1000);
    CHECK(r.runs(1));
  }
}

static void test_controller() {
  Rig r;
  fk::Controller c(&r.client);
  c.tick(r.t, true);
  c.set_board_updating(true);
  CHECK(c.start_firmware_update(fk::Source::HOME_ASSISTANT).result == Result::BUSY);
  c.set_board_updating(false);
  CHECK(c.start_firmware_update(fk::Source::HOME_ASSISTANT).accepted());
  r.run(200);
  c.tick(r.t, true);
  CHECK(c.set_mode(fk::Mode::HEAT, fk::Source::PHONE).result == Result::BUSY);
  CHECK(r.finish());
  r.run(300);
  c.tick(r.t, true);
  CHECK(r.upd.done());
  CHECK(c.set_mode(fk::Mode::HEAT, fk::Source::PHONE).accepted());
}

// What Home Assistant shows through an update ("Safety chip firmware", "Safety chip update status"
// and "...progress", the controller status): offered, writing, installed, failed, not available.
static void test_home_assistant_texts() {
  const fk::Source ha = fk::Source::HOME_ASSISTANT;
  {
    Rig r;
    fk::Controller c(&r.client);
    c.tick(r.t, true);
    CHECK(std::string(fk::heater_firmware_text(r.client)) == "sim safety");
    CHECK(std::string(fk::firmware_update_status(c.status(), r.client)) == "0.2.0 available (the heater runs 0.1.0)");
    CHECK(std::isnan(c.status().update_progress));
    CHECK(c.start_firmware_update(ha).accepted());
    bool writing = false, rising = true;
    float last = -1.0f;
    for (int i = 0; i < 4000 && r.upd.running(); i++) {
      r.run(50);
      c.tick(r.t, true);
      const fk::Status &s = c.status();
      if (!r.upd.running())
        break;
      CHECK(s.update_running && s.state == fk::HeaterState::UPDATING);
      CHECK(std::isfinite(s.update_progress));
      if (s.update_progress < last)
        rising = false;
      last = s.update_progress;
      writing = writing || contains(fk::firmware_update_status(s, r.client), "Writing ");
    }
    CHECK(writing && rising && last > 50.0f);
    r.run(300);
    c.tick(r.t, true);
    CHECK(r.upd.done());
    CHECK(std::string(fk::firmware_update_status(c.status(), r.client)) == "Installed 0.2.0");
    CHECK(!c.status().update_running);
    CHECK(c.status().state == fk::HeaterState::OFF);
  }
  {
    // Refused by the MCU (still hot): the reason, and the old firmware runs on.
    Rig r;
    r.mcu.app_hot = true;
    fk::Controller c(&r.client);
    c.tick(r.t, true);
    CHECK(c.start_firmware_update(ha).accepted());
    CHECK(r.finish(5000));
    c.tick(r.t, true);
    const std::string t = fk::firmware_update_status(c.status(), r.client);
    CHECK(t.rfind("Failed: ", 0) == 0 && contains(t, "off and cold"));
    CHECK(!c.status().update_running);
  }
  {
    // A build without an image: not available, and the controller refuses the button.
    SimStm32 m;
    fk::LinkClient lc(&m);
    fk::McuUpdate u(&m);
    lc.set_mcu_updater(&u);
    fk::Controller c(&lc);
    c.tick(0, true);
    CHECK(std::string(fk::firmware_update_status(c.status(), lc)) == "Not available");
    CHECK(c.start_firmware_update(ha).result == Result::NOT_SUPPORTED);
    CHECK(std::string(fk::heater_firmware_text(lc)) == "Unknown");  // nothing heard yet
  }
}

// ---------------------------------------------------------------- the automatic update (rev A2)

// The board updates the MCU by itself, only when the heater is off and cold and no board update runs.
// It never does so when the build does not switch it on (a build without safety_link's auto_update).
static void test_auto_update() {
  Rig r;
  r.run(70000);
  CHECK_EQ(r.mcu.prepares, 0);  // off unless set
  r.mcu.app_hot = true;         // the heat exchanger at 90 C: the MCU answers "not off"
  r.run(2000);
  r.client.set_auto_update(true);
  r.run(70000);
  // "Not off" is not a try: the board asks again a minute later.
  CHECK(r.mcu.prepares == 2 && !r.upd.running());
  r.mcu.app_state = 3;  // heating, the exchanger cold again
  r.mcu.app_hot = false;
  r.run(65000);
  CHECK_EQ(r.mcu.prepares, 2);
  r.client.set_board_updating(true);  // the board's own update first
  r.mcu.app_state = 1;
  r.run(65000);
  CHECK_EQ(r.mcu.prepares, 2);
  r.client.set_board_updating(false);
  for (int i = 0; i < 10000 && !r.upd.running(); i++)
    r.run(1);
  CHECK(r.st().update_running);
  r.run(100);
  CHECK_EQ(r.mcu.prepares, 3);
  CHECK(r.st().state == fk::HeaterState::UPDATING);
  CHECK(r.finish());
  CHECK(r.upd.done());
  r.run(1000);
  CHECK(r.runs(2));
  r.run(15u * 60u * 1000u);
  CHECK_EQ(r.mcu.prepares, 3);  // up to date: nothing more
  CHECK(!r.st().update_failed);
}

// An MCU of an older build whose Status and Detail records are shorter: the link comes up (HELLO),
// the records do not decode, so the board neither controls the heater nor shows it answering. The
// update still goes on: the MCU itself judges off and cold at UPDATE_PREPARE.
static void test_auto_update_across_status_size() {
  Rig r(10 * 1024 + 104, CONFIGURED_OPTR, LINK_STATUS_SIZE - 3);
  r.mcu.app_detail_len = LINK_DETAIL_SIZE - 4;  // an older build's Detail record, too short to read
  r.mcu.app_hot = true;
  r.client.set_auto_update(true);
  r.run(2000);
  CHECK(!r.st().answering);
  CHECK_EQ(r.mcu.prepares, 1);  // refused while hot: "not off", asked again later
  CHECK(!r.upd.running());
  r.mcu.app_hot = false;
  for (int i = 0; i < 70000 && !r.upd.running(); i++)
    r.run(1);
  CHECK(r.upd.running());
  r.run(100);
  CHECK_EQ(r.mcu.prepares, 2);
  r.mcu.app_status_len = LINK_STATUS_SIZE;  // the new image sends the full records
  r.mcu.app_detail_len = LINK_DETAIL_SIZE;
  CHECK(r.finish());
  CHECK(r.upd.done());
  r.run(2000);
  CHECK(r.runs(2) && r.st().answering);
}

// Three tries, 1 and 10 minutes apart, then it gives up (alert bit 14) until an update works.
static void test_auto_gives_up() {
  Rig r;
  r.mcu.pid = 0x460;  // every try fails before anything is erased: the old firmware runs on
  r.client.set_auto_update(true);
  r.run(1000);
  CHECK_EQ(r.mcu.prepares, 1);
  CHECK(r.finish());
  r.run(55000);
  CHECK_EQ(r.mcu.prepares, 1);  // the pause
  r.run(10000);
  CHECK_EQ(r.mcu.prepares, 2);
  CHECK(r.finish());
  r.run(9u * 60u * 1000u);
  CHECK_EQ(r.mcu.prepares, 2);
  r.run(60u * 1000u);
  CHECK_EQ(r.mcu.prepares, 3);
  CHECK(r.finish());
  CHECK(!r.st().update_failed);  // not before HELLO had its minute
  r.run(65000);
  CHECK(r.st().update_failed);
  CHECK(r.runs(1));  // the heater still runs its previous firmware
  r.run(60u * 60u * 1000u);
  CHECK_EQ(r.mcu.prepares, 3);  // given up
  // An update that works (Home Assistant's button, or the next restart's tries) clears it.
  r.mcu.pid = 0x466;
  CHECK(r.client.start_firmware_update().accepted());
  CHECK(r.finish());
  r.run(2000);
  CHECK(r.runs(2));
  CHECK(!r.st().update_failed);
}

// The whole board loses power mid-write: after the restart the board continues its unfinished update
// by itself, when the MCU (left in its bootloader) is silent for 5 s.
static void test_auto_power_loss() {
  Rig r;
  r.client.set_auto_update(true);
  r.mcu.power_loss_write_at = 20;
  for (int i = 0; i < 20000 && r.mcu.powered; i++)
    r.run(1);
  CHECK(!r.mcu.powered);
  fk::McuUpdate upd(&r.mcu);
  upd.set_image(r.image.data(), uint32_t(r.image.size()), r.image.data() + 0x100);
  upd.load(true);
  fk::LinkClient client(&r.mcu);
  client.set_mcu_updater(&upd);
  client.set_auto_update(true);
  r.mcu.drive_reset(false);
  r.mcu.drive_boot(false);
  r.mcu.bootloader_framing(false);
  r.mcu.power_on();
  uint32_t t = r.t + 100000;
  auto run = [&](uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      t++;
      r.mcu.tick(t);
      client.loop(t);
    }
  };
  run(4000);
  CHECK(!upd.running() && !upd.done());  // not silent 5 s yet
  run(1500);
  CHECK(upd.running() || upd.done());  // continued by itself, without UPDATE_PREPARE (no firmware runs)
  for (int i = 0; i < 120000 && upd.running(); i++)
    run(1);
  CHECK(upd.done());
  run(1000);
  CHECK(r.flash_matches());
  CHECK(client.up() && client.info().version[1] == 2);
}

// ---------------------------------------------------------------- the first install (WDG-17)

// A new start of the ESP32 against the chip of r: a power-on reset or not. No pin is ever driven.
struct Start {
  SimStm32 &mcu;
  fk::McuUpdate upd;
  fk::LinkClient client;
  uint32_t t;
  fk::McuUpdate::ProbeRecord saved{};
  int saves = 0;
  static const uint8_t POWER_ON = 1, USB = 11;  // esp_reset_reason_t
  Start(Rig &r, bool power_on, const fk::McuUpdate::ProbeRecord *before = nullptr)
      : mcu(r.mcu), upd(&r.mcu), client(&r.mcu), t(r.t + 100000) {
    upd.set_image(r.image.data(), uint32_t(r.image.size()), r.image.data() + 0x100);
    if (before != nullptr)
      upd.load_record(*before);
    upd.on_record([this](const fk::McuUpdate::ProbeRecord &rec) {
      saved = rec;
      saves++;
    });
    upd.note_start(power_on ? POWER_ON : USB, power_on);
    client.set_mcu_updater(&upd);
    client.set_first_install_probe(power_on);
    if (power_on)
      mcu.power_on();
  }
  std::string record() const {
    char text[256];
    upd.record_text(text, sizeof(text));
    return text;
  }
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      t++;
      mcu.tick(t);
      client.loop(t);
    }
  }
  bool no_pins() const { return mcu.boot_drives == 0 && mcu.reset_drives == 0; }
};

static void blank(Rig &r, uint32_t optr) {
  std::memset(r.mcu.flash, 0xFF, 30 * 2048);
  r.mcu.set_optr(optr);
  r.mcu.power_off();
  r.mcu.boot_drives = r.mcu.reset_drives = 0;
}

static void test_first_install() {
  {
    // A blank chip: the option bytes, then the image, with no pin.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    Start s(r, true);
    std::vector<std::string> notes;
    s.upd.on_option_note([&](const char *line) { notes.push_back(line); });
    s.run(60000);
    CHECK(s.upd.done());
    CHECK_EQ(notes.size(), 15u);  // each double word but FLASH_OPTR
    CHECK(notes.size() > 2 && notes[2] == "Option word +0x18 reads 0000001F FFFFFFE0, FF00FF3F 00FF00C0 sent");
    CHECK_EQ(r.mcu.option_writes, 1);
    CHECK_EQ(r.mcu.optr, CONFIGURED_OPTR);
    CHECK_EQ(fk::get_u32(r.mcu.opt + 4), ~CONFIGURED_OPTR);
    CHECK_EQ(fk::get_u32(r.mcu.opt + 0x18), 0x0000001Fu);  // no page write-protected
    CHECK(r.flash_matches());
    CHECK(r.mcu.saved_pages_intact());
    CHECK(s.client.up() && s.client.info().version[1] == 2);
    CHECK(s.no_pins());
    CHECK_EQ(s.saved.result, fk::McuUpdate::ProbeRecord::DONE);
    CHECK_EQ(s.saved.starts[0], 0x81);
    CHECK_EQ(s.saved.optr, SimStm32::FACTORY_OPTR);
    CHECK_EQ(s.saved.page0, 1);
    CHECK(contains(s.record(), "power-on+probe"));
    CHECK(contains(s.record(), "FLASH_OPTR 0xDFFFE1AA, page 0 erased, re-sync after the option write: 0 stray"));
  }
  {
    // A restart while the loader answers: the record says so (the next start must not probe without
    // a power-on, as the loader can be in the middle of a command).
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    Start s(r, true);
    for (int i = 0; i < 60000 && r.mcu.erases == 0; i++)
      s.run(1);
    CHECK_EQ(s.saved.result, fk::McuUpdate::ProbeRecord::RUNNING);
    Start again(r, false, &s.saved);
    CHECK_EQ(again.saved.result, fk::McuUpdate::ProbeRecord::RUNNING);
    CHECK_EQ(again.saved.starts[0], Start::USB);
    CHECK_EQ(again.saved.starts[1], 0x81);
    CHECK(contains(again.record(), "starts usb power-on+probe"));
    CHECK(contains(again.record(), "not finished"));
    CHECK(!again.upd.probe_at_start(false));  // until a power-on
    CHECK(again.upd.probe_at_start(true));
    // The link stays silent: no byte goes into a loader that waits inside a command.
    again.client.set_first_install_probe(false);
    again.client.set_install_unfinished(true);
    const int sent = r.mcu.sent;
    again.run(10000);
    CHECK_EQ(r.mcu.sent, sent);
    fk::HeaterStatus st;
    again.client.read_status(st);
    CHECK(st.install_unfinished && !st.answering);
    uint8_t install = 0;  // USB STATUS: nothing runs until the power-on
    const char *text = "";
    CHECK(again.client.mcu_install(install, text));
    CHECK_EQ(install, fk::McuUpdate::ProbeRecord::FAILED);
    CHECK(contains(text, "switch the board off and on"));
    CHECK(contains(again.client.firmware_update_text(), "switch the board off and on"));
    CHECK(again.client.start_firmware_update().result == Result::NOT_OFF);
    CHECK(again.no_pins());
    // A power-on ends it: the probe installs from where the chip is.
    r.mcu.power_off();
    Start on(r, true, &again.saved);
    on.run(60000);
    CHECK(on.upd.done());
    CHECK(r.flash_matches());
    CHECK_EQ(on.saved.result, fk::McuUpdate::ProbeRecord::DONE);
  }
  {
    // A USB restart of the ESP32 with the MCU blank in its loader: the probe runs and installs.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    r.mcu.power_on();
    fk::McuUpdate::ProbeRecord before{};
    before.result = fk::McuUpdate::ProbeRecord::NO_ANSWER;
    Start s(r, false, &before);
    CHECK(s.upd.probe_at_start(false));
    s.client.set_first_install_probe(true);
    s.run(60000);
    CHECK(s.upd.done());
    CHECK(r.flash_matches());
    CHECK(s.no_pins());
  }
  {
    // A loader at a wrong baud (an autobaud on a glitch): the stray bytes are recorded.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    r.mcu.wrong_baud_reply = 0xE0;
    Start s(r, true);
    s.run(3000);
    CHECK(!s.upd.running() && !s.upd.failed());
    CHECK_EQ(s.saved.result, fk::McuUpdate::ProbeRecord::NO_ANSWER);
    CHECK_EQ(s.saved.stray, fk::McuUpdate::PROBE_TRIES);
    CHECK(contains(s.record(), "no answer, 3 stray bytes E0 E0 E0"));
    CHECK_EQ(r.mcu.option_writes + r.mcu.writes, 0);
    CHECK(s.no_pins());
  }
  {
    // A loader at a wrong baud after its option-load reset: the record keeps the re-sync's bytes, and
    // the next power-up installs the image.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    r.mcu.wrong_baud_after_options = 0xC0;
    Start s(r, true);
    s.run(10000);
    CHECK(s.upd.failed());
    CHECK_EQ(s.saved.result, fk::McuUpdate::ProbeRecord::FAILED);
    CHECK_EQ(s.saved.resync_stray, 15);  // one for each 0x7F: 3 rounds of 5
    CHECK(contains(s.record(), "re-sync after the option write: 15 stray bytes C0 C0 C0 C0"));
    CHECK(contains(s.record(), "step check-options"));
    CHECK(s.no_pins());
    r.mcu.wrong_baud_after_options = -1;
    r.mcu.wrong_baud_reply = -1;
    r.mcu.power_off();
    Start again(r, true, &s.saved);
    again.run(60000);
    CHECK(again.upd.done());
    CHECK(r.flash_matches());
  }
  {
    // A cut after the option write: the image only.
    Rig r;
    blank(r, CONFIGURED_OPTR);
    Start s(r, true);
    s.run(60000);
    CHECK(s.upd.done());
    CHECK_EQ(r.mcu.option_writes, 0);
    CHECK(r.flash_matches());
    CHECK(s.no_pins());
  }
  {
    // A firmware runs (as on the first board): one 0x7F, then the link as always. Nothing else.
    Rig r;
    r.mcu.power_off();
    r.mcu.boot_drives = r.mcu.reset_drives = 0;
    const int erases = r.mcu.erases, writes = r.mcu.writes;
    Start s(r, true);
    s.run(3000);
    CHECK(!s.upd.running() && !s.upd.failed() && !s.upd.done());
    CHECK(s.client.up() && s.client.info().version[1] == 1);
    CHECK_EQ(s.saved.result, fk::McuUpdate::ProbeRecord::NO_ANSWER);
    CHECK_EQ(s.saved.stray, 0);
    CHECK_EQ(r.mcu.erases + r.mcu.writes + r.mcu.option_writes, erases + writes);
    CHECK(s.no_pins());
  }
  {
    // Not a power-on start: no 0x7F, and a blank chip stays as it is.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    Start s(r, false);
    s.run(10000);
    CHECK(!s.upd.running() && !s.upd.done());
    CHECK_EQ(r.mcu.option_writes + r.mcu.writes, 0);
    CHECK(s.no_pins());
  }
  {
    // Not the factory value: nothing written, the MCU stays in its loader.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR & ~fk::g030::OPTR_IWDG_SW);
    Start s(r, true);
    s.run(10000);
    CHECK(s.upd.failed());
    CHECK(contains(s.upd.text(), "factory value"));
    CHECK_EQ(r.mcu.option_writes + r.mcu.erases + r.mcu.writes, 0);
    CHECK(s.no_pins());
  }
  {
    // WDG-7 after a power loss in the option write: RDP level 1, reads refused, nothing written.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    fk::put_u32(r.mcu.opt + 4, 0);
    Start s(r, true);
    s.run(10000);
    CHECK(s.upd.failed());
    CHECK(contains(s.upd.text(), "protection"));
    CHECK_EQ(r.mcu.option_writes + r.mcu.erases + r.mcu.writes, 0);
    CHECK(s.no_pins());
  }
  for (int misreads : {1, 100}) {
    // The option bytes read back with a wrong bit: once, a second read passes; each time, no erase
    // follows, and the record names the double word.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    r.mcu.option_misreads = misreads;
    Start s(r, true);
    s.run(60000);
    CHECK_EQ(r.mcu.option_writes, 1);
    CHECK_EQ(s.upd.done(), misreads == 1);
    if (misreads > 1) {
      CHECK(contains(s.record(), "Failed: option bytes read back DEFEE1AA 21011E45, not DEFEE1AA 21011E55"));
      CHECK_EQ(r.mcu.erases + r.mcu.writes, 0);
    }
  }
  {
    // Pages 0 to 31 write-protected after the option write: a failure that names the word.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    r.mcu.wrp1a_after = 0x001F0000;
    Start s(r, true);
    s.run(60000);
    CHECK(s.upd.failed());
    CHECK(contains(s.record(), "Failed: option word +0x18 protects pages: 001F0000 FFE0FFFF"));
    CHECK_EQ(r.mcu.erases + r.mcu.writes, 0);
  }
  {
    // The option write ACKed but not taken: the read-back refuses, and no erase follows.
    Rig r;
    blank(r, SimStm32::FACTORY_OPTR);
    r.mcu.option_write_ignored = true;
    Start s(r, true);
    s.run(10000);
    CHECK(s.upd.failed());
    CHECK(contains(s.upd.text(), "read back"));
    CHECK_EQ(r.mcu.erases + r.mcu.writes, 0);
    CHECK(s.no_pins());
  }
  {
    // BOOT0 high at power-on with a firmware in flash: the loader answers, Go at once, no write.
    Rig r;
    r.mcu.power_off();
    r.mcu.boot_high = true;
    const int writes = r.mcu.writes;
    Start s(r, true);
    r.mcu.boot_high = false;
    s.run(3000);
    CHECK(s.upd.done());
    CHECK_EQ(r.mcu.gos, 1);
    CHECK_EQ(r.mcu.writes + r.mcu.option_writes + r.mcu.erases, writes);
    CHECK(s.client.up() && s.client.info().version[1] == 1);
    CHECK_EQ(s.saved.result, fk::McuUpdate::ProbeRecord::DONE);  // not "not finished": a restart probes again
    CHECK_EQ(s.saved.page0, 2);
  }
}

// HEATER_UPDATE ("Try again"): a fresh round now, under the same checks; 13 where the board does not
// update its own MCU.
static void test_try_again() {
  {
    Rig r;
    CHECK(r.client.retry_firmware_update().result == Result::NOT_SUPPORTED);  // auto_update off
    CHECK_EQ(r.mcu.prepares, 0);
  }
  Rig r;
  r.mcu.pid = 0x460;
  r.mcu.cool_param = true;
  r.client.set_auto_update(true);
  r.run(13u * 60u * 1000u);  // three tries, then given up
  CHECK(r.st().update_failed);
  CHECK_EQ(r.mcu.prepares, 3);
  r.mcu.pid = 0x466;
  r.mcu.app_hot = true;  // 90 C, at or above "Cooldown to" as read: refused at once
  r.run(1000);
  CHECK(r.client.retry_firmware_update().result == Result::NOT_OFF);
  CHECK_EQ(r.mcu.prepares, 3);
  r.mcu.app_hot = false;
  r.run(1000);
  r.client.set_board_updating(true);
  CHECK(r.client.retry_firmware_update().result == Result::BUSY);
  r.client.set_board_updating(false);
  CHECK(r.client.retry_firmware_update().accepted());
  CHECK(!r.st().update_failed);  // trying again
  CHECK(r.client.retry_firmware_update().result == Result::BUSY);
  CHECK(r.finish());
  r.run(2000);
  CHECK(r.runs(2));
  CHECK(!r.st().update_failed);
  CHECK(r.client.retry_firmware_update().result == Result::REFUSED);  // nothing to do
}

int main() {
  test_commands();
  test_update();
  test_whole_application();
  test_refusals();
  test_wrong_chip();
  test_verify();
  test_power_loss();
  test_link_faults();
  test_version_mismatch();
  test_option_bytes();
  test_controller();
  test_home_assistant_texts();
  test_auto_update();
  test_auto_update_across_status_size();
  test_auto_gives_up();
  test_auto_power_loss();
  test_try_again();
  test_first_install();
  return report("mcu_update");
}
