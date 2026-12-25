// The ESP32 side of the link against a simulated safety MCU built on the shared C codec: start-up,
// the start-number rule from both ends, resets, lost replies, the dead-man, parameters.
#include <cmath>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "../heater_log.h"
#include "../check_names.h"
#include "../link_client.h"
#include "fake_heater.h"

using fk::HeaterState;
using fk::Mode;
using fk::Result;

// A safety MCU: a small burn state machine behind the link callbacks.
struct SimMcu {
  int apply_save = -1;  // PARAM_APPLY's save byte, as last received
  link_start_gate gate;
  link_deadman deadman;
  uint32_t now = 0;
  bool silent = false;  // drops every request (cable unplugged, MCU hung)
  bool no_starts = false;
  uint8_t refuse = LINK_OK;  // the answer to every start, when not LINK_OK
  uint8_t why = 0;           // link_status.fault_detail: the reason of a refusal
  uint8_t major = 0;         // HELLO's link major, when not 0
  uint8_t checks = 0;  // HELLO's checks byte
  int16_t hx = LINK_UNKNOWN_I16;  // the heat exchanger in Status
  bool short_detail = false;      // DETAIL answers a record 2 bytes short (an MCU of another build)
  int set_result = LINK_STORED;   // the answer to PARAM_SET
  uint16_t self_test_failed = 0, self_test_peak_ma = 0;
  uint8_t state = 1;    // the app protocol's heater states
  uint8_t ack = 0, start_result = 0;
  int phase = 0;        // polls spent in the current state
  link_desired last{};
  int polls = 0, deadman_stops = 0, resets = 0;
  uint8_t fault = 0;
  uint8_t client_major = 0;  // from the client's HELLO (the server refuses POLL without it)
  // LNK-13: the two snapshot slots; old_build answers SNAPSHOT as an older MCU build does.
  link_snapshot snap[2]{};
  bool old_build = false;
  int snap_asks = 0;
  struct P {
    uint16_t id;
    int32_t value, staged;
    bool is_staged;
    const char *name;
  };
  std::vector<P> params{{7, 60, 0, false, "Preheat time"}, {0x80, 15, 0, false, "Pump min"}};
  // Id 7: a description in three pieces (120 bytes); id 0x80: none.
  std::string help7 = std::string(100, 'a') + std::string(20, 'b');
  int help_asks = 0;
  // The fault log (capability 15): newest first, at most 32.
  bool has_log = true;
  std::vector<link_fault_entry> log;
  uint8_t log_seq = 0;
  int log_reads = 0, log_clears = 0;
  void log_add(uint8_t fault, uint8_t why) {
    link_fault_entry e{};
    e.kind = LINK_LOG_FAULT;
    e.code = fault;
    e.why = why;
    e.step = 6;
    e.seq = log_seq = uint8_t(log_seq == 255 ? 1 : log_seq + 1);
    e.board_c = 41;
    e.hx = 2513;
    e.supply = 2380;
    e.uptime_s = 3725;
    log.insert(log.begin(), e);
    if (log.size() > 32)
      log.pop_back();
  }

  SimMcu() {
    link_start_gate_init(&gate);
    link_deadman_init(&deadman);
  }
  bool burning() const { return (state >= 2 && state <= 4) || state == 7; }

  void poll(const link_desired *w, link_status *o) {
    polls++;
    last = *w;
    link_deadman_feed(&deadman, now);  // as safety.c: only an accepted POLL feeds the dead-man
    bool off_wanted = w->mode == LINK_MODE_OFF;
    bool start = link_start_gate_check(&gate, w->start, w->mode);
    ack = gate.last;  // the last number it acted on, also the one it records after a reset
    if (start) {
      if (refuse != LINK_OK) {
        start_result = refuse;
      } else if (no_starts || state != 1) {
        start_result = LINK_BUSY;
      } else if (!off_wanted) {
        start_result = LINK_OK;
        state = w->mode == LINK_MODE_PRIME ? 7 : 2;
        phase = 0;
        fault = 0;
      }
    }
    phase++;
    if (state == 2 && phase > 3) {
      state = w->mode == LINK_MODE_FAN ? 4 : 3;
      phase = 0;
    }
    if (off_wanted && (state == 2 || state == 3 || state == 4 || state == 7)) {
      state = 6;
      phase = 0;
    }
    if (state == 6 && phase > 3) {
      state = 1;
      phase = 0;
    }
    o->state = state;
    o->fault = fault;
    o->fault_detail = why;
    o->start_ack = ack;
    o->start_result = start_result;
    o->supply = 1240;
    o->heat_exchanger = hx;
    o->fan_rpm = state == 1 ? 0 : 2800;
    o->power = state == 3 ? uint8_t(1 + (w->power * 99 + 50) / 100) : 0;  // as burn_power_pct()
    // Ignition while starting, stopping while it stops, else the overheat trim.
    o->power_reason = state == 2 ? 3 : state == 6 ? 11 : 8;
    o->overheat_trim = 12;
    o->fuel_trim = -7;                           /* as the pump gets it */
    o->flags = uint8_t((no_starts ? LINK_STATUS_NO_STARTS : 0) | (fault != 0 ? LINK_STATUS_FAULT_LATCHED : 0));
    o->log_seq = log.empty() ? 0 : log.front().seq;
    for (const P &p : params)
      if (p.is_staged)
        o->flags |= LINK_STATUS_PARAMS_STAGED;
  }
  // Time passes on the MCU without polls.
  void tick(uint32_t t) {
    now = t;
    if (link_deadman_expired(&deadman, now, burning())) {
      state = 6;  // burn-off and cooldown on its own
      phase = 0;
      deadman_stops++;
      link_deadman_feed(&deadman, now);
    }
  }
  void flame_out() {
    state = 1;
    fault = 8;
  }
  // An MCU reset: the MCU forgets everything and never resumes.
  void reset() {
    link_start_gate_init(&gate);
    link_deadman_init(&deadman);
    state = 1;
    ack = 0;
    client_major = 0;  // forgotten: no POLL until the next HELLO
    resets++;
  }
};

static void s_info(void *c, link_info *o) {
  SimMcu *m = static_cast<SimMcu *>(c);
  o->kind = LINK_KIND_STM32;
  o->capabilities = LINK_CAP_FAN_ONLY | LINK_CAP_PRIME | LINK_CAP_PRIME_STOP | LINK_CAP_PARAMETERS |
                    (m->has_log ? LINK_CAP_FAULT_LOG : 0);
  o->param_count = uint8_t(m->params.size());
  o->checks = m->checks;
  o->self_test_failed = m->self_test_failed;
  o->self_test_peak_ma = m->self_test_peak_ma;
  if (m->major != 0)
    o->major = m->major;
  strcpy(o->text, "sim 1.0");
}
static void s_poll(void *c, const link_desired *w, link_status *o) { static_cast<SimMcu *>(c)->poll(w, o); }
static void s_detail(void *c, link_detail *o) {
  (void) c;
  o->fan_v = 390;
  o->glow_v = 820;
  o->glow_a = 830;
  o->fan_a = 215;
  o->pump_ma = 340;
  o->board = 412;
  o->co_check_try = 1;
  o->co_check_recover = 1234;
}
static int s_describe(void *c, uint8_t i, link_param_desc *o) {
  SimMcu *m = static_cast<SimMcu *>(c);
  if (i >= m->params.size())
    return LINK_OUT_OF_RANGE;
  o->index = i;
  o->count = uint8_t(m->params.size());
  o->id = m->params[i].id;
  o->unit = 1;
  o->min = 0;
  o->max = 200;
  o->step = 5;
  o->group = i == 0 ? 4 : 2;  // start-up, fuel pump
  o->level = i == 0 ? 1 : 7;  // advanced, then a level this client does not know
  strcpy(o->name, m->params[i].name);
  return LINK_OK;
}
static int s_help(void *c, uint16_t id, const char **text) {
  SimMcu *m = static_cast<SimMcu *>(c);
  m->help_asks++;
  if (id == 7)
    *text = m->help7.c_str();
  else if (id == 0x80)
    *text = "";
  else
    return LINK_OUT_OF_RANGE;
  return LINK_OK;
}
static int s_get(void *c, uint16_t id, link_param_value *o) {
  for (auto &p : static_cast<SimMcu *>(c)->params)
    if (p.id == id) {
      o->id = id;
      o->flags = uint8_t(LINK_PARAM_KNOWN | (p.is_staged ? LINK_PARAM_STAGED : 0));
      o->value = p.value;
      o->staged = p.staged;
      return LINK_OK;
    }
  return LINK_OUT_OF_RANGE;
}
static int s_set(void *c, uint16_t id, int32_t v) {
  for (auto &p : static_cast<SimMcu *>(c)->params)
    if (p.id == id) {
      SimMcu *m = static_cast<SimMcu *>(c);
      if (m->set_result != LINK_STORED)
        return m->set_result;
      p.staged = v;
      p.is_staged = true;
      return LINK_STORED;
    }
  return LINK_OUT_OF_RANGE;
}
static int s_apply(void *c, uint8_t save) {
  static_cast<SimMcu *>(c)->apply_save = save;
  for (auto &p : static_cast<SimMcu *>(c)->params)
    if (p.is_staged) {
      p.value = p.staged;
      p.is_staged = false;
    }
  return LINK_OK;
}
static int s_defaults(void *c) {
  static_cast<SimMcu *>(c)->params[0].value = 60;
  return LINK_OK;
}
static uint8_t s_fault_log(void *c, uint8_t from, link_fault_entry *out, uint8_t *total) {
  SimMcu *m = static_cast<SimMcu *>(c);
  m->log_reads++;
  *total = uint8_t(m->log.size());
  uint8_t got = 0;
  for (size_t i = from; i < m->log.size() && got < LINK_FAULT_LOG_PAGE; i++)
    out[got++] = m->log[i];
  return got;
}
static int s_fault_log_clear(void *c) {
  SimMcu *m = static_cast<SimMcu *>(c);
  m->log.clear();
  m->log_clears++;
  return LINK_OK;
}
static int s_snapshot(void *c, uint8_t which, link_snapshot *out) {
  SimMcu *m = static_cast<SimMcu *>(c);
  m->snap_asks++;
  if (which > 1 || m->snap[which].kind == 0)
    return LINK_OUT_OF_RANGE;
  *out = m->snap[which];
  return LINK_OK;
}
static int s_fault_reset(void *c) {
  static_cast<SimMcu *>(c)->fault = 0;
  return LINK_OK;
}

// The wire: the client's bytes go through a request parser to the server, its replies come back.
struct Wire : fk::LinkTransport {
  SimMcu *mcu;
  link_mcu ops{};
  link_parser rx;
  std::deque<uint8_t> to_client;
  int corrupt_next = 0;
  explicit Wire(SimMcu *m) : mcu(m) {
    link_parser_init(&rx, LINK_REQUEST);
    ops.ctx = m;
    ops.info = s_info;
    ops.poll = s_poll;
    ops.detail = s_detail;
    ops.param_describe = s_describe;
    ops.param_get = s_get;
    ops.param_help = s_help;
    ops.param_set = s_set;
    ops.param_apply = s_apply;
    ops.param_defaults = s_defaults;
    ops.fault_reset = s_fault_reset;
    ops.fault_log = s_fault_log;
    ops.fault_log_clear = s_fault_log_clear;
    ops.snapshot = s_snapshot;
    ops.client_major = &m->client_major;
  }
  void send(const uint8_t *data, size_t len) override {
    if (mcu->silent)
      return;
    for (size_t i = 0; i < len; i++) {
      if (!link_parser_feed(&rx, data[i]))
        continue;
      uint8_t reply[LINK_FRAME_MAX];
      size_t n;
      if (mcu->old_build && link_frame_op(rx.buf) == LINK_OP_SNAPSHOT) {  // its link.c has no such case
        mcu->snap_asks++;
        n = link_build_reply(link_frame_seq(rx.buf), LINK_OP_SNAPSHOT, LINK_UNKNOWN_OP, nullptr, 0, reply);
      } else if (mcu->short_detail && link_frame_op(rx.buf) == LINK_OP_DETAIL) {
        uint8_t d[LINK_DETAIL_SIZE];
        link_detail full;
        link_detail_unknown(&full);
        full.board = 300;
        link_encode_detail(&full, d);
        n = link_build_reply(link_frame_seq(rx.buf), LINK_OP_DETAIL, LINK_OK, d, LINK_DETAIL_SIZE - 2, reply);
      } else {
        n = link_server_handle(&ops, rx.buf, reply);
      }
      if (corrupt_next > 0) {
        corrupt_next--;
        reply[n - 1] ^= 0xFF;
      }
      to_client.insert(to_client.end(), reply, reply + n);
    }
  }
  int read() override {
    if (to_client.empty())
      return -1;
    int c = to_client.front();
    to_client.pop_front();
    return c;
  }
};

struct Rig {
  SimMcu mcu;
  Wire wire{&mcu};
  fk::LinkClient client{&wire};
  uint32_t t = 1000;
  // Runs the client (and the MCU's clock) for ms milliseconds in 10 ms steps.
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 10) {
      t += 10;
      mcu.tick(t);
      client.loop(t);
    }
  }
  fk::HeaterStatus st() {
    fk::HeaterStatus s;
    client.read_status(s);
    return s;
  }
};

static void test_startup() {
  Rig r;
  CHECK(!r.client.up());
  CHECK(r.st().control == fk::ControlStatus::NO_REPLY);  // nothing heard yet
  r.run(50);
  CHECK(r.client.up());
  CHECK(std::strcmp(r.client.firmware_text(), "sim 1.0") == 0);
  r.run(2000);
  CHECK(r.mcu.polls >= 15);  // about 10 a second
  CHECK_EQ(r.mcu.last.flags, 0);
  CHECK(r.st().control == fk::ControlStatus::IDLE);
  fk::HeaterStatus s = r.st();
  CHECK(s.answering);
  CHECK(s.state == HeaterState::OFF);
  CHECK(s.supply_v == 12.4f);
  CHECK(s.fan_v == 3.9f);
  CHECK(s.glow_a == 8.3f);
  CHECK(s.fan_a == 2.15f);       // 0.01 A on the link
  CHECK(s.pump_a == 0.34f);      // mA on the link
  CHECK(s.board_temp_c == 41.2f);  // 0.1 C on the link
  CHECK(std::isnan(s.co_ppm));  // this MCU does not report it
  // The parameter table comes over the link.
  CHECK(r.client.capabilities() & fk::cap::PARAMETERS);
  CHECK(r.client.capabilities() & fk::cap::FAN_ONLY);
  CHECK_EQ(r.client.param_count(), 2);
  fk::ParamInfo pi;
  CHECK(r.client.param_info(1, pi) && pi.id == 0x80 && std::strcmp(pi.name, "Pump min") == 0);
  CHECK(pi.group == fk::ParamGroup::FUEL_PUMP);
  CHECK(pi.level == fk::ParamLevel::EXPERT);  // an unknown level shows as expert
  CHECK(r.client.param_info(0, pi) && pi.group == fk::ParamGroup::START_UP && pi.level == fk::ParamLevel::ADVANCED);
  fk::ParamValue pv;
  CHECK(r.client.param_get(7, pv) && pv.known && pv.value == 60);
  // The descriptions come too, in pieces, once.
  CHECK(r.client.param_help(7) == r.mcu.help7);
  CHECK(std::string(r.client.param_help(0x80)).empty());
  CHECK(std::string(r.client.param_help(99)).empty());
  CHECK_EQ(r.mcu.help_asks, 3 + 1);
  r.run(5000);
  CHECK_EQ(r.mcu.help_asks, 4);
}

// The target by phase: the MCU's Ignition power until the flame, its Fan cooldown while it stops.
static void test_phase_target() {
  Rig r;
  r.mcu.params.push_back({0x15, 30, 0, false, "Fan cooldown"});
  r.mcu.params.push_back({0x26, 20, 0, false, "Ignition power"});
  r.run(800);  // HELLO, the table and its values
  CHECK(r.client.set_power_demand(60).accepted());
  CHECK(r.client.set_mode(Mode::HEAT).accepted());
  r.run(150);
  CHECK(r.mcu.state == 2);
  CHECK(r.st().state == HeaterState::STARTING && r.st().target_pct == 20 && r.st().power_reason == 3);
  CHECK(r.client.ignition_power() == 20);  // as read, not the default
  r.run(1000);
  CHECK(r.mcu.state == 3 && r.st().target_pct == 60);
  CHECK(r.client.set_mode(Mode::OFF).accepted());
  r.run(150);
  CHECK(r.mcu.state == 6);
  CHECK(r.st().target_pct == 30 && r.st().power_reason == 11);
}

static void test_start_rule() {
  Rig r;
  r.run(500);
  CHECK(r.client.set_power_demand(40).accepted());
  CHECK(r.client.set_mode(Mode::HEAT).accepted());
  // Asked, not reported yet: the heater still says off, the control status is STARTING.
  CHECK(r.st().state == HeaterState::OFF);
  CHECK(r.st().control == fk::ControlStatus::STARTING);
  r.run(1000);
  CHECK(r.mcu.state == 3);
  CHECK(r.st().state == HeaterState::HEATING);
  CHECK(r.st().control == fk::ControlStatus::RUNNING);
  CHECK_EQ(r.mcu.last.power, 39);  // 40 % is level 39 of the heater's range
  CHECK(std::fabs(r.st().power_pct - 40.0f) < 0.5f);
  // 1 % is the low end of the heater's range (level 0), 100 % its top.
  CHECK(r.client.set_power_demand(1).accepted());
  r.run(300);
  CHECK_EQ(r.mcu.last.power, 0);
  CHECK(std::fabs(r.st().power_pct - 1.0f) < 1e-3f);
  CHECK(r.client.set_power_demand(100).accepted());
  r.run(300);
  CHECK_EQ(r.mcu.last.power, 100);
  CHECK(std::fabs(r.st().power_pct - 100.0f) < 1e-3f);
  CHECK(r.st().target_pct == 100 && r.st().power_reason == 8 && r.st().overheat_trim_pct == 12);
  CHECK_EQ(r.st().pump_fuel_trim_pct, -7);  // the fuel trim as the pump gets it
  // Heat -> fan or priming during a run: off first.
  CHECK(r.client.set_mode(Mode::FAN).result == Result::NOT_OFF);
  CHECK(r.client.set_mode(Mode::HEAT).accepted());  // unchanged mode: fine
  CHECK(r.client.set_mode(Mode::PRIME).result == Result::NOT_OFF);

  // The heater stops by itself: it stays off, and the client follows.
  r.mcu.flame_out();
  r.run(500);
  CHECK(r.mcu.state == 1);
  CHECK(r.st().mode == Mode::OFF);
  CHECK(r.st().fault == fk::Fault::FLAME_OUT);
  // A new start by the user works.
  CHECK(r.client.set_mode(Mode::HEAT).accepted());
  r.run(600);
  CHECK(r.mcu.state == 3);

  // Off, then the client refuses a start during the cooldown.
  CHECK(r.client.set_mode(Mode::OFF).accepted());
  r.run(150);
  CHECK(r.mcu.state == 6);
  CHECK(r.client.set_mode(Mode::HEAT).result == Result::NOT_OFF);
  r.run(1000);
  CHECK(r.mcu.state == 1);
}

static void test_resets() {
  // The ESP32 restarts while the MCU keeps its last number: the next start is still a new one.
  Rig r;
  r.run(300);
  r.client.set_mode(Mode::HEAT);
  r.run(600);
  r.client.set_mode(Mode::OFF);
  r.run(1500);
  CHECK(r.mcu.state == 1);
  {
    Wire w2(&r.mcu);
    fk::LinkClient fresh(&w2);  // a restarted ESP32 on the same MCU
    uint32_t t = r.t;
    for (int i = 0; i < 50; i++) {
      t += 10;
      r.mcu.tick(t);
      fresh.loop(t);
    }
    CHECK(r.mcu.state == 1);  // nothing started by itself
    CHECK(fresh.set_mode(Mode::HEAT).accepted());
    for (int i = 0; i < 60; i++) {
      t += 10;
      r.mcu.tick(t);
      fresh.loop(t);
    }
    CHECK(r.mcu.state == 3);
    CHECK_EQ(r.mcu.ack, r.mcu.last.start);  // the restarted ESP32's own new number
    fresh.set_mode(Mode::OFF);
    for (int i = 0; i < 150; i++) {
      t += 10;
      r.mcu.tick(t);
      fresh.loop(t);
    }
    r.t = t;
  }

  // The MCU resets mid-run: it never resumes, and the client sees it off.
  Rig q;
  q.run(300);
  q.client.set_mode(Mode::HEAT);
  q.run(600);
  CHECK(q.mcu.state == 3);
  q.mcu.reset();
  q.run(1000);
  CHECK(q.mcu.state == 1);
  CHECK(q.st().mode == Mode::OFF);
}

static void test_lost_link() {
  Rig r;
  r.run(300);
  r.client.set_mode(Mode::HEAT);
  r.run(600);
  CHECK(r.mcu.state == 3);
  // The client drops a corrupted reply, and the next poll repeats everything.
  r.wire.corrupt_next = 1;
  r.run(300);
  CHECK(r.client.up());
  CHECK(r.client.frames_bad() >= 1);
  // The MCU goes silent: after three missed replies the heater does not answer.
  r.mcu.silent = true;
  r.run(400);
  CHECK(!r.client.up());
  fk::HeaterStatus s = r.st();
  CHECK(!s.answering);
  CHECK(s.control == fk::ControlStatus::NO_REPLY);
  CHECK(s.state == HeaterState::UNKNOWN);
  CHECK(r.client.set_mode(Mode::FAN).result == Result::NOT_OFF || !r.client.up());
  // A stop now is stored, not done: the status shows it waiting for the heater.
  CHECK(r.client.set_mode(Mode::OFF).result == Result::STORED);
  CHECK(r.st().stop_waiting && r.st().mode == Mode::OFF);
  // ... and the MCU's dead-man burns off on its own after 2 s.
  r.run(2000);
  CHECK_EQ(r.mcu.deadman_stops, 1);
  CHECK(r.mcu.state == 6 || r.mcu.state == 1);
  CHECK(r.st().stop_waiting);
  // Back: HELLO again, and the client does not start the stopped heater again. The stop has
  // reached the heater: no longer waiting.
  r.mcu.silent = false;
  r.run(1500);
  CHECK(r.client.up());
  CHECK(r.mcu.state == 1);
  CHECK(r.st().mode == Mode::OFF);
  CHECK(!r.st().stop_waiting);
  CHECK(r.client.set_mode(Mode::OFF).result == Result::OK);
  // The MCU answers but the heater behind it does not (state unknown, as a board that runs the heater
  // over its own wire reports it): no reply, and a stop waits the same way.
  r.mcu.state = 0;
  r.run(300);
  CHECK(r.st().answering && r.st().state == HeaterState::UNKNOWN);
  CHECK(r.st().control == fk::ControlStatus::NO_REPLY);
  CHECK(r.client.set_mode(Mode::OFF).result == Result::STORED && r.st().stop_waiting);
  r.mcu.state = 1;
  r.run(300);
  CHECK(!r.st().stop_waiting);
}

// The MCU restarts and refuses POLL until it hears HELLO again: the client sends HELLO at once,
// well before its 30 s refresh.
static void test_hello_after_mcu_restart() {
  Rig r;
  r.run(300);
  CHECK(r.client.up());
  int polls = r.mcu.polls;
  r.mcu.reset();
  r.run(1000);
  CHECK(r.client.up());
  CHECK(r.mcu.polls > polls + 5);
  CHECK(r.st().answering);
}

static void test_refusals() {
  Rig r;
  r.run(300);
  r.mcu.no_starts = true;
  r.run(200);
  CHECK(r.client.set_mode(Mode::HEAT).result == Result::BUSY);
  // A failed power-up self-test: refused with its own reason, not busy, from the next HELLO on.
  uint32_t hellos = r.client.hello_count();
  r.mcu.checks = LINK_CHECK_SELF_TEST;
  r.mcu.self_test_failed = 1u << 4;  // CHECK_FAIL_PUMP_NO_CURRENT
  r.mcu.self_test_peak_ma = 85;
  r.mcu.reset();
  r.run(1000);
  CHECK(r.client.hello_count() > hellos);
  fk::Outcome o = r.client.set_mode(Mode::FAN);
  CHECK(o.result == Result::REFUSED && std::strstr(o.reason, "self-test failed (pump_no_current, peak 85 mA)") != nullptr);
  char names[48];
  fk::checks_text(LINK_CHECK_SELF_TEST | LINK_CHECK_NTC_OPEN, names, sizeof(names));
  CHECK(std::strcmp(names, "self_test ntc_open") == 0);
  fk::checks_text(0, names, sizeof(names));
  CHECK(std::strcmp(names, "none") == 0);
  r.mcu.checks = 0;
  r.mcu.no_starts = false;
  // Silent from the start: refused with no reply.
  Rig q;
  q.mcu.silent = true;
  q.run(300);
  CHECK(q.client.set_mode(Mode::HEAT).result == Result::NO_REPLY);
  CHECK_EQ(q.client.capabilities(), 0);
}

// A HELLO with a link major one higher: every start is refused, and no POLL goes out.
static void test_unknown_major() {
  Rig r;
  r.mcu.major = LINK_MAJOR + 1;
  r.run(500);
  CHECK(!r.client.up() && r.client.incompatible());
  for (Mode m : {Mode::HEAT, Mode::FAN, Mode::PRIME}) {
    fk::Outcome o = r.client.set_mode(m);
    CHECK(o.result == Result::NO_REPLY && std::strcmp(o.reason, "the safety chip speaks an unknown link version") == 0);
  }
  r.run(2000);
  CHECK_EQ(r.mcu.polls, 0);
}

// A start the MCU refuses: event 0A once, with the MCU's reason and the text for it.
static void test_start_refused() {
  Rig r;
  fk::Controller c(&r.client);
  std::vector<std::pair<uint16_t, std::string>> got;
  c.on_event([&](fk::Event e, Result res, uint16_t id, const char *text) {
    if (e == fk::Event::START_REFUSED && res == Result::REFUSED)
      got.push_back({id, text});
  });
  auto run = [&](int steps) {
    for (int i = 0; i < steps; i++) {
      r.run(10);
      c.tick(r.t, true);
    }
  };
  run(30);
  r.mcu.refuse = LINK_NOT_OFF;
  r.mcu.why = uint8_t(fk::Reason::STILL_HOT);
  CHECK(c.set_mode(Mode::HEAT, fk::Source::PHONE).accepted());
  run(100);
  CHECK(got.size() == 1 && got[0].first == 25 && got[0].second == "the heater is still hot: it must cool down first");
  CHECK(c.status().mode == Mode::OFF && r.mcu.state == 1);
  // No reason: the plain text.
  r.mcu.why = 0;
  CHECK(c.set_mode(Mode::HEAT, fk::Source::PHONE).accepted());
  run(100);
  CHECK(got.size() == 2 && got[1].first == 0 && got[1].second == "the heater refused the start");
}

static void test_params() {
  Rig r;
  int changed = 0, applied = 0;
  struct L : fk::HeaterListener {
    int *changed, *applied;
    int fault_resets = 0, defaults = 0, refused = 0;
    void on_heater_event(fk::Event e, Result res, uint16_t, const char *) override {
      if (e == fk::Event::FAULT_RESET && res == Result::OK)
        fault_resets++;
      if (e == fk::Event::PARAMS_DEFAULTS && res == Result::OK)
        defaults++;
      if (e == fk::Event::PARAM_CHANGED && res == Result::OK)
        (*changed)++;
      if (e == fk::Event::PARAM_CHANGED && res != Result::OK)
        refused++;
      if (e == fk::Event::PARAMS_APPLIED && res == Result::OK)
        (*applied)++;
    }
  } l;
  l.changed = &changed;
  l.applied = &applied;
  r.client.set_listener(&l);
  r.run(1000);
  CHECK(r.client.param_set(7, 999).result == Result::OUT_OF_RANGE);
  CHECK(r.client.param_set(7, 73).result == Result::OUT_OF_RANGE);  // off the 5 step
  CHECK(r.client.param_set(99, 1).result == Result::OUT_OF_RANGE);
  CHECK(r.client.param_set(7, 75).accepted());
  fk::ParamValue v;
  CHECK(r.client.param_get(7, v) && v.staged && v.staged_value == 75 && v.value == 60);
  CHECK_EQ(r.st().params_pending, 1);
  r.run(300);
  CHECK(r.mcu.params[0].is_staged);
  CHECK_EQ(l.refused, 0);  // "stored" is no refusal
  // A value the MCU refuses: the event, and the value is not staged here any more.
  r.mcu.set_result = LINK_OUT_OF_RANGE;
  CHECK(r.client.param_set(0x80, 20).accepted());
  r.run(300);
  CHECK_EQ(l.refused, 1);
  CHECK(r.client.param_get(0x80, v) && !v.staged);
  r.mcu.set_result = LINK_STORED;
  CHECK(r.client.param_get(7, v) && v.staged && v.staged_value == 75);
  CHECK(r.client.param_apply().accepted());
  r.run(1500);
  CHECK_EQ(r.mcu.params[0].value, 75);
  CHECK_EQ(r.mcu.apply_save, 1);  // the link's byte: always save
  CHECK_EQ(applied, 1);
  CHECK(r.client.param_get(7, v) && !v.staged && v.value == 75);
  CHECK(changed >= 1);
  CHECK_EQ(r.st().params_pending, 0);
  // Factory reset of the MCU's parameters, and a fault reset.
  // For each, an event gives the MCU's own result later.
  CHECK(r.client.reset_parameters().accepted());
  CHECK(r.client.reset_fault().result == Result::REFUSED);  // no fault
  r.mcu.fault = 4;
  r.run(200);
  CHECK(r.client.reset_fault().accepted());
  r.run(1000);
  CHECK_EQ(r.mcu.params[0].value, 60);
  CHECK_EQ(r.mcu.fault, 0);
  CHECK_EQ(l.fault_resets, 1);
  CHECK_EQ(l.defaults, 1);
  // Every poll carries the trims.
  r.client.set_trims(-40, 12);
  r.run(200);
  CHECK_EQ(r.mcu.last.fuel_trim, -30);  // held to the protocol's range
  CHECK_EQ(r.mcu.last.fan_trim, 12);
  r.client.set_trims(0, 45);
  r.run(200);
  CHECK_EQ(r.mcu.last.fan_trim, 30);
}

static std::vector<fk::HeaterLogEntry> client_log(const fk::LinkClient &c) {
  std::vector<fk::HeaterLogEntry> v(fk::HEATER_LOG_MAX + 4);
  v.resize(c.fault_log(0, v.data(), v.size()));
  return v;
}

static void test_fault_log() {
  // The client reads the whole log on connect, newest first, a page of four at a time.
  Rig r;
  for (int i = 0; i < 6; i++)
    r.mcu.log_add(uint8_t(4 + i), uint8_t(10 + i));
  r.run(500);
  CHECK(r.client.capabilities() & fk::cap::FAULT_LOG);
  std::vector<fk::HeaterLogEntry> v = client_log(r.client);
  CHECK_EQ(v.size(), 6);
  CHECK_EQ(r.mcu.log_reads, 2);
  CHECK(v[0].seq == 6 && v[0].code == 9 && v[0].why == 15 && v[5].seq == 1 && v[5].code == 4);
  CHECK(v[0].kind == fk::HEATER_LOG_FAULT && v[0].step == 6 && v[0].board_c == 41 && v[0].hx_c10 == 2513);
  CHECK(v[0].supply_cv == 2380 && v[0].uptime_s == 3725);
  fk::HeaterStatus s = r.st();
  CHECK(s.fault_log_seq == 6 && s.fault_log_count == 6);
  // Part of it on request.
  fk::HeaterLogEntry two[2];
  CHECK_EQ(r.client.fault_log(4, two, 2), 2);
  CHECK(two[0].seq == 2 && two[1].seq == 1);
  CHECK_EQ(r.client.fault_log(6, two, 2), 0);
  // Nothing new: no more reads.
  r.run(3000);
  CHECK_EQ(r.mcu.log_reads, 2);
  // A new entry: the number in Status changes, and the client reads the log again.
  r.mcu.log_add(8, 4);
  r.run(300);
  v = client_log(r.client);
  CHECK(v.size() == 7 && v[0].seq == 7 && v[0].code == 8);
  CHECK_EQ(r.st().fault_log_seq, 7);
  CHECK_EQ(r.mcu.log_reads, 4);
  // A full log: 32 entries in eight reads. The client asks again for a reply lost on the way.
  for (int i = 0; i < 40; i++)
    r.mcu.log_add(5, 17);
  int reads = r.mcu.log_reads;
  r.wire.corrupt_next = 0;
  r.run(150);
  r.wire.corrupt_next = 1;
  r.run(2000);
  v = client_log(r.client);
  CHECK_EQ(v.size(), 32);
  CHECK(v[0].seq == 47 && v[31].seq == 16);
  CHECK(r.mcu.log_reads >= reads + 8);
  CHECK_EQ(r.st().fault_log_count, 32);
  // Cleared through the client: the MCU empties it, Status says so, the client follows.
  CHECK(r.client.clear_fault_log().accepted());
  r.run(500);
  CHECK_EQ(r.mcu.log_clears, 1);
  CHECK(client_log(r.client).empty());
  CHECK(r.st().fault_log_seq == 0 && r.st().fault_log_count == 0);
  // The link goes down: the log stays as last read. When the link is up again, the client reads
  // the log again.
  r.mcu.log_add(11, 13);
  r.mcu.silent = true;
  r.run(1000);
  CHECK(!r.client.up());
  CHECK(client_log(r.client).empty());
  CHECK(!r.client.clear_fault_log().accepted());
  r.mcu.silent = false;
  r.run(1000);
  v = client_log(r.client);
  CHECK(v.size() == 1 && v[0].code == 11);

  // An MCU without a log: the client never asks for it, and a clear is not supported.
  Rig n;
  n.mcu.has_log = false;
  n.mcu.log_add(4, 14);
  n.run(2000);
  CHECK(!(n.client.capabilities() & fk::cap::FAULT_LOG));
  CHECK_EQ(n.mcu.log_reads, 0);
  CHECK(client_log(n.client).empty());
  CHECK(n.client.clear_fault_log().result == Result::NOT_SUPPORTED);
}

// LNK-14: the client reads the MCU's snapshot once for each new latched fault, and once for a failed
// power-up test. An MCU of an older build answers UNKNOWN_OP: the client stops asking, and the
// heater works as before.
static void test_snapshots() {
  uint8_t rec[fk::MCU_SNAPSHOT_SIZE];
  {
    Rig r;
    r.mcu.log_add(4, 14);  // a fault from before the link came up: not read
    r.mcu.fault = 4;
    r.mcu.snap[0].kind = LINK_SNAP_RUN_FAULT;
    r.mcu.snap[0].log_seq = r.mcu.log_seq;
    r.run(1000);
    CHECK_EQ(r.mcu.snap_asks, 0);
    CHECK(!r.client.take_mcu_snapshot(0, rec));
    // A new latched fault: one read, handed over once.
    r.mcu.log_add(5, 17);
    r.mcu.snap[0].log_seq = r.mcu.log_seq;
    r.mcu.snap[0].failed = 3;  // open coil
    r.run(500);
    CHECK_EQ(r.mcu.snap_asks, 1);
    CHECK(r.client.take_mcu_snapshot(0, rec) && rec[0] == LINK_SNAP_RUN_FAULT && rec[4] == 3 && rec[6] == r.mcu.log_seq);
    CHECK(!r.client.take_mcu_snapshot(0, rec));
    r.run(3000);
    CHECK_EQ(r.mcu.snap_asks, 1);
    // A new entry whose record is an older fault's (the entry did not latch a new one): not handed over.
    r.mcu.log_add(8, 4);
    r.run(500);
    CHECK_EQ(r.mcu.snap_asks, 2);
    CHECK(!r.client.take_mcu_snapshot(0, rec));
    // A failed power-up test (HELLO): read once.
    r.mcu.self_test_failed = 0x0010;
    r.mcu.snap[1].kind = LINK_SNAP_POWER_UP;
    r.mcu.snap[1].step = 7;
    r.run(fk::LinkClient::INFO_REFRESH_MS + 1000);
    CHECK(r.client.take_mcu_snapshot(1, rec) && rec[0] == LINK_SNAP_POWER_UP && rec[3] == 7);
    r.run(fk::LinkClient::INFO_REFRESH_MS + 1000);
    CHECK_EQ(r.mcu.snap_asks, 3);
  }
  {
    // The old MCU: one SNAPSHOT, answered UNKNOWN_OP, then none; starts and the fault log go on.
    Rig r;
    r.mcu.old_build = true;
    r.run(1000);
    r.mcu.log_add(5, 17);
    r.mcu.fault = 5;
    r.run(500);
    CHECK_EQ(r.mcu.snap_asks, 1);
    r.mcu.log_add(5, 17);
    r.mcu.self_test_failed = 0x0010;
    r.run(fk::LinkClient::INFO_REFRESH_MS + 1000);
    CHECK_EQ(r.mcu.snap_asks, 1);
    CHECK(!r.client.take_mcu_snapshot(0, rec) && !r.client.take_mcu_snapshot(1, rec));
    CHECK(r.client.up() && client_log(r.client).size() == 2);
    r.mcu.fault = 0;
    CHECK(r.client.set_mode(fk::Mode::HEAT).accepted());
    r.run(500);
    CHECK(r.mcu.state != 1);
  }
}

static void test_fault_log_text() {
  // What Home Assistant shows for the newest entry.
  char t[200];
  fk::HeaterLogEntry e;
  fk::heater_log_text(nullptr, t, sizeof(t));
  CHECK(std::strcmp(t, "None") == 0);
  e.kind = fk::HEATER_LOG_FAULT;
  e.code = 6;
  e.why = 5;
  e.step = 6;
  e.seq = 12;
  e.board_c = 46;
  e.hx_c10 = 2513;
  e.supply_cv = 2380;
  e.uptime_s = 3 * 3600 + 25 * 60 + 7;
  fk::heater_log_text(&e, t, sizeof(t));
  CHECK(std::strcmp(t, "#12 Overheated: the heat exchanger passed its temperature limit, while running, 3 h 25 min after "
                       "a reset (heat exchanger 251.3 C, supply 23.80 V, board 46 C)") == 0);
  e.code = 0;
  e.why = 2;
  e.step = 5;
  e.uptime_s = 59;
  e.hx_c10 = INT16_MIN;
  e.board_c = -128;
  fk::heater_log_text(&e, t, sizeof(t));
  CHECK(std::strcmp(t, "#12 Stopped: the board lost contact with the heater, while warming up, 59 s after "
                       "a reset (supply 23.80 V)") == 0);
  e.kind = fk::HEATER_LOG_RESET;
  e.code = 2;
  e.step = 8;
  e.uptime_s = 0;
  e.hx_c10 = 1500;
  fk::heater_log_text(&e, t, sizeof(t));
  CHECK(std::strcmp(t, "#12 Safety chip reset: watchdog, cooling down after it (heat exchanger 150.0 C, supply "
                       "23.80 V)") == 0);
  // The safety MCU's own fault: its 3.3 V supply too low, while off.
  e.kind = fk::HEATER_LOG_FAULT;
  e.code = 15;
  e.why = 22;
  e.step = 0;
  e.uptime_s = 4;
  fk::heater_log_text(&e, t, sizeof(t));
  CHECK(std::strcmp(t, "#12 Safety chip fault: the safety chip's 3.3 V supply is too low, while off, 4 s after a "
                       "reset (heat exchanger 150.0 C, supply 23.80 V)") == 0);
  // Codes it does not know, and a short buffer.
  e.kind = fk::HEATER_LOG_FAULT;
  e.code = 99;
  e.why = 99;
  e.step = 99;
  e.uptime_s = 2 * 86400 + 5 * 3600;
  e.supply_cv = 0xFFFF;
  e.hx_c10 = INT16_MIN;
  fk::heater_log_text(&e, t, sizeof(t));
  CHECK(std::strcmp(t, "#12 Other fault: code 99, in step 99, 2 d 5 h after a reset") == 0);
  char small[10];
  fk::heater_log_text(&e, small, sizeof(small));
  CHECK(std::strcmp(small, "#12 Other") == 0);
}

static void test_controller_on_top() {
  // The shared controller drives the link like any backend.
  Rig r;
  fk::Controller c(&r.client);
  r.run(300);
  c.tick(r.t, true);
  CHECK(c.set_power(55, fk::Source::PHONE).accepted());
  CHECK(c.set_mode(Mode::HEAT, fk::Source::PHONE).accepted());
  for (int i = 0; i < 80; i++) {
    r.run(10);
    c.tick(r.t, true);
  }
  CHECK(c.status().state == HeaterState::HEATING);
  CHECK_EQ(int(c.status().run_source), int(fk::Source::PHONE));
  CHECK_EQ(r.mcu.last.power, 55);  // 55 % is level 55 of the heater's range
}

// Heat during fan only: the fan stops, heat starts as from off, and the run is the heat source's.
static void test_fan_to_heat() {
  Rig r;
  fk::Controller c(&r.client);
  std::vector<std::string> refused;
  c.on_event([&](fk::Event e, Result, uint16_t, const char *text) {
    if (e == fk::Event::START_REFUSED)
      refused.push_back(text);
  });
  auto run = [&](int steps) {
    for (int i = 0; i < steps; i++) {
      r.run(10);
      c.tick(r.t, true);
    }
  };
  run(30);
  CHECK(c.set_mode(Mode::FAN, fk::Source::PHONE).accepted());
  run(80);
  CHECK(r.mcu.state == 4);
  CHECK(c.set_mode(Mode::HEAT, fk::Source::HOME_ASSISTANT).accepted());
  CHECK(c.status().mode == Mode::HEAT);
  run(3);
  CHECK(r.mcu.last.mode == LINK_MODE_OFF && r.mcu.state != 4);  // the fan stops first
  run(150);
  CHECK(r.mcu.state == 3);  // SimMcu starts only from off
  CHECK(c.status().state == HeaterState::HEATING && refused.empty());
  CHECK_EQ(int(c.status().run_source), int(fk::Source::HOME_ASSISTANT));
  // Heat -> fan only still needs off first.
  CHECK(c.set_mode(Mode::FAN, fk::Source::PHONE).result == Result::NOT_OFF);

  // The heat start refused after the fan stopped: the heater stays off, with the reason.
  CHECK(c.set_mode(Mode::OFF, fk::Source::PHONE).accepted());
  run(80);
  CHECK(c.set_mode(Mode::FAN, fk::Source::PHONE).accepted());
  run(80);
  CHECK(r.mcu.state == 4);
  r.mcu.refuse = LINK_NOT_OFF;
  r.mcu.why = uint8_t(fk::Reason::STILL_HOT);
  CHECK(c.set_mode(Mode::HEAT, fk::Source::PHONE).accepted());
  run(150);
  CHECK(refused.size() == 1 && refused[0] == "the heater is still hot: it must cool down first");
  CHECK(c.status().mode == Mode::OFF && r.mcu.state == 1);
}

// A safety MCU updater that only counts the reset pulses (restart()).
struct PulseOnly : fk::McuUpdater {
  int restarts = 0;
  const uint8_t version[3] = {1, 0, 0};
  bool available() const override { return false; }
  const uint8_t *image_version() const override { return version; }
  bool may_take(uint32_t) const override { return false; }
  fk::Outcome begin(fk::McuJob, bool, uint32_t) override { return fk::Outcome::refuse(Result::NOT_SUPPORTED, "x"); }
  void prepared(uint8_t, const uint8_t *, size_t) override {}
  void on_link(bool, const uint8_t *) override {}
  void loop(uint32_t) override {}
  bool owns_uart() const override { return false; }
  bool running() const override { return false; }
  bool pending() const override { return false; }
  float progress() const override { return 0; }
  const char *text() const override { return ""; }
  void restart(uint32_t) override { restarts++; }
};

// OVH-2: the exchanger sensor open at power-up (self-test bit 12). Starts are refused with the
// text that says what to do. With the sensor read again, a fault reset restarts the MCU (STM_NRST),
// so its power-up test runs again. Any other failed check (a pump unplugged at power-up): a reset
// with the heater off runs the test again too.
static void test_hx_open_at_power_up() {
  Rig r;
  PulseOnly pulse;
  r.client.set_mcu_updater(&pulse);
  r.mcu.checks = LINK_CHECK_SELF_TEST;
  r.mcu.self_test_failed = fk::LinkClient::SELF_TEST_HX_OPEN;
  r.run(300);
  fk::Outcome o = r.client.set_mode(Mode::CHECKUP);
  CHECK(o.result == Result::REFUSED && std::strcmp(o.reason, fk::LinkClient::HX_OPEN_TEXT) == 0);
  char names[48];
  fk::self_test_text(fk::LinkClient::SELF_TEST_HX_OPEN, names, sizeof(names));
  CHECK(std::strcmp(names, "hx_open") == 0);
  // Still open: no restart, the same text.
  o = r.client.reset_fault();
  CHECK(o.result == Result::REFUSED && std::strcmp(o.reason, fk::LinkClient::HX_OPEN_TEXT) == 0);
  CHECK_EQ(pulse.restarts, 0);
  // Plugged in: the reset restarts the MCU, and the link comes up again with its new HELLO.
  r.mcu.hx = 215;
  r.run(200);
  CHECK(r.client.reset_fault().accepted());
  CHECK_EQ(pulse.restarts, 1);
  CHECK(!r.client.up());
  r.mcu.reset();
  r.mcu.checks = 0;
  r.mcu.self_test_failed = 0;
  r.run(1000);
  CHECK(r.client.up() && r.client.set_mode(Mode::HEAT).accepted());
  CHECK(r.client.set_mode(Mode::OFF).accepted());
  r.run(1000);
  // The pump drew no current at power-up (it was unplugged): refused until a reset tests again.
  r.mcu.checks = LINK_CHECK_SELF_TEST;
  r.mcu.self_test_failed = 1u << 4;
  r.mcu.reset();
  r.run(1000);
  CHECK(std::strstr(r.client.set_mode(Mode::HEAT).reason, "the board needs checking") != nullptr);
  CHECK(r.client.reset_fault().accepted() && pulse.restarts == 2);
}

// The check up and the other modes: one at a time, each refusal with its own text.
static void test_checkup_and_modes() {
  Rig r;
  r.run(300);
  CHECK(r.client.set_mode(Mode::FAN).accepted());
  r.run(600);
  CHECK(r.mcu.state == 4);
  fk::Outcome o = r.client.set_mode(Mode::CHECKUP);  // during fan only
  CHECK(o.result == Result::NOT_OFF && std::strcmp(o.reason, "the heater must be off") == 0);
  CHECK(r.client.set_mode(Mode::OFF).accepted());
  r.run(1000);
  CHECK(r.client.set_mode(Mode::CHECKUP).accepted());
  r.run(300);
  for (Mode m : {Mode::HEAT, Mode::FAN, Mode::PRIME}) {
    o = r.client.set_mode(m);
    CHECK(o.result == Result::NOT_OFF && std::strcmp(o.reason, "a check up runs: wait for its end, or stop it") == 0);
  }
  CHECK(r.client.set_mode(Mode::OFF).accepted());
}

// Detail: the CO check's reading 30 s after (co_check_recover); a record of another size leaves no
// old values.
static void test_detail_record() {
  Rig r;
  r.run(1500);
  fk::HeaterStatus s = r.st();
  CHECK(s.co_check_try == 1 && s.co_check_recover == 1234 && s.board_temp_c == 41.2f);
  r.mcu.short_detail = true;
  r.run(1500);
  s = r.st();
  CHECK(s.co_check_try == 0 && s.co_check_recover == LINK_UNKNOWN_U16 && std::isnan(s.board_temp_c));
}

int main() {
  test_startup();
  test_start_rule();
  test_phase_target();
  test_resets();
  test_lost_link();
  test_hello_after_mcu_restart();
  test_refusals();
  test_unknown_major();
  test_start_refused();
  test_params();
  test_controller_on_top();
  test_fan_to_heat();
  test_fault_log();
  test_snapshots();
  test_fault_log_text();
  test_hx_open_at_power_up();
  test_checkup_and_modes();
  test_detail_record();
  return report("link_client");
}
