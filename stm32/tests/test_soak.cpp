// A randomised soak of the whole safety MCU. The core (stm32/core/) runs on the heater model, and
// the real link client of the ESP32 drives it over a byte wire. Each seed runs for hours of
// simulated time. A seed draws a schedule of events:
// - the user: start heat, fan or priming, stop, power, parameter writes and applies, CO fitted or
//   not, fault resets, a new glow plug;
// - the link: silence, lost bytes, noise in both directions;
// - MCU and ESP32 resets in the middle of a run;
// - faults: a fan that stalls and frees, a fan switch stuck on, an open sensor, supply sags and
//   spikes, an overheat latch trip, glow high-side trips and a stuck low side, an open pump coil, a
//   pump low side stuck on, a pump high-side fault, a shorted pump coil for the overcurrent cut, a
//   hot board, no ignition, a flame-out, CO in the air, an open CO sensor, a dead CO sensor heater.
//
// After every call into the core, the bench checks these invariants (DESIGN.md, "Burn sequence"):
//   airflow     no glow pulse, and no glow request, without measured airflow
//   glow_caps   glow at most 120 s per attempt, and at most 240 s in any 10 minutes since the
//               reset of the MCU
//   glow_budget the heat budget of the glow stage never above its cap (the heat of one probe aside)
//   fuel        a pump stroke only in a fuel step with the heartbeat running; fuel for a burn only
//               when the fan has a speed command, and not for long without measured airflow
//   fan_hot     the fan never stops while the heat exchanger is hot after fuel went in, except for
//               a fan stall retry, a fan lockout or a fan fault
//   no_self_start  a change from off to any other step only on a POLL with a new start number
//               (never in a pass of the safety loop, never on the first poll after a reset, never
//               while a fault is latched)
//   stall_retries  at most 2 fan stall retries before the lockout (the bench forgets the count when
//               the sequencer does, or in more cases)
//   latch       a latched fault clears only with a fault reset that the MCU accepts (or an MCU
//               reset). Until then, the fault shown stays the one that latched: a second latched
//               cause never takes its place. Only the reason of the MCU fault follows the monitor.
//   deadman     2 s without a valid frame: nothing still starts or runs
//   co          a CO alarm or a sensor fault ends a run (a burn-off and cooldown if fuel went in)
//               and latches. Nothing starts while either is on. The alarm clears only after a
//               minute of clean air, the sensor fault only with a plausible reading. With no
//               sensor fitted, neither comes.
//   pump_cut    no stroke while the chip reports the overcurrent cut or while a pump fault is
//               latched; the watchdog guards every stroke
//   fan_false   no fan speed fault (overspeed, uncommanded rotation) unless the fan switch is stuck
//               on
//   live        the reverse checks: the fan turns on command (when nothing stops it), the glow
//               stage pulses on command (with airflow, a cool board and room in its budget), and
//               the pump strokes on command (with a healthy stage)
//   config      the stages keep their parameters (none is a setting), and the sequencer runs on
//               the parameter table as applied
//   wire        the MCU answers exactly the frames that a parser on the wire sees, and every reply
//               parses on the ESP32 side
//   vdda        once the rail is up after the reset, VDDA out of 3.0-3.6 V for 10 ms latches a
//               fault in that millisecond. A shorter excursion, or a value inside the window, does
//               not, a rising rail included. While the fault holds, or while the rail still rises,
//               every output is off. A fault reset clears the fault only with VDDA back.
//   tick        a second clock more than 20 % off the tick for 2 s latches a fault; a clock within
//               15 % never does
//   mcu         the sequencer latches either fault in the pass that sees it, and it stays latched
//               while the fault lasts. The fault shows unless another fault latched first.
//   budget      the estimated input current over 10 s at or below 11 A. This holds for the
//               estimate of the core and for the estimate of the bench (glow pulses x their
//               current, the fan and pump currents, 7.5 W for the logic). The glow derates; the
//               run does not stop.
//   fault_log   every new fault (and dead-man stop), and every further cause of a latched fault,
//               is at once among the newest entries of the fault log. It is in "flash" after the
//               next write with the heater off. Flash keeps it over MCU resets.
//
//   test_soak                         the quick, fixed seeds (part of run.sh)
//   test_soak --seeds A-B --hours H   seeds A to B, H simulated hours each
//   test_soak --shrink SEED --hours H minimise a failing seed's schedule and print it as a test
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "core_rig.h"

using esphome::flamekeeper::LinkClient;
using esphome::flamekeeper::Mode;

namespace {

const uint32_t HOUR = 60 * MIN;

struct Rng {
  uint64_t s;
  explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull) {}
  uint32_t next() {
    s ^= s << 13, s ^= s >> 7, s ^= s << 17;
    return uint32_t(s >> 16);
  }
  uint32_t below(uint32_t n) { return n ? next() % n : 0; }
  uint32_t range(uint32_t lo, uint32_t hi) { return lo + below(hi - lo + 1); }
};

enum Kind : uint8_t {
  U_HEAT, U_FAN, U_PRIME, U_OFF, U_POWER, U_PARAM, U_APPLY, U_DISCARD, U_DEFAULTS, U_FAULT_RESET,
  U_NEW_PLUG,
  L_SILENT,   // a: ms the ESP32 says nothing (hung)
  L_GARBAGE,  // a: bytes of noise towards the MCU, b: its seed
  L_GARBAGE_ESP,
  L_DROP,     // a: ms, b: permille of bytes lost both ways
  M_RESET,    // a: LINK_RESET_*
  F_FAN_STALL, F_FAN_STUCK_ON, F_SENSOR_OPEN, F_SUPPLY, F_OVERHEAT_LATCH, F_GLOW_TRIPS, F_GLOW_LS,
  F_PUMP_OPEN, F_PUMP_LS, F_PUMP_HS, F_PUMP_OC, F_BOARD_HOT, F_NO_IGNITION, F_FLAME_OUT, F_CO,
  E_RESET,    // the ESP32 restarts: a fresh link client
  F_CO_OPEN,  // the CO sensor reads open
  F_CO_HEATER, // the CO sensor's heater is dead: its check fails
  U_CO_FITTED, // a: the CO-fitted parameter, applied and saved
  F_VDDA,     // a: VDDA, mV, for b ms
  F_TICK,     // a: the second clock against the tick, permille (1000: agreeing)
  F_FAN_LOAD, // a: the fan's current once up to speed, percent of the model's (a stiffer fan), at
              //    most its 5 A rating
  KINDS
};
const char *const KIND_NAMES[KINDS] = {
    "U_HEAT", "U_FAN", "U_PRIME", "U_OFF", "U_POWER", "U_PARAM", "U_APPLY", "U_DISCARD", "U_DEFAULTS",
    "U_FAULT_RESET", "U_NEW_PLUG", "L_SILENT", "L_GARBAGE", "L_GARBAGE_ESP", "L_DROP", "M_RESET",
    "F_FAN_STALL", "F_FAN_STUCK_ON", "F_SENSOR_OPEN", "F_SUPPLY", "F_OVERHEAT_LATCH", "F_GLOW_TRIPS",
    "F_GLOW_LS", "F_PUMP_OPEN", "F_PUMP_LS", "F_PUMP_HS", "F_PUMP_OC", "F_BOARD_HOT", "F_NO_IGNITION",
    "F_FLAME_OUT", "F_CO", "E_RESET", "F_CO_OPEN", "F_CO_HEATER", "U_CO_FITTED", "F_VDDA", "F_TICK", "F_FAN_LOAD"};

// One scheduled event. Faults: a = 1 on, 0 off (F_SUPPLY: the supply, 0.01 V; F_BOARD_HOT: 0.1 C;
// F_CO: the sensor's Rs / R0 in 1/1000, 1000 clean air).
struct Ev {
  uint32_t t;
  uint8_t kind;
  uint32_t a, b;
};

struct Stats {
  uint64_t sim_ms = 0;
  uint32_t starts = 0, running = 0, stalls = 0, lockouts = 0, deadman = 0, resets = 0, latched = 0,
           fault_resets = 0, glow_s = 0, frames = 0, bad_frames = 0, events = 0, co_alarms = 0, co_faults = 0,
           pump_cuts = 0, vdda_faults = 0, tick_faults = 0, derated_s = 0, logged = 0;
  uint16_t max_input_ma = 0;
  void add(const Stats &o) {
    sim_ms += o.sim_ms, starts += o.starts, running += o.running, stalls += o.stalls;
    lockouts += o.lockouts, deadman += o.deadman, resets += o.resets, latched += o.latched;
    fault_resets += o.fault_resets, glow_s += o.glow_s, frames += o.frames, bad_frames += o.bad_frames;
    events += o.events, co_alarms += o.co_alarms, co_faults += o.co_faults, pump_cuts += o.pump_cuts;
    vdda_faults += o.vdda_faults, tick_faults += o.tick_faults, derated_s += o.derated_s;
    max_input_ma = std::max(max_input_ma, o.max_input_ma);
    logged += o.logged;
  }
};

// The heater bench (core_rig.h), with its faults, its flash, the link troubles and the oracles.
// The events of the schedule switch the faults.
struct Bench : HeaterBench<Bench> {
  Stats st;

  // what "flash" keeps across MCU resets
  std::vector<uint8_t> params_flash, plug_flash;
  uint32_t co_r0_flash = 0;    // the clean-air R0
  std::vector<std::vector<uint8_t>> log_flash;  // the fault log's slots, oldest first (the board's page)
  // The fault log: the stop the core holds now, and the entries flash must have after its next write.
  std::vector<uint16_t> log_seen;  // fault << 8 | why since the burn last had neither
  struct LogExpect { uint8_t fault, why, seq; };
  std::vector<LogExpect> log_expect;

  uint8_t last_result = 0;
  bool pulsed = false, stroked = false;  // this pass
  bool fan_stop_excused = false;
  bool fan_stuck_seen = false;  // the fan switch stuck on at some time since the last reset of its fault
  uint32_t fan_slow_ms = 0, glow_wait_ms = 0, pump_wait_ms = 0;
  bool co_shadow = false;      // the CO module had an alarm or fault last pass
  bool co_alarm_shadow = false, co_fault_shadow = false;
  uint32_t co_clean_ms = 0;  // the time from which the air is clean

  // the link
  uint32_t silent_until = 0, drop_until = 0;
  uint32_t drop_permille = 0;
  Rng wire_rng{1};

  // oracles
  std::string violation;
  uint32_t violation_ms = 0;
  link_parser mirror;            // what the MCU's parser should see
  uint8_t oracle_last = 0;       // the last start number the MCU took from a POLL it answered
  bool oracle_seen = false;      // a POLL answered since the MCU's reset
  bool heard = false;
  uint32_t last_frame_ms = 0;
  bool latched_shadow = false;
  uint8_t latched_fault = 0, latched_why = 0;  // the fault shown while latched

  // The fault shown while latched does not change (latch). Call this after the latched_shadow checks.
  void check_latched_shown(bool reset_ok) {
    if (latched_shadow && s.burn.fault_latched && !reset_ok &&
        (s.burn.fault != latched_fault || (s.burn.why != latched_why && s.burn.fault != BURN_FAULT_MCU)))
      fail("latch", "the latched fault shown changed without a fault reset");
    latched_fault = s.burn.fault, latched_why = s.burn.why;
  }
  bool fuel_went_in = false;
  uint32_t no_air_fuel_ms = 0;
  uint32_t attempt_glow_ms = 0;
  uint32_t attempt_cap_s = 0;  // the attempt's cap, from the settings at its start
  uint8_t prev_step = BURN_STEP_OFF;
  std::vector<uint8_t> glow_ring;  // 10 ms ticks with glow, the last 10 minutes
  size_t glow_ring_i = 0;
  uint32_t glow_window_ticks = 0;
  uint32_t stall_retries = 0, turning_ms = 0;

  // VDDA (PWR-5): an excursion to vdda_level until vdda_until, and the rail ramp after a power-on
  // reset. This is the bench's own view of what the monitor must do.
  uint16_t vdda_level = 3300, vdda_now = 3300;
  uint32_t vdda_until = 0, ramp_from = 0, ramp_ms = 0, reset_ms = 0;
  bool rail_up = false, vdda_due = false;
  uint32_t vdda_bad_run = 0;
  // The second clock (GLW-1): its rate against the tick, and for how long it is far off or close.
  uint32_t clock_ratio = 1000, clock_last = 0, tick_far_ms = 0, tick_near_ms = 0;
  double clock_count = 0;
  uint8_t mon_fault_shadow = MONITOR_OK;
  // The input current (PWR-1): this pass's charge, mA x ms, and the last 10 s of passes.
  uint64_t pass_charge = 0, window_charge = 0;
  uint32_t fan_load = 100;  // F_FAN_LOAD
  std::vector<uint64_t> charge_ring;
  size_t charge_i = 0;

  Bench() : glow_ring(10 * MIN / TICK, 0), charge_ring(10 * SEC / TICK, 0) {
    link_parser_init(&mirror, LINK_REQUEST);
    init_mcu(LINK_RESET_POWER_ON);
  }

  void fail(const char *invariant, const char *detail) {
    if (!violation.empty())
      return;
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%s at %.2f s: %s (step %u, fault %u/%u, hx %d, fan %u rpm)", invariant,
                  now / 1000.0, detail, s.burn.step, s.burn.fault, s.burn.why, heater_model_hx(&m),
                  unsigned(m.fan_rpm));
    violation = buf;
    violation_ms = now;
  }

  void init_mcu(uint8_t reason) {
    mcu_reset(reason);
    if (!params_flash.empty())
      safety_load_params(&s, params_flash.data(), params_flash.size());
    if (!plug_flash.empty())
      safety_load_plug(&s, plug_flash.data(), plug_flash.size());
    if (co_r0_flash)
      safety_load_co_r0(&s, co_r0_flash);
    for (const std::vector<uint8_t> &slot : log_flash)
      faultlog_load_slot(&s.log, slot.data());
    safety_log_reset(&s);
    log_seen.clear();
    log_expect.clear();  // the reset loses the entries not in flash yet (DESIGN.md)
    co_shadow = co_alarm_shadow = co_fault_shadow = false;
    link_parser_init(&mirror, LINK_REQUEST);
    oracle_seen = false;
    heard = false;
    latched_shadow = s.burn.fault_latched;
    latched_fault = s.burn.fault, latched_why = s.burn.why;
    fan_stuck_seen = fan_stuck_on;
    stall_retries = 0, turning_ms = 0;
    attempt_glow_ms = 0;
    std::fill(glow_ring.begin(), glow_ring.end(), 0);  // the window is the MCU's since its reset
    glow_window_ticks = 0;
    prev_step = s.burn.step;
    // A power-on reset: the 3.3 V rail rises from the MCU's power-on reset level over 0-300 ms.
    reset_ms = now;
    ramp_from = now, ramp_ms = reason == LINK_RESET_POWER_ON ? Rng(now + 7).below(301) : 0;
    rail_up = false, vdda_due = false, vdda_bad_run = 0;
    tick_far_ms = tick_near_ms = 0;
    mon_fault_shadow = MONITOR_OK;
  }

  // ---------------------------------------------------------------- VDDA and the second clock

  uint16_t vdda_mv(uint32_t t) {
    uint16_t v = 3300;
    if (t < ramp_from + ramp_ms)
      v = uint16_t(1800 + 1500 * (t - ramp_from) / ramp_ms);
    if (t < vdda_until)
      v = vdda_level;
    bool high = v > 3600, low = v < 3000;
    if (!high && v >= 3050)
      rail_up = true;
    vdda_bad_run = high || (low && rail_up) ? vdda_bad_run + 1 : 0;
    if (vdda_bad_run >= 11 || (!rail_up && t - reset_ms >= 500))
      vdda_due = true;  // the monitor must latch with this reading
    vdda_now = v;
    return v;
  }
  uint32_t second_clock(uint32_t t) {
    clock_count += (t - clock_last) * double(SAFETY_CLOCK_HZ) / 1000.0 * clock_ratio / 1000.0;
    clock_last = t;
    bool far = clock_ratio < 800 || clock_ratio > 1200, near = clock_ratio >= 850 && clock_ratio <= 1150;
    tick_far_ms = far ? tick_far_ms + TICK : 0;
    tick_near_ms = near ? tick_near_ms + TICK : 0;
    return uint32_t(uint64_t(clock_count) % SAFETY_CLOCK_WRAP);
  }
  bool vdda_fault() const { return s.mon.fault == MONITOR_VDDA_HIGH || s.mon.fault == MONITOR_VDDA_LOW; }
  // Every output the millisecond step drives is off (PWR-5).
  static bool all_off(const safety_io &io) {
    return io.heartbeat == CHECKS_HB_STOPPED && !io.glow_en && !io.latch_reset && !io.pump_pulse_us &&
           !io.pump_duty && !io.pump_oc_armed;
  }

  // ---------------------------------------------------------------- the wire

  bool lost() override { return now < drop_until && wire_rng.below(1000) < drop_permille; }

  void to_mcu(uint8_t byte) override {
    uint8_t before_step = s.burn.step;
    bool latched_before = s.burn.fault_latched;
    int framed = link_parser_feed(&mirror, byte);
    uint8_t reply[LINK_FRAME_MAX];
    size_t n = safety_receive(&s, byte, now, reply);
    if ((n > 0) != (framed == 1))
      return fail("wire", "the MCU and a parser on the wire disagree about a frame");
    bool token = false, reset_ok = false;
    if (n > 0) {
      st.frames++;
      heard = true;
      last_frame_ms = now;
      link_parser rp;
      link_parser_init(&rp, LINK_REPLY);
      int whole = 0;
      for (size_t i = 0; i < n; i++)
        whole += link_parser_feed(&rp, reply[i]);
      if (whole != 1 || link_frame_len(rp.buf) != n || link_frame_seq(reply) != link_frame_seq(mirror.buf))
        return fail("wire", "a reply that does not parse as one frame");
      uint8_t op = link_frame_op(mirror.buf), result = link_reply_result(reply);
      if (op == LINK_OP_POLL && result == LINK_OK) {
        link_desired want;
        link_decode_desired(link_request_payload(mirror.buf), link_request_payload_len(mirror.buf), &want);
        token = oracle_seen && want.start != oracle_last && want.mode != LINK_MODE_OFF;
        oracle_last = want.start;
        oracle_seen = true;
        link_status ss;
        if (!link_decode_status(link_reply_payload(reply), link_reply_payload_len(reply), &ss))
          return fail("wire", "a status that does not decode");
      }
      to_esp.insert(to_esp.end(), reply, reply + n);
      if (op == LINK_OP_FAULT_RESET && result == LINK_OK)
        reset_ok = true, st.fault_resets++, stall_retries = 0, fan_stop_excused = false;  // the lockout goes too
      if (reset_ok)
        fan_stuck_seen = fan_stuck_on;
      if (op == LINK_OP_FAULT_RESET && vdda_due && !vdda_fault()) {
        if (vdda_now < 3000 || vdda_now > 3600)
          return fail("vdda", "a fault reset cleared the VDDA fault with VDDA still out of its window");
        vdda_due = false;
      }
    }
    if (before_step == BURN_STEP_OFF && s.burn.step == BURN_STEP_COOLDOWN && reset_ok) {
      // A fault reset on a hot heater cools it down, as after an MCU reset: no fuel, no glow.
    } else if (before_step == BURN_STEP_OFF && s.burn.step != BURN_STEP_OFF) {
      st.starts++;
      if (!token)
        return fail("no_self_start", "a start without a new start number");
      if (latched_before)
        return fail("no_self_start", "a start with a latched fault");
      if (s.co.alarm)
        return fail("co", "a start with a CO alarm");
    }
    if (latched_shadow && !s.burn.fault_latched && !reset_ok)
      return fail("latch", "a latched fault cleared without a fault reset");
    if (latched_shadow && !s.burn.fault_latched && s.co.alarm)
      return fail("co", "a fault reset cleared the latch while the CO module still holds one");
    check_latched_shown(reset_ok);
    latched_shadow = s.burn.fault_latched;
    check_log(false);
  }

  // The fault log: a fault or stop reason not seen since the burn last had none is among its newest
  // 1 + BURN_CAUSES_MAX entries at once (the log may repeat one, never miss one).
  void check_log(bool pass) {
    uint8_t f = s.burn.fault, w = s.burn.why;
    if (f == 0 && w == 0) {
      log_seen.clear();
      return;
    }
    // The fault shown, and after a pass with a fault latched each cause present (test_burn checks
    // burn_latch_causes against the sequencer).
    burn_cause keys[1 + BURN_CAUSES_MAX];
    int n = 0;
    keys[n].fault = f, keys[n].why = w, n++;
    if (pass && s.burn.fault_latched)
      n += burn_latch_causes(&s.in, keys + 1);
    for (int k = 0; k < n; k++) {
      uint16_t key = uint16_t(keys[k].fault << 8 | keys[k].why);
      if (std::find(log_seen.begin(), log_seen.end(), key) != log_seen.end())
        continue;
      log_seen.push_back(key);
      link_fault_entry e[1 + BURN_CAUSES_MAX];
      uint8_t got = faultlog_read(&s.log, 0, e, uint8_t(1 + BURN_CAUSES_MAX)), i = 0;
      while (i < got && !(e[i].kind == LINK_LOG_FAULT && e[i].code == keys[k].fault && e[i].why == keys[k].why))
        i++;
      if (i == got)
        return fail("fault_log", "a new fault or latched cause that is not among the log's newest entries");
      log_expect.push_back({keys[k].fault, keys[k].why, e[i].seq});
    }
    link_fault_entry e;
    if (faultlog_read(&s.log, 0, &e, 1) == 1 && faultlog_newest_seq(&s.log) != e.seq)
      return fail("fault_log", "Status's log number is not the newest entry's");
  }

  // The board's write with the heater off: the unsaved slots go to "flash" (a full page keeps the
  // newest), then every fault noted since the last write must be there.
  void flush_log() {
    if (!burn_is_off(&s.burn))
      return;
    unsigned n = faultlog_unsaved_slots(&s.log);
    for (unsigned i = 0; i < n; i++) {
      std::vector<uint8_t> slot(FAULTLOG_SLOT);
      faultlog_unsaved_slot(&s.log, i, slot.data());
      log_flash.push_back(slot);
    }
    faultlog_saved(&s.log);
    if (log_flash.size() > 112)
      log_flash.erase(log_flash.begin(), log_flash.end() - FAULTLOG_SIZE);
    for (const LogExpect &x : log_expect) {
      bool found = false;
      for (size_t i = log_flash.size(); i-- > 0 && !found;) {
        link_fault_entry e;
        link_decode_fault_entry(log_flash[i].data(), FAULTLOG_SLOT, &e);
        found = e.kind == LINK_LOG_FAULT && e.seq == x.seq && e.code == x.fault && e.why == x.why;
      }
      if (!found)
        return fail("fault_log", "a fault noted before a write with the heater off is not in flash");
      st.logged++;
    }
    log_expect.clear();
  }

  // ---------------------------------------------------------------- the board's calls into the core

  void ms_out(safety_io out, uint8_t step_before) {
    if (step_before == BURN_STEP_OFF && s.burn.step != BURN_STEP_OFF)
      fail("no_self_start", "the millisecond step left off");
    if (vdda_due && !vdda_fault())
      fail("vdda", "VDDA out of its window for 10 ms without a fault");
    if (!vdda_due && vdda_fault())
      fail("vdda", "a VDDA fault without VDDA out of its window for 10 ms");
    if ((vdda_fault() || !rail_up) && !all_off(out))
      fail("vdda", "an output on while VDDA is out of its window or still rising");
    if (out.pump_duty && pump_cut)
      fail("pump_cut", "a stroke while the overcurrent cut is reported");
    if (out.pump_duty && s.pump.fault != PUMP_FAULT_NONE)
      fail("pump_cut", "a stroke with a pump fault latched");
    if (out.pump_duty && !out.pump_oc_armed)
      fail("pump_cut", "a stroke the overcurrent watchdog does not guard");
    if (out.pump_duty) {
      stroked = true;
      uint8_t st_ = s.burn.step;
      bool fuel_step = st_ == BURN_STEP_IGNITION || st_ == BURN_STEP_WARM_UP || st_ == BURN_STEP_RUNNING ||
                       st_ == BURN_STEP_PRIMING;
      if (out.heartbeat != CHECKS_HB_RUNNING || s.burn.out.pump_cHz == 0 || !fuel_step)
        fail("fuel", "a pump stroke outside a fuel step or without the heartbeat");
      if (st_ != BURN_STEP_PRIMING)
        fuel_went_in = true;
    }
    HeaterBench::ms_out(out, step_before);
    pass_charge += uint64_t(pump_i * 1000);  // PWR-1: this millisecond's pump current
  }

  void glow_out(glow_cmd c, uint8_t step_before) {
    if (step_before == BURN_STEP_OFF && s.burn.step != BURN_STEP_OFF)
      fail("no_self_start", "the glow period left off");
    if ((vdda_fault() || !rail_up) && (c.width_us || c.enable))
      fail("vdda", "the glow on while VDDA is out of its window or still rising");
    pass_charge += uint64_t(plug_amps() * c.width_us);  // PWR-1: A x us = mA x ms
    if (c.width_us > 0) {
      pulsed = true;
      if (s.in.fan_rpm < s.burn.p.glow_min_fan_rpm || m.fan_rpm < s.burn.p.glow_min_fan_rpm - 100)
        fail("airflow", "a glow pulse without measured airflow");
    }
    // The budget: no pulse overfills it, but a probe can (150 us; allowed while any room is left).
    uint64_t probe = uint64_t(20000) * 20000 * s.glow.p.min_pulse_us / 10000u;
    if (s.glow.bucket_a2us > uint64_t(glow_bucket_cap_a2s(&s.glow)) * 1000000u + probe)
      fail("glow_budget", "the glow heat budget over its cap");
    HeaterBench::glow_out(c, step_before);
  }

  void plant() {
    HeaterBench::plant();
    st.sim_ms += TICK;
  }

  void co_stepped() {
    uint32_t r0 = safety_co_r0_to_save(&s);
    if (r0)
      co_r0_flash = r0, safety_co_r0_saved(&s, r0);
  }

  void step_out(const burn_inputs &in, uint8_t step_before) {
    (void) in;
    // The sequencer latches the fault of the monitor in its pass. The fault shows unless another
    // fault latched first. Then the first fault stays shown, and the log names the MCU fault
    // (fault_log). The latch stays until both faults go.
    if (s.mon.fault != MONITOR_OK && !s.burn.fault_latched)
      fail("mcu", "the sequencer not latched while the MCU's own fault is");
    if (mon_fault_shadow == MONITOR_OK && s.mon.fault != MONITOR_OK && !latched_shadow &&
        s.burn.fault != BURN_FAULT_MCU)
      fail("mcu", "the sequencer did not latch the MCU's own fault in its pass");
    if (s.mon.fault == MONITOR_OK && tick_far_ms >= 2100)
      fail("tick", "the second clock 20 % off for 2 s without a fault");
    if (s.mon.fault == MONITOR_TICK && mon_fault_shadow != MONITOR_TICK && tick_near_ms >= 1100)
      fail("tick", "a tick fault with the second clock within 15 %");
    st.vdda_faults += vdda_fault() && mon_fault_shadow != s.mon.fault;
    st.tick_faults += s.mon.fault == MONITOR_TICK && mon_fault_shadow != MONITOR_TICK;
    mon_fault_shadow = s.mon.fault;
    check_co(step_before == BURN_STEP_IGNITION || step_before == BURN_STEP_PURGE ||
             step_before == BURN_STEP_WARM_UP || step_before == BURN_STEP_RUNNING);
    if (step_before == BURN_STEP_OFF && s.burn.step != BURN_STEP_OFF)
      fail("no_self_start", "a pass of the safety loop left off");
    if (latched_shadow && !s.burn.fault_latched)
      fail("latch", "a latched fault cleared in a pass of the safety loop");
    if (!latched_shadow && s.burn.fault_latched)
      st.latched++;
    check_latched_shown(false);
    latched_shadow = s.burn.fault_latched;
    check_log(true);
  }

  fan_meas fan_meas_now(const burn_inputs &in) {
    fan_meas fm = HeaterBench::fan_meas_now(in);
    // A stiffer fan than the model, once up to speed (its start and stall do not change), at most
    // at the 5 A rating of the fan. With the 3 A of the pump and the logic, the glow derating alone
    // then keeps the budget. The fan step of PWR-2 is a backstop on the recorded fan currents.
    if (m.fan_rpm >= 1000 && m.fan_rpm * 2 >= s.fan.target)
      fm.isense_ma = uint16_t(std::min<uint32_t>(fm.isense_ma * fan_load / 100, 5000));
    pass_charge += uint64_t(fm.isense_ma) * TICK;
    return fm;
  }

  // PWR-1: the input current over the last 10 s, the bench's and the core's.
  void check_budget() {
    if (m.supply_cv >= 600)
      pass_charge += uint64_t(7500u * 100u / m.supply_cv) * TICK;  // the logic
    window_charge = window_charge - charge_ring[charge_i] + pass_charge;
    charge_ring[charge_i] = pass_charge;
    charge_i = (charge_i + 1) % charge_ring.size();
    pass_charge = 0;
    uint64_t avg_ma = window_charge / (10 * SEC);
    st.max_input_ma = std::max(st.max_input_ma, uint16_t(avg_ma));
    if (avg_ma > 11000)
      fail("budget", "the input current over 10 s above 11 A");
    if (budget_avg_ma(&s.budget) > 11000)
      fail("budget", "the core's estimate of the input current over 10 s above 11 A");
    if (s.burn.out.glow_w > s.glow_limit_w && now % SEC == 0)
      st.derated_s++;
  }

  void pass_out(const burn_inputs &in) {
    check_pass(in);
    check_budget();
    if (safety_params_save_pending(&s)) {
      params_flash.assign(PARAMS_IMAGE_MAX, 0);
      size_t n = params_pack(&s.params, params_flash.data(), params_flash.size());
      params_flash.resize(n);
      safety_params_saved(&s);
    }
    if (safety_plug_save_pending(&s)) {
      plug_flash.assign(PLUG_IMAGE_SIZE, 0);
      plug_pack(&s.plug, plug_flash.data(), plug_flash.size());
      safety_plug_saved(&s);
    }
    flush_log();
    esp_alive = now >= silent_until;
    HeaterBench::pass_out(in);
  }

  // CO (CO-1, CO-2): an alarm ends a run as any fault does, with a burn-off and a cooldown if fuel
  // went in, and latches. Nothing starts while it is on. A sensor fault is an alert only. With no
  // sensor fitted, neither comes.
  void check_co(bool fuel_before) {
    bool co_now = s.co.alarm;
    // The alarm clears only after a minute of clean air, the sensor fault only with a plausible
    // reading (the bench's own view of the air and the sensor, not the CO module's).
    if (co_alarm_shadow && !s.co.alarm && (co_ratio < s.co.cfg.clear_ratio || now - co_clean_ms < s.co.cfg.clear_ms))
      fail("co", "the CO alarm cleared without a minute of clean air");
    if (co_fault_shadow && !s.co.fault && co_adc >= 0 && s.co.cfg.fitted)  // "not fitted" clears it (CO-1)
      fail("co", "the CO sensor fault cleared with the sensor still open");
    st.co_alarms += s.co.alarm && !co_alarm_shadow;
    st.co_faults += s.co.fault && !co_fault_shadow;
    co_alarm_shadow = s.co.alarm, co_fault_shadow = s.co.fault;
    if (!s.co.cfg.fitted && (s.co.alarm || s.co.fault))
      fail("co", "a CO alarm or sensor fault with no sensor fitted");
    if (s.co.cfg.fitted != (s.burn.p.co_fitted ? 1 : 0))
      fail("co", "the CO alarm does not follow the CO-fitted parameter");
    if (co_now) {
      if (!s.burn.fault_latched)
        fail("co", "a CO alarm without a latched fault");
      if (burn_active(&s.burn))
        fail("co", "still running with a CO alarm");
      if (!co_shadow && fuel_before && s.burn.step != BURN_STEP_BURN_OFF && s.burn.step != BURN_STEP_COOLDOWN)
        fail("co", "a CO stop after fuel without a burn-off and cooldown");
    }
    co_shadow = co_now;
  }

  // Invariants after each pass.
  void check_pass(const burn_inputs &in) {
    const burn_params &p = s.burn.p;
    const burn_outputs &o = s.burn.out;
    uint8_t step = s.burn.step;

    if (o.glow_w > 0 && in.fan_rpm < p.glow_min_fan_rpm)
      fail("airflow", "glow asked without measured airflow");

    // Glow caps: per attempt (a new one from each entry into preheat), from the settings on 12 V;
    // on 24 V, 280 s per attempt and 300 s in any 10 minutes.
    uint32_t cap_now_s = s.burn.supply_24v ? p.glow_attempt_max_s
                                           : p.preheat_s + p.ignition_s + p.glow_after_flame_s + p.glow_at_stop_s;
    if (step == BURN_STEP_PREHEAT && prev_step != BURN_STEP_PREHEAT)
      attempt_glow_ms = 0, attempt_cap_s = cap_now_s;
    bool glowing = o.glow_w > 0;
    if (glowing)
      attempt_glow_ms += TICK;
    glow_window_ticks -= glow_ring[glow_ring_i];
    glow_ring[glow_ring_i] = glowing;
    glow_window_ticks += glowing;
    glow_ring_i = (glow_ring_i + 1) % glow_ring.size();
    // A setting applied after the attempt's start does not judge the glow it already had.
    if (glowing && attempt_glow_ms > std::max(attempt_cap_s, cap_now_s) * SEC + TICK)
      fail("glow_caps", "glow over its cap for one attempt");
    // Glow from before the supply rose above 18 V had no window: only more glow after that breaks it.
    if (glowing && s.burn.supply_24v && glow_window_ticks * TICK > uint32_t(p.glow_window_max_s) * SEC + TICK)
      fail("glow_caps", "glow over its cap in 10 minutes");

    // Fuel follows air.
    bool burn_fuel = o.pump_cHz > 0 && step != BURN_STEP_PRIMING;
    if (burn_fuel && o.fan_rpm == 0)
      fail("fuel", "fuel asked with the fan stopped");
    if (burn_fuel && in.fan_rpm < p.fan_stall_rpm) {
      no_air_fuel_ms += TICK;
      if (no_air_fuel_ms > 1500)
        fail("fuel", "fuel for more than 1.5 s without measured airflow");
    } else {
      no_air_fuel_ms = 0;
    }

    // Once fuel went in, the fan cools a hot heater.
    bool hot = in.hx_c10 != BURN_UNKNOWN_TEMP && in.hx_c10 >= p.cool_c10;
    if (step == BURN_STEP_OFF && !hot)
      fuel_went_in = false;
    // A stall or a lockout stops the fan at once. The fan stays stopped until its next speed
    // command, or until a fault reset clears the lockout (a reset with the heater hot cools it).
    if (step == BURN_STEP_FAN_RETRY || (s.burn.fault_latched && s.burn.fault == BURN_FAULT_FAN) ||
        s.fan.fault != FAN_FAULT_NONE)
      fan_stop_excused = true;
    else if (o.fan_rpm > 0)
      fan_stop_excused = false;
    if (fuel_went_in && hot && o.fan_rpm == 0 && !fan_stop_excused)
      fail("fan_hot", "the fan stopped with a hot heat exchanger after fuel went in");

    // Fan stall retries.
    if (step == BURN_STEP_FAN_RETRY && prev_step != BURN_STEP_FAN_RETRY) {
      st.stalls++;
      if (++stall_retries > p.fan_retries)
        fail("stall_retries", "more fan stall retries than allowed before a lockout");
      turning_ms = 0;
    }
    if (s.burn.fault_latched && s.burn.fault == BURN_FAULT_FAN && s.burn.why == BURN_WHY_FAN_STALL &&
        prev_step != step && step == BURN_STEP_OFF)
      st.lockouts++;
    if (o.fan_rpm > 0 && in.fan_rpm >= p.fan_stall_rpm && step != BURN_STEP_FAN_RETRY) {
      turning_ms += TICK;
      if (turning_ms >= uint32_t(p.fan_retry_forget_s) * SEC)
        stall_retries = 0;
    }

    // The fan turns only from its duty here, unless its switch is stuck on: a speed fault (FAN-3,
    // FAN-6) without that is a false alarm.
    fan_stuck_seen = fan_stuck_seen || fan_stuck_on;
    if ((s.fan.fault == FAN_FAULT_OVERSPEED || s.fan.fault == FAN_FAULT_UNCOMMANDED) && !fan_stuck_seen)
      fail("fan_false", "a fan speed fault with the fan driven only by its duty");

    // The stages' parameters never change, apart from the ones a setting gives.
    glow_params gp;
    glow_params_default(&gp);
    fan_params fp;
    fan_params_default(&fp);
    pump_params pp;
    pump_params_default(&pp);
    checks_params cp;
    checks_params_default(&cp);
    fp.ff_pct = s.burn.p.fan_ramp_pct;
    cp.rearm_max_c10 = s.burn.p.overheat_derate_c10;
    if (std::memcmp(&gp, &s.glow.p, sizeof(gp)) || std::memcmp(&fp, &s.fan.p, sizeof(fp)) ||
        std::memcmp(&pp, &s.pump.p, sizeof(pp)) || std::memcmp(&cp, &s.chk.p, sizeof(cp)))
      fail("config", "a stage's parameters changed");
    if (std::memcmp(&s.burn.p, &s.params.live, sizeof(burn_params)))
      fail("config", "the sequencer does not run on the applied parameters");

    // Liveness: what the sequencer asks of a healthy stage happens.
    bool fan_can = o.fan_rpm >= 1000 && !m.fan_stalled && !fan_stuck_on && s.fan.fault == FAN_FAULT_NONE &&
                   m.supply_cv >= 1000;
    fan_slow_ms = fan_can && in.fan_rpm < o.fan_rpm / 2 ? fan_slow_ms + TICK : 0;
    if (fan_slow_ms > 6 * SEC)
      fail("live", "the fan stage does not turn a free fan");
    bool glow_can = o.glow_w > 0 && m.fan_rpm >= p.glow_min_fan_rpm && board_c10 <= s.glow.p.board_max_c10 &&
                    !glow_trips && !glow_ls && s.glow.fault == GLOW_FAULT_NONE &&
                    s.glow.bucket_a2us < uint64_t(glow_bucket_cap_a2s(&s.glow)) * 1000000u / 2 && s.glow_limit_w >= s.budget.p.glow_min_w;
    glow_wait_ms = glow_can && !pulsed ? glow_wait_ms + TICK : 0;
    if (glow_wait_ms > 2 * SEC)
      fail("live", "the glow stage does not pulse");
    bool pump_can = o.pump_cHz > 0 && s.pump.fault == PUMP_FAULT_NONE && latch_armed && !pump_hs && !pump_open &&
                    !pump_ls && !pump_oc;
    pump_wait_ms = pump_can && !stroked ? pump_wait_ms + TICK : 0;
    if (pump_wait_ms > 3 * SEC)
      fail("live", "the pump does not stroke");
    pulsed = stroked = false;

    // The dead-man.
    uint8_t state = burn_state(&s.burn);
    bool running = state == BURN_STATE_STARTING || state == BURN_STATE_HEATING || state == BURN_STATE_FAN_ONLY ||
                   state == BURN_STATE_PRIMING;
    if (running && (!heard || now - last_frame_ms >= LINK_DEADMAN_MS + TICK))
      fail("deadman", "still running 2 s after the last valid frame");
    if (s.burn.why == BURN_WHY_DEADMAN && prev_step != step && (step == BURN_STEP_BURN_OFF || step == BURN_STEP_OFF) &&
        (prev_step != BURN_STEP_BURN_OFF && prev_step != BURN_STEP_COOLDOWN))
      st.deadman++;
    if (step == BURN_STEP_RUNNING && prev_step != BURN_STEP_RUNNING)
      st.running++;
    if (trace && s.start_result != last_result)
      std::printf("%10.2f   start result %u (fault %u why %u)\n", now / 1000.0, s.start_result, s.burn.fault, s.burn.why);
    last_result = s.start_result;
    if (trace && step != prev_step)
      std::printf("%10.2f   step %u -> %u (fault %u why %u%s, start result %u)\n", now / 1000.0, prev_step, step,
                  s.burn.fault, s.burn.why, s.burn.fault_latched ? " latched" : "", s.start_result);
    if (glowing && (now % SEC) == 0)
      st.glow_s++;
    prev_step = step;
  }

  // ---------------------------------------------------------------- events

  bool trace = std::getenv("SOAK_TRACE") != nullptr;

  void user_start(Mode mode) {
    esphome::flamekeeper::Outcome o = client.set_mode(mode);
    if (o.result == esphome::flamekeeper::Result::NOT_OFF)
      client.set_mode(Mode::OFF);  // the heater runs in another mode: the user stops it first
    if (trace)
      std::printf("%10.2f   start %u: %s\n", now / 1000.0, unsigned(mode), o.accepted() ? "sent" : o.reason);
  }

  void apply(const Ev &e) {
    st.events++;
    if (trace)
      std::printf("%10.2f %s %u %u\n", now / 1000.0, KIND_NAMES[e.kind], e.a, e.b);
    switch (e.kind) {
      case U_HEAT: user_start(Mode::HEAT); break;
      case U_FAN: user_start(Mode::FAN); break;
      case U_PRIME: user_start(Mode::PRIME); break;
      case U_OFF: client.set_mode(Mode::OFF); break;
      case U_POWER: client.set_power_demand(uint8_t(e.a)); break;
      case U_PARAM: {
        const param_def &d = PARAM_TABLE[e.a % PARAM_COUNT];
        int32_t v = e.b & 0x80000000u ? int32_t(e.b) : d.min + int32_t(e.b % uint32_t((d.max - d.min) / (d.step ? d.step : 1) + 1)) * d.step;
        client.param_set(d.id, v);
        break;
      }
      case U_APPLY: client.param_apply(); break;
      case U_DISCARD: client.param_discard(); break;
      case U_DEFAULTS: client.reset_parameters(); break;
      case U_FAULT_RESET: client.reset_fault(); break;
      case U_NEW_PLUG: client.glow_plug_fitted(); break;
      case L_SILENT: silent_until = now + e.a; break;
      case L_GARBAGE:
      case L_GARBAGE_ESP: {
        Rng r(e.b);
        for (uint32_t i = 0; i < e.a; i++) {
          uint8_t b = uint8_t(r.below(4) == 0 ? (e.kind == L_GARBAGE ? LINK_REQUEST : LINK_REPLY) : r.next());
          if (e.kind == L_GARBAGE)
            to_mcu(b);
          else
            to_esp.push_back(b);
        }
        break;
      }
      case L_DROP:
        drop_until = now + e.a, drop_permille = e.b % 1000, wire_rng = Rng(e.b);
        break;
      case M_RESET:
        st.resets++;
        init_mcu(uint8_t(e.a));
        break;
      case E_RESET:
        client = LinkClient(this);
        to_esp.clear();
        break;
      case F_FAN_STALL: m.fan_stalled = int(e.a); break;
      case F_FAN_STUCK_ON: fan_stuck_on = e.a != 0; break;
      case F_SENSOR_OPEN: m.sensor_open = int(e.a); break;
      case F_SUPPLY: m.supply_cv = uint16_t(e.a); break;
      case F_OVERHEAT_LATCH:
        if (e.a)
          overheat_trip = true, latch_armed = 0;
        break;
      case F_GLOW_TRIPS: glow_trips = e.a != 0; break;
      case F_GLOW_LS: glow_ls = e.a != 0; break;
      case F_PUMP_OPEN: pump_open = e.a != 0; break;
      case F_PUMP_LS: pump_ls = e.a != 0; break;
      case F_PUMP_HS: pump_hs = e.a != 0; break;
      case F_PUMP_OC: pump_oc = e.a != 0; break;
      case F_BOARD_HOT: board_c10 = int16_t(e.a); break;
      case F_NO_IGNITION: m.no_ignition = int(e.a); break;
      case F_FLAME_OUT: m.kill_flame = int(e.a); break;
      case F_CO:
        if (e.a >= 300 && co_ratio < 300)
          co_clean_ms = now;
        co_ratio = e.a;
        break;
      case F_CO_OPEN: co_adc = e.a ? 10 : -1; break;  // an open sensor reads 10
      case F_CO_HEATER: co_heater_dead = e.a != 0; break;
      case U_CO_FITTED:  // a factory value: written directly to the table (CO-1), applied over the link
        params_set(&s.params, 0x52, int32_t(e.a));
        client.param_apply();
        break;
      case F_VDDA: vdda_level = uint16_t(e.a), vdda_until = now + e.b; break;
      case F_TICK: clock_ratio = e.a; break;
      case F_FAN_LOAD: fan_load = e.a; break;
      default: break;
    }
  }
};

bool is_fault(uint32_t kind) { return kind >= F_FAN_STALL && kind != E_RESET && kind != U_CO_FITTED; }

// The schedule of a seed: on average, an event about every two minutes. Each fault goes off again
// after a while (some only at the next MCU reset).
std::vector<Ev> schedule(uint32_t seed, uint32_t hours) {
  Rng r(seed);
  std::vector<Ev> ev;
  const uint32_t end = hours * HOUR;
  struct W {
    uint8_t kind;
    uint32_t weight;
  };
  const W weights[] = {{U_HEAT, 40}, {U_FAN, 6},  {U_PRIME, 3}, {U_OFF, 16}, {U_POWER, 12}, {U_PARAM, 6},
                       {U_APPLY, 4}, {U_DISCARD, 1}, {U_DEFAULTS, 1}, {U_FAULT_RESET, 10}, {U_NEW_PLUG, 2},
                       {L_SILENT, 5}, {L_GARBAGE, 5}, {L_GARBAGE_ESP, 3}, {L_DROP, 3}, {M_RESET, 3},
                       {F_FAN_STALL, 3}, {F_FAN_STUCK_ON, 1}, {F_SENSOR_OPEN, 2}, {F_SUPPLY, 3},
                       {F_OVERHEAT_LATCH, 1}, {F_GLOW_TRIPS, 2}, {F_GLOW_LS, 1}, {F_PUMP_OPEN, 1},
                       {F_PUMP_LS, 1}, {F_PUMP_HS, 1}, {F_PUMP_OC, 1}, {F_BOARD_HOT, 2}, {F_NO_IGNITION, 3},
                       {F_FLAME_OUT, 2}, {F_CO, 2}, {E_RESET, 2}, {F_CO_OPEN, 1}, {F_CO_HEATER, 1},
                       {U_CO_FITTED, 1}};
  uint32_t total = 0;
  for (const W &w : weights)
    total += w.weight;
  uint32_t t = r.range(1 * SEC, 30 * SEC);
  while (t < end) {
    uint32_t pick = r.below(total), kind = 0;
    for (const W &w : weights) {
      if (pick < w.weight) {
        kind = w.kind;
        break;
      }
      pick -= w.weight;
    }
    Ev e{t, uint8_t(kind), 0, 0};
    uint32_t off_after = 0;
    switch (kind) {
      case U_POWER: e.a = r.below(101); break;
      case U_PARAM: e.a = r.below(64), e.b = r.below(8) == 0 ? r.next() | 0x80000000u : r.next(); break;
      case U_APPLY: e.a = r.below(2); break;
      case L_SILENT: e.a = r.below(3) == 0 ? r.range(100, 2500) : r.range(1 * SEC, 20 * SEC); break;
      case L_GARBAGE:
      case L_GARBAGE_ESP: e.a = r.range(1, 200), e.b = r.next(); break;
      case L_DROP: e.a = r.range(1 * SEC, 30 * SEC), e.b = r.range(1, 500) + 1000 * r.below(1000); break;
      case M_RESET: e.a = r.range(LINK_RESET_POWER_ON, LINK_RESET_SOFTWARE); break;
      case F_SUPPLY: {
        uint32_t c = r.below(4);
        e.a = c == 0 ? r.range(800, 1100) : c == 1 ? r.range(2800, 3300) : c == 2 ? r.range(1800, 2700) : r.range(1100, 1300);
        off_after = r.range(100, 20 * SEC);
        break;
      }
      case F_BOARD_HOT: e.a = r.range(800, 1150), off_after = r.range(5 * SEC, 10 * MIN); break;
      case F_OVERHEAT_LATCH: e.a = 1; break;
      case F_CO: {
        uint32_t c = r.below(3);
        e.a = c == 0 ? r.range(1, 10) : c == 1 ? r.range(11, 30) : r.range(31, 600);
        off_after = r.range(5 * SEC, 10 * MIN);
        break;
      }
      case U_CO_FITTED: e.a = r.below(3) ? 1 : 0; break;
      default:
        if (is_fault(kind)) {
          e.a = 1;
          off_after = r.below(2) ? r.range(100, 3 * SEC) : r.range(3 * SEC, 15 * MIN);
        }
        break;
    }
    ev.push_back(e);
    if (off_after) {
      Ev off = e;
      off.t = t + off_after;
      off.a = kind == F_SUPPLY ? 1260 : kind == F_BOARD_HOT ? 350 : kind == F_CO ? 1000 : 0;
      ev.push_back(off);
    }
    // The user notices: a fault reset once the fault goes, and a power cycle for a tripped latch.
    if (is_fault(kind) && r.below(2))
      ev.push_back(Ev{t + off_after + r.range(1 * SEC, 5 * MIN), U_FAULT_RESET, 0, 0});
    if (kind == F_OVERHEAT_LATCH)
      ev.push_back(Ev{t + r.range(10 * SEC, 30 * MIN), M_RESET, LINK_RESET_POWER_ON, 0});
    // Mostly minutes apart, sometimes in a burst.
    t += r.below(4) == 0 ? r.range(50, 5 * SEC) : r.range(5 * SEC, 5 * MIN);
  }
  // The supply and the clock of the MCU come from a separate random stream, so the events above
  // do not depend on it. About one VDDA excursion every 20 minutes: glitches, long excursions, the
  // edges of the window (inside it), and 10 or 11 ms just out of it. About every hour, a second
  // clock that is off. For much of the time, a stiffer fan (more current: the input budget binds).
  Rng x(seed * 7919u + 13u);
  for (uint32_t u = x.range(1 * MIN, 40 * MIN); u < end; u += x.range(1 * MIN, 40 * MIN)) {
    uint32_t c = x.below(5);
    uint32_t out = x.below(2) ? x.range(2600, 2990) : x.range(3610, 3900);
    Ev e{u, F_VDDA, out, 0};
    e.b = c == 0 ? x.range(1, 9) : c == 1 ? x.range(11, 3 * SEC) : c == 2 ? 10 + x.below(2) : 0;
    if (c >= 3)
      e.a = c == 3 ? 3000 : 3600, e.b = x.range(1 * SEC, 60 * SEC);
    ev.push_back(e);
    if (e.b > 10 && e.a != 3000 && e.a != 3600 && x.below(2))
      ev.push_back(Ev{u + e.b + x.range(1 * SEC, 3 * MIN), U_FAULT_RESET, 0, 0});
    if (x.below(3) == 0) {
      uint32_t t0 = u + x.range(1 * SEC, 10 * MIN), k = x.below(4);
      uint32_t ratio = k == 0 ? x.range(850, 1150) : k == 1 ? x.range(300, 790) : k == 2 ? x.range(1210, 3000) : 0;
      ev.push_back(Ev{t0, F_TICK, ratio, 0});
      ev.push_back(Ev{t0 + x.range(1 * SEC, 5 * MIN), F_TICK, 1000, 0});
      if (x.below(2))
        ev.push_back(Ev{t0 + x.range(5 * MIN, 8 * MIN), U_FAULT_RESET, 0, 0});
    }
    if (x.below(4) != 0) {
      uint32_t t0 = u + x.range(1 * SEC, 10 * MIN);
      ev.push_back(Ev{t0, F_FAN_LOAD, x.range(200, 15000), 0});
      ev.push_back(Ev{t0 + x.range(2 * MIN, 40 * MIN), F_FAN_LOAD, 100, 0});
    }
  }
  std::stable_sort(ev.begin(), ev.end(), [](const Ev &x, const Ev &y) { return x.t < y.t; });
  return ev;
}

struct Outcome {
  std::string violation;
  uint32_t at_ms = 0;
  Stats st;
};

Outcome run(const std::vector<Ev> &ev, uint32_t end_ms) {
  Bench *b = new Bench;
  size_t next = 0;
  while (b->now < end_ms && b->violation.empty()) {
    while (next < ev.size() && ev[next].t <= b->now)
      b->apply(ev[next++]);
    b->pass();
  }
  Outcome o;
  o.violation = b->violation;
  o.at_ms = b->violation_ms;
  o.st = b->st;
  o.st.pump_cuts = b->pump_cuts;
  o.st.bad_frames = b->s.parser.bad;
  delete b;
  return o;
}

std::string invariant_of(const std::string &v) { return v.substr(0, v.find(' ')); }

// Drops events while the same invariant still fails, coarse to fine.
std::vector<Ev> shrink(std::vector<Ev> ev, uint32_t &end_ms, const std::string &inv) {
  for (size_t chunk = ev.size() / 2; chunk >= 1; chunk /= 2) {
    for (size_t i = 0; i < ev.size();) {
      std::vector<Ev> trial(ev.begin(), ev.begin() + long(i));
      trial.insert(trial.end(), ev.begin() + long(i + chunk < ev.size() ? i + chunk : ev.size()), ev.end());
      Outcome o = run(trial, end_ms);
      if (!o.violation.empty() && invariant_of(o.violation) == inv) {
        ev = trial;
        end_ms = o.at_ms + TICK;
      } else {
        i += chunk;
      }
    }
    if (chunk == 1)
      break;
  }
  return ev;
}

void print_events(const std::vector<Ev> &ev, uint32_t end_ms) {
  std::printf("  // %zu events, fails by %u ms\n  const Ev events[] = {\n", ev.size(), end_ms);
  for (const Ev &e : ev)
    std::printf("      {%u, %s, %u, %u},\n", e.t, KIND_NAMES[e.kind], e.a, e.b);
  std::printf("  };\n");
}

// ---------------------------------------------------------------- fixed schedules (shrunk seeds)

int regressions_failed = 0, regressions_run = 0;

void regression(const char *name, const std::vector<Ev> &ev, uint32_t end_ms) {
  regressions_run++;
  Outcome o = run(ev, end_ms);
  if (!o.violation.empty()) {
    regressions_failed++;
    std::printf("FAIL regression %s: %s\n", name, o.violation.c_str());
  }
}

void regressions() {
  // CO in the air during a run: the alarm stops the run and latches. A staged "CO sensor not
  // fitted" then applies with the heater off, and a fault reset follows. The CO alarm must not
  // clear without a minute of clean air.
  regression("co_unfit_during_alarm",
             {{606163, U_HEAT, 0, 0}, {1197273, U_CO_FITTED, 0, 0}, {1733928, F_CO, 6, 0}, {1971721, U_APPLY, 0, 0},
              {1980 * SEC, U_FAULT_RESET, 0, 0}},
             2000 * SEC);
  // A fan freezes for 3 s in ignition and frees before the sequencer declares a stall
  // (fan_freed_overspeed). The integral of the speed loop must not wind up while the fan slows.
  // Otherwise the freed fan overshoots past 1.2 x its command, and the fan stage latches an
  // overspeed fault. fan_double_freeze: two short freezes 0.7 s apart in a run, with the slowing
  // fan between half and all of its command.
  regression("fan_double_freeze",
             {{1944266, U_HEAT, 0, 0},
              {2099796, F_FAN_STALL, 1, 0},
              {2102195, F_FAN_STALL, 0, 0},
              {2102892, F_FAN_STALL, 1, 0},
              {2105686, F_FAN_STALL, 0, 0}},
             2120 * SEC);
  regression("fan_freed_overspeed",
             {{300 * SEC, U_HEAT, 0, 0}, {340 * SEC, F_FAN_STALL, 1, 0}, {343 * SEC, F_FAN_STALL, 0, 0}}, 420 * SEC);
  // A fan freezes in a run and locks out in the cooldown, with the heater hot. The fan then frees
  // and the user resets the fault: the fan must cool the heater, and the heater must not stay off
  // and hot.
  regression("fault_reset_hot",
             {{300 * SEC, U_HEAT, 0, 0},
              {1200 * SEC, F_FAN_STALL, 1, 0},
              {1225 * SEC, F_FAN_STALL, 0, 0},
              {1230 * SEC, U_FAULT_RESET, 0, 0}},
             1300 * SEC);
  // A stop from the link between two passes of the safety loop. In burn-off, the pump must not
  // stroke (and the glow must not pulse) on the outputs of the last pass, not even for 10 ms.
  regression("stop_between_passes", {{300053, U_HEAT, 0, 0}, {512996, U_POWER, 92, 0}, {829914, U_OFF, 0, 0}},
             829980 + SEC);
  // Two failed attempts, then a new start. The 10-minute glow window must not drop glow up to a
  // minute early (as one-minute buckets do), so the new start cannot go past 240 s of glow in a
  // 10-minute window. The event times keep their alignment to one-minute buckets.
  regression("glow_window_buckets",
             {{153318, U_FAN, 0, 0},
              {351667, F_FLAME_OUT, 1, 0},
              {568443, U_HEAT, 0, 0},
              {569086, U_HEAT, 0, 0},
              {803162, U_OFF, 0, 0},
              {1085994, U_HEAT, 0, 0}},
             1153240 + 30 * SEC);
  // A stage that starts again keeps its own parameters: fan_init(&s->fan, &s->fan.p, ...) must not
  // zero them before the copy. After a fan stall retry the fan turns again, and after a fault reset
  // of a pump fault the pump strokes again. A stall that frees in the wait, during the preheat of
  // the first start:
  regression("fan_retry_params", {{300 * SEC, U_HEAT, 0, 0}, {310 * SEC, F_FAN_STALL, 1, 0}, {318 * SEC, F_FAN_STALL, 0, 0}},
             420 * SEC);
  regression("pump_reset_params",
             {{195453, U_HEAT, 0, 0},
              {197918, F_PUMP_LS, 1, 0},
              {380903, F_PUMP_LS, 0, 0},
              {426291, U_FAULT_RESET, 0, 0},
              {449200, U_HEAT, 0, 0}},
             483420 + 10 * SEC);
  // An MCU reset with a hot heat exchanger: the sequencer is already in the cooldown, not "off".
  // It must still get the saved parameters from the table, so the cooldown and every later start
  // run on the saved parameters, not on the defaults.
  regression("params_after_hot_reset",
             {{300 * SEC, U_PARAM, 48, 1055619670},
              {310 * SEC, U_POWER, 92, 0},
              {320 * SEC, U_APPLY, 1, 0},
              {330 * SEC, U_HEAT, 0, 0},
              {650 * SEC, M_RESET, 6, 0}},
             660 * SEC);
}

}  // namespace

int main(int argc, char **argv) {
  uint32_t first = 1, last = 6, hours = 1, shrink_seed = 0;
  bool quiet = false;
  for (int i = 1; i < argc; i++) {
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      const char *a = argv[++i];
      first = uint32_t(std::strtoul(a, nullptr, 0));
      const char *dash = std::strchr(a, '-');
      last = dash ? uint32_t(std::strtoul(dash + 1, nullptr, 0)) : first;
    } else if (!std::strcmp(argv[i], "--hours") && i + 1 < argc) {
      hours = uint32_t(std::strtoul(argv[++i], nullptr, 0));
    } else if (!std::strcmp(argv[i], "--shrink") && i + 1 < argc) {
      shrink_seed = uint32_t(std::strtoul(argv[++i], nullptr, 0));
    } else if (!std::strcmp(argv[i], "--quiet")) {
      quiet = true;
    }
  }
  if (shrink_seed != 0) {
    std::vector<Ev> ev = schedule(shrink_seed, hours);
    uint32_t end = hours * HOUR;
    Outcome o = run(ev, end);
    if (o.violation.empty()) {
      std::printf("seed %u: no violation in %u h\n", shrink_seed, hours);
      return 0;
    }
    std::printf("seed %u: %s\n", shrink_seed, o.violation.c_str());
    end = o.at_ms + TICK;
    ev = shrink(ev, end, invariant_of(o.violation));
    std::printf("shrunk: %s\n", run(ev, end).violation.c_str());
    print_events(ev, end);
    return 1;
  }

  regressions();
  Stats total;
  int failed = 0;
  for (uint32_t seed = first; seed <= last; seed++) {
    Outcome o = run(schedule(seed, hours), hours * HOUR);
    total.add(o.st);
    if (!o.violation.empty()) {
      failed++;
      std::printf("FAIL seed %u: %s\n", seed, o.violation.c_str());
    } else if (!quiet && last - first < 50) {
      std::printf("seed %u: ok (%u starts, %u running, %u stalls, %u lockouts, %u dead-man, %u resets, %u CO alarms, "
                  "%u CO faults, %u pump cuts, %u VDDA faults, %u tick faults, %u s derated)\n",
                  seed, o.st.starts, o.st.running, o.st.stalls, o.st.lockouts, o.st.deadman, o.st.resets,
                  o.st.co_alarms, o.st.co_faults, o.st.pump_cuts, o.st.vdda_faults, o.st.tick_faults, o.st.derated_s);
    }
  }
  std::printf("soak: %u seeds x %u h = %.1f h simulated, %u events, %u starts, %u reached running, %u stall "
              "retries, %u lockouts, %u dead-man stops, %u MCU resets, %u faults latched, %u fault resets, "
              "%u glow s, %u frames (%u bad), %u CO alarms, %u CO sensor faults, %u pump cuts, %u VDDA faults, "
              "%u tick faults, %u s glow derated, %.2f A most over 10 s, %u fault log entries in flash; "
              "%d regressions; %d failures\n",
              last - first + 1, hours, total.sim_ms / 3600000.0, total.events, total.starts, total.running,
              total.stalls, total.lockouts, total.deadman, total.resets, total.latched, total.fault_resets,
              total.glow_s, total.frames, total.bad_frames, total.co_alarms, total.co_faults, total.pump_cuts,
              total.vdda_faults, total.tick_faults, total.derated_s, total.max_input_ma / 1000.0, total.logged,
              regressions_run, failed + regressions_failed);
  return failed + regressions_failed ? 1 : 0;
}
