#include "ble_protocol.h"

#include "automation.h"
#include "aux_io.h"
#include "bytes.h"
#include "history.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace esphome {
namespace flamekeeper {
namespace ble {

namespace {

const uint8_t BASE_UUID[16] = {0x81, 0xce, 0x00, 0x00, 0x02, 0x4c, 0x41, 0x4c,
                               0x9c, 0xa7, 0xe0, 0x97, 0x2f, 0xed, 0x52, 0xee};

size_t result(uint8_t req, uint8_t opcode, Result r, const char *text, uint8_t *out, size_t cap) {
  out[0] = req;
  out[1] = opcode;
  out[2] = uint8_t(r);
  size_t n = 3;
  if (text != nullptr) {
    size_t len = strlen(text);
    if (len > cap - n)
      len = cap - n;
    memcpy(out + n, text, len);
    n += len;
  }
  return n;
}

size_t outcome(uint8_t req, uint8_t opcode, const Outcome &o, uint8_t *out, size_t cap) {
  return result(req, opcode, o.result, o.result == Result::OK ? nullptr : o.reason, out, cap);
}


// PARAM_GROUP: the code and name of the index-th group that has parameters, in menu order
// (PARAM_GROUP_ORDER). Each PARAM_DESCRIBE tells the group of its parameter.
size_t param_group(uint8_t req, uint8_t opcode, uint8_t index, const Controller &c, uint8_t *out, size_t cap) {
  const size_t total = c.param_count();
  uint8_t groups = 0;
  int found = -1;
  for (ParamGroup g : PARAM_GROUP_ORDER) {
    bool any = false;
    ParamInfo info;
    for (size_t i = 0; i < total && !any; i++)
      any = c.param_info(i, info) && info.group == g;
    if (!any)
      continue;
    if (groups == index)
      found = int(g);
    groups++;
  }
  if (found < 0)
    return result(req, opcode, Result::OUT_OF_RANGE, "no such group index", out, cap);
  size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
  out[k] = index;
  out[k + 1] = groups;
  out[k + 2] = uint8_t(found);
  k += 3;
  const char *name = param_group_name(ParamGroup(found));
  size_t len = strlen(name);
  if (len > cap - k)
    len = cap - k;
  memcpy(out + k, name, len);
  return k + len;
}


uint8_t fixed_u8_or(float v, uint8_t unknown) {
  if (std::isnan(v) || v < 0.0f)
    return unknown;
  return v >= 254.5f ? 254 : uint8_t(std::lround(v));
}

void put_timer(uint8_t *p, const TimerSpec &t) {
  p[0] = t.flags;
  p[1] = t.days;
  put_u16(p + 2, t.start_min);
  put_u32(p + 4, t.once_utc);
  put_u16(p + 8, t.duration_min);
  p[10] = t.mode;
  p[11] = t.heat_mode;
  p[12] = t.power;
  put_u16(p + 13, uint16_t(t.target_x10));
}

TimerSpec get_timer(const uint8_t *p) {
  TimerSpec t;
  t.flags = p[0];
  t.days = p[1];
  t.start_min = get_u16(p + 2);
  t.once_utc = uint32_t(get_i32(p + 4));
  t.duration_min = get_u16(p + 8);
  t.mode = p[10];
  t.heat_mode = p[11];
  t.power = p[12];
  t.target_x10 = int16_t(get_u16(p + 13));
  return t;
}

// Writes a thermometer at `p` as SENSOR_FOUND and SENSOR_STATUS send it: address, kind, RSSI,
// temperature, humidity, battery.
size_t put_sensor(uint8_t *p, const FoundSensor &f) {
  memcpy(p, f.address, 6);
  p[6] = uint8_t(f.kind);
  p[7] = uint8_t(f.rssi);
  put_fixed_i16(p + 8, f.temperature_c, 10.0f);
  p[10] = fixed_u8_or(f.humidity_pct, 0xFF);
  p[11] = f.battery_pct < 0 ? 0xFF : uint8_t(f.battery_pct);
  return 12;
}

// The commands for the AUX wires (PROTOCOL.md, AUX wires). A board without AUX wires answers
// wires = 0 and keeps the records.
size_t aux_command(uint8_t req, uint8_t opcode, const uint8_t *arg, size_t n, AuxIo &x, uint8_t *out, size_t cap) {
  auto bad = [&]() { return result(req, opcode, Result::BAD_LENGTH, "wrong argument length", out, cap); };
  const uint8_t wires = uint8_t(x.wires());
  switch (opcode) {
    case op::AUX_GET: {
      AuxRecord r;
      if (n != 1)
        return bad();
      if (!x.get(arg[0], r))
        return result(req, opcode, Result::OUT_OF_RANGE, "no such wire", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k] = arg[0];
      out[k + 1] = wires;
      out[k + 2] = r.function;
      out[k + 3] = r.flags;
      put_u16(out + k + 4, r.time);
      put_u16(out + k + 6, r.threshold);
      put_u16(out + k + 8, r.reserved);
      return k + 10;
    }
    case op::AUX_SET: {
      if (n != 9)
        return bad();
      AuxRecord r;
      r.function = arg[1];
      r.flags = arg[2];
      r.time = get_u16(arg + 3);
      r.threshold = get_u16(arg + 5);
      r.reserved = get_u16(arg + 7);
      return outcome(req, opcode, x.set(arg[0], r), out, cap);
    }
    case op::AUX_STATUS: {
      if (n != 0)
        return bad();
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k++] = wires;
      for (size_t i = 0; i < AuxIo::WIRES; i++, k += 4) {
        const AuxIo::WireStatus w = x.status(i);
        out[k] = w.function;
        out[k + 1] = w.flags;
        put_u16(out + k + 2, w.centivolts);
      }
      return k;
    }
    case op::AUX_SWITCH:
      if (n != 2)
        return bad();
      if (arg[1] > 1)
        return result(req, opcode, Result::OUT_OF_RANGE, "on is 0 or 1", out, cap);
      return outcome(req, opcode, x.switch_output(arg[0], arg[1] != 0), out, cap);
    default:
      return result(req, opcode, Result::UNKNOWN_OPCODE, "unknown opcode", out, cap);
  }
}

// The automation commands (PROTOCOL.md).
size_t automation_command(uint8_t req, uint8_t opcode, const uint8_t *arg, size_t n, Automation &a, Controller &c,
                          Source source, uint8_t *out, size_t cap) {
  auto bad = [&]() { return result(req, opcode, Result::BAD_LENGTH, "wrong argument length", out, cap); };
  const uint32_t now = c.now();
  switch (opcode) {
    case op::CLOCK_SET:
      if (n != 4)
        return bad();
      return outcome(req, opcode, a.set_clock(get_u32(arg), ClockSource::APP, now), out, cap);
    case op::TIME_ZONE_SET: {
      // u8 n, POSIX TZ, u8 m, IANA name
      if (n < 2 || n < size_t(2 + arg[0]) || n != size_t(2 + arg[0] + arg[1 + arg[0]]))
        return bad();
      const size_t pn = arg[0], nn = arg[1 + pn];
      if (pn == 0 || pn > Automation::TZ_MAX || nn > Automation::ZONE_NAME_MAX)
        return result(req, opcode, Result::OUT_OF_RANGE, "a POSIX zone of 1 to 63 bytes, a name of at most 40", out, cap);
      char tz[Automation::TZ_MAX + 1], name[Automation::ZONE_NAME_MAX + 1];
      memcpy(tz, arg + 1, pn);
      tz[pn] = '\0';
      memcpy(name, arg + 2 + pn, nn);
      name[nn] = '\0';
      return outcome(req, opcode, a.set_time_zone(tz, name), out, cap);
    }
    case op::CLOCK_GET: {
      if (n != 0)
        return bad();
      const uint32_t utc = a.utc(now);
      int32_t off_now = 0, off_after = 0;
      uint32_t next = 0;
      a.zone_info(utc, &off_now, &next, &off_after);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      put_u32(out + k, utc);
      out[k + 4] = uint8_t(utc == 0 ? ClockSource::NONE : a.clock_source());
      out[k + 5] = uint8_t((a.clock_trusted() ? 0x01 : 0) | (a.time_zone().empty() ? 0 : 0x02));
      put_u32(out + k + 6, uint32_t(off_now));
      put_u32(out + k + 10, next);
      put_u32(out + k + 14, uint32_t(off_after));
      k += 18;
      const size_t pn = a.time_zone().size(), nn = a.zone_name().size();
      out[k++] = uint8_t(pn);
      memcpy(out + k, a.time_zone().data(), pn);
      k += pn;
      out[k++] = uint8_t(nn);
      memcpy(out + k, a.zone_name().data(), nn);
      return k + nn;
    }
    case op::METERS: {
      if (n != 0)
        return bad();
      FuelMeter::Totals t = a.meters(now);
      const uint32_t v[9] = {t.run_fuel,  t.run_burn,  t.run_glow,  t.month_fuel, t.month_burn,
                             t.life_fuel, t.life_burn, t.life_glow, t.tank_used};
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      for (uint32_t x : v) {
        put_u32(out + k, x);
        k += 4;
      }
      for (int i = 0; i < FuelMeter::DAYS; i++) {  // today first
        put_u32(out + k, t.day_fuel[i]);
        put_u32(out + k + 4, t.day_burn[i]);
        k += 8;
      }
      return k;
    }
    case op::TANK_SET:
      if (n != 1)
        return bad();
      return outcome(req, opcode, a.tank_set(arg[0], source), out, cap);
    case op::ALERTS_CLEAR:
      if (n != 2)
        return bad();
      return outcome(req, opcode, a.clear_alerts(get_u16(arg)), out, cap);
    case op::AUTO_REARM:
      if (n != 0)
        return bad();
      return outcome(req, opcode, a.rearm(source), out, cap);
    case op::TIMER_GET: {
      if (n != 1)
        return bad();
      TimerSpec t;
      if (!a.timer_get(arg[0], t))
        return result(req, opcode, Result::OUT_OF_RANGE, "no such timer slot", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k] = arg[0];
      out[k + 1] = uint8_t(Automation::TIMERS);
      put_timer(out + k + 2, t);
      return k + 2 + TIMER_RECORD_SIZE;
    }
    case op::TIMER_SET:
      if (n != 1 + TIMER_RECORD_SIZE)
        return bad();
      return outcome(req, opcode, a.timer_set(arg[0], get_timer(arg + 1)), out, cap);
    case op::TIMER_DELETE:
      if (n != 1)
        return bad();
      return outcome(req, opcode, a.timer_delete(arg[0]), out, cap);
    case op::SENSOR_SCAN:
      if (n != 1)
        return bad();
      if (arg[0] == 0) {
        a.sensors().stop_scan();
        return result(req, opcode, Result::OK, nullptr, out, cap);
      }
      if (arg[0] < 5 || arg[0] > 60)
        return result(req, opcode, Result::OUT_OF_RANGE, "0 to stop, or 5 to 60 seconds", out, cap);
      a.sensors().scan(arg[0], now);
      return result(req, opcode, Result::OK, nullptr, out, cap);
    case op::SENSOR_FOUND: {
      if (n != 1)
        return bad();
      RoomSensors &rs = a.sensors();
      const size_t count = rs.found_count();
      const bool scanning = rs.scanning(now);
      if (arg[0] >= count && !(arg[0] == 0 && count == 0))
        return result(req, opcode, Result::OUT_OF_RANGE, "no thermometer at this index", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k] = arg[0];
      out[k + 1] = uint8_t(count);
      if (count == 0) {
        out[k + 2] = scanning ? 0x01 : 0;
        return k + 3;
      }
      const FoundSensor &f = rs.found(arg[0]);
      out[k + 2] = uint8_t((scanning ? 0x01 : 0) | (rs.is_chosen(f.address) ? 0x02 : 0));
      k += 3;
      k += put_sensor(out + k, f);
      size_t len = strnlen(f.name, SENSOR_NAME_MAX);
      memcpy(out + k, f.name, len);
      return k + len;
    }
    case op::SENSOR_USE: {
      if (n != 7)
        return bad();
      if (arg[6] > uint8_t(THERMO_KIND_LAST))
        return result(req, opcode, Result::OUT_OF_RANGE, "unknown thermometer kind", out, cap);
      a.sensor_use(arg, ThermoKind(arg[6]));
      return result(req, opcode, Result::OK, nullptr, out, cap);
    }
    case op::LOG_READ: {
      if (n != 4)
        return bad();
      LogRecord recs[7];
      const size_t got = a.log().read(uint32_t(get_i32(arg)), recs, 7);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      put_u32(out + k, a.log().newest());
      out[k + 4] = uint8_t(got);
      k += 5;
      for (size_t i = 0; i < got; i++) {
        put_u32(out + k, recs[i].seq);
        put_u32(out + k + 4, recs[i].utc);
        out[k + 8] = recs[i].kind;
        out[k + 9] = recs[i].source;
        put_u16(out + k + 10, recs[i].a);
        put_u32(out + k + 12, recs[i].b);
        k += 16;
      }
      return k;
    }
    case op::LOG_DETAIL: {
      if (n != 5)
        return bad();
      Automation::Snapshot s;
      if (!a.snapshot(get_u32(arg), s))
        return result(req, opcode, Result::OUT_OF_RANGE, "no readings were kept for this entry", out, cap);
      size_t k;
      if (arg[4] == 0) {
        k = result(req, opcode, Result::OK, nullptr, out, cap);
        put_u32(out + k, s.seq);
        out[k + 4] = s.reason;
        std::memcpy(out + k + 5, s.state, sizeof(s.state));
        std::memcpy(out + k + 5 + sizeof(s.state), s.telemetry, sizeof(s.telemetry));
        return k + 5 + sizeof(s.state) + sizeof(s.telemetry);
      }
      if (arg[4] == 2) {  // LNK-14: the safety MCU's record
        if (!s.mcu)
          return result(req, opcode, Result::OUT_OF_RANGE, "no safety chip record was kept for this entry", out,
                        cap);
        k = result(req, opcode, Result::OK, nullptr, out, cap);
        std::memcpy(out + k, s.mcu_rec, sizeof(s.mcu_rec));
        return k + sizeof(s.mcu_rec);
      }
      if (arg[4] != 1 || !s.burn)
        return result(req, opcode, Result::OUT_OF_RANGE, "no heat exchanger readings were kept for this entry",
                      out, cap);
      k = result(req, opcode, Result::OK, nullptr, out, cap);
      std::memcpy(out + k, s.window, sizeof(s.window));
      return k + sizeof(s.window);
    }
    case op::GLOW_HEALTH: {
      if (n != 0)
        return bad();
      const Automation::Maintenance &m = a.maintenance();
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      put_u16(out + k, m.glow_baseline_mohm);
      put_u16(out + k + 2, m.glow_n == 0 ? 0xFFFF : m.glow_readings[m.glow_n - 1]);
      put_u16(out + k + 4, m.glow_starts);
      out[k + 6] = m.glow_n;
      k += 7;
      for (size_t i = 0; i < m.glow_n; i++, k += 2)
        put_u16(out + k, m.glow_readings[i]);
      return k;
    }
    case op::GLOW_NEW_PLUG:
      if (n != 0)
        return bad();
      return outcome(req, opcode, a.glow_new_plug(), out, cap);
    case op::SOOT_RESET:
      if (n != 0)
        return bad();
      return outcome(req, opcode, a.soot_reset(), out, cap);
    case op::RUN_UNTIL:
      if (n != 4)
        return bad();
      return outcome(req, opcode, a.run_until(get_u32(arg), source), out, cap);
    case op::START_AT: {
      if (n != START_AT_SIZE)
        return bad();
      const Automation::RunSpec run{get_u16(arg + 4), arg[6], arg[7], arg[8], int16_t(get_u16(arg + 9))};
      return outcome(req, opcode, a.start_at(get_u32(arg), run), out, cap);
    }
    case op::START_AT_GET: {
      if (n != 0)
        return bad();
      const Automation::StartAt sa = a.start_at_get();
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      put_u32(out + k, sa.utc);
      put_u16(out + k + 4, sa.run.minutes);
      out[k + 6] = sa.run.mode;
      out[k + 7] = sa.run.heat_mode;
      out[k + 8] = sa.run.power;
      put_u16(out + k + 9, uint16_t(sa.run.target_x10));
      return k + START_AT_SIZE;
    }
    case op::SENSOR_DETAILS: {
      if (n != 0)
        return bad();
      const RoomSensors &rs = a.sensors();
      FoundSensor f = rs.has_chosen() ? rs.chosen() : FoundSensor{};
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      memcpy(out + k, f.address, 6);
      out[k + 6] = uint8_t(f.kind);
      out[k + 7] = f.model;
      const size_t len = strnlen(f.name, SENSOR_NAME_MAX);
      out[k + 8] = uint8_t(len);
      memcpy(out + k + 9, f.name, len);
      k += 9 + len;
      const size_t mlen = strnlen(f.model_name, SENSOR_MODEL_MAX);
      out[k] = uint8_t(mlen);
      memcpy(out + k + 1, f.model_name, mlen);
      return k + 1 + mlen;
    }
    case op::SENSOR_STATUS: {
      if (n != 0)
        return bad();
      const RoomSensors &rs = a.sensors();
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      FoundSensor f = rs.chosen();
      if (!rs.has_chosen())
        f = FoundSensor{};
      k += put_sensor(out + k, f);
      put_u16(out + k, rs.age_s(now));
      return k + 2;
    }
    default:
      return result(req, opcode, Result::UNKNOWN_OPCODE, "unknown opcode", out, cap);
  }
}

}  // namespace

void uuid_bytes(uint16_t short_id, uint8_t out[16]) {
  // The string form is big-endian; Bluetooth sends 128-bit UUIDs least significant byte first.
  uint8_t be[16];
  memcpy(be, BASE_UUID, 16);
  be[2] = uint8_t(short_id >> 8);
  be[3] = uint8_t(short_id);
  for (int i = 0; i < 16; i++)
    out[i] = be[15 - i];
}

size_t encode_info(uint32_t heater_capabilities, const BoardInfo &info, uint8_t *out) {
  out[0] = PROTOCOL_MAJOR;
  out[1] = BOARD_FLAMEKEEPER_REV_A2;
  out[2] = uint8_t((info.pairing_locked ? 0x01 : 0) | (info.pin_changed ? 0x02 : 0) | (info.configured ? 0x04 : 0) |
                   (RECORDS_REVISION << 4));  // bit 3 is 0
  // Bits 0-3 and 5 come from the heater. The other bits come from the board.
  put_u16(out + 3, uint16_t((heater_capabilities & 0x2Fu) | CAP_HA_SWITCH |
                            ((heater_capabilities & cap::BLUETOOTH_ROOM) ? CAP_BLUETOOTH_ROOM : 0) |
                            ((heater_capabilities & cap::WIRED_ROOM) ? CAP_WIRED_ROOM : 0) |
                            (info.can_update ? CAP_BOARD_UPDATE : 0) | (info.has_relay ? CAP_RELAY : 0) | (info.has_http_api ? CAP_HTTP_API : 0) |
                            (info.has_support ? CAP_SUPPORT : 0) |
                            ((heater_capabilities & cap::HA_ROOM) ? CAP_HA_ROOM : 0) |
                            ((heater_capabilities & cap::WEB_ROOM) ? CAP_WEB_ROOM : 0) |
                            ((heater_capabilities & cap::FAULT_LOG) ? CAP_HEATER_LOG : 0)));
  out[5] = uint8_t(info.wifi);
  out[6] = uint8_t(info.ha);
  out[7] = info.version[0];
  out[8] = info.version[1];
  out[9] = info.version[2];
  put_u32(out + 10, info.build_utc);
  put_u16(out + 14, info.pairing_locked ? info.pairing_wait_s : 0);
  size_t n = strnlen(info.name, HEATER_NAME_MAX);
  out[INFO_FIXED] = uint8_t(n);
  memcpy(out + INFO_FIXED + 1, info.name, n);
  memcpy(out + INFO_FIXED + 1 + n, info.safety_version, 3);
  return INFO_FIXED + 1 + n + 3;
}

bool valid_name(const uint8_t *s, size_t len) {
  if (len > HEATER_NAME_MAX)
    return false;
  for (size_t i = 0; i < len;) {
    uint8_t b = s[i];
    size_t more = b < 0x80 ? 0 : (b & 0xE0) == 0xC0 ? 1 : (b & 0xF0) == 0xE0 ? 2 : (b & 0xF8) == 0xF0 ? 3 : 9;
    if (more == 9 || i + more >= len)
      return false;
    uint32_t cp = more == 0 ? b : b & (0x3F >> more);
    for (size_t k = 1; k <= more; k++) {
      if ((s[i + k] & 0xC0) != 0x80)
        return false;
      cp = (cp << 6) | (s[i + k] & 0x3F);
    }
    static const uint32_t SHORTEST[4] = {0, 0x80, 0x800, 0x10000};
    if (cp < SHORTEST[more] || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF))
      return false;
    if (cp < 0x20 || (cp >= 0x7F && cp <= 0x9F))
      return false;
    i += 1 + more;
  }
  return true;
}

size_t encode_state(const Status &s, uint8_t *out) {
  out[0] = (s.answering ? 0x01 : 0) | (s.failsafe_stopped ? 0x02 : 0) | (s.self_test_failed != 0 ? 0x04 : 0) |
           (s.soot_draining ? 0x08 : 0) |
           (s.board_updating ? 0x10 : 0) | (s.relay_phones != 0 ? 0x20 : 0) | (s.thermo_paused ? 0x40 : 0) |
           (s.support_on ? 0x80 : 0);
  out[1] = uint8_t(s.mode);
  out[2] = uint8_t(s.heat_mode);
  out[3] = s.power;
  put_fixed_i16(out + 4, s.target_c, 10.0f);
  put_fixed_i16(out + 6, s.room_c, 10.0f);
  out[8] = uint8_t(s.room_source);
  out[9] = uint8_t(s.state);
  out[10] = uint8_t(s.control);
  out[11] = uint8_t(s.fault);
  out[12] = uint8_t(s.heat_source != Source::NONE ? s.heat_source : s.ending_source);
  out[13] = s.params_pending;
  put_u16(out + 14, s.prime_left_s);
  put_u16(out + 16, s.failsafe_left_s >= 0xFFFF ? 0xFFFF : uint16_t(s.failsafe_left_s));
  put_u16(out + 18, s.alerts);
  out[20] = s.automatic;
  out[21] = s.fuel_left;
  out[22] = s.stop_waiting ? 0x01 : 0;  // bit 0: a stop waits
  out[23] = s.timer_slot;
  put_u32(out + 24, s.run_end_utc);  // the end of any run: from its timer, or from RUN_UNTIL
  put_u32(out + 28, s.run_id);
  out[32] = s.fault_log_seq;  // the newest heater fault log entry (0 none); read the log when it changes
  put_u32(out + 33, s.start_at_utc);  // the next START_AT start (0 none) and the minutes of its run
  put_u16(out + 37, s.start_at_min);
  out[39] = s.soot_pct;  // the soot meter, % of the burn-off alert level (0xFF off)
  return STATE_SIZE;
}

size_t encode_telemetry(const Status &s, uint8_t *out) {
  put_fixed_i16(out + 0, s.heat_exchanger_c, 10.0f);
  put_fixed_i16(out + 2, s.intake_c, 10.0f);
  put_fixed_u16(out + 4, s.supply_v, 100.0f);
  put_fixed_u16(out + 6, s.fan_rpm, 1.0f);
  put_fixed_u16(out + 8, s.fan_v, 100.0f);
  put_fixed_u16(out + 10, s.pump_hz, 100.0f);
  put_fixed_u16(out + 12, s.glow_w, 1.0f);
  put_fixed_u16(out + 14, s.glow_v, 100.0f);
  put_fixed_u16(out + 16, s.glow_a, 100.0f);
  out[18] = fixed_u8(s.power_pct);
  out[19] = s.fault_reason;
  put_fixed_u16(out + 20, s.co_ppm, 1.0f);
  put_fixed_i16(out + 22, s.altitude_m, 1.0f);
  put_fixed_u16(out + 24, s.pressure_hpa, 10.0f);
  if (std::isnan(s.run_time_s) || s.run_time_s < 0.0f) {
    put_u32(out + 26, 0xFFFFFFFFu);
  } else {
    double t = std::floor(double(s.run_time_s));
    put_u32(out + 26, t >= 4294967294.0 ? 0xFFFFFFFEu : uint32_t(t));
  }
  out[30] = s.co_state;
  put_u32(out + 31, s.run_s);  // in Telemetry, not State: it changes every second
  put_fixed_i16(out + 35, s.room_wired_c, 10.0f);  // the reading of each room source, in use or not
  put_fixed_i16(out + 37, s.room_ha_c, 10.0f);
  put_fixed_i16(out + 39, s.room_bt_c, 10.0f);
  out[41] = uint8_t(s.altitude_trim_pct);  // 0x80: altitude trim off, or no altitude yet
  out[42] = uint8_t(s.fuel_trim_pct);      // the fuel trim as the pump gets it, % signed
  put_fixed_i16(out + 43, s.altitude_smoothed_m, 1.0f);
  out[45] = s.target_pct;
  out[46] = s.power_reason;
  out[47] = s.overheat_trim_pct;
  put_fixed_i16(out + 48, s.board_temp_c, 10.0f);  // the safety MCU's board thermistor
  put_fixed_u16(out + 50, s.glow_target_w, 1.0f);
  put_fixed_i16(out + 52, s.room_web_c, 10.0f);
  out[54] = s.power_parts.code;
  out[55] = s.power_parts.asked;
  out[56] = s.power_parts.minimum;
  out[57] = uint8_t(s.power_parts.room);
  out[58] = s.power_parts.boost;
  return TELEMETRY_SIZE;
}

size_t encode_event(Event event, Result r, uint16_t id, const char *text, uint8_t *out, size_t cap) {
  if (event == Event::PARAMS_DEFAULTS)
    return 0;  // for the board only (a factory reset waits for it): apps do not get it
  if (event == Event::PARAM_CHANGED) {
    size_t n = result(0, uint8_t(event), r, nullptr, out, cap);
    put_u16(out + n, id);
    return n + 2;
  }
  if (event == Event::PARAMS_APPLIED) {  // u16 the refused parameter (0: none), then the text
    size_t n = result(0, uint8_t(event), r, nullptr, out, cap);
    put_u16(out + n, id);
    n += 2;
    size_t len = text != nullptr ? strlen(text) : 0;
    if (len > cap - n)
      len = cap - n;
    memcpy(out + n, text, len);
    return n + len;
  }
  // u8 alert bit, reason or step, then the text
  if (event == Event::ALERT || event == Event::START_REFUSED || event == Event::CHECKUP_STEP) {
    size_t n = result(0, uint8_t(event), r, nullptr, out, cap);
    out[n++] = uint8_t(id);
    size_t len = text != nullptr ? strlen(text) : 0;
    if (len > cap - n)
      len = cap - n;
    memcpy(out + n, text, len);
    return n + len;
  }
  return result(0, uint8_t(event), r, text, out, cap);
}

size_t encode_wifi_event(const WifiStatus *connected, const char *failure, uint8_t *out, size_t cap) {
  if (connected == nullptr)
    return result(0, EVENT_WIFI_CHANGED, Result::REFUSED, failure, out, cap);
  size_t n = result(0, EVENT_WIFI_CHANGED, Result::OK, nullptr, out, cap);
  memcpy(out + n, connected->ip, 4);
  n += 4;
  size_t len = strnlen(connected->ssid, SSID_MAX);
  if (len > cap - n)
    len = cap - n;
  memcpy(out + n, connected->ssid, len);
  return n + len;
}

bool support_allowed(uint8_t opcode) {
  // A support session reads and never writes. A command that is not in this list is refused,
  // also a command added later.
  switch (opcode) {
    case op::HEATER_LOG:
    case op::BOARD_IDS:
    case op::HISTORY_READ:
    case op::EXCHANGER_MARKS:
    case op::GAUGE_MARKS:
    case op::PARAM_DESCRIBE:
    case op::PARAM_GET:
    case op::PARAM_GROUP:
    case op::PARAM_HELP:
    case op::PARAM_DESCRIBE_ID:
    case op::WIFI_STATUS:
    case op::HA_STATUS:
    case op::CLOCK_GET:
    case op::METERS:
    case op::START_AT_GET:
    case op::TIMER_GET:
    case op::LOG_READ:
    case op::GLOW_HEALTH:
    case op::LOG_DETAIL:
    case op::SENSOR_FOUND:
    case op::SENSOR_STATUS:
    case op::SENSOR_DETAILS:
    case op::AUX_GET:
    case op::AUX_STATUS:
    case op::HA_ROOM_STATUS:
    case op::UPDATE_STATUS:
    case op::RELAY_STATUS:
    case op::RELAY_KEY:
    case op::SUPPORT_STATUS:
    case op::HTTP_API_STATUS:
      return true;
    default:
      return false;
  }
}

size_t handle_command(const uint8_t *in, size_t len, Controller &c, Link &link, BoardSettings &board, uint8_t *out,
                      size_t cap) {
  if (len == 0 || in[0] == 0)
    return 0;
  uint8_t req = in[0];
  if (len < 2)
    return result(req, 0, Result::BAD_LENGTH, "no opcode", out, cap);
  uint8_t opcode = in[1];
  const uint8_t *arg = in + 2;
  size_t n = len - 2;
  auto need = [&](size_t want) { return n == want; };
  if (link.support() && !support_allowed(opcode))
    return result(req, opcode, Result::NOT_ALLOWED, "remote support access may not do this", out, cap);
  const Source PHONE = link.support()                             ? Source::SUPPORT
                       : link.transport() == Transport::BLUETOOTH ? Source::PHONE
                       : link.transport() == Transport::RELAY   ? Source::RELAY_APP
                       : link.transport() == Transport::HTTP_API ? Source::HTTP_API
                                                                : Source::WIFI_APP;
  // Reads a "u8 length, bytes" field. False if the field goes past the end.
  auto field = [&](size_t at, const uint8_t **p, size_t *flen) {
    if (at >= n || at + 1 + arg[at] > n)
      return false;
    *flen = arg[at];
    *p = arg + at + 1;
    return true;
  };

  switch (opcode) {
    case op::SET_MODE:
      if (!need(1))
        break;
      if (arg[0] > uint8_t(Mode::FAN))  // priming has its own command (it needs the confirmation)
        return result(req, opcode, Result::OUT_OF_RANGE, "mode is 0 off, 1 heat, 2 fan only", out, cap);
    {
      c.set_start_slot(link.phone_slot());  // the starter of the live card, if this command starts a run
      const Outcome o = c.set_mode(Mode(arg[0]), PHONE);
      c.set_start_slot(-1);
      return outcome(req, opcode, o, out, cap);
    }
    case op::SET_HEAT_MODE:
      if (!need(1))
        break;
      return outcome(req, opcode, c.set_heat_mode(HeatMode(arg[0]), PHONE), out, cap);
    case op::SET_POWER:
      if (!need(1))
        break;
      return outcome(req, opcode, c.set_power(arg[0], PHONE), out, cap);
    case op::SET_TARGET:
      if (!need(2))
        break;
      if (get_u16(arg) == 0x8000)
        return result(req, opcode, Result::OUT_OF_RANGE, "no target given", out, cap);
      return outcome(req, opcode, c.set_target(int16_t(get_u16(arg)) / 10.0f, PHONE), out, cap);
    case op::SET_ROOM_SOURCE:
      if (!need(1))
        break;
      return outcome(req, opcode, c.set_room_source(RoomSource(arg[0]), PHONE), out, cap);
    case op::PRIME_START:
      if (!need(1))
        break;
      if (arg[0] != PRIME_CONFIRM)
        return result(req, opcode, Result::NOT_CONFIRMED, "ask the user to confirm they are at the heater", out,
                      cap);
      return outcome(req, opcode, c.start_prime(PHONE), out, cap);
    case op::PRIME_STOP:
      if (!need(0))
        break;
      return outcome(req, opcode, c.stop_prime(PHONE), out, cap);
    case op::CHECKUP_START: {
      if (!need(1))
        break;
      // The fan turns, the plug glows and the pump strokes: the user is at the heater.
      if (link.transport() != Transport::BLUETOOTH)
        return result(req, opcode, Result::BLUETOOTH_ONLY, "the check up is started over Bluetooth", out, cap);
      if (arg[0] != PRIME_CONFIRM)
        return result(req, opcode, Result::NOT_CONFIRMED, "ask the user to confirm the check up", out, cap);
      Automation *a = c.automation();
      if (a == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "not on this board", out, cap);
      c.set_start_slot(link.phone_slot());
      const Outcome o = a->checkup().start(PHONE);
      c.set_start_slot(-1);
      return outcome(req, opcode, o, out, cap);
    }
    case op::CHECKUP_STATUS: {
      if (!need(0))
        break;
      Automation *a = c.automation();
      if (a == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "not on this board", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      a->checkup().encode(out + k);
      return k + Checkup::STATUS_SIZE;
    }
    case op::FAULT_RESET:
      if (!need(0))
        break;
      return outcome(req, opcode, c.reset_fault(PHONE), out, cap);
    case op::HEATER_UPDATE:
      if (!need(0))
        break;
      return outcome(req, opcode, c.retry_firmware_update(PHONE), out, cap);
    case op::SETUP: {
      if (!need(SETUP_SIZE))
        break;
      Controller::SetupValues v;
      v.fuel_low_chz = get_u16(arg);
      v.fuel_high_chz = get_u16(arg + 2);
      v.fan_low_rpm = get_u16(arg + 4);
      v.fan_high_rpm = get_u16(arg + 6);
      v.pump_size = get_u16(arg + 8);
      v.cutoff = get_u16(arg + 10);
      v.altitude_trim = arg[12];
      return outcome(req, opcode, c.setup(v, PHONE), out, cap);
    }
    case op::EXCHANGER_MARKS: {
      if (!need(0))
        break;
      const Controller::ExchangerParams &m = c.exchanger_params();
      const Tuning &t = c.tuning();
      const bool soot = t.extra(M_SOOT_TRACK) != 0;  // soot marks only when the board tracks the buildup
      const float v[6] = {c.param_number(m.cooldown_end),
                          c.param_number(m.glow_off),
                          soot ? float(t.extra(M_SOOT_FLOOR)) : NAN,
                          soot ? float(t.extra(M_BURNOFF_C)) : NAN,
                          c.param_number(m.derate),
                          c.param_number(m.stop)};
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k++] = m.hardware_cutout ? 0x01 : 0;
      for (float x : v) {
        put_u16(out + k, std::isfinite(x) ? uint16_t(int16_t(std::lround(x * 10.0f))) : 0x7FFF);
        k += 2;
      }
      return k;
    }
    case op::GAUGE_MARKS: {
      if (!need(0))
        break;
      const Controller::GaugeParams &g = c.gauge_params();
      auto limit = [&c](uint16_t limit_id, uint16_t max_id) {
        return limit_id != 0 ? c.param_number(limit_id) : c.param_range_max(max_id);
      };
      const float v[8] = {c.param_number(g.pump_min) * 100.0f, c.param_number(g.pump_max) * 100.0f,
                          limit(g.pump_limit, g.pump_max) * 100.0f, c.param_number(g.fan_min),
                          c.param_number(g.fan_max), limit(g.fan_limit, g.fan_max),
                          c.param_number(g.fan_only_min), c.param_number(g.fan_only_max)};
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k++] = 0;
      for (float x : v) {
        put_u16(out + k, std::isfinite(x) && x >= 0.0f ? uint16_t(std::min(65534.0f, std::round(x))) : 0xFFFF);
        k += 2;
      }
      return k;
    }
    case op::HEATER_LOG: {
      if (!need(1))
        break;
      if (!(c.heater()->capabilities() & cap::FAULT_LOG))
        return result(req, opcode, Result::NOT_SUPPORTED, "this heater has no fault log", out, cap);
      // The entry count, then up to 8 entries from the arg-th newest, as the safety MCU link has them.
      HeaterLogEntry e[HEATER_LOG_PAGE];
      const size_t got = c.fault_log(arg[0], e, HEATER_LOG_PAGE);
      HeaterStatus hs;
      c.heater()->read_status(hs);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k++] = hs.fault_log_count;
      for (size_t i = 0; i < got; i++, k += HEATER_LOG_ENTRY_SIZE) {
        uint8_t *p = out + k;
        p[0] = e[i].kind;
        p[1] = e[i].code;
        p[2] = e[i].why;
        p[3] = e[i].step;
        p[4] = e[i].seq;
        p[5] = uint8_t(e[i].board_c);
        put_u16(p + 6, uint16_t(e[i].hx_c10));
        put_u16(p + 8, e[i].supply_cv);
        put_u32(p + 10, e[i].uptime_s);
      }
      return k;
    }
    case op::HEATER_LOG_CLEAR:
      if (!need(0))
        break;
      return outcome(req, opcode, c.clear_fault_log(PHONE), out, cap);
    case op::BOARD_IDS: {
      if (!need(0))
        break;
      BoardIds ids;
      if (!board.board_ids(ids))
        return result(req, opcode, Result::NOT_SUPPORTED, "this board does not say", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      size_t sl = strnlen(ids.serial, SERIAL_MAX);
      out[k++] = uint8_t(sl);
      memcpy(out + k, ids.serial, sl);
      k += sl;
      memcpy(out + k, ids.wifi_mac, 6);
      memcpy(out + k + 6, ids.bluetooth_mac, 6);
      return k + 12;
    }
    case op::HISTORY_READ: {
      if (!need(5))
        break;
      const history::Store *store = board.history();
      if (store == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "this board keeps no history", out, cap);
      if (arg[4] == 0)
        return result(req, opcode, Result::OUT_OF_RANGE, "ask for 1 to 10 records", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      return k + history::encode_read(*store, get_u32(arg), arg[4], out + k, cap - k);
    }
    case op::SET_NAME:
      if (n > HEATER_NAME_MAX)
        return result(req, opcode, Result::OUT_OF_RANGE, "the name has at most 29 bytes", out, cap);
      if (!valid_name(arg, n))
        return result(req, opcode, Result::OUT_OF_RANGE, "the name is not plain UTF-8 text", out, cap);
      return outcome(req, opcode, board.name_set(arg, n), out, cap);

    case op::PARAM_DESCRIBE:
    case op::PARAM_DESCRIBE_ID: {
      if (!need(opcode == op::PARAM_DESCRIBE ? 1 : 2))
        break;
      size_t count = c.param_count();  // the heater's parameters, then the board's own
      ParamInfo info;
      size_t index = arg[0];
      if (opcode == op::PARAM_DESCRIBE_ID) {  // the same answer, found by id
        const uint16_t id = get_u16(arg);
        for (index = 0; index < count; index++)
          if (c.param_info(index, info) && info.id == id)
            break;
        if (index >= count)
          return result(req, opcode, Result::OUT_OF_RANGE, "no such parameter", out, cap);
      }
      if (index >= count || !c.param_info(index, info))
        return result(req, opcode, Result::OUT_OF_RANGE, "no such parameter index", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      uint8_t *p = out + k;
      p[0] = uint8_t(index > 255 ? 255 : index);
      p[1] = uint8_t(count > 255 ? 255 : count);
      put_u16(p + 2, info.id);
      p[4] = info.flags;
      p[5] = uint8_t(info.unit);
      p[6] = info.decimals;
      p[7] = uint8_t(info.group);
      p[8] = uint8_t(info.level);
      put_u32(p + 9, uint32_t(info.min));
      put_u32(p + 13, uint32_t(info.max));
      put_u32(p + 17, uint32_t(info.step));
      put_u32(p + 21, uint32_t((info.flags & pflag::DEFAULT_KNOWN) ? info.def : 0));
      k += PARAM_DESC_FIXED;
      size_t name = strlen(info.name);
      if (name > PARAM_NAME_MAX)
        name = PARAM_NAME_MAX;
      if (name > cap - k)
        name = cap - k;
      memcpy(out + k, info.name, name);
      return k + name;
    }
    case op::PARAM_GROUP: {
      if (!need(1))
        break;
      return param_group(req, opcode, arg[0], c, out, cap);
    }
    case op::PARAM_HELP: {
      if (!need(2))
        break;
      uint16_t id = get_u16(arg);
      const char *help = c.param_help(id);
      if (help == nullptr)
        return result(req, opcode, Result::OUT_OF_RANGE, "no such parameter", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      put_u16(out + k, id);
      k += 2;
      size_t n = strlen(help);
      if (n > PARAM_HELP_MAX)
        n = PARAM_HELP_MAX;
      if (n > cap - k)
        n = cap - k;
      memcpy(out + k, help, n);
      return k + n;
    }
    case op::PARAM_GET: {
      if (!need(2))
        break;
      uint16_t id = get_u16(arg);
      ParamValue v;
      if (!c.param_get(id, v))
        return result(req, opcode, Result::OUT_OF_RANGE, "no such parameter", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      put_u16(out + k, id);
      out[k + 2] = (v.known ? 0x01 : 0) | (v.staged ? 0x02 : 0);
      put_u32(out + k + 3, uint32_t(v.value));
      put_u32(out + k + 7, uint32_t(v.staged ? v.staged_value : v.value));
      return k + 11;
    }
    case op::PARAM_SET:
      if (!need(6))
        break;
      return outcome(req, opcode, c.param_set(get_u16(arg), get_i32(arg + 2), PHONE), out, cap);
    case op::PARAM_APPLY:
      if (!need(0))
        break;
      return outcome(req, opcode, c.param_apply(PHONE), out, cap);
    case op::PARAM_DISCARD:
      if (!need(0))
        break;
      return outcome(req, opcode, c.param_discard(PHONE), out, cap);

    case op::FORGET_ME: {
      if (n > 1)
        break;
      const uint8_t flags = n == 1 ? arg[0] : 0;
      if (flags & ~op::FORGET_BOND)
        return result(req, opcode, Result::OUT_OF_RANGE, "unknown flags", out, cap);
      if ((flags & op::FORGET_BOND) && link.transport() != Transport::BLUETOOTH)
        return result(req, opcode, Result::BLUETOOTH_ONLY, "a bond is removed over Bluetooth", out, cap);
      return outcome(req, opcode, link.forget_me((flags & op::FORGET_BOND) != 0), out, cap);
    }
    case op::PAIRINGS: {
      if (!need(0))
        break;
      Pairings p;
      board.pairings(p);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k++] = p.app_keys;
      out[k++] = p.app_key_slots;
      out[k++] = p.bonds;
      out[k++] = p.bond_slots;
      return k;
    }
    case op::FACTORY_RESET: {
      if (!need(1))
        break;
      // Only a phone paired with the PIN, beside the heater: never over Wi-Fi, the relay or the API.
      if (link.transport() != Transport::BLUETOOTH)
        return result(req, opcode, Result::BLUETOOTH_ONLY, "a factory reset is sent over Bluetooth", out, cap);
      if (arg[0] != RESET_CONFIRM)
        return result(req, opcode, Result::NOT_CONFIRMED, "ask the user to confirm the factory reset", out, cap);
      // The reset restarts the board: never while the heater runs, stops or cools down, or during an update.
      const Status &st = c.status();
      if (st.update_running || st.state == HeaterState::UPDATING || st.board_updating)
        return result(req, opcode, Result::BUSY, "a firmware update is under way", out, cap);
      if (st.mode != Mode::OFF)
        return result(req, opcode, Result::NOT_OFF, "turn the heater off first", out, cap);
      if (st.state != HeaterState::OFF && st.state != HeaterState::UNKNOWN)
        return result(req, opcode, Result::NOT_OFF, "the heater is not off yet (wait for the cooldown)", out, cap);
      return outcome(req, opcode, board.factory_reset_from_app(), out, cap);
    }
    case op::WIFI_KEY: {
      if (!need(0))
        break;
      uint8_t id[KEY_ID_SIZE], secret[KEY_SECRET_SIZE];
      Outcome o = link.issue_wifi_key(id, secret);
      if (o.result != Result::OK)
        return outcome(req, opcode, o, out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      memcpy(out + k, id, KEY_ID_SIZE);
      memcpy(out + k + KEY_ID_SIZE, secret, KEY_SECRET_SIZE);
      memset(secret, 0, sizeof(secret));
      const int slot = link.phone_slot();  // the phone's key slot, as RELAY_SESSION logs it
      out[k + KEY_ID_SIZE + KEY_SECRET_SIZE] = slot < 0 ? 0xFF : uint8_t(slot);
      return k + KEY_ID_SIZE + KEY_SECRET_SIZE + 1;
    }

    case op::PIN_SET: {
      if (!need(4))
        break;
      uint32_t pin = uint32_t(get_i32(arg));
      if (pin > 999999)
        return result(req, opcode, Result::OUT_OF_RANGE, "the PIN has six digits", out, cap);
      return outcome(req, opcode, board.set_pin(pin), out, cap);
    }

    case op::WIFI_STATUS: {
      if (!need(0))
        break;
      WifiStatus w;
      board.wifi_status(w);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k] = uint8_t(w.state);
      out[k + 1] = uint8_t(w.rssi);
      memcpy(out + k + 2, w.ip, 4);
      k += 6;
      size_t hl = strnlen(w.host, HOST_NAME_MAX);
      out[k++] = uint8_t(hl);
      memcpy(out + k, w.host, hl);
      k += hl;
      size_t sl = strnlen(w.ssid, SSID_MAX);
      memcpy(out + k, w.ssid, sl);
      return k + sl;
    }
    case op::WIFI_SET: {
      const uint8_t *ssid, *pw;
      size_t ssid_len, pw_len;
      if (!field(0, &ssid, &ssid_len) || !field(1 + ssid_len, &pw, &pw_len) || 2 + ssid_len + pw_len != n)
        break;
      if (ssid_len == 0 || ssid_len > SSID_MAX)
        return result(req, opcode, Result::OUT_OF_RANGE, "the network name has 1 to 32 bytes", out, cap);
      if (pw_len != 0 && (pw_len < WIFI_PASSWORD_MIN || pw_len > WIFI_PASSWORD_MAX))
        return result(req, opcode, Result::OUT_OF_RANGE, "the Wi-Fi password has 8 to 63 characters, or none",
                      out, cap);
      return outcome(req, opcode, board.wifi_set(ssid, ssid_len, pw, pw_len), out, cap);
    }
    case op::WIFI_OFF:
      if (!need(0))
        break;
      return outcome(req, opcode, board.wifi_off(), out, cap);

    case op::HTTP_API_STATUS:
    case op::HTTP_API_SET:
    case op::HTTP_API_TOKEN_NEW:
    case op::HTTP_API_TOKEN_REVOKE:
    case op::HTTP_API_TOKEN_REQUIRED: {
      if (!need(opcode == op::HTTP_API_SET || opcode == op::HTTP_API_TOKEN_REQUIRED ? 1 : 0))
        break;
      if (link.transport() == Transport::HTTP_API)  // never through the API itself
        return result(req, opcode, Result::REFUSED, "set from the app", out, cap);
      if (!board.http_api_supported())
        return result(req, opcode, Result::NOT_SUPPORTED, "no web page and API on this board", out, cap);
      if (opcode == op::HTTP_API_STATUS) {
        size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
        out[k] = board.http_api_flags();
        return k + 1;
      }
      if (opcode == op::HTTP_API_SET) {
        if (arg[0] > 1)
          return result(req, opcode, Result::OUT_OF_RANGE, "0 off, 1 on", out, cap);
        return outcome(req, opcode, board.http_api_set(arg[0] == 1), out, cap);
      }
      if (opcode == op::HTTP_API_TOKEN_REQUIRED) {
        if (arg[0] > 1)
          return result(req, opcode, Result::OUT_OF_RANGE, "0 no token, 1 token required", out, cap);
        return outcome(req, opcode, board.http_api_token_required(arg[0] == 1), out, cap);
      }
      if (opcode == op::HTTP_API_TOKEN_REVOKE)
        return outcome(req, opcode, board.http_api_token_revoke(), out, cap);
      char text[HTTP_API_TEXT + 1];
      Outcome o = board.http_api_token_new(text);
      if (o.result != Result::OK)
        return outcome(req, opcode, o, out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      memcpy(out + k, text, HTTP_API_TEXT);
      return k + HTTP_API_TEXT;
    }
    case op::HA_STATUS: {
      if (!need(0))
        break;
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k] = uint8_t(board.ha_state());
      return k + 1;
    }
    case op::HA_SET: {
      if (!need(1))
        break;
      if (arg[0] > 1)
        return result(req, opcode, Result::OUT_OF_RANGE, "0 off, 1 on", out, cap);
      // A switch restarts the board, and a restart never resumes a run. Thus the heater must be off.
      const Status &st = c.status();
      if (st.mode != Mode::OFF || (st.state != HeaterState::OFF && st.state != HeaterState::UNKNOWN))
        return result(req, opcode, Result::NOT_OFF, "switching Home Assistant restarts the board: turn the heater off first",
                      out, cap);
      return outcome(req, opcode, board.ha_set(arg[0] == 1), out, cap);
    }
    case op::HA_KEY:
    case op::HA_KEY_NEW: {
      if (!need(0))
        break;
      uint8_t key[HA_KEY_SIZE];
      Outcome o = opcode == op::HA_KEY ? board.ha_key(key) : board.ha_key_new(key);
      if (o.result != Result::OK)
        return outcome(req, opcode, o, out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      memcpy(out + k, key, HA_KEY_SIZE);
      memset(key, 0, sizeof(key));
      return k + HA_KEY_SIZE;
    }


    // ---------------------------------------------------------------- the internet relay
    case op::RELAY_STATUS:
    case op::RELAY_SET:
    case op::RELAY_KEY: {
      RelayControl *rc = board.relay();
      if (rc == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "this build has no internet relay", out, cap);
      if (opcode == op::RELAY_KEY) {
        if (!need(0))
          break;
        RelayStatus st;
        rc->relay_status(st, c.now());
        if (!st.has_id)
          return result(req, opcode, Result::REFUSED, "no relay key yet: turn the relay on once", out, cap);
        size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
        memcpy(out + k, st.public_key, sizeof(st.public_key));
        return k + sizeof(st.public_key);
      }
      if (opcode == op::RELAY_SET) {
        if (n < 2 || arg[0] > 1 || n != size_t(2 + arg[1]))
          break;
        if (arg[1] != 0 && !relay_host_ok(arg + 2, arg[1]))
          return result(req, opcode, Result::OUT_OF_RANGE, "not a host name or address", out, cap);
        return outcome(req, opcode, rc->relay_set(arg[0] == 1, arg + 2, arg[1]), out, cap);
      }
      if (!need(0))
        break;
      RelayStatus st;
      rc->relay_status(st, c.now());
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k++] = st.on ? 1 : 0;
      out[k++] = uint8_t(st.state);
      if (st.has_id)
        memcpy(out + k, st.id, 16);
      else
        memset(out + k, 0, 16);
      k += 16;
      put_u32(out + k, st.since_s);
      k += 4;
      out[k++] = c.status().relay_phones;
      const size_t hl = strlen(st.host);
      out[k++] = uint8_t(hl);
      memcpy(out + k, st.host, hl);
      return k + hl;
    }

    // ---------------------------------------------------------------- remote support access
    case op::SUPPORT_STATUS:
    case op::SUPPORT_SET: {
      SupportControl *sc = board.support();
      if (sc == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "this build has no remote support access", out, cap);
      if (opcode == op::SUPPORT_SET) {
        if (!need(1))
          break;
        if (link.transport() == Transport::HTTP_API)
          return result(req, opcode, Result::NOT_ALLOWED, "only a paired phone can change support access", out,
                        cap);
        const Outcome o = sc->support_set(arg[0], PHONE);
        if (!o.accepted())
          return outcome(req, opcode, o, out, cap);
      } else if (!need(0)) {
        break;
      }
      SupportStatus st;
      sc->support_status(st);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      out[k++] = uint8_t((st.on ? 0x01 : 0) | (st.connected ? 0x02 : 0) | (st.end_utc != 0 ? 0x04 : 0));
      out[k++] = st.hours;
      put_u32(out + k, st.left_s);
      k += 4;
      put_u32(out + k, st.end_utc);
      k += 4;
      // The code goes only to a phone: never back to the support tool, nor to the HTTP API.
      const bool phone = !link.support() && link.transport() != Transport::HTTP_API;
      const size_t cl = phone ? strnlen(st.code, sizeof(st.code)) : 0;
      out[k++] = uint8_t(cl);
      memcpy(out + k, st.code, cl);
      return k + cl;
    }

    // ---------------------------------------------------------------- push notifications
    case op::PUSH_PREFS:
    case op::PUSH_PREFS_GET: {
      PushControl *pc = board.push();
      if (pc == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "this build sends no push notifications", out, cap);
      const int slot = link.phone_slot();
      if (opcode == op::PUSH_PREFS) {
        if (!need(PUSH_PREFS_SIZE))
          break;
        PushPrefs p;
        p.alerts = get_u16(arg);
        p.events = arg[2];
        p.flags = arg[3];
        return outcome(req, opcode, pc->prefs_set(slot, p), out, cap);
      }
      if (!need(0))
        break;
      PushPrefs p;
      if (!pc->prefs_get(slot, p))
        return result(req, opcode, Result::KEY_UNKNOWN, "this phone has no Wi-Fi key yet: ask for one first", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      put_u16(out + k, p.alerts);
      out[k + 2] = p.events;
      out[k + 3] = p.flags;
      return k + 4;
    }

    // ---------------------------------------------------------------- board firmware updates
    case op::UPDATE_BEGIN:
    case op::UPDATE_STATUS:
    case op::UPDATE_FINISH:
    case op::UPDATE_ABORT: {
      BoardUpdater *u = board.updater();
      if (u == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "this build takes no firmware updates from the app", out,
                      cap);
      if (opcode == op::UPDATE_BEGIN) {
        if (!need(4 + UPDATE_HASH_SIZE))
          break;
        if (link.transport() != Transport::BLUETOOTH)
          return result(req, opcode, Result::BLUETOOTH_ONLY, "firmware updates go over Bluetooth", out, cap);
        uint32_t offset = 0;
        Outcome o = u->update_begin(uint32_t(get_i32(arg)), arg + 4, &offset);
        if (o.result != Result::OK)
          return outcome(req, opcode, o, out, cap);
        size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
        put_u32(out + k, offset);
        put_u16(out + k + 4, link.update_chunk_max());
        return k + 6;
      }
      if (!need(0))
        break;
      if (opcode == op::UPDATE_STATUS) {
        UpdateStatus st;
        u->update_status(st);
        size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
        out[k] = uint8_t(st.state);
        put_u32(out + k + 1, st.size);
        put_u32(out + k + 5, st.received);
        memcpy(out + k + 9, st.sha256, UPDATE_HASH_SIZE);
        out[k + 9 + UPDATE_HASH_SIZE] = uint8_t(st.last);
        return k + 10 + UPDATE_HASH_SIZE;
      }
      if (opcode == op::UPDATE_FINISH)
        return outcome(req, opcode, u->update_finish(), out, cap);
      u->update_abort();
      return result(req, opcode, Result::OK, nullptr, out, cap);
    }

    // ---------------------------------------------------------------- automation
    case op::CLOCK_SET:
    case op::CLOCK_GET:
    case op::TIME_ZONE_SET:
    case op::METERS:
    case op::TANK_SET:
    case op::ALERTS_CLEAR:
    case op::AUTO_REARM:
    case op::TIMER_GET:
    case op::TIMER_SET:
    case op::TIMER_DELETE:
    case op::SENSOR_SCAN:
    case op::SENSOR_FOUND:
    case op::SENSOR_USE:
    case op::SENSOR_STATUS:
    case op::SENSOR_DETAILS:
    case op::LOG_READ:
    case op::LOG_DETAIL:
    case op::GLOW_HEALTH:
    case op::GLOW_NEW_PLUG:
    case op::SOOT_RESET:
    case op::RUN_UNTIL:
    case op::START_AT:
    case op::START_AT_GET: {
      Automation *a = c.automation();
      if (a == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "not on this board", out, cap);
      return automation_command(req, opcode, arg, n, *a, c, PHONE, out, cap);
    }
    case op::HA_ROOM_STATUS: {  // the Home Assistant room sensor, set in Home Assistant
      if (n != 0)
        return result(req, opcode, Result::BAD_LENGTH, "wrong argument length", out, cap);
      size_t k = result(req, opcode, Result::OK, nullptr, out, cap);
      const char *id = c.ha_entity();
      const size_t len = strnlen(id, Controller::HA_ENTITY_MAX);
      const float v = c.room().home_assistant_c();
      out[k] = uint8_t((c.ha_connected() ? 0x01 : 0) | (len != 0 ? 0x02 : 0) | (std::isfinite(v) ? 0x04 : 0));
      put_fixed_i16(out + k + 1, v, 10.0f);
      out[k + 3] = uint8_t(len);
      memcpy(out + k + 4, id, len);
      return k + 4 + len;
    }
    case op::PUMP_SIZE_SET:
      if (!need(3))
        break;
      if (arg[2] > 1)
        return result(req, opcode, Result::OUT_OF_RANGE, "how: 0 the rates stay, 1 a different pump", out, cap);
      return outcome(req, opcode, c.set_pump_size(get_u16(arg), arg[2] == 1, PHONE), out, cap);
    case op::HA_ROOM_SET: {
      if (n < 1 || n != size_t(1 + arg[0]))
        return result(req, opcode, Result::BAD_LENGTH, "wrong argument length", out, cap);
      const char *id = reinterpret_cast<const char *>(arg + 1);
      if (!Controller::ha_entity_valid(id, arg[0]))
        return result(req, opcode, Result::OUT_OF_RANGE, "an entity id such as sensor.bedroom_temperature", out, cap);
      return outcome(req, opcode, board.set_ha_room_entity(id, arg[0]), out, cap);
    }
    // ---------------------------------------------------------------- AUX wires
    case op::AUX_GET:
    case op::AUX_SET:
    case op::AUX_STATUS:
    case op::AUX_SWITCH: {
      AuxIo *x = c.aux();
      if (x == nullptr)
        return result(req, opcode, Result::NOT_SUPPORTED, "not on this board", out, cap);
      return aux_command(req, opcode, arg, n, *x, out, cap);
    }
    default:
      return result(req, opcode, Result::UNKNOWN_OPCODE, "unknown opcode", out, cap);
  }
  return result(req, opcode, Result::BAD_LENGTH, "wrong argument length", out, cap);
}

}  // namespace ble
}  // namespace flamekeeper
}  // namespace esphome
