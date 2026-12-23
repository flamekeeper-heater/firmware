#pragma once
// The names of the safety MCU's start-up check bits, for the log, refusals and the HTTP API.

#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace esphome {
namespace flamekeeper {

// The set bits of v by name, "bitN" past the names, "none" for 0.
inline void bits_text(uint16_t v, const char *const *names, unsigned count, char *out, size_t cap) {
  size_t n = 0;
  out[0] = 0;
  for (unsigned i = 0; i < 16; i++) {
    if (!(v & (1u << i)))
      continue;
    char other[8];
    std::snprintf(other, sizeof(other), "bit%u", i);
    const char *name = i < count ? names[i] : other;
    int w = std::snprintf(out + n, cap - n, "%s%s", n ? " " : "", name);
    if (w < 0 || size_t(w) >= cap - n)
      return;
    n += size_t(w);
  }
  if (n == 0)
    std::snprintf(out, cap, "none");
}

// HELLO's checks bits (LINK_CHECK_*).
inline void checks_text(uint8_t checks, char *out, size_t cap) {
  static const char *const NAMES[] = {"option_bytes", "self_test", "ntc_open", "params_default"};
  bits_text(checks, NAMES, 4, out, cap);
}

// The power-up test's failed checks, as the MCU's console names them (CHECK_FAIL_* in
// stm32/core/checks.h, bit 0 first).
inline void self_test_text(uint16_t failed, char *out, size_t cap) {
  static const char *const NAMES[] = {"latch_hold",      "latch_rearm",       "static_heartbeat", "pump_hs_fault",
                                      "pump_no_current", "pump_hs_short",     "pump_hs_no_output", "glow_hs_short",
                                      "glow_hb_hold",    "glow_hs_no_output", "glow_ls_short",     "timeout",
                                      "hx_open",         "latch_trip",        "latch_release",    "pump_hs_latch"};
  bits_text(failed, NAMES, 16, out, cap);
}

// The pump stage's fault (PUMP_FAULT_* in stm32/core/pump.h).
inline const char *pump_fault_text(uint8_t fault) {
  static const char *const NAMES[] = {"none", "overcurrent", "low_side", "open_coil", "high_side"};
  return fault < 5 ? NAMES[fault] : "other";
}

}  // namespace flamekeeper
}  // namespace esphome
