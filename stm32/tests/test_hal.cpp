// The STM32 driver's host-testable decisions (hal/hal_stm32g0.h): the option-byte check (WDG-1)
// against the ESP32 updater's own rule for the option bytes it writes (stm32_boot.h), and the Hall
// speed (GLW-14).
#include <cstdio>

// The ESP32's header first: the register macros in ST's device header would shadow its names.
#include "../../esp32/components/flamekeeper/stm32_boot.h"
#include "../hal/hal_stm32g0.h"
#include "../../common/test/check.h"

namespace g030 = esphome::flamekeeper::g030;


// The bits match the map both sides share (common/g030/g030_map.h).
static void test_optr_bits() {
  CHECK(FLASH_OPTR_IWDG_SW == G030_OPTR_IWDG_SW);
  CHECK(FLASH_OPTR_IWDG_STOP == G030_OPTR_IWDG_STOP);
  CHECK(FLASH_OPTR_IWDG_STDBY == G030_OPTR_IWDG_STDBY);
  CHECK(FLASH_OPTR_nBOOT_SEL == G030_OPTR_NBOOT_SEL);
  CHECK(FLASH_OPTR_nBOOT1 == G030_OPTR_NBOOT1);
  CHECK(FLASH_OPTR_nBOOT0 == G030_OPTR_NBOOT0);
}

// The MCU accepts exactly the values that the updater leaves unchanged. The test covers every
// combination of the six bits and a few values of the rest. OPTVERR fails the check always.
static void test_optr_matches_updater() {
  const uint32_t six = FLASH_OPTR_IWDG_SW | FLASH_OPTR_IWDG_STOP | FLASH_OPTR_IWDG_STDBY | FLASH_OPTR_nBOOT_SEL |
                       FLASH_OPTR_nBOOT1 | FLASH_OPTR_nBOOT0;
  const uint32_t rest[] = {0x00000000u, 0xDFFFE1AAu & ~six, 0xFFFFFFFFu & ~six, 0x000000BBu};
  int accepted = 0;
  for (uint32_t r : rest) {
    for (uint32_t k = 0; k < 64; k++) {
      uint32_t optr = r;
      for (int b = 0, bit = 0; b < 32; b++)
        if (six & (1u << b))
          optr |= ((k >> bit++) & 1u) << b;
      bool as_required = g030::optr_required(optr) == optr;
      CHECK(hal_optr_wdg1_ok(optr, 0) == as_required);
      CHECK(!hal_optr_wdg1_ok(optr, FLASH_SR_OPTVERR));
      accepted += hal_optr_wdg1_ok(optr, 0);
    }
  }
  CHECK(accepted == 4);  // one combination of the six, whatever the rest
}

// The bring-up tests' values: the factory option bytes (nBOOT_SEL 1, IWDG_SW 1) fail, the
// updater's result from them passes, and a wrong value in any one of the six bits fails.
static void test_optr_examples() {
  const uint32_t factory = 0xDFFFE1AAu, ok = 0xDEFEE1AAu;
  CHECK(!hal_optr_wdg1_ok(factory, 0));
  CHECK(hal_optr_wdg1_ok(ok, 0));
  CHECK(g030::optr_required(factory) == ok);
  CHECK(!hal_optr_wdg1_ok(factory & ~FLASH_OPTR_nBOOT_SEL, 0));  // IWDG_SW still 1
  CHECK(!hal_optr_wdg1_ok(factory & ~FLASH_OPTR_IWDG_SW, 0));    // nBOOT_SEL still 1
  CHECK(!hal_optr_wdg1_ok(ok & ~FLASH_OPTR_nBOOT1, 0));          // BOOT0 high boots SRAM
  CHECK(!hal_optr_wdg1_ok(ok & ~FLASH_OPTR_nBOOT0, 0));
  CHECK(!hal_optr_wdg1_ok(ok & ~FLASH_OPTR_IWDG_STOP, 0));
  CHECK(!hal_optr_wdg1_ok(ok & ~FLASH_OPTR_IWDG_STDBY, 0));
  CHECK(hal_optr_wdg1_ok(ok, FLASH_SR_EOP));  // other FLASH_SR flags do not matter
}

// GLW-14: the edges stop. The speed holds for three periods (one missed edge passes), then reads 0,
// at least 20 ms and at most 300 ms after the last edge. Ticks of 10 us.
static void test_hall_stop() {
  CHECK(hal_hall_rpm_of(2000, 0) == 1500);
  CHECK(hal_hall_rpm_of(2000, 6000) == 1500);  // 60 ms: three periods
  CHECK(hal_hall_rpm_of(2000, 6001) == 0);
  CHECK(hal_hall_rpm_of(4000, 12000) == 750);  // 2 pulses each turn: 40 ms a pulse is 750 rpm
  CHECK(hal_hall_rpm_of(4000, 12001) == 0);
  CHECK(hal_hall_rpm_of(500, 2000) == 6000);  // the minimum, 20 ms
  CHECK(hal_hall_rpm_of(500, 2001) == 0);
  CHECK(hal_hall_rpm_of(30000, 30000) == 100);  // the maximum, 300 ms: under the stall speed
  CHECK(hal_hall_rpm_of(30000, 30001) == 0);
  CHECK(hal_hall_rpm_of(0, 0) == 0);              // no period yet
  CHECK(hal_hall_rpm_of(25, 0) == 0xFFFF);        // no wrap of a short period
}

int main() {
  test_hall_stop();
  test_optr_bits();
  test_optr_matches_updater();
  test_optr_examples();
  return check_report("hal");
}
