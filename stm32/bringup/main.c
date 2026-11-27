/* The main of the bring-up image: the production start-up (the watchdog first, then the clocks
 * and peripherals), the production board layer once a millisecond, and the console after it.
 * `build.sh bringup` builds it. That command compiles the STM32 driver with five functions renamed
 * to bringup_chip_* (console.h). Thus the console versions are between the board layer and the
 * chip. */
#include <string.h>

#include "../board/board.h"
#include "../hal/hal_stm32g0.h"
#include "../hal/g030_fields.h"
#include "console.h"

static board b;
static console con;

void bringup_sys_reset(void) {
  SCB->AIRCR = SCB_AIRCR_VECTKEY_KEY | SCB_AIRCR_SYSRESETREQ_Msk;
  for (;;) {
  }
}

void bringup_sys_read(uint32_t addr, uint8_t *out, size_t n) {
  memcpy(out, (const void *) (uintptr_t) addr, n);
}

int main(void) {
  hal_iwdg_start(); /* WDG-2, WDG-3: before anything that could hang */
  hal_clock_init();
  hal_init();
  console_boot boot;
  boot.csr = RCC->CSR; /* before hal_reset_reason clears the flags */
  boot.optr = FLASH->OPTR;
  boot.flash_sr = FLASH->SR;
  uint8_t reason = hal_reset_reason();
  uint8_t faults = hal_option_faults();
  uint32_t now = 0;
  board_init(&b, now, reason, faults);
  console_init(&con, &b, &boot, now);
  __asm__ volatile("cpsie i");
  for (;;) {
    if (!hal_ms_elapsed())
      continue;
    now++;
    hal_ms_tick();
    board_ms(&b, now);
    console_ms(&con, now);
    if (con.hang) {
      /* WDG-14: a hung program. Every timer continues with its last setting (the fan PWM, a glow
       * pulse width, the pump duty). The heartbeat burst stops by itself in 25 ms or less, and
       * the watchdog resets the chip. */
      for (;;) {
      }
    }
  }
}
