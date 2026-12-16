/* The start-up calls of the STM32G030 driver, in addition to hal.h. */
#ifndef FLAMEKEEPER_HAL_STM32G0_H
#define FLAMEKEEPER_HAL_STM32G0_H

#include <stdint.h>

#include "../../common/g030/g030_map.h"
#include "../board/hal.h"
#include "g030_fields.h"

/* The saved pages (HAL_PAGE_*): the last two pages of the flash, the SAVED region of the linker
 * script. hal_flash_write writes a whole image and hal_flash_read reads it back. An image is at
 * most HAL_FLASH_IMAGE_MAX bytes from the start of a page. */
#define HAL_SAVED_PAGE_FIRST 30u
#define HAL_SAVED_PAGES 2u
#define HAL_FLASH_IMAGE_MAX 256u

/* The flash map and the option bits must agree with the chip map (common/g030/g030_map.h, which
 * the ESP32 updater uses when it writes). Any difference stops the build. */
#define HAL_SAME_AS_MAP(name, a, b) typedef char hal_same_as_map_##name[(a) == (b) ? 1 : -1]
HAL_SAME_AS_MAP(flash_base, FLASH_BASE, G030_FLASH_BASE);
HAL_SAME_AS_MAP(page_size, HAL_FLASH_PAGE_SIZE, G030_PAGE_SIZE);
HAL_SAME_AS_MAP(saved_page, HAL_SAVED_PAGE_FIRST, G030_SAVED_PAGE);
HAL_SAME_AS_MAP(saved_pages_end, HAL_SAVED_PAGE_FIRST + HAL_SAVED_PAGES, G030_PAGES);
HAL_SAME_AS_MAP(iwdg_sw, FLASH_OPTR_IWDG_SW, G030_OPTR_IWDG_SW);
HAL_SAME_AS_MAP(iwdg_stop, FLASH_OPTR_IWDG_STOP, G030_OPTR_IWDG_STOP);
HAL_SAME_AS_MAP(iwdg_stdby, FLASH_OPTR_IWDG_STDBY, G030_OPTR_IWDG_STDBY);
HAL_SAME_AS_MAP(nboot_sel, FLASH_OPTR_nBOOT_SEL, G030_OPTR_NBOOT_SEL);
HAL_SAME_AS_MAP(nboot1, FLASH_OPTR_nBOOT1, G030_OPTR_NBOOT1);
HAL_SAME_AS_MAP(nboot0, FLASH_OPTR_nBOOT0, G030_OPTR_NBOOT0);

void hal_iwdg_start(void);      /* first thing after reset (WDG-2, WDG-3) */
void hal_clock_init(void);      /* 64 MHz from HSI16 through the PLL; SysTick at 1 ms, polled */
void hal_init(void);            /* pins default-off, timers, ADC, USART2 */
uint8_t hal_reset_reason(void); /* LINK_RESET_* */
uint8_t hal_option_faults(void); /* LINK_CHECK_OPTION_BYTES when the option bytes are wrong */
int hal_ms_elapsed(void);       /* 1 once per millisecond (the SysTick count flag) */
void hal_ms_tick(void);         /* the millisecond count of the driver */

void TIM3_IRQHandler(void);
void ADC_IRQHandler(void);
void USART2_IRQHandler(void);
void NMI_Handler(void);

/* The NMI test (host-tested): for FLASH->ECCR, the saved page that holds a double ECC error, 0 or
 * 1 (HAL_PAGE_*), or -1 for any other case (no ECCD, or the error is in system flash: SYSF_ECC).
 * ADDR_ECC is the offset of the failing double word from the start of the flash. Its 14 bits cover
 * exactly the largest single bank of the G0 (128 KB) in double words. A byte offset covers only
 * 16 KB. UNVERIFIED on silicon. */
static inline int hal_ecc_saved_page(uint32_t eccr) {
  uint32_t page;
  if (!(eccr & FLASH_ECCR_ECCD) || (eccr & FLASH_ECCR_SYSF_ECC))
    return -1;
  page = (eccr & FLASH_ECCR_ADDR_ECC) * 8u / HAL_FLASH_PAGE_SIZE;
  return page - HAL_SAVED_PAGE_FIRST < HAL_SAVED_PAGES ? (int) (page - HAL_SAVED_PAGE_FIRST) : -1;
}

/* GLW-14: the Hall speed (host-tested). TIM16 captures each edge in ticks of 10 us. PERIOD is the
 * time between the last two edges, SINCE_EDGE the time since the last edge (0 PERIOD: no speed
 * yet). The edges have stopped, and the speed is 0, when no edge comes within
 * HAL_HALL_STOP_PERIODS times the last period, but at least HAL_HALL_STOP_MIN_MS and at most
 * HAL_HALL_STOP_MAX_MS. Three periods let one missed edge pass. The maximum keeps speeds down to
 * 100 rpm, under the stall speed, and it is less than the 655 ms wrap of the 16-bit timer. The fan's
 * rotor gives HAL_HALL_PULSES_PER_TURN pulses each turn (FAN-2). */
#define HAL_HALL_TICK_HZ 100000u
#define HAL_HALL_PULSES_PER_TURN 2u
#define HAL_HALL_STOP_PERIODS 3u
#define HAL_HALL_STOP_MIN_MS 20u
#define HAL_HALL_STOP_MAX_MS 300u
static inline uint16_t hal_hall_rpm_of(uint32_t period, uint32_t since_edge) {
  const uint32_t ticks_ms = HAL_HALL_TICK_HZ / 1000u;
  uint32_t limit = period * HAL_HALL_STOP_PERIODS, rpm;
  if (limit < HAL_HALL_STOP_MIN_MS * ticks_ms)
    limit = HAL_HALL_STOP_MIN_MS * ticks_ms;
  if (limit > HAL_HALL_STOP_MAX_MS * ticks_ms)
    limit = HAL_HALL_STOP_MAX_MS * ticks_ms;
  if (period == 0 || since_edge > limit)
    return 0;
  rpm = 60u * HAL_HALL_TICK_HZ / (period * HAL_HALL_PULSES_PER_TURN);
  return (uint16_t) (rpm > 0xFFFFu ? 0xFFFFu : rpm);
}

/* WDG-1, WDG-4: the option bytes as the ESP32 updater writes them (its optr_required): the
 * hardware starts the IWDG (IWDG_SW 0), and the IWDG runs in stop and standby (IWDG_STOP,
 * IWDG_STDBY 1); boot from the BOOT0 pin (nBOOT_SEL 0), main flash while the pin is low and the ROM
 * bootloader while the ESP32 holds it high (nBOOT1 1), nBOOT0 1. Every other bit is free. The
 * option bytes are also wrong if they did not load (OPTVERR in FLASH->SR). The host tests compare
 * this check with the rule of the updater. */
#define HAL_OPTR_CHECKED                                                                     \
  (FLASH_OPTR_IWDG_SW | FLASH_OPTR_IWDG_STOP | FLASH_OPTR_IWDG_STDBY | FLASH_OPTR_nBOOT_SEL | \
   FLASH_OPTR_nBOOT1 | FLASH_OPTR_nBOOT0)
#define HAL_OPTR_REQUIRED (FLASH_OPTR_IWDG_STOP | FLASH_OPTR_IWDG_STDBY | FLASH_OPTR_nBOOT1 | FLASH_OPTR_nBOOT0)
static inline int hal_optr_wdg1_ok(uint32_t optr, uint32_t flash_sr) {
  return (optr & HAL_OPTR_CHECKED) == HAL_OPTR_REQUIRED && !(flash_sr & FLASH_SR_OPTVERR);
}

#endif /* FLAMEKEEPER_HAL_STM32G0_H */
