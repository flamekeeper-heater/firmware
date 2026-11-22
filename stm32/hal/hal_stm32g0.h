/* The start-up calls of the STM32G030 driver, in addition to hal.h. */
#ifndef FLAMEKEEPER_HAL_STM32G0_H
#define FLAMEKEEPER_HAL_STM32G0_H

#include <stdint.h>

#include "../board/hal.h"
#include "stm32g030.h"

/* The saved pages (HAL_PAGE_*): the last two pages of the flash, the SAVED region of the linker
 * script. hal_flash_write writes a whole image and hal_flash_read reads it back. An image is at
 * most HAL_FLASH_IMAGE_MAX bytes from the start of a page. */
#define HAL_SAVED_PAGE_FIRST 30u
#define HAL_SAVED_PAGES 2u
#define HAL_FLASH_IMAGE_MAX 256u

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

/* The NMI's decision (host-tested): for FLASH_ECCR, the saved page holding a double ECC error, 0 or
 * 1 (HAL_PAGE_*), or -1 for anything else (no ECCD, or the error is in system flash: SYSF_ECC).
 * ADDR_ECC is the failing double word's offset from the start of the flash: its 14 bits span
 * exactly the G0's largest single bank (128 KB) in double words, where a byte offset would reach
 * only 16 KB. UNVERIFIED on silicon. */
static inline int hal_ecc_saved_page(uint32_t eccr) {
  uint32_t page;
  if (!(eccr & FLASH_ECCR_ECCD) || (eccr & FLASH_ECCR_SYSF_ECC))
    return -1;
  page = (eccr & FLASH_ECCR_ADDR_ECC) * 8u / HAL_FLASH_PAGE_SIZE;
  return page - HAL_SAVED_PAGE_FIRST < HAL_SAVED_PAGES ? (int) (page - HAL_SAVED_PAGE_FIRST) : -1;
}

#endif /* FLAMEKEEPER_HAL_STM32G0_H */
