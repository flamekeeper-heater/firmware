/* hal.h on the STM32G030K8 of the rev A2 board: pins from the board's pin map, timers per CFG-13,
 * the heartbeat burst per PMP-1, the watchdog per WDG-2/3/16. Bare registers (stm32g030.h), no
 * vendor HAL.
 *
 * UNVERIFIED: this code comes from RM0444 and the alternate-function table of the datasheet. It
 * compiles, but it did not run yet. Before you trust any of it, check these items on the first
 * board or a NUCLEO-G031K8: the clock tree, every alternate-function number, the DMAMUX request id,
 * the ADC channel order, the flash page programming, and the timer outputs on a scope.
 *
 * The comment above the ADC section below describes the ADC schedule (one ADC for the scan, the
 * glow pulse readings and the pump overcurrent watchdog).
 *
 * The CO sensor (CO-9) is CO_ADC on PA11 / IN15, last in the scan, and CO_HEAT_EN on PC6 as a plain
 * output (CFG-10: no hardware PWM; the heater of the MiCS-5524 is always on). C_CO_ADC (100 nF)
 * keeps the 47 k divider voltage stable for the short sample time. UNVERIFIED: PA11 is not
 * remapped to PA9 (SYSCFG_CFGR1.PA11_RMP stays 0), and PA9, which shares the pin, stays analog. */
#include "../board/hal.h"

#include <string.h>

#include "../../common/link/link.h"
#include "../board/pump_oc.h"
#include "hal_stm32g0.h"
#include "stm32g030.h"

#define SYSCLK_HZ 64000000u

/* ---------------------------------------------------------------- clocks, ticks, reset, options */

void hal_clock_init(void) {
  /* 2 wait states, prefetch, cache */
  FLASH_ACR = (FLASH_ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_2WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN;
  while ((FLASH_ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_2WS) {
  }
  /* PLL: HSI16 / M 1 x N 8 / R 2 = 64 MHz. */
  RCC_PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI16 | RCC_PLLCFGR_PLLM(0u) | RCC_PLLCFGR_PLLN(8u) | RCC_PLLCFGR_PLLREN |
                RCC_PLLCFGR_PLLR(1u);
  RCC_CR |= RCC_CR_PLLON;
  while (!(RCC_CR & RCC_CR_PLLRDY)) {
  }
  RCC_CFGR = (RCC_CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
  while ((RCC_CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
  }
  SYST_RVR = SYSCLK_HZ / 1000u - 1u;
  SYST_CVR = 0;
  SYST_CSR = SYST_CSR_CLKSOURCE | SYST_CSR_ENABLE; /* no interrupt: polled */
}

int hal_ms_elapsed(void) { return (SYST_CSR & SYST_CSR_COUNTFLAG) != 0; }

uint8_t hal_reset_reason(void) {
  uint32_t csr = RCC_CSR;
  RCC_CSR |= RCC_CSR_RMVF; /* clear the flags for next time */
  if (csr & RCC_CSR_IWDGRSTF)
    return LINK_RESET_WATCHDOG;
  if (csr & RCC_CSR_SFTRSTF)
    return LINK_RESET_SOFTWARE;
  if (csr & RCC_CSR_PWRRSTF)
    return LINK_RESET_POWER_ON;
  if (csr & RCC_CSR_PINRSTF)
    return LINK_RESET_PIN;
  return LINK_RESET_UNKNOWN;
}

/* WDG-1, WDG-4: the option bytes that the ESP32 updater writes (hal_optr_wdg1_ok). */
uint8_t hal_option_faults(void) {
  return (uint8_t) (hal_optr_wdg1_ok(FLASH_OPTR, FLASH_SR) ? 0u : LINK_CHECK_OPTION_BYTES);
}

/* WDG-2, WDG-3: the watchdog starts at every start-up, about 80 ms (LSI 32 kHz / 4, 640). */
void hal_iwdg_start(void) {
  IWDG_KR = IWDG_KR_KEY_START;
  IWDG_KR = IWDG_KR_KEY_UNLOCK;
  IWDG_PR = 0u;
  IWDG_RLR = 640u;
  while (IWDG_SR & (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)) {
  }
  IWDG_KR = IWDG_KR_KEY_RELOAD;
}

void hal_iwdg_refresh(void) { IWDG_KR = IWDG_KR_KEY_RELOAD; }

/* GLW-1: the second clock. The RTC on the LSI (the watchdog's oscillator, independent of HSI16 and
 * the PLL that make the tick), its asynchronous prescaler at 128 (LSI 32 kHz / 128 = 250 Hz) and
 * its synchronous one at the full 15 bits, so the sub-second counter (RTC_SSR) counts down from
 * 32767 at 250 Hz and wraps every 131 s; read straight from the counter (BYPSHAD). The calendar
 * runs too, unused. Started in every reset (RTCSEL is written once per backup-domain reset), every
 * wait bounded: a dead LSI leaves the count still, which the tick check reports.
 * UNVERIFIED on the chip: the RTC kernel clock from the LSI, SSR's rate, and that two reads in a row
 * agree within a few tries. */
#define RTC_PREDIV_A 127u
#define RTC_PREDIV_S (HAL_SECOND_CLOCK_WRAP - 1u)
typedef char rtc_gives_the_second_clock[(32000u / (RTC_PREDIV_A + 1u) == HAL_SECOND_CLOCK_HZ) ? 1 : -1];

static void rtc_init(void) {
  RCC_APBENR1 |= RCC_APBENR1_PWREN | RCC_APBENR1_RTCAPBEN;
  PWR_CR1 |= PWR_CR1_DBP;
  RCC_CSR |= RCC_CSR_LSION; /* on already when the IWDG runs */
  for (volatile int i = 0; i < 20000 && !(RCC_CSR & RCC_CSR_LSIRDY); i++) {
  }
  if ((RCC_BDCR & RCC_BDCR_RTCSEL) != RCC_BDCR_RTCSEL_LSI) {
    RCC_BDCR = RCC_BDCR_BDRST;
    RCC_BDCR = 0;
  }
  RCC_BDCR = RCC_BDCR_RTCSEL_LSI | RCC_BDCR_RTCEN;
  RTC_WPR = RTC_WPR_KEY_UNLOCK1;
  RTC_WPR = RTC_WPR_KEY_UNLOCK2;
  RTC_ICSR = RTC_ICSR_INIT;
  for (volatile int i = 0; i < 20000 && !(RTC_ICSR & RTC_ICSR_INITF); i++) {
  }
  RTC_PRER = RTC_PRER_PREDIV_S(RTC_PREDIV_S); /* two writes, synchronous first (RM0454) */
  RTC_PRER = RTC_PRER_PREDIV_S(RTC_PREDIV_S) | RTC_PRER_PREDIV_A(RTC_PREDIV_A);
  RTC_CR = RTC_CR_BYPSHAD;
  RTC_ICSR = 0; /* out of init: the counters run */
  RTC_WPR = RTC_WPR_KEY_LOCK;
}

uint16_t hal_second_clock(void) {
  /* Straight from the counter: two equal reads in a row. */
  uint32_t a, b = RTC_SSR & RTC_SSR_SS;
  for (int i = 0; i < 4; i++) {
    a = b;
    b = RTC_SSR & RTC_SSR_SS;
    if (a == b)
      break;
  }
  if (b > RTC_PREDIV_S)
    b = RTC_PREDIV_S;
  return (uint16_t) (RTC_PREDIV_S - b); /* count up */
}

/* ---------------------------------------------------------------- pins */

static void pin_mode(uint32_t port, unsigned pin, unsigned mode) {
  GPIO_MODER(port) = (GPIO_MODER(port) & ~GPIO_MODER_MODER_Msk(pin)) | GPIO_MODER_MODER(pin, mode);
}
static void pin_af(uint32_t port, unsigned pin, unsigned af) {
  if (pin < 8)
    GPIO_AFRL(port) = (GPIO_AFRL(port) & ~GPIO_AFRL_AFSEL_Msk(pin)) | GPIO_AFRL_AFSEL(pin, af);
  else
    GPIO_AFRH(port) = (GPIO_AFRH(port) & ~GPIO_AFRH_AFSEL_Msk(pin)) | GPIO_AFRH_AFSEL(pin, af);
  pin_mode(port, pin, GPIO_MODER_MODER_AF);
}
static void pin_pull_up(uint32_t port, unsigned pin) {
  GPIO_PUPDR(port) = (GPIO_PUPDR(port) & ~GPIO_PUPDR_PUPDR_Msk(pin)) | GPIO_PUPDR_PUPDR(pin, GPIO_PUPDR_PUPDR_UP);
}
static void pin_set(uint32_t port, unsigned pin, int on) {
  GPIO_BSRR(port) = on ? GPIO_BSRR_BS(pin) : GPIO_BSRR_BR(pin);
}
static int pin_get(uint32_t port, unsigned pin) { return (int) ((GPIO_IDR(port) & GPIO_IDR_IDR(pin)) >> pin); }

/* Disable interrupts around a write that an interrupt also makes. irq_restore sets the previous
 * state, so these functions are safe before main enables interrupts. */
static uint32_t irq_off(void) {
  uint32_t m;
  __asm__ volatile("mrs %0, primask\n cpsid i" : "=r"(m) : : "memory");
  return m;
}
static void irq_restore(uint32_t m) { __asm__ volatile("msr primask, %0" : : "r"(m) : "memory"); }

/* ---------------------------------------------------------------- timers */

/* PMP-1: the heartbeat burst. The TIM1 DMA writes these CCR1 values, one per update (1 ms):
 * HB_BURST updates at half duty, then 0. Thus the burst ends in hardware, with or without
 * interrupts. timers_init fills the array once. The array is in RAM, not flash: a flash page erase
 * stalls every flash read, also the DMA reads. */
#define HB_BURST 25
static volatile uint16_t burst[HB_BURST + 1];
/* Set when the pump overcurrent cut (PMP-7) stops the heartbeat. No burst starts until the core
 * gets the report (hal_pump_overcurrent). After that, the core holds the heartbeat off itself. */
static volatile uint8_t hb_blocked;

/* The glow period and the two readings TIM3 picks in it (the ADC schedule below). */
#define GLOW_PERIOD_US 5000u
#define ADC_SCAN_US (HAL_ADC_COUNT * 2u) /* 32 ADC clocks (19.5 sampling + 12.5) at 16 MHz: 2 us */
#define GLOW_PULSE_PICK_US (105u + ADC_SCAN_US) /* the picked reading is from 105-125 us into the pulse */
#define GLOW_LONGEST_PULSE_US 4950u             /* GLW-4: at most 99 % duty */
#define GLOW_GAP_PICK_US (GLOW_LONGEST_PULSE_US + 25u + ADC_SCAN_US) /* >= 25 us after it */
/* The scan must fit before each pick: the gap pick before the period ends, the pulse pick before
 * the shortest pulse (150 us) ends. */
typedef char adc_scan_fits_the_glow_period
    [(GLOW_GAP_PICK_US < GLOW_PERIOD_US - 1u && GLOW_PULSE_PICK_US < 150u) ? 1 : -1];

static void timers_init(void) {
  /* TIM1, 25 kHz: CH1 the heartbeat (bursts by DMA), CH2 the fan. Repetition counter 24: an update
   * (and a DMA request) every 25 periods = 1 ms. */
  TIM_PSC(TIM1) = 0;
  TIM_ARR(TIM1) = SYSCLK_HZ / 25000u - 1u;
  TIM_RCR(TIM1) = 24;
  TIM_CCMR1(TIM1) = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2M_PWM1 | TIM_CCMR1_OC2PE;
  TIM_CCR1(TIM1) = 0;
  TIM_CCR2(TIM1) = 0;
  TIM_CCER(TIM1) = TIM_CCER_CC1E | TIM_CCER_CC2E;
  TIM_BDTR(TIM1) = TIM_BDTR_MOE;
  TIM_DIER(TIM1) = TIM_DIER_UDE; /* the update's DMA request */
  TIM_EGR(TIM1) = TIM_EGR_UG;
  TIM_CR1(TIM1) = TIM_CR1_CEN | TIM_CR1_ARPE;
  for (int i = 0; i < HB_BURST; i++)
    burst[i] = (uint16_t) ((TIM_ARR(TIM1) + 1u) / 2u);
  burst[HB_BURST] = 0;
  DMAMUX_C0CR = DMAMUX_REQ_TIM1_UP;
  DMA_CPAR1 = (uint32_t) &TIM_CCR1(TIM1);
  /* TIM3, 200 Hz at 1 MHz: CH1 the glow pulse; CH2 and CH3 (no pins) pick the pulse and gap
   * readings from the ADC's scan (GLW-6, the ADC schedule below). */
  TIM_PSC(TIM3) = SYSCLK_HZ / 1000000u - 1u;
  TIM_ARR(TIM3) = GLOW_PERIOD_US - 1u;
  TIM_CCMR1(TIM3) = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE;
  TIM_CCR1(TIM3) = 0;
  TIM_CCR2(TIM3) = GLOW_PULSE_PICK_US;
  TIM_CCR3(TIM3) = GLOW_GAP_PICK_US;
  TIM_CCER(TIM3) = TIM_CCER_CC1E;
  TIM_DIER(TIM3) = TIM_DIER_CC2IE | TIM_DIER_CC3IE;
  TIM_EGR(TIM3) = TIM_EGR_UG;
  TIM_CR1(TIM3) = TIM_CR1_CEN | TIM_CR1_ARPE;
  NVIC_ISER = NVIC_ISER_SETENA(IRQ_TIM3);
  /* TIM16, 100 kHz: input capture of the Hall on CH1. */
  TIM_PSC(TIM16) = SYSCLK_HZ / 100000u - 1u;
  TIM_ARR(TIM16) = 0xFFFF;
  TIM_CCMR1(TIM16) = TIM_CCMR1_CC1S_TI1;
  TIM_CCER(TIM16) = TIM_CCER_CC1E;
  TIM_CR1(TIM16) = TIM_CR1_CEN;
  /* TIM17, 20 kHz: the pump's PWM. */
  TIM_PSC(TIM17) = 0;
  TIM_ARR(TIM17) = SYSCLK_HZ / 20000u - 1u;
  TIM_CCMR1(TIM17) = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE;
  TIM_CCR1(TIM17) = 0;
  TIM_CCER(TIM17) = TIM_CCER_CC1E;
  TIM_BDTR(TIM17) = TIM_BDTR_MOE;
  TIM_EGR(TIM17) = TIM_EGR_UG;
  TIM_CR1(TIM17) = TIM_CR1_CEN | TIM_CR1_ARPE;
}

void hal_heartbeat(uint8_t mode) {
  /* The pump overcurrent cut also writes TIM1 CCMR1 and the DMA channel. */
  uint32_t m = irq_off();
  if (hb_blocked && mode != HAL_HB_STATIC_LOW)
    mode = HAL_HB_STOPPED;
  uint32_t ccmr = TIM_CCMR1(TIM1) & ~TIM_CCMR1_OC1M;
  if (mode == HAL_HB_BURST) {
    DMA_CCR1 = 0;
    DMA_CMAR1 = (uint32_t) burst;
    DMA_CNDTR1 = HB_BURST + 1;
    /* memory to peripheral, memory increment, 16 bit both sides */
    DMA_CCR1 = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PSIZE_16 | DMA_CCR_MSIZE_16 | DMA_CCR_EN;
    TIM_CCMR1(TIM1) = ccmr | TIM_CCMR1_OC1M_PWM1;
    irq_restore(m);
    return;
  }
  DMA_CCR1 = 0;
  TIM_CCR1(TIM1) = 0;
  /* Static levels for the self-tests (PMP-11): forced active / inactive. */
  TIM_CCMR1(TIM1) = ccmr | (mode == HAL_HB_STATIC_HIGH ? TIM_CCMR1_OC1M_FORCE_HIGH : TIM_CCMR1_OC1M_FORCE_LOW);
  irq_restore(m);
}

void hal_fan_duty(uint16_t permille) { TIM_CCR2(TIM1) = (TIM_ARR(TIM1) + 1u) * permille / 1000u; }
void hal_pump_duty(uint16_t permille) { TIM_CCR1(TIM17) = (TIM_ARR(TIM17) + 1u) * permille / 1000u; }
void hal_glow_next_pulse_us(uint16_t us) { TIM_CCR1(TIM3) = us; }

static uint32_t hall_last, hall_period, hall_seen_ms;
static uint32_t ms_count;

uint16_t hal_hall_rpm(void) {
  if (TIM_SR(TIM16) & TIM_SR_CC1IF) {
    uint32_t cap = TIM_CCR1(TIM16);
    hall_period = (cap - hall_last) & 0xFFFFu;
    hall_last = cap;
    hall_seen_ms = ms_count;
  }
  if (ms_count - hall_seen_ms > 300u || hall_period == 0)
    return 0;
  return (uint16_t) (60u * 100000u / hall_period); /* one Hall pulse per turn: PROVISIONAL */
}

/* ---------------------------------------------------------------- ADC */

/* The ADC schedule. One ADC serves the regular readings, the glow pulse readings and the pump
 * overcurrent watchdog, so nothing starts a conversion of its own:
 *
 *   The ADC scans every channel without a stop (continuous mode, the CFG-1 bit-mask order). DMA
 *   channel 2 copies each result into adc_buf[] in circular mode: adc_buf[i] always holds the
 *   latest conversion of channel i. A conversion is 2 us, a scan ADC_SCAN_US (20 us).
 *
 *   - The main loop copies adc_buf every millisecond (hal_adc_scan). Each value is at most one scan
 *     old (the fresh readings of PMP-1). The main loop restarts a stopped ADC (an overrun, a DMA
 *     error, no end of sequence for a millisecond) from the first channel, so adc_buf never shifts.
 *   - Glow (GLW-6): TIM3 makes GLOW_PWM. Its period starts with the pulse. TIM3 picks two readings
 *     from adc_buf in its compare interrupts. CC2 at GLOW_PULSE_PICK_US (125 us): GLOW_ISENSE
 *     converted 105-125 us after the pulse started (its 10 us filter is settled; the shortest
 *     pulse is 150 us). The pick is kept only if GLOW_PWM is still high (thus the pulse was on for
 *     all that time). CC3 at GLOW_GAP_PICK_US (4995 us): GLOW_ISENSE and VIN_SENSE converted
 *     4975-4995 us, at least 25 us after the longest pulse (99 %) ended. These are kept only if
 *     GLOW_PWM is low. The CC2 interrupt gives both to the main loop (hal_glow_period), which plans
 *     the next pulse in the same period.
 *   - Pump (PMP-7): the analog watchdogs monitor the PUMP_ISENSE conversion in every scan: AWD1
 *     above the threshold, AWD2 at or below it. hal_pump_oc_arm arms them for each stroke. While
 *     they are armed, their interrupt (the highest priority) uses pump_oc to count consecutive
 *     conversions above the threshold. Two (40 us) cut the stroke immediately: PUMP_CMD goes low,
 *     the heartbeat DMA stops and the heartbeat output goes low. The next hal_pump_overcurrent
 *     reports the cut to the core.
 *   - Self-test pump pulses also read PUMP_ISENSE from adc_buf.
 *
 * UNVERIFIED on the chip: the conversion time (32 ADC clocks at PCLK / 4), and thus the scan time
 * and every pick window; that continuous mode adds no gap between scans; the DMA request (DMAMUX
 * 5); the interrupt latencies that the windows allow (a few us; ADC first, then TIM3, then
 * USART2); the watchdog latency from a conversion to PUMP_CMD low; and that a 1.2 us sampling
 * time is sufficient for every source (for the high-impedance ones, CO_ADC and VIN_SENSE, only if
 * a capacitor at the pin holds them). */

static volatile uint16_t adc_buf[HAL_ADC_COUNT];

static void adc_init(void) {
  ADC_CR = ADC_CR_ADVREGEN; /* the regulator */
  for (volatile int i = 0; i < 2000; i++) {
  }
  ADC_CR |= ADC_CR_ADCAL; /* calibration */
  while (ADC_CR & ADC_CR_ADCAL) {
  }
  ADC_CFGR2 = ADC_CFGR2_CKMODE_PCLK_DIV4;
  ADC_SMPR = ADC_SMPR_SMP1_19_5;
  ADC_CFGR1 = 0; /* CFG-1: bit-mask selection, 12 bit, single */
  ADC_CCR |= ADC_CCR_VREFEN;
  ADC_ISR = ADC_ISR_ADRDY;
  ADC_CR |= ADC_CR_ADEN;
  while (!(ADC_ISR & ADC_ISR_ADRDY)) {
  }
}

/* Waits for the end of one scan, for a few scan times at most. */
static void adc_wait_scan(void) {
  for (volatile int i = 0; i < 400 && !(ADC_ISR & ADC_ISR_EOS); i++) {
  }
}

/* Starts or restarts the scan from its first channel, adc_buf[0]. */
static void adc_start(void) {
  if (ADC_CR & ADC_CR_ADSTART) {
    ADC_CR = ADC_CR_ADVREGEN | ADC_CR_ADSTP;
    while (ADC_CR & ADC_CR_ADSTART) {
    }
  }
  DMA_CCR2 = 0;
  DMA_IFCR = DMA_IFCR_CGIF2 | DMA_IFCR_CTCIF2 | DMA_IFCR_CHTIF2 | DMA_IFCR_CTEIF2;
  DMA_CPAR2 = (uint32_t) &ADC_DR;
  DMA_CMAR2 = (uint32_t) adc_buf;
  DMA_CNDTR2 = HAL_ADC_COUNT;
  /* peripheral to memory, circular, memory increment, 16 bit both sides */
  DMA_CCR2 = DMA_CCR_CIRC | DMA_CCR_MINC | DMA_CCR_PSIZE_16 | DMA_CCR_MSIZE_16 | DMA_CCR_EN;
  ADC_ISR = ADC_ISR_OVR | ADC_ISR_EOS;
  ADC_CR = ADC_CR_ADVREGEN | ADC_CR_ADSTART;
}

static void irq_priority(unsigned irq, uint32_t level) {
  NVIC_IPR(irq / 4u) = (NVIC_IPR(irq / 4u) & ~NVIC_IPR_PRI_Msk(irq)) | NVIC_IPR_PRI(irq, level);
}

static void adc_schedule_init(void) {
  /* Ascending channel numbers: IN0, 1, 4, 5, 6, 9, 10, 11, 13 (VREFINT), 15: the HAL_ADC_ order. */
  static const uint8_t ch[HAL_ADC_COUNT] = {0, 1, 4, 5, 6, 9, 10, 11, 13, 15};
  uint32_t mask = 0;
  for (int i = 0; i < HAL_ADC_COUNT; i++)
    mask |= 1u << ch[i];
  ADC_CHSELR = mask;
  while (!(ADC_ISR & ADC_ISR_CCRDY)) {
  }
  ADC_ISR = ADC_ISR_CCRDY;
  /* DMA in circular mode, continuous, the data kept on an overrun (the DMA then stops, so
   * adc_buf never shifts; hal_adc_scan restarts it), AWD1 on PUMP_ISENSE (IN6) alone. */
  ADC_CFGR1 = ADC_CFGR1_DMAEN | ADC_CFGR1_DMACFG | ADC_CFGR1_CONT | ADC_CFGR1_AWD1SGL |
              ADC_CFGR1_AWD1EN | ADC_CFGR1_AWD1CH(6);
  ADC_AWD1TR = ADC_AWD1TR_HT1(0xFFFu); /* nothing above full scale: quiet until armed */
  ADC_AWD2TR = ADC_AWD2TR_HT2(0xFFFu); /* nothing below 0 */
  ADC_AWD2CR = ADC_AWD2CR_AWD2CH6;
  ADC_IER = 0;
  DMAMUX_C1CR = DMAMUX_REQ_ADC;
  /* Priorities: the overcurrent cut first (0, the reset value), then the glow picks, the link. */
  irq_priority(IRQ_TIM3, 0x40u);
  irq_priority(IRQ_USART2, 0x80u);
  NVIC_ISER = NVIC_ISER_SETENA(IRQ_ADC);
  adc_start();
  adc_wait_scan();
}

void hal_adc_scan(uint16_t raw[HAL_ADC_COUNT]) {
  uint32_t isr = ADC_ISR;
  /* Stopped: an overrun, a DMA error, or no end of a scan since the last call. */
  if ((isr & ADC_ISR_OVR) || (DMA_ISR & DMA_ISR_TEIF2) || !(isr & ADC_ISR_EOS) || !(ADC_CR & ADC_CR_ADSTART)) {
    adc_start();
    adc_wait_scan();
  }
  ADC_ISR = ADC_ISR_EOS;
  for (int i = 0; i < HAL_ADC_COUNT; i++)
    raw[i] = adc_buf[i];
}

uint16_t hal_vrefint_cal(void) { return VREFINT_CAL; }

/* ---------------------------------------------------------------- glow readings (GLW-6) */

static volatile hal_glow_sample glow_ready;
static volatile uint8_t glow_fresh;
static uint16_t gap_i, gap_vin; /* the last gap pick, for the hand-over in the next period */

void TIM3_IRQHandler(void) {
  uint32_t sr = TIM_SR(TIM3) & (TIM_SR_CC2IF | TIM_SR_CC3IF);
  TIM_SR(TIM3) = ~sr;
  int pulse_on = pin_get(GPIOB, 4); /* GLOW_PWM */
  if ((sr & TIM_SR_CC3IF) && !pulse_on) { /* the end of the gap */
    gap_i = adc_buf[HAL_ADC_GLOW_I];
    gap_vin = adc_buf[HAL_ADC_VIN];
  }
  if (sr & TIM_SR_CC2IF) { /* inside the pulse */
    glow_ready.pulse_i = pulse_on ? adc_buf[HAL_ADC_GLOW_I] : 0u;
    glow_ready.gap_i = gap_i;
    glow_ready.gap_vin = gap_vin;
    glow_fresh = 1;
  }
}

uint8_t hal_glow_period(hal_glow_sample *g) {
  if (!glow_fresh)
    return 0;
  uint32_t m = irq_off();
  g->pulse_i = glow_ready.pulse_i;
  g->gap_i = glow_ready.gap_i;
  g->gap_vin = glow_ready.gap_vin;
  glow_fresh = 0;
  irq_restore(m);
  return 1;
}

/* ---------------------------------------------------------------- pump (PMP-7, self-tests) */

static uint16_t pump_peak;

void hal_pump_test_pulse_us(uint16_t us) {
  /* One pulse on PUMP_CMD, driven directly (PB9 as a plain output). The peak of PUMP_ISENSE comes
   * from the scan. */
  uint16_t peak = 0;
  uint32_t ticks = us * (SYSCLK_HZ / 1000000u), reload = SYST_RVR + 1u;
  pin_mode(GPIOB, 9, GPIO_MODER_MODER_OUTPUT);
  pin_set(GPIOB, 9, 1);
  uint32_t start = SYST_CVR, now;
  do {
    uint16_t r = adc_buf[HAL_ADC_PUMP_I];
    if (r > peak)
      peak = r;
    now = SYST_CVR; /* counts down, wraps at the reload */
  } while ((start >= now ? start - now : start + reload - now) < ticks);
  pin_set(GPIOB, 9, 0);
  pin_af(GPIOB, 9, 2u);
  pump_peak = peak;
}

uint16_t hal_pump_peak_raw(void) {
  uint16_t r = pump_peak;
  pump_peak = 0;
  return r;
}

static pump_oc oc;
static volatile uint8_t oc_on;     /* armed by the core */
static volatile uint8_t oc_report; /* a cut that the core did not get yet */
static uint8_t pump_forced;        /* PUMP_CMD is forced low after a cut */
static uint16_t oc_threshold;

static void oc_thresholds(uint16_t t) {
  ADC_AWD1TR = ADC_AWD1TR_HT1(t);                              /* AWD1: above t */
  ADC_AWD2TR = ADC_AWD2TR_HT2(0xFFFu) | ADC_AWD2TR_LT2(t + 1u); /* AWD2: below t + 1, at or below t */
  oc_threshold = t;
}

/* The cut, in the interrupt: PUMP_CMD goes low and the heartbeat stops at once (PMP-7). This does
 * the same as hal_pump_duty(0) and hal_heartbeat(HAL_HB_STOPPED), without a wait for the main loop. */
static void pump_cut(void) {
  TIM_CCMR1(TIM17) = (TIM_CCMR1(TIM17) & ~TIM_CCMR1_OC1M) | TIM_CCMR1_OC1M_FORCE_LOW;
  TIM_CCR1(TIM17) = 0;
  DMA_CCR1 = 0;
  TIM_CCR1(TIM1) = 0;
  TIM_CCMR1(TIM1) = (TIM_CCMR1(TIM1) & ~TIM_CCMR1_OC1M) | TIM_CCMR1_OC1M_FORCE_LOW;
  ADC_IER = 0;
  pump_forced = 1;
  hb_blocked = 1;
  oc_report = 1;
}

void ADC_IRQHandler(void) {
  uint32_t isr = ADC_ISR & (ADC_ISR_AWD1 | ADC_ISR_AWD2), ier = ADC_IER;
  ADC_ISR = isr;
  if (!oc_on) {
    ADC_IER = 0;
    return;
  }
  int high = (isr & ADC_ISR_AWD1) && (ier & ADC_IER_AWD1IE);
  int low = (isr & ADC_ISR_AWD2) && (ier & ADC_IER_AWD2IE);
  if (pump_oc_event(&oc, high, low)) {
    pump_cut();
    return;
  }
  ADC_IER = ADC_IER_AWD1IE | (pump_oc_listening(&oc) ? ADC_IER_AWD2IE : 0u);
}

void hal_pump_oc_arm(uint8_t on, uint16_t threshold_raw, uint16_t hold_us) {
  if (threshold_raw > 4094u)
    threshold_raw = 4094u;
  uint32_t m = irq_off();
  if (!on) {
    oc_on = 0;
    ADC_IER = 0;
  } else if (!oc_on && !oc_report) {
    /* A new stroke: clear the flags, set the threshold, give PUMP_CMD back to its PWM after a cut. */
    oc_thresholds(threshold_raw);
    pump_oc_arm(&oc, pump_oc_need(hold_us, ADC_SCAN_US));
    if (pump_forced) {
      TIM_CCMR1(TIM17) = (TIM_CCMR1(TIM17) & ~TIM_CCMR1_OC1M) | TIM_CCMR1_OC1M_PWM1;
      pump_forced = 0;
    }
    ADC_ISR = ADC_ISR_AWD1 | ADC_ISR_AWD2;
    ADC_IER = ADC_IER_AWD1IE;
    oc_on = 1;
  } else if (oc_on && !oc.cut && threshold_raw != oc_threshold) {
    oc_thresholds(threshold_raw); /* VDDA changed: keep the same current */
  }
  irq_restore(m);
}

uint8_t hal_pump_overcurrent(void) {
  uint32_t m = irq_off();
  uint8_t r = oc_report;
  oc_report = 0;
  hb_blocked = 0; /* the core has the report and holds the heartbeat off itself */
  irq_restore(m);
  return r;
}

/* ---------------------------------------------------------------- digital lines */

uint8_t hal_overheat_n(void) { return (uint8_t) pin_get(GPIOC, 14); }
uint8_t hal_pump_hs_flt_n(void) { return (uint8_t) pin_get(GPIOC, 15); }
uint8_t hal_pwr_flt_n(void) { return (uint8_t) pin_get(GPIOA, 7); }
void hal_glow_en(uint8_t on) { pin_set(GPIOB, 0, on); }
void hal_latch_reset(uint8_t level) { pin_set(GPIOB, 6, level); }
void hal_co_heater(uint8_t on) { pin_set(GPIOC, 6, on); }

/* ---------------------------------------------------------------- the link (USART2) */

static volatile uint8_t rx_buf[128], tx_buf[128];
static volatile uint8_t rx_head, rx_tail, tx_head, tx_tail;

void USART2_IRQHandler(void) {
  uint32_t isr = USART_ISR;
  if (isr & USART_ISR_ORE)
    USART_ICR = USART_ICR_ORECF; /* overrun: drop, the parser resynchronises */
  if (isr & USART_ISR_RXNE) {
    uint8_t next = (uint8_t) ((rx_head + 1u) & 127u);
    uint8_t c = (uint8_t) USART_RDR;
    if (next != rx_tail) {
      rx_buf[rx_head] = c;
      rx_head = next;
    }
  }
  if ((isr & USART_ISR_TXE) && (USART_CR1 & USART_CR1_TXEIE)) {
    if (tx_tail != tx_head) {
      USART_TDR = tx_buf[tx_tail];
      tx_tail = (uint8_t) ((tx_tail + 1u) & 127u);
    } else {
      USART_CR1 &= ~USART_CR1_TXEIE;
    }
  }
}

int hal_uart_getc(void) {
  if (rx_tail == rx_head)
    return -1;
  uint8_t c = rx_buf[rx_tail];
  rx_tail = (uint8_t) ((rx_tail + 1u) & 127u);
  return c;
}

void hal_uart_write(const uint8_t *d, size_t n) {
  for (size_t i = 0; i < n; i++) {
    uint8_t next = (uint8_t) ((tx_head + 1u) & 127u);
    if (next == tx_tail)
      break; /* full: the ESP32 times out and asks again */
    tx_buf[tx_head] = d[i];
    tx_head = next;
  }
  USART_CR1 |= USART_CR1_TXEIE;
}

/* ---------------------------------------------------------------- flash (the last two pages) */

static volatile uint8_t flash_unreadable; /* a bit per saved page */

/* A double ECC error causes the NMI. In a saved page (a write that a power loss interrupted):
 * record the page, clear ECCD and return. The load completes with corrupt data, the CRCs of the
 * images reject it, and the board writes the page again. For any other error, the handler waits
 * for the watchdog.
 * UNVERIFIED on silicon: that the NMI returns into the load, and the scale of ADDR_ECC. */
void NMI_Handler(void) {
  uint32_t eccr = FLASH_ECCR;
  int page = hal_ecc_saved_page(eccr);
  if (page < 0)
    for (;;) {
    }
  flash_unreadable |= (uint8_t) (1u << page);
  FLASH_ECCR = (eccr & FLASH_ECCR_ECCCIE) | FLASH_ECCR_ECCD; /* clear ECCD only, keep ECCCIE */
}

uint8_t hal_flash_unreadable(uint8_t page) { return (uint8_t) ((flash_unreadable >> page) & 1u); }

static uint32_t page_addr(uint8_t page) {
  return FLASH_MEM_BASE + (HAL_SAVED_PAGE_FIRST + page) * HAL_FLASH_PAGE_SIZE;
}

size_t hal_flash_read(uint8_t page, uint8_t *out, size_t cap) {
  const uint8_t *p = (const uint8_t *) page_addr(page);
  size_t n = cap < HAL_FLASH_IMAGE_MAX ? cap : HAL_FLASH_IMAGE_MAX;
  memcpy(out, p, n);
  return n;
}

/* ST's sequence (RM0454, and HAL's FLASH_WaitForLastOperation): before touching FLASH_CR and after
 * each erase or double word, wait for BSY1, then for CFGBSY (FLASH_CR still taken by the
 * operation) unless an error flag is up, which ST's HAL does not wait past either; the caller
 * reads the errors at the end (flash_lock_result). */
static void flash_wait(void) {
  while (FLASH_SR & FLASH_SR_BSY1) {
  }
  while ((FLASH_SR & (FLASH_SR_CFGBSY | FLASH_SR_ERRORS)) == FLASH_SR_CFGBSY) {
  }
}

/* Unlocks FLASH_CR once the flash is idle, and clears EOP and any old errors. */
static void flash_unlock(void) {
  flash_wait();
  FLASH_KEYR = FLASH_KEY1;
  FLASH_KEYR = FLASH_KEY2;
  FLASH_SR = FLASH_SR_CLEAR;
}

/* Writes n bytes from d to addr (erased, double-word aligned), 64 bits at a time. 0xFF fills the
 * rest of a last partial double word. */
static void flash_program_dwords(uint32_t addr, const uint8_t *d, size_t n) {
  FLASH_CR = FLASH_CR_PG;
  for (size_t i = 0; i < n; i += 8) {
    uint32_t w[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    memcpy(w, d + i, n - i < 8 ? n - i : 8);
    REG(addr + i) = w[0];
    REG(addr + i + 4) = w[1];
    flash_wait();
  }
}

/* Locks FLASH_CR again: 0, or -1 if any operation since flash_unlock raised an error. */
static int flash_lock_result(void) {
  FLASH_CR = FLASH_CR_LOCK;
  return (FLASH_SR & FLASH_SR_ERRORS) ? -1 : 0;
}

int hal_flash_write(uint8_t page, const uint8_t *d, size_t n) {
  if (n > HAL_FLASH_IMAGE_MAX)
    return -1;
  flash_unlock();
  FLASH_CR = FLASH_CR_PER | FLASH_CR_PNB(HAL_SAVED_PAGE_FIRST + page) | FLASH_CR_STRT; /* erase */
  flash_wait();
  flash_program_dwords(page_addr(page), d, n);
  if (flash_lock_result())
    return -1;
  flash_unreadable &= (uint8_t) ~(1u << page); /* erased and written again */
  return 0;
}

const uint8_t *hal_flash_page(uint8_t page) { return (const uint8_t *) page_addr(page); }

/* Writes double words into an erased part of the page, with no erase (the R0 log of the CO sensor). */
int hal_flash_program(uint8_t page, uint16_t offset, const uint8_t *d, size_t n) {
  if ((offset & 7u) || (n & 7u) || offset + n > HAL_FLASH_PAGE_SIZE)
    return -1;
  flash_unlock();
  flash_program_dwords(page_addr(page) + offset, d, n);
  return flash_lock_result();
}

/* ---------------------------------------------------------------- start-up */

void hal_init(void) {
  RCC_IOPENR = RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;
  RCC_AHBENR |= RCC_AHBENR_DMA1EN; /* and its DMAMUX */
  RCC_APBENR1 |= RCC_APBENR1_TIM3EN | RCC_APBENR1_USART2EN;
  RCC_APBENR2 |= RCC_APBENR2_SYSCFGEN | RCC_APBENR2_TIM1EN | RCC_APBENR2_TIM16EN | RCC_APBENR2_TIM17EN |
                 RCC_APBENR2_ADCEN;

  /* Outputs are off before the pins become outputs (CFG-9). */
  pin_set(GPIOB, 0, 0);
  pin_mode(GPIOB, 0, GPIO_MODER_MODER_OUTPUT); /* GLOW_EN */
  pin_set(GPIOB, 6, 0);
  pin_mode(GPIOB, 6, GPIO_MODER_MODER_OUTPUT); /* LATCH_RESET */
  pin_set(GPIOC, 6, 0);
  pin_mode(GPIOC, 6, GPIO_MODER_MODER_OUTPUT); /* CO_HEAT_EN */
  /* Inputs: PC14, PC15 inputs only (CFG-5), pull-ups on PA7 and PC15 (CFG-11). */
  pin_mode(GPIOC, 14, GPIO_MODER_MODER_INPUT);
  pin_mode(GPIOC, 15, GPIO_MODER_MODER_INPUT);
  pin_pull_up(GPIOC, 15);
  pin_mode(GPIOA, 7, GPIO_MODER_MODER_INPUT);
  pin_pull_up(GPIOA, 7);
  GPIO_LCKR(GPIOC) = GPIO_LCKR_LCKK | GPIO_LCKR_LCK(14); /* OVH-5: lock PC14 as an input */
  GPIO_LCKR(GPIOC) = GPIO_LCKR_LCK(14);
  GPIO_LCKR(GPIOC) = GPIO_LCKR_LCKK | GPIO_LCKR_LCK(14);
  (void) GPIO_LCKR(GPIOC);
  /* Analog inputs stay in their reset (analog) mode. */

  timers_init();
  pin_af(GPIOA, 8, 2u);  /* HEARTBEAT, TIM1_CH1 */
  pin_af(GPIOB, 3, 1u);  /* FAN_PWM, TIM1_CH2 */
  pin_af(GPIOB, 4, 1u);  /* GLOW_PWM, TIM3_CH1 */
  pin_af(GPIOB, 8, 2u);  /* HALL, TIM16_CH1 */
  pin_af(GPIOB, 9, 2u);  /* PUMP_CMD, TIM17_CH1 */

  adc_init();
  adc_schedule_init();
  rtc_init();

  /* USART2 at 115200 8N1 (PA2 TX, PA3 RX). */
  USART_BRR = SYSCLK_HZ / 115200u;
  USART_CR1 = USART_CR1_RXNEIE | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
  pin_af(GPIOA, 2, 1u);
  pin_af(GPIOA, 3, 1u);
  NVIC_ISER = NVIC_ISER_SETENA(IRQ_USART2);
}

void hal_ms_tick(void) { ms_count++; }
