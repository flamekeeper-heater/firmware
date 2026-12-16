# Firmware requirements (board rev A2)

This file gives the requirements that the board hardware puts on the firmware. Code comments cite
them by id (for example `PMP-7`, `GLW-1`).

**Columns.**
- *On*: the processor that carries the requirement. STM = the STM32G030 safety MCU, ESP = the
  ESP32-C6, both, or PROD = the production and programming procedure.
- *Kind*: REQ = a requirement on the firmware. NOTE = a firmware rule that the hardware design
  recommends. FACT = a hardware fact that the firmware must obey.

**Figures.** The figures come from the board design and from data sheets. No figure is measured on
a board yet. The calculated figures (trip points, caps, timer windows) are provisional until the
board design is final. These words mark the status of a figure:
- ASSUMED: not confirmed by a data sheet or a measurement.
- PROVISIONAL: a tunable value, to be checked on the prototypes.
- UNVERIFIED: the code exists, but it did not run on a chip yet.

---

## 1. Safety MCU: watchdog, option bytes, boot

| ID | On | Kind | Requirement |
|---|---|---|---|
| WDG-1 | PROD | REQ | Program the option bytes IWDG_SW = 0, IWDG_STOP = 1 and IWDG_STDBY = 1, together with nBOOT_SEL = 0, nBOOT1 = 1 and nBOOT0 = 1 (FLASH_OPTR, 0x1FFF7800). |
| WDG-2 | STM | REQ | At each start, write 0xCCCC to IWDG_KR. This starts the IWDG if a corrupted option load set IWDG_SW = 1. When the IWDG runs, the write has no effect. |
| WDG-3 | STM | REQ | At each start, set IWDG PR and RLR immediately, for a timeout of 100 ms or less. Until then, the timeout is about 0.5 s after a reset (PR /4, RLR 0xFFF) and about 32.8 s after a bootloader Go (prescaler at maximum). |
| WDG-4 | STM | REQ | At each start, read FLASH_OPTR. If IWDG_SW = 1, nBOOT_SEL = 1 or OPTVERR is set, report a fault over the link. The burner does not start. |
| WDG-5 | STM | REQ | Do not change nBOOT_SEL, nBOOT1 or nBOOT0. The G030 has no BOOT_LOCK. |
| WDG-6 | both | FACT | The hardware of the G030 cannot lock the watchdog on. There is no BOOT_LOCK, and RDP level 2 disables the bootloader and SWD, which the ESP32 uses for updates. Do not use RDP level 2. The watchdog is mandatory only by procedure and by WDG-2 to WDG-4. |
| WDG-7 | STM | FACT | If an option-byte word does not match its complement, every USR option bit loads as 1 (IWDG_SW = 1, nBOOT_SEL = 1) and RDP loads as level 1. WDG-2 and WDG-4 exist for this reason. |
| WDG-8 | STM | FACT | The ROM bootloader sets the IWDG prescaler to maximum and refreshes the IWDG. Thus the IWDG does not reset a part that is in the bootloader. The bootloader does not start the IWDG. |
| WDG-9 | STM | FACT | When the IWDG runs, it cannot be stopped. When a debugger halts the core, the IWDG continues to count unless DBG_IWDG_STOP = 1. |
| WDG-10 | STM | NOTE | Optional hardening: nRST_STOP = 0 and nRST_STDBY = 0 change an accidental Stop or Standby entry into a reset. |
| WDG-11 | PROD | REQ | Program the option bytes only when the supply is stable, no watchdog reset is pending and the reset line is clean. |
| WDG-12 | PROD | NOTE | First programming over the UART: a blank chip starts the bootloader (empty check). Write the option-byte area with nBOOT_SEL = 0 and the watchdog bits, reload the option bytes and program the application. Then end with a bootloader Go (0x08000000), a power cycle or OBL_LAUNCH. Do not use a plain NRST pulse: the EMPTY flag stays incorrect until the next option load. The ESP32 does this at the first power-up after its own USB flash (WDG-17). Alternative: SWD on J_DEBUG. |
| WDG-13 | PROD | FACT | UNVERIFIED (ST AN3155): that the ROM bootloader accepts Write Memory to 0x1FFF7800, and whether the complement word must be supplied. Prove the UART procedure on the first board. If it fails, use SWD. |
| WDG-14 | PROD | NOTE | Bring-up: read back the option bytes. A test build that stops the IWDG refresh must reset within the timeout, with GLOW_EN low and GLOW_PWM, FAN_PWM and PUMP_CMD idle after the reset. With the timers left on (a program that does not respond), the plug and the pump must be off within the watchdog time. |
| WDG-15 | STM | FACT | The factory value of FLASH_OPTR is 0xDFFFE1AA: IWDG_STOP and IWDG_STDBY are already 1. Only IWDG_SW and nBOOT_SEL change from the factory values. |
| WDG-17 | ESP | REQ | First install over the link. At each start of the ESP32 and before the link's first frame, send up to three 0x7F at 8E1 and drive neither STM_BOOT nor STM_NRST. After a start whose install did not finish (the ESP32 restarted after a ROM bootloader answered and before the install ended), send nothing on the link, neither 0x7F nor a link frame, until a power-on reset of the ESP32, and raise alert bit 14 with the reason. Continue only when a ROM bootloader answers. Read the option bytes and page 0. With page 0 not erased, write nothing and Go (0x08000000). With page 0 erased: FLASH_OPTR 0xDFFFE1AA (WDG-15) gets 0xDEFEE1AA and its complement, the other option words as read, and then the application; FLASH_OPTR 0xDEFEE1AA gets the application only. Write no other option value, never an RDP level other than 0, and send no read-out or write protection command. After the option write, reach the bootloader again with 0x7F only, and read back all 128 bytes as written before the first erase. A failure writes nothing more and leaves the MCU in its bootloader until the next power-up. |
| WDG-16 | STM | REQ | Refresh the IWDG in one location only: the safety loop, after the same checks that start the next heartbeat burst (PMP-1). Do not refresh it from an interrupt or a timer. The IWDG is the only item that stops a program that does not respond while its timers continue to run. |

## 2. Safety MCU: peripherals and pins

| ID | On | Kind | Requirement |
|---|---|---|---|
| CFG-1 | STM | REQ | Use the ADC with CHSELRMOD = 0 (channel selection by bit mask). CO_ADC is channel 15, which the configurable sequencer cannot select. Also, the 9 external channels and VREFINT are more than its 8 entries. |
| CFG-2 | STM | REQ | Keep LSEON at 0. PC14 and PC15 are GPIO. |
| CFG-3 | STM | REQ | Do not set the PxN_CDEN clamp-diode bits. Keep the FT_e input diode disabled on all analog pins (leakage 5 uA with the diode, 70 nA without it). ASSUMED: the reset value of the CDEN bits is 0. |
| CFG-4 | STM | FACT | SYSCFG_CFGR1 PA11_RMP must stay 0. CO_ADC is on pad 22, which is PA11. |
| CFG-5 | STM | FACT | PC14 and PC15 sink 3 mA maximum and must not source current. Use them only as inputs (OVERHEAT_N_MCU, PUMP_HS_FLT_N). |
| CFG-6 | STM | REQ | The application must not drive PA14 (BOOT0 = SWCLK = STM_BOOT) as a GPIO. |
| CFG-7 | STM | FACT | The G030 has no TIM2, LPTIM, LPUART or programmable BOR or PVD. POR and PDR are fixed (2.06-2.14 V and 1.96-2.04 V). VDD is 2.0-3.6 V. V3V3 is 3.2-3.4 V. |
| CFG-8 | STM | FACT | Memory: 64 KB flash, 8 KB RAM. The design ASSUMES a firmware of about 24 KB without a vendor HAL. The part must hold two times that size, thus the firmware is 32 KB maximum. |
| CFG-9 | STM | FACT | Off by default: GLOW_EN and PUMP_CMD have 100 k pull-down resistors. GLOW_PWM and FAN_PWM have no pull-down of their own: the 100 k resistor on the driver side of their coupling capacitor keeps them low. CO_HEAT_EN has a 100 k pull-down. At reset, all MCU pins are analog, high impedance (only PA13 has a pull-up and PA14 a pull-down). The firmware relies on this until it configures the pins. |
| CFG-10 | STM | FACT | CO_HEAT_EN (PC6) is on or off only. TIM3_CH1 of PC6 is the same channel as GLOW_PWM (PB4), thus the CO heater has no hardware PWM. |
| CFG-11 | STM | REQ | Enable the internal pull-ups on PA7 (PWR_FLT_N) and PC15 (PUMP_HS_FLT_N) before you read them. These lines have no external pull-up. With the pull-up off, the pin reads low, which is a fault (the safe direction). |
| CFG-12 | STM | FACT | Pad 23 (PA10 and PA12 together) is not used. PA11_RMP (CFG-4) is the only remap bit that a signal uses. |
| CFG-13 | STM | FACT | Timers: TIM1 carries HEARTBEAT (CH1, PA8) and FAN_PWM (CH2, PB3). TIM3 carries GLOW_PWM (CH1, PB4). TIM16 captures HALL (PB8). TIM17 carries PUMP_CMD (PB9). FAN_PWM and GLOW_PWM continue in a program that does not respond: only the heartbeat rule (PMP-1) and the watchdog (WDG-16) stop them. HEARTBEAT and FAN_PWM use the same TIM1 counter (one frequency, 25 kHz). Do not stop TIM1 and do not put it in one-pulse mode while the fan can run. Gate the heartbeat on CH1 only (PMP-1). |

## 3. ESP32 to safety MCU: link, reset, update

| ID | On | Kind | Requirement |
|---|---|---|---|
| LNK-1 | both | FACT | The link: STM32 USART2, PA2 (TX, LINK_TX) and PA3 (RX, LINK_RX). ESP32 IO20 (RX) and IO19 (TX), UART1 through the GPIO matrix. Both lines are high when idle (the reset pull-ups agree). |
| LNK-2 | ESP | NOTE | When a USB-UART drives MCU_RX on J_DEBUG pin 7, the ESP32 keeps IO19 (LINK_RX) in high impedance. |
| LNK-3 | ESP | NOTE | Configure STM_NRST (IO23, 1 k series resistor) as open drain: drive it low, or else keep it in high impedance. |
| LNK-4 | ESP | NOTE | Assert STM_NRST or STM_BOOT only when the safety MCU reports idle and cold over the link, or when the link has been silent for 5 s or more. A held NRST stops the fan, and the heater can still be hot. |
| LNK-5 | ESP | FACT | The STM32 drives NRST low for 20 us or more at each internal reset (IWDG resets also). The ESP32 sees STM_NRST low and must not think that it is its own command. |
| LNK-6 | ESP | NOTE | Bootloader entry (when nBOOT_SEL = 0): drive STM_BOOT (IO14) high, pulse STM_NRST low and release it. Wait about 10 ms and release STM_BOOT to high impedance. Then use the bootloader on the link at 115200 8E1 (0x7F init) through USART2. This procedure does not use application code. |
| LNK-7 | ESP | NOTE | Keep STM_BOOT in high impedance while an SWD probe is connected. |
| LNK-8 | ESP | FACT | Keep LINK_RX (STM32 PA3) high when the STM32 can be in the bootloader. On bootloader versions 5.1 and 5.2, a PA3 held low stops the detection of USART2. |
| LNK-9 | ESP | FACT | IO14 (STM_BOOT) has no pull resistor at ESP32 reset. The 10 k pull-down at the STM32 holds the line while the ESP32 resets, thus the STM32 starts its application. |
| LNK-10 | ESP | NOTE | ESPHome logs go to USB Serial/JTAG (logger hardware_uart: USB_SERIAL_JTAG). UART0 (TXD0, RXD0) stays free for J_DEBUG (ROM log, UART download). |
| LNK-11 | ESP | FACT | The ESP32 has no connection to a heater power output. It can control them only through requests to the STM32 over the link. Its own outputs (panel, AUX) cannot start the burner. |
| LNK-12 | STM | FACT | The ESP32 gets VIN_SENSE only from the STM32, which sends it over the link. |
| LNK-13 | STM | REQ | When a fault latches or a self-test fails, the STM32 keeps a record of the inputs of that moment: the raw ADC scan, the input and output lines, the heartbeat's time, the pump and fan readings and VDDA. It keeps the newest of each kind (run fault, self-test) in RAM only, and sends it on the link's SNAPSHOT request. |
| LNK-14 | ESP | REQ | The ESP32 reads the STM32's record once when the fault log number changes with a latched fault, and once when the power-up test reports failed checks. It keeps the record with the snapshot of that event (LOG_DETAIL part 2), and logs a failed power-up test as an event with a snapshot. An STM32 that does not know SNAPSHOT works as before. |

## 4. Supply and input current

| ID | On | Kind | Requirement |
|---|---|---|---|
| PWR-1 | STM | REQ | Keep the calculated input current (glow + fan + pump + logic) at or below INPUT_BUDGET_A = 11 A continuous, as an average over 10 s. Each stage is switched directly, thus its input current is its average switch current: for the glow, duty x pulse current (GLOW_ISENSE); for the fan, FAN_ISENSE (motor current x duty). No converter efficiency applies. Worst case without the budget: 18.7 A at 9 V, 15.5 A at 12 V, 10.5 A at 20 V, 9.2 A at 24 V. Thus the budget limits the current below about 18.6 V. |
| PWR-2 | STM | REQ | Decrease the glow power first (P_set limit = the budget minus the fan, pump and logic parts), then the fan. |
| PWR-3 | STM | REQ | The budget of PWR-1 is the input-current requirement at 12 V and at 24 V. Without it, a 12 V system at brown-out can draw about 17.5 A. |
| PWR-4 | STM | REQ | Measure VDDA through VREFINT (VDDA = 3.0 V x VREFINT_CAL / VREFINT_DATA) at start and each second. |
| PWR-5 | STM | REQ | If VDDA is above 3.6 V (V3V3 over-voltage, for example from a shorted switch in the 3.3 V converter) or below 3.0 V: set all enables low, stop the heartbeat, latch a fault and report it over the link. This rule is the only protection against V3V3 over-voltage. |
| PWR-6 | STM | FACT | VREFINT is ADC channel 13 (1.182-1.232 V). VREFINT_CAL is measured at VDDA = 3.0 V. The reading error at 3.6 V is about 23 mV (calculated: 22.7 mV). |
| PWR-7 | both | FACT | On USB power only, V5, VIN and VIN_SENSE stay at 0 V. The gate drivers have no power and all outputs are off. Both processors operate. |
| PWR-8 | STM | FACT | VIN_SENSE = VIN x 6.8 k / 106.8 k (PB7, ADC IN11). |
| PWR-9 | STM | REQ | VIN: use the mean of the last 32 scans of VIN_SENSE (one each millisecond), not one sample, and correct it for the ADC's sampling current and offset: counts = 0.9906 x the divider's counts + 18. The supply then reads within 1 % from 9 to 30 V. The figures are fitted on the first rev A2 board: PROVISIONAL. |
| PWR-10 | STM | REQ | The heater heats on a supply from 10.5 V to 30 V. Outside it: no start, and a run stops with the fault "supply low" or "supply high" after 5 s. 10.5 V: the glow power falls from 11 V and the fan needs 10 V. 30 V: the board's maximum rating. The battery cut-off (a board setting) is separate. |

## 5. Glow stage (safety MCU)

The supply switches the plug directly. A protected high side (a TPS48111, enabled by GLOW_EN and by
the HB_OK output of the heartbeat detector) and a low side pulsed by GLOW_PWM. The firmware sets the
power of the plug with the duty, for 12 V and 24 V plugs. All figures are calculated or come from a
data sheet.

| ID | On | Kind | Requirement |
|---|---|---|---|
| GLW-1 | STM | REQ | On-time limit, counted by the safety loop from its own tick. An attempt begins at each preheat; the glow at a stop counts in the attempt that lit. On a 12 V supply, an attempt may glow as long as its settings ask: preheat, ignition, glow after flame and glow at stop (750 s with each at its maximum), with no 10-minute window; GLW-21 limits the heat. Once the supply has read above 18 V since the last reset of the safety MCU: MAX_ON_S = 280 s maximum for each attempt, GLOW_ON_BUDGET_S = 300 s maximum in each 10 minutes, and a heat start waits until the 10-minute allowance holds a full preheat. Keep the count in a variable that the ESP32 cannot write. Each second, compare the tick with a second clock (the LSI of the IWDG through TIM16 capture, or the clock of the link). A tick error of more than 20 % is a fault. No hardware limits the glow time. |
| GLW-2 | STM | REQ | Power by duty: D = P_set / (VIN x I_pulse). Read I_pulse on GLOW_ISENSE during a pulse. P_set is P_SET_MAX_W = 90 W maximum (75 W below 11 V; the stock heater uses 69 W normally and about 90 W at its peak). The duty changes with the measured VIN, thus one setting is correct for a 12 V plug and a 24 V plug on each supply. |
| GLW-3 | STM | REQ | Soft start, as on the stock board: start near 2-3 V equivalent on the plug (rms = sqrt(duty) x pulse voltage) and increase to P_set over some seconds. No hardware sets a minimum duty. The minimum duty that gives a current reading is 3 % at 200 Hz (150 us pulses): 1.8-2.0 V equivalent on a 0.15-0.6 Ohm plug at 12 V. At 24 V, 3 % gives 3.7-4.0 V, which is too much. A 2.5 V start needs 1.2-1.4 % (58-70 us pulses, no current reading), or 150 us pulses at 80 Hz (2.3-2.5 V, with a current reading). |
| GLW-4 | STM | REQ | For each pulse: the rms plug current is I_RMS_MAX_A = 15 A maximum (D <= (15 / I_pulse)^2; the limit of the connector and of the 15 A fuse of the heater). The on-time is 1.5 ms maximum when the pulse current is more than 22 A (the timed cut, GLW-17), and 0.3 ms maximum when it is more than 100 A (heating of the FET). The duty is never 100 %: the coupling capacitor needs an edge, thus the maximum is 99 %. |
| GLW-5 | STM | REQ | Set the pulse width before the pulse starts. A pulse is not cut short during the pulse (the G030 has no break input on this path). Predicted current: I_p = (current measured in the last pulse) x (VIN_SENSE now / VIN_SENSE then) x 1.1. If I_p is more than 100 A: 0.3 ms maximum. From 22 A to 100 A: 1.5 ms maximum. Below 22 A: up to 99 %, within GLW-2 and GLW-4. The first pulse of a start, and the first pulse after a gap of more than 50 ms, is a 150 us probe, permitted at all currents. If a reading is more than I_p, that increase step stops, and the next pulse uses the new reading. Reason: the plug resistance only increases while pulsed and decreases over some seconds. One incorrectly predicted 1.5 ms pulse at 100 A heats the FET by about 68 K. |
| GLW-6 | STM | REQ | ADC timing for each pulse: one GLOW_ISENSE sample, triggered by the timer, 100-150 us after the pulse starts (the 10 us filter settles in 50 us; ISENSE_MIN_PULSE_US = 150). One VIN_SENSE and one GLOW_ISENSE sample in the gap just before the next pulse. Each gap must read zero current. Current in a gap means that the low side stays on (Q_GLOW_LS shorted, or its drive rail at VIN, GLW-23): set GLOW_EN low within 1 ms, stop the run and do not restart (GLW-8 refuses the restart). The firmware takes the pulse reading 105-125 us into each pulse and the gap reading at 4975-4995 us, from the continuous scan, in TIM3 compare interrupts. The planner uses them once each period. UNVERIFIED. |
| GLW-7 | STM | REQ | Set GLOW_EN high 20 ms or more after the heartbeat starts (the gate supply of the high side must charge). |
| GLW-8 | STM | REQ | Before each start: with GLOW_EN low, GLOW_VSENSE must read 0 V. If not, the high side is shorted: no start. Then, with GLOW_EN high and GLOW_PWM low, GLOW_VSENSE must read the supply and GLOW_ISENSE must read no current. If not, the low side is shorted: set GLOW_EN low within 1 ms, no start. |
| GLW-9 | STM | REQ | PWR_FLT_N low means that the high side latched an over-current or a short. Clear it with GLOW_EN low for 0.5 s. Three faults in sequence are a fault. A trip also shows as GLOW_VSENSE at 0 V while GLOW_EN is high. |
| GLW-10 | STM | REQ | Plug type detection, PROVISIONAL. There is no plug-type setting: the safety MCU finds the type. At each cold start (GLW-11), resistance = VIN / I_probe: below 0.8 Ohm is a 12 V plug, 1.1-2.6 Ohm is a 24 V plug. A supply above 18 V is a 24 V system (a 12 V system stays below 15 V). Other values: no start, and the fault "glow plug not recognised". Keep the detected type in non-volatile memory. "New glow plug fitted" clears it. |
| GLW-11 | STM | REQ | "Cold" for GLW-10, PROVISIONAL until measured on prototypes: no glow for 10 minutes or more, counted from 0 after each reset of the safety MCU, AND NTC_ADC (the heat exchanger) within 10 K of BOARD_NTC or below 40 C. The cold ranges overlap a warm 12 V plug (0.88-1.4 Ohm is in the 24 V range), thus the detection never runs on a warm plug. A warm start with no remembered type (a new board, a new plug, a memory fault): on a 24 V supply, no start until a cold start detects the plug; on a 12 V supply, a plug that reads below 1.1 Ohm (no 24 V plug reads less, warm or cold) is a 12 V plug and starts with no warning, and any other reading gives a warning (GLW-13). Only a cold start stores the type. |
| GLW-12 | STM | REQ | Warm start: check the first probe pulse against the remembered type. A remembered 12 V plug that reads more than 1.4 Ohm, or a remembered 24 V plug that reads less than 1.3 Ohm, does not start on a 24 V supply, and gives a warning on a 12 V supply (GLW-13). |
| GLW-13 | both | REQ | A 24 V plug on a 12 V supply cannot overheat (the worst result is a plug that does not get hot enough): start, record it and show it in the app as a warning. The same warning for a warm start on a 12 V supply that GLW-11 or GLW-12 does not permit on a 24 V supply. A 12 V plug on a 24 V supply starts: the duty sets its power (GLW-2). |
| GLW-14 | STM | REQ | Airflow: energize the plug only while the fan speed is measured: the HALL speed (PB8) must be at or above the minimum that the burn needs. Do not use the FAN_PWM command or FAN_ISENSE alone. Before GLOW_EN goes high, and before each glow pulse, the safety loop checks a new Hall speed. When the speed is below that minimum or the Hall edges stop, GLOW_PWM stops and GLOW_EN goes low in the same loop pass. The edges have stopped when no edge comes within 3 times the last period, but at least 20 ms and at most 300 ms after the last edge (PROVISIONAL). Three periods let one missed edge pass. No hardware does this. Minimum speed GLOW_MIN_FAN_RPM = 1000 rpm, PROVISIONAL until measured. The stock start runs the fan at about 1500 rpm during the glow, and the fan needs about 10 s to get to a new speed. Thus the start sequence increases the fan speed before the first glow pulse. The fan check and the preheat run at Fan min, which is at least 1200 rpm. |
| GLW-15 | STM | REQ | If BOARD_NTC is more than 85 C: no glow. |
| GLW-16 | STM | FACT | Only the firmware stops these conditions: a fully hot 12 V plug (0.88-1.4 Ohm, 17-27 A) held on at 24 V (below the timed cut); a low side that stays on with a hot plug (the MCU sees current between pulses and sets GLOW_EN low); a glow longer than its time limit while the program runs. |
| GLW-17 | STM | FACT | Hardware protection without a processor: HB_OK low (no heartbeat) opens the high side within 6 us. Timed cut above 22.5-28.3 A for more than 2.0-4.9 ms (short cold pulses pass; it stops a 12 V plug held on at 24 V, up to about 0.7 Ohm at 20 V, 0.8 Ohm at 24 V and 1.0 Ohm at 30 V). Short-circuit cut at 211-284 A within 1.6 us. The two cuts latch, show on PWR_FLT_N and clear with GLOW_EN low or HB_OK low. If GLOW_PWM stays high: one pulse of about 140 ms maximum, then off. The 15 A fuse of the heater. |
| GLW-18 | STM | FACT | Scales: GLOW_ISENSE (PA1) 9 mV/A during a pulse, full scale 356 A, one step 0.09 A. UNVERIFIED: calibrate GLOW_ISENSE on the first boards before you trust the figures of GLW-4, GLW-5 and GLW-21. GLOW_VSENSE (PA0) = plug + side / 19, 142 us filter (the plug voltage during a pulse; rms = that value x sqrt(duty)). GLOW_PWM: PB4, TIM3_CH1, 200 Hz. |
| GLW-19 | STM | FACT | Plug resistance ranges (ASSUMED, except where stated): 12 V plug 0.15-0.6 Ohm cold, 0.88-1.4 Ohm hot. 24 V plug 1.3-2.2 Ohm cold (specification of a known brand), 3.0-7.0 Ohm hot. Series path about 0.02 Ohm. |
| GLW-20 | STM | NOTE | The start sequence of the stock heater has a 180 s, 10 s, 180 s glow profile. A start sequence based on it must obey GLW-1. |
| GLW-21 | STM | REQ | Run current: a leaky bucket of plug current squared x time. Each pulse adds I_pulse^2 x on-time. On a 12 V supply the bucket holds 16000 A2s and drains all the time at 110 A2s each second: 110 A2 (10.5 A rms) has no time limit, and 90 W into a hot 12 V plug of about 0.86 Ohm (about 105 A2) is under it. From empty, 15 A rms is permitted for about 140 s; a full bucket holds the current to 110 A2. Once the supply has read above 18 V since the last reset of the safety MCU: 32000 A2s maximum, sized for a 280 s glow (GLW-1) at the full 90 W into the hot 12 V plug (29400 A2s) plus about 10 %, drained only while the plug is off, linearly at 40.5 A2s each second (full to empty in about 13 minutes). A heat start waits while more than half of the bucket is used. The level stays from one run to the next. After each reset of the safety MCU, the bucket starts empty, with no extra fan run before the first glow. This must be tested on the board: the FET temperatures after a reset during a preheat. The 15 A rms limit (GLW-4) stays the short-term limit. Measured on the first board (12 V supply, room 14 C): a 270 s glow at 67 W (about 20100 A2s) raised the two glow FETs by about 8 K, and 90 W over 112 s also by about 8 K. Not measured: a glow longer than 270 s at 90 W, any glow on a 24 V supply. BOARD_NTC, 35-45 mm from the FETs, does not measure them. |
| GLW-22 | STM | REQ | Self-test of the heartbeat control on the glow high side, before each start and in the production test of each board, as the first glow check (before GLW-8). Stop HEARTBEAT for 50 ms or more (HB_OK low; the same stopped period as PMP-14) and keep GLOW_PWM low. Set GLOW_EN high for 20 ms (the gate-charge time of GLW-7). Ignore the first 1 ms (the GLOW_VSENSE filter, 1.42 kOhm x 100 nF = 0.14 ms, settles in about 0.7 ms). Then read GLOW_VSENSE each 1 ms: GLOW_OUT (GLOW_VSENSE x 19) must stay below 20 % of VIN (VIN_SENSE). Then set GLOW_EN low. If a reading is more: the high side comes on without the heartbeat (HB_OK does not get to the enable of the TPS48111). No start, a fault for the app, and the board needs repair. No plug current flows (the low side is off), and the reading is correct with or without a plug (the sense divider pulls GLOW_OUT down). Do not send a GLOW_PWM probe pulse (a cold 12 V plug on 24 V draws about 160 A). The 20 % threshold is PROVISIONAL until the off level is measured on prototypes. Reason: HB_OK gets to the enable through one via, after the two pump-gate branches. Thus the pump self-tests (PMP-11 to PMP-14) do not find an open connection there. The internal pull-down of the enable is only about 60 nA. |
| GLW-23 | STM | FACT | Low-side gate drive: U_GLOW_DRV gets power from its own rail VDRV_GLOW. Q_GLOW_VDRV (an MMBT5551 follower on an 11 V zener) makes this rail from VIN: 8.3-11.1 V gate drive from 10 V supply and more (7.5 V at 9 V). Q_GLOW_LS at 10 V: 5.4 mOhm maximum, turn-on 0.5 us, turn-off 0.6 us. Minimum pulse 6.8 us at 9 V. The rail is live when VIN is live, also when V5 is off. The input pull-down of the driver and its UVLO (below 4.65 V) keep the gate low. Single fault without a clamp: if Q_GLOW_VDRV is shorted or the zener is open, VIN gets to the driver (more than its 20 V rating on 24 V), and Q_GLOW_LS can stay on. GLW-8 (before each start) and GLW-6 (each gap in a run) find this fault. Production test: VDRV_GLOW (on C_GLOW_DRV1) reads 9-11.7 V on a 24 V supply. |
| GLW-24 | STM | REQ | Glow at an asked stop: when the user stops a run after the flame was seen, the plug glows from the stop, from a tenth of the set glow power up to the set power over the "Glow at stop" time (0-120 s, default 30 s). The time counts from the stop and does not depend on the burn-off time: a longer glow goes on into the cooldown, and the glow ends when the run ends. A stop for any other cause (a fault, the link's dead-man) does not glow, and a fault during the stop glow ends it. The stop glow needs measured airflow (GLW-14), counts in GLW-1 and GLW-21 like any glow, and ends early when either runs out; burn-off and cooldown keep their own times. |

## 6. Fan stage (safety MCU)

One low-side switch (Q_FAN), pulsed at 25 kHz. There is no high-side feed, no enable line and no
voltage reading.

| ID | On | Kind | Requirement |
|---|---|---|---|
| FAN-1 | STM | REQ | Duty maximum = FAN_V_MAX / VIN_SENSE: 10 V at the motor (42 % on 24 V). FAN_PWM: PB3, TIM1_CH2, 25 kHz. |
| FAN-2 | STM | REQ | Close the speed loop on HALL (PB8, TIM16_CH1). Motor voltage = duty x VIN_SENSE (calculated: there is no FAN_VSENSE). Motor current = FAN_ISENSE / (15 mOhm x duty). The fan's rotor gives 2 Hall pulses each turn: the speed is 60 / (2 x the pulse period). |
| FAN-3 | STM | REQ | Hall speed or current without a command, a speed 20 % above the command, or current with no Hall edges for 1 s: stop the fuel and the plug, give the alarm and set FAN_PWM low. A stalled motor is off within 1 s (the shunt is rated 1 W: 8 A). An overspeed must continue for 500 ms before it latches. The integral of the speed loop increases only within a quarter of the command. Thus a fan that turns again after a short freeze does not cause an incorrect overspeed fault. |
| FAN-4 | STM | REQ | If BOARD_NTC is more than 85 C: decrease the fan duty to the level that the burn needs (and no glow, GLW-15). When the fan is held down, decrease the heater level, pump first, thus the fuel always agrees with the available air: use the highest level whose recorded fan current fits (0.6 A, 1.55 A and 3.9 A at levels 1, 6 and 10). The permitted fan current falls from the level 10 current at 85 C to the level 1 current at 100 C. |
| FAN-5 | STM | REQ | Stall retries, 2 maximum: a stall (FAN-3, or no speed within the spin-up time) stops the fuel, the glow and the fan immediately. After 5 s the fan tries again. A run that had fuel (or a hot heat exchanger) goes to cooldown. A start before fuel, or a fan-only run, continues. The third stall locks out the fan until a fault reset. The count goes back to zero after 10 minutes of normal operation. The 5 s and the 10 minutes are PROVISIONAL. |
| FAN-6 | STM | NOTE | With FAN_PWM at 0, FAN_ISENSE must read about 0. Current with no duty means that Q_FAN stays on: alarm, fuel and plug off (FAN-7). |
| FAN-7 | STM | FACT | The hardware does not stop these conditions (a fan that runs is the safe side: no fuel, no plug). If Q_FAN is shorted, or the duty is too high on 24 V, the motor runs at the full supply until the 8 A fuse (F_FAN) opens or the user stops it. Only the fuse clears a shorted fan wire, and Q_FAN can fail too. If FAN_PWM stays high: one pulse of about 1.5 ms maximum. |
| FAN-8 | STM | FACT | Scales: FAN_ISENSE (PA5) 15 mV for each A of AVERAGE switch current (motor current x duty), 1 ms filter, one ADC step 54 mA. This is coarse, but sufficient to find a stalled, missing or shorted motor. HALL: DRV5033, open drain, 10 k to V3V3. Stage rating 5 A. Full speed about 4.3 A at 9.4 V. |
| FAN-9 | STM | REQ | Start current, PROVISIONAL: F_FAN is a soldered 8 A fuse that opens one time, and the stall current of the motor is not known. A stalled or frozen fan at 42 % on 24 V draws about 10 V / R: more than 8 A below about 1.25 Ohm, possibly before the 1 s of FAN-3. Increase the duty from 0 over 1 s or more, and keep the motor current (FAN-2: FAN_ISENSE / (15 mOhm x duty)) at or below 6 A. While it is more than 6 A, do not increase the duty, and decrease it if the current stays more than 6 A for 50 ms. This limit applies when HALL shows the motor below half its commanded speed. The 1 s stall rule of FAN-3 still stops a start in which the fan does not turn. Below 10 % duty, the current calculation is too coarse (one ADC step is 54 mA / duty): there the duty increases on time only. |
| FAN-10 | STM | REQ | Fan after a run: the burn-off holds the fan of the run, or the cooldown speed when that is higher. The cooldown speed is the "Fan cooldown" setting, a power on the fan line (15-100 %, default 25 %). From the start of the cooldown, the fan falls at 20 % of the fan line each minute down to the cooldown speed; a stop from below it goes up to it at once. While the heat-exchanger reading is at or above the overheat derate setting, the fan runs at Fan max in burn-off and cooldown, until the reading is 10 C below that setting. A cooldown at power-up (a hot heat exchanger) runs at the cooldown speed with the same rule. The purge between ignition attempts runs at Fan max. |
| FAN-11 | STM | REQ | Power change while heating: the fan and the fuel move together at 5 % of the power line each second, up and down. The fan is never below the fuel, and the fuel never goes above the power that the measured fan speed carries (2 % margin). A cap cuts the fuel at once: the board-hot cap (FAN-4), the input budget (PWR-1) and the faults. The fuel trim of a hot heat exchanger (OVH-15) is not a cut. The flame-out allowance (OVH-11) starts again at each fuel decrease, so it runs from the end of a ramp down. |
| FAN-12 | STM | REQ | Board fan trim: the safety MCU applies the Fan trim setting the board sends with each poll (-30..+30 %) to every fan speed of a burn (ignition, warm-up, running; the burn-off holds that speed): the speed the power gives, times (100 + trim) %. Fan min and max do not hold it: it stops only at this fan's speed at 10 V ("Fan speed at 10 V", the drive's top) and at the glow's least fan speed (GLW-14). Fan only, self-test, preheat and cooldown take no trim. FAN-11 reads the measured fan speed back on the untrimmed fan line, so the trim changes the air for each power and never holds the fuel back. The trim is 0 until the first poll after a reset; while the link is silent the last trim holds until the dead-man stops the run (2 s). |
| FAN-13 | STM | REQ | Fan and pump curve while it runs: the Pump min, Pump max, Fan min and Fan max settings (0x01, 0x02, 0x10, 0x11) also apply while the heater runs (after warm-up), runs fan only or primes; every other heater setting, and any apply that holds one, applies only while it is off. None applies while it starts (through warm-up) or stops (burn-off, cooldown). While it runs, the fan speed and the pump rate move to the new curve at the FAN-11 rate of each line, the fan first when they go up and the fuel first when they go down; in fan only the new speed applies at once. The checks between the settings stay (a minimum not above its maximum, the fan minimum above the glow airflow minimum, PMP-4). |

## 7. Pump and interlock (safety MCU)

| ID | On | Kind | Requirement |
|---|---|---|---|
| PMP-1 | STM | REQ | HEARTBEAT on PA8, TIM1_CH1 (25 kHz; 20-40 kHz guaranteed) must stop when the safety loop stops. It must not be a free-running timer output. TIM1 also carries FAN_PWM (CH2, CFG-13), thus its counter runs freely at 25 kHz and only CH1 is gated. Do not use one-pulse mode: it stops the full counter, and the fan with it. Procedure: set the repetition counter of TIM1 to 25 (one update each 1 ms). A DMA channel on the update request writes CCR1 from a buffer of 26 entries: 25 x half period, then 0. The safety loop starts that DMA again for each burst. Thus the hardware ends the burst, also with interrupts off, and the burst uses no interrupt. The safety loop starts each burst only after it (1) did all its checks, (2) read all ADC channels again, and (3) confirmed that the main loop and the link task each set their alive flag after the last pass. One loop pass each 10 ms maximum. A burst is 25 ms maximum. HB_OK goes low about 3 ms after the last edge and opens the high sides of the plug and of the pump. |
| PMP-2 | STM | REQ | Start the heartbeat 20 ms or more (HS_ARM_WAIT_MS) before the first stroke. Make sure that PUMP_HS_FLT_N is high before the strokes start. |
| PMP-3 | STM | REQ | PUMP_CMD: PB9, TIM17_CH1, PWM at about 20 kHz. Default mode: duty = 12 V / VIN_SENSE for each stroke of about 38 ms. Possible extension: pull-in current, pull-in time and hold current as settings, controlled on PUMP_ISENSE. |
| PMP-4 | STM | REQ | Pulse rate limit 6.0 Hz continuous. Priming: up to 10 Hz. Rate and pulse length are firmware parameters. |
| PMP-5 | STM | NOTE | The supply filter is calculated for a stroke duty of 0.38 maximum (priming: 10 Hz x 38 ms strokes). |
| PMP-6 | STM | REQ | Coil current 2.0 A maximum (HARNESS_PUMP_MAX_A; J_HARNESS is a 3 A JST XH), except pull-in pulses of 50 ms maximum (PUMP_PULLIN_MAX_MS). |
| PMP-7 | STM | REQ | During a stroke (from the first PWM pulse to PUMP_DECAY_WAIT_MS after the last): if PUMP_ISENSE is more than about 3.3 A (or saturated) for more than 50 us, set PUMP_CMD low AND stop HEARTBEAT, and latch a fault (ADC analog watchdog, armed for the full stroke). A low PUMP_CMD during a stroke is not a fault condition. The firmware uses the ADC analog watchdogs AWD1 and AWD2 on IN6 in the continuous scan (one conversion each 2 us, one scan each 20 us). Two conversions in sequence above the threshold (1842 counts at 3.3 V) cut the pump in the ADC interrupt. Latency and gain are UNVERIFIED. |
| PMP-8 | STM | REQ | Between strokes: the coil current must decrease below 0.1 A (ISENSE_UNEXPECTED_A) within PUMP_DECAY_WAIT_MS = 30 ms after the last pulse. From then to the next stroke, PUMP_ISENSE above 0.1 A on two sequential samples means that the low side conducts: stop HEARTBEAT, set PUMP_CMD low and latch. A current above 0.1 A at the time limit is the same fault (no extension). Check each gap. |
| PMP-9 | STM | REQ | PUMP_HS_FLT_N low means that the TPS48111 latched an over-current or a short (low is a fault; read with the internal pull-up, CFG-11): stop. One re-arm (heartbeat stop and start) maximum for each burn, then lock out. |
| PMP-10 | STM | REQ | Normal stop: set PUMP_CMD low first, wait PUMP_DECAY_WAIT_MS (30 ms), then stop the heartbeat. |
| PMP-11 | STM | REQ | Self-test 1, before the first start: latch armed, HEARTBEAT static HIGH for 10 ms or more, then a PUMP_CMD pulse of 300-500 us: PUMP_ISENSE must stay below 0.1 A. Do the test again with HEARTBEAT static LOW. A self-test longer than 2 s fails; the sequencer waits that long plus one safety loop pass (10 ms). |
| PMP-12 | STM | REQ | Self-test 2: heartbeat on, latch NOT re-armed (OVERHEAT_N low): a PUMP_CMD pulse must show no current. |
| PMP-13 | STM | REQ | Self-test 3: heartbeat on, latch armed: PUMP_HS_FLT_N high, then a PUMP_CMD pulse of 300-500 us must show an increase of current to 0.2 A or more, at any supply from 9 V. If a self-test fails: no start. |
| PMP-14 | STM | REQ | Read-back of the high side: PUMP_VSENSE (PA4) = the + wire of the pump / 19. Before each start, with the heartbeat stopped for 50 ms, PUMP_VSENSE must be below 80 % of VIN_SENSE. If not, the high side of the pump is shorted: no start. With the heartbeat on and no overheat, it must read VIN_SENSE within 10 %. Diode leakage sets the off level (to be measured on prototypes). |
| PMP-15 | STM | REQ | Open coil: a full stroke whose peak current stays below 300 mA (no increase of current) is a low stroke. Two low strokes in a row (the count of PMP-8) are a fault. A full stroke at 300 mA or more starts the count again; a stroke cut short (PMP-10) counts neither way. Count each low stroke since the MCU's power-up, and keep the lowest PUMP_VSENSE reading (PMP-14) of the last one: both go to the ESP32 with the pump fault. Near VIN, the coil or its wiring is open; near 0, the high side was off. |
| PMP-16 | STM | FACT | The TPS48111 latch clears only when INP changes (the firmware stops and starts the heartbeat again) or VIN goes off and on. The high side is valid 10.2 ms maximum after VIN. It needs VIN above 5.4-5.8 V. |
| PMP-17 | STM | FACT | Scale: PUMP_ISENSE (TPS48111 IMON) 0.45 V/A, zero error 13 mA maximum, 33 us filter. |
| PMP-18 | STM | FACT | The heartbeat detector ignores a static level and a signal at 300 Hz or less. Its output goes low 3.5 ms maximum after the heartbeat stops. |
| PMP-19 | STM | REQ | Ignition fuel: from the first stroke, the pump and the fan follow the power line (Pump min to max, Fan min to max) from 0 % up at 20 % each minute, a fixed rate, to the "Ignition power" setting (1-50 %, default 25 %), whatever power is asked. A higher asked power applies only after the flame is seen: the warm-up goes from where the ramp is to the asked power, up or down. |
| PMP-20 | STM | REQ | Board fuel trim: the safety MCU applies the fuel trim the board sends with each poll (the Fuel trim setting plus the altitude trim, held to -30..+30 %) to every pump rate of a heat run (ignition, warm-up, running): the rate the power gives, times (100 + trim) %. Pump min and max do not hold it: only the pump's 6 Hz limit (PMP-4) does, and the fuel trim reported is the one the pump gets. The overheat trim (OVH-15) then takes its share off that result. Priming and the fan take no trim. FAN-11 compares fuel and air on the power line before the trims, so a positive trim gives more fuel for the same fan. The trim is 0 until the first poll after a reset; while the link is silent the last trim holds until the dead-man stops the run (2 s). |

## 8. Overheat latch and heat-exchanger NTC (safety MCU, ESP32)

| ID | On | Kind | Requirement |
|---|---|---|---|
| OVH-1 | STM | REQ | OVERHEAT_N (read on PC14 = OVERHEAT_N_MCU through 10 k) reads low after each power-up. The pump cannot run until the firmware re-arms the latch. |
| OVH-2 | STM | REQ | Re-arm only when NTC_ADC is plausible and below the "Overheat derate" setting (0x50, at most 250 C, 20 K under the nominal 270 C trip of OVH-8), 500 ms or more after power-up (latch_rearm_ms worst case 261 ms), with one LATCH_RESET (PB6) low-high-low pulse. Then make sure that OVERHEAT_N is high. An open reading before the mean of OVH-14 has refreshed (500 ms + 1024 ms after power-up) is not yet a failure: wait, with the latch tripped. After that, an open reading fails the self-test. |
| OVH-3 | STM | REQ | OVERHEAT_N high immediately after a reset (before the firmware re-armed it) means "armed by a brown-out". After an exit from the ROM bootloader, it can mean that the PB6 pull-up of the bootloader re-armed it. Thus OVERHEAT_N high after a reset is not verified until NTC_ADC is checked again. |
| OVH-4 | STM | REQ | OVERHEAT_N low during a burn is a hardware overheat trip: stop the fuel and keep the fan on for the cooldown. |
| OVH-5 | STM | REQ | PC14 stays an input: configure it and lock it (GPIO LCKR). |
| OVH-6 | STM | REQ | Open NTC: on the filtered reading (OVH-14), a value colder than -30 C, or colder than the table's coldest point, is open: do not start, or stop. At a start from off, a heat-exchanger reading below 0 C and more than 20 K below the board thermistor (TS-2) is a sensor fault too: do not start (below 0 C only, because after a run the board can stay warmer than the cooled exchanger). An open sensor reads -30 C or colder, so this test finds it above an ambient of about -10 C. Colder, neither test can tell an open sensor from a cold one: OVH-7 and OVH-11 stay the cover. |
| OVH-7 | STM | REQ | During a start, if the heat-exchanger reading does not increase within the expected time after ignition, it is a sensor fault. An open sensor reads cold always, and the latch cannot trip. The rise: one third of the flame rise (5 C with the default and lowest flame rise of 15 C: the "Flame rise" setting, 0x25, is 15-50 C) above the reading when the fuel starts, held for 5 s on the filtered reading (OVH-14), within the ignition time (90 s by default). The flame rise that ends the ignition also counts only when held for 5 s: noise near the cold end of the scale (more than 1 K a count) must not pass as a rise. If no attempt of the start rises that much, the last attempt ends with a sensor fault (no temperature rise), not a start failure. A first attempt with no rise gets its second attempt, because a dry attempt (air in the fuel line) also shows no rise. A flame always passes: it must rise three times as much in the same time. PROVISIONAL. |
| OVH-8 | STM | REQ | The firmware overheat limit is a setting below the hardware trip (nominal trip 270 C; the highest value seen at full power is 240 C). |
| OVH-9 | STM | FACT | NTC curve ASSUMED: 50 kOhm at 25 C, B = 3950 K. NTC_ADC is ratiometric to VDDA (470 Ohm top resistor). The resolution is best at 100-300 C and coarse when cold. The ADC's sampling current through R_NTC_ADC (10 k) and its offset move the reading: counts = 0.9907 x the divider's counts + 13.3, fitted on the first rev A2 board (PROVISIONAL). The firmware's table includes this, so 25 C reads true within 4 K. The trip point must be confirmed on the bench. |
| OVH-10 | STM | FACT | A shorted NTC, or an NTC wire shorted to the chassis, trips the latch. An NTC wire shorted to VIN is not shown to be safe. |
| OVH-11 | STM | REQ | Flame-out: if the heat exchanger is 40 C below the peak of the run, stop the run (fault 8, reason 4). For 10 minutes after a fuel decrease, the peak follows the heat exchanger down at 10 C each minute maximum, because less fuel cools it. Thus a power decrease is not a flame-out, but a flame that goes out cools much faster and still stops the run. The 10 minutes and the 10 C each minute are PROVISIONAL until measured on the board. |
| OVH-12 | ESP | REQ | Fading flame: while the heater heats, with the pump and the fan steady for 10 minutes (no pump decrease of more than 0.15 Hz, no fan increase of more than 10 %), a heat exchanger 15 C below its highest value of the last 5 minutes gives the burn alert. At 25 C below the value where the fall started, with the fuel still steady, the board stops the run and turns off the automatic starts. Each limit needs two readings in sequence past it. The values are PROVISIONAL until checked over more runs. |
| OVH-13 | ESP | REQ | Automatic starts back on: while they are off after a problem, a run started by a person (a phone over any link, Home Assistant, the HTTP API, the heater's own controls, a wired input; not a timer, frost protection or a scheduled start) that heats for 5 minutes without a break turns them on again. The board logs that as re-armed, with the run's source, and clears the alert. A later fading flame or flame-out turns them off again. |
| OVH-14 | STM | REQ | The heat-exchanger reading is the mean of the last 1024 scans of NTC_ADC (one each millisecond, about 1 s, as 32 means of 32 scans), at 1/32 count, not one sample. Ripple on VDDA (the ADC's reference) moves one sample by up to 16 counts near full scale; the mean cuts that below one count. Near -20 C one count is 3-10 K and the open-sensor limit (OVH-6) is 1 count away. |
| OVH-15 | STM | REQ | Fuel trim of a hot heat exchanger: at or below the "Overheat derate" setting (0x50) no trim. Above it, the pump rate is cut back on a straight line, from 0 at the derate setting to the "Overheat fuel trim" setting (0x53, 5-50 %, default 30 %) at the "Overheat stop" setting (0x51), where the run stops (OVH-8). The trim is a share of the fuel-trimmed pump rate (PMP-20), never below the pump's minimum or that rate, whichever is lower; the trim reported is the share taken off. It follows the temperature, so it is a slope, never a cut. Fuel only: the fan keeps the speed of the asked power, and the running power reported is that power, before the trim. The derate setting is always below the stop setting (a parameter set that breaks this is refused). |
| OVH-16 | STM | REQ | Hot heater: the heat exchanger at or above the "Cooldown to" setting (0x41) counts as hot. A hot heater cools down first after a reset or a cleared fault, refuses a heat start (not off) and refuses a safety firmware update (not off). The board's automatic update of the safety firmware asks and takes that answer: "not off" is not a try. A retry asked from the app is refused at once while the heat exchanger is at or above "Cooldown to" as the board last read it. |

## 9. Board thermistor BOARD_NTC (safety MCU)

| ID | On | Kind | Requirement |
|---|---|---|---|
| TS-1 | STM | REQ | BOARD_NTC (PB2, RT_BOARD in the intake air) is the intake temperature and the only temperature of the board. A reading outside -40 to 125 C is a sensor fault (fault 12, intake air sensor): no start of any kind (heat, fan only or priming), and no glow. During a run, the run stops as for an open heat-exchanger sensor (OVH-6): a burn goes through its burn-off and cooldown, and these continue. Above 85 C: no glow, and decrease the fan duty (GLW-15, FAN-4). |
| TS-2 | STM | FACT | Divider: 10 k to V3V3, NCP18XH103F03RB (10 k NTC) to GND. |
| TS-3 | STM | FACT | There is no temperature reading of the glow or fan switch stages, in hardware or firmware. The current rules (GLW-4, GLW-5, FAN-3) and the hardware cuts protect them. |

## 10. CO sensor (the safety MCU reads and heats; the ESP32 gives the alerts)

`common/co/co_alarm.c` implements CO-1 and CO-3 to CO-8. The ESP32 side (alerts, refused starts, a
second-level stop) is in `esp32/components/flamekeeper/automation.cpp`. The link carries the state.

| ID | On | Kind | Requirement |
|---|---|---|---|
| CO-1 | both | REQ | CO_FITTED is the ONLY setting that tells if the CO sensor is installed. The firmware keeps it as heater parameter 0x52 "CO sensor fitted", default 1 (fitted). It is a factory value: read-only over the link, kept by a parameter reset, and written only by the bring-up console. It changes only while the heater is off, and a change to "not fitted" is refused while the CO alarm is on. |
| CO-2 | both | REQ | With CO_FITTED = true, a reading outside the plausible band is a CO sensor FAULT: an alert in the app and in Home Assistant ("the heater runs without CO protection"), and an external buzzer if installed. It does not stop the heater and does not refuse a start; only the CO alarm stops the heater. It is never "not installed". A check at start can only WARN of a difference. It never disables the alarm. |
| CO-3 | STM | REQ | Plausibility: CO_ADC / V3V3 below CO_OPEN_FRAC_MAX = 0.5 % is a CO sensor FAULT (open sensor or sensor heater, sensor heater off, or CO_HEAT_EN stays low). A reading at the rail reads as very high CO (the alarm). The firmware latches a sensor fault after 5 s below 21 counts, and only from 10 minutes after power-up (the learning time of CO-7). Before that, such a reading shows "warming up". |
| CO-4 | STM | NOTE | Heater check: turn off the sensor heater for some seconds one time after power-up. The reading of a serviceable sensor decreases clearly. A broken sensor heater shows no change. The firmware does the check 10 minutes after power-up (the learning time of CO-7), turns the heater off for 5 s, and the reading must decrease by 30 % (ASSUMED). A failed check is a sensor fault (CO-2). |
| CO-5 | STM | NOTE | Heat the sensor while the board is on. Ignore the readings of the first minutes after power-up (ASSUMED: 3 minutes). |
| CO-6 | STM | NOTE | Alarm on a high threshold, with a time filter. The sensor also reacts to solvents, alcohol and humidity. An unwanted shutdown is acceptable. The firmware gives the alarm at Rs / R0 <= 0.03 for 60 s or <= 0.01 for 10 s (levels ASSUMED). Each time is a credit: each reading at or over the level adds its time, each reading under it takes its time back, never below 0, so a reading that jumps around a level does not restart the count. The alarm latches. FAULT_RESET clears it only after 60 s of clean air. |
| CO-7 | STM | NOTE | Learn R0 in clean air (the part spread is 15:1) and give the alarm on Rs / R0 (about 0.03 at 300 ppm, 0.01 at 1000 ppm). A sensor installed by hand gets a 24 h sensor-heater burn-in before the firmware learns R0 (ASSUMED). The firmware uses the highest reading as R0, ages it by 1/64 each 10 minutes and keeps it in flash. Learning takes 10 minutes. |
| CO-8 | STM | REQ | Below -30 C, the alarm is not reliable (sensor rating -30 to 85 C). The app shows the state "too cold" as a warning, and the alarm still operates: a high reading stops the heater and latches. |
| CO-9 | STM | FACT | CO_ADC is a divider from V3V3 (Rs over R_CO_LOAD, 47 k), read on PA11, IN15, ratiometric. CO_HEAT_EN (PC6) switches the sensor heater from V5 (on USB power, about 22 mA if on). |
| CO-10 | STM | REQ | Each CO reading (one each second) is the mean of the CO_ADC scans of that second. The alarm thresholds and hold times act on these readings. The ppm shown on the link is the mean of the last 30 readings; the alarm does not use it. |

## 11. ESP32 peripherals: AUX, thermostat, panel, external buzzer, barometer

| ID | On | Kind | Requirement |
|---|---|---|---|
| AUX-1 | ESP | NOTE | AUXn_OUT high pulls the line to GND (open drain, relay coil energized). |
| AUX-2 | ESP | REQ | Into inductive loads (relay coils, contactors), the AUX outputs are ON or OFF only, with AUX_MIN_OFF_INTERVAL_S = 2 s or more between two turn-offs of the same line. PWM only into resistive loads. |
| AUX-3 | ESP | REQ | Drive AUXn_OUT only when the wire is an output. |
| AUX-4 | ESP | FACT | An AUX input (AUXn_SENSE, ADC1) reads only a SOURCED voltage, 0-30 V (+30 V gives 2.75 V maximum at the pin). It cannot read a contact to GND. |
| AUX-5 | ESP | NOTE | AUX2 as a thermostat input: keep AUX2_OUT low (switch off) and read AUX2_CONTACT (low = contact closed = heat demand) with a debounce. The firmware controls the minimum run and off times and the cooldown. |
| AUX-6 | ESP | REQ | Configure IO22 (AUX2_CONTACT) as a digital input with BOTH internal pull resistors off before you read it. Ignore AUX2_CONTACT until then: with the reset pull-up, a closed contact reads 1.1-1.9 V, which is not a valid level. |
| AUX-7 | ESP | REQ | AUX2_SENSE is on IO6 (ADC1_CH6). AUX1_SENSE is on IO0 (ADC1_CH0, no pull at reset). IO6 has a pull-up at reset (about 45 k), which holds AUX2_SENSE at about 1.2-1.3 V through the divider. Disable the pull of IO6 before you read the ADC, and ignore AUX2_SENSE until then. |
| AUX-8 | ESP | NOTE | On an output, the read-back verifies the load: switch on, AUX2_CONTACT low. Switch off, with a load to VIN, high. With no load on the wire, AUX2_SENSE reads about 0.25 V, not 0. |
| AUX-9 | ESP | NOTE | Use the average or the median of some ADC samples of AUX1_SENSE and AUX2_SENSE: their traces are adjacent to digital lines. |
| PNL-1 | ESP | NOTE | The panel UART TX must be INVERTED (open-drain N-FET driver: pin high = line low). |
| PNL-2 | ESP | FACT | Panel bus: one wire, half duplex, 25000 baud, 5 V logic. TX on IO3, RX on IO2 through a divider. PANEL_PWR_EN (IO5) switches the 5 V of the panel. The bus also carries 1-Wire devices. |
| PNL-3 | ESP | REQ | The panel pins carry the stock panel OR a custom remote: one device on the bus at a time. |
| BUZ-1 | ESP | REQ | The board has no buzzer. An external self-driven 12 V or 12-24 V buzzer goes on an AUX output (+ to the fused supply, - to AUX1 or AUX2), 0.1 A maximum. Drive it on and off only, with beeps of 50 ms or more. No kHz tone PWM. The 2 s between turn-offs of AUX-2 is for coils: a buzzer keeps almost no energy, thus short beeps are permitted. A transducer without its own oscillator is NOT supported. |
| BUZ-2 | ESP | NOTE | The AUX sense divider shows that the buzzer is connected (the wire is near the supply voltage when off). |
| BAR-1 | ESP | NOTE | The barometer is a Tokmas "BMP388(TOKMAS)", NOT a Bosch part. It has DPS310-type registers (ID 0x0D reads 0x11), I2C address 0x76. The ESPHome bmp581 and bmp3xx components do not apply. |
| BAR-2 | ESP | NOTE | Altitude trim needs (ASSUMED): 10 m resolution, 50 m absolute accuracy, down to 500 hPa. |
| RF-1 | ESP | FACT | The board has no 433 MHz receiver and no RF_DATA line. The firmware has no 433 MHz code. |

## 12. Pin maps and signals between the processors

STM32G030K8T6 (LQFP32):

| ID | Signal | STM32 pin | Use |
|---|---|---|---|
| PIN-S1 | GLOW_EN | PB0 | Output, 100 k pull-down on the line: INP of the glow high side |
| PIN-S2 | GLOW_PWM | PB4 | TIM3_CH1, 200 Hz: the glow low side (through a coupling capacitor) |
| PIN-S3 | FAN_PWM | PB3 | TIM1_CH2, 25 kHz: the fan low side (through a coupling capacitor) |
| PIN-S4 | (not used) | PA15, PB5, PA12 (pad 23) | |
| PIN-S5 | PUMP_CMD | PB9 | TIM17_CH1 PWM, 100 k pull-down |
| PIN-S6 | CO_HEAT_EN | PC6 | On or off only |
| PIN-S7 | HEARTBEAT | PA8 | TIM1_CH1, controlled by the safety loop (PMP-1) |
| PIN-S8 | OVERHEAT_N_MCU | PC14 | Input only, through 10 k |
| PIN-S9 | LATCH_RESET | PB6 | Output, a rising edge re-arms; I2C1 SCL in the bootloader |
| PIN-S10 | PUMP_HS_FLT_N | PC15 | Input only, internal pull-up, LOW = fault latched in the pump high side |
| PIN-S10a | PWR_FLT_N | PA7 | Input, internal pull-up, LOW = fault latched in the glow high side |
| PIN-S11 | GLOW_VSENSE / GLOW_ISENSE | PA0 / PA1 | ADC IN0 / IN1 |
| PIN-S12 | PUMP_VSENSE / FAN_ISENSE | PA4 / PA5 | ADC IN4 / IN5 |
| PIN-S13 | PUMP_ISENSE | PA6 | ADC IN6 |
| PIN-S15 | NTC_ADC | PB1 | ADC IN9 |
| PIN-S16 | BOARD_NTC | PB2 | ADC IN10 |
| PIN-S17 | VIN_SENSE | PB7 | ADC IN11; I2C1 SDA in the bootloader (the reading is incorrect only in the bootloader) |
| PIN-S18 | CO_ADC | PA11 (pad 22) | ADC IN15; PA11_RMP = 0 |
| PIN-S19 | HALL | PB8 | TIM16_CH1 input capture |
| PIN-S20 | LINK_TX / LINK_RX | PA2 / PA3 | USART2, also the port of the ROM bootloader |
| PIN-S21 | STM_NRST / STM_BOOT (= SWCLK) / SWDIO | NRST / PA14 / PA13 | Reset, BOOT0, SWD |

ESP32-C6-MINI-1-H8 (8 MB flash):

| ID | Signal | ESP32 pin | Use |
|---|---|---|---|
| PIN-E1 | LINK_RX / LINK_TX | IO19 (TX) / IO20 (RX) | UART1 to the STM32 |
| PIN-E2 | STM_NRST / STM_BOOT | IO23 / IO14 | Open-drain reset; bootloader selection |
| PIN-E3 | I2C_SCL / I2C_SDA | IO15 / IO18 | Barometer (IO15 is a strapping pin, 4.7 k pull-up) |
| PIN-E4 | AUX1_SENSE / AUX2_SENSE | IO0 / IO6 | ADC1_CH0 / CH6. IO6 has a pull-up at reset: turn it off before you read (AUX-7) |
| PIN-E5 | AUX1_OUT / AUX2_OUT | IO7 / IO1 | Outputs, no pull at reset |
| PIN-E6 | PANEL_PWR_EN | IO5 | Strapping pin, 100 k pull-down |
| PIN-E7 | PANEL_DATA_TX / PANEL_DATA_RX | IO3 / IO2 | Panel UART (TX inverted). IO2 is an input, no pull, not a strapping pin |
| PIN-E8 | (not used) | | No RF_DATA line (RF-1) |
| PIN-E9 | ESP_TX / ESP_RX | TXD0 / RXD0 | UART0 to J_DEBUG (ROM log, download) |
| PIN-E10 | USB_DN / USB_DP | IO12 / IO13 | Native USB Serial/JTAG |
| PIN-E11 | AUX2_CONTACT | IO22 | Thermostat read-back, pull resistors off (AUX-6) |
| PIN-E12 | (strapping) | IO8, IO9 | IO8 has only a pull-up. IO9 is the BOOT switch |
| PIN-E13 | (not used) | IO4, IO21 | IO4 (MTMS strapping pin) is not connected. IO21 has a pull-up at reset. There is no reset button |

| ID | On | Kind | Requirement |
|---|---|---|---|
| PIN-1 | both | FACT | No power-stage output (GLOW_EN, GLOW_PWM, FAN_PWM, PUMP_CMD, HEARTBEAT, CO_HEAT_EN) is on a pin that the ROM bootloader uses. |
| PIN-2 | ESP | FACT | Pins with a 45 k pull-up at reset: IO6, IO9, TXD0, RXD0, IO18 to IO23. The pins that drive actuators have no pull at reset (IO1, IO3, IO5, IO7, IO14). |
| PIN-3 | ESP | FACT | The strapping pins IO4, IO5, IO8, IO9 and IO15 are at the safe boot level when idle (IO4 is not connected). The ROM boot log drives TXD0. |
| PIN-4 | STM | FACT | A blank, erased or bootloader-mode G030 cannot turn on an output or defeat the interlock. The only side effect is a possible re-arm of the latch (OVH-3). |
