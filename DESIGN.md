# Design

## Two processors

| | ESP32-C6 (this firmware) | STM32G030 safety MCU |
|---|---|---|
| Start and stop sequences, fault checks, glow plug, pump and fan outputs | asks | owns |
| Heater parameters (ignition, glow, pump and fan limits, cooldown) | shows and forwards them | owns, keeps in flash |
| Thermostat | owns: sends power and starts or stops | follows |
| Altitude fuel trim | owns: adds it to the fuel trim | applies it |
| Room temperature, barometer, apps, Home Assistant | owns | |
| CO alarm | alerts and refuses starts on an alarm | reads and judges the sensor, stops the heater on an alarm |

The safety MCU is the only way to the heater. A hardware heartbeat from its safety loop enables
the glow plug and pump outputs, so a hung MCU switches them off whatever the ESP32 does.

## ESP32 firmware

```
apps (Bluetooth, Wi-Fi, relay)    Home Assistant entities    board inputs
              \                           |                       /
               +---------------  Controller  ---------------------+
                                     |
                                heater.h (Heater)
                                     |
                         link_client  ->  safety MCU (UART)
```

- **Every request goes through the controller** (`controller.*`), whatever its source. Same
  checks, same refusals, same log line. It also runs the thermostat, the altitude trim, the room
  temperature sources and the Home Assistant failsafe.
- **`heater.h` is the only face of the heater.** Nothing above it knows which backend is in use.
  `safety_link` is the board's backend: `link_client.*` speaks the link protocol on UART1. Another
  heater can be supported with another `Heater` implementation, or with an emulator that answers
  the link client in memory.
- **The app protocol** (`ble_protocol.*`) is one encoder and command handler for both transports:
  `flamekeeper_ble` (Bluetooth GATT on Bluedroid) and `flamekeeper_net` (the HTTP server, the
  encrypted WebSocket and the relay connection). Sign-in and frame encryption are in
  `wifi_session.*` and `crypto.*`, on mbedTLS.
- **Board services** (`board_services.*`): the PIN, Wi-Fi setup, Home Assistant on demand, firmware
  updates (`board_update.*`) and the factory reset, with everything they keep in NVS.
- **Automation** (`automation.*`): frost protection, timers, fuel meters and tank, alerts,
  maintenance and the event log. A refused or failed automatic start disarms frost protection and
  timers until the user re-arms them; they never retry by themselves. A fading flame (the heat
  exchanger cooling 10 C in 5 minutes while the pump and the fan are steady: a blocked exhaust,
  fuel running out) raises the burn alert before it becomes a fault; 25 C down, the board stops
  the run and disarms them too.
- **Bluetooth thermometers**: `flamekeeper_thermo` listens to ESPHome's BLE tracker, and
  `ble_thermo.*` decodes the adverts.

The core in `components/flamekeeper/` is plain C++ with no ESPHome or hardware dependency, so it is
host-tested in `tests/run.sh`. The ESPHome glue is the hub (`flamekeeper.*`) and the entity
platforms.

**Rules the code keeps:**

- A start needs an explicit request. Nothing resumes heating after a restart of either processor.
- A dropped Bluetooth or Wi-Fi connection changes nothing on the heater.
- Only runs started from Home Assistant stop when Home Assistant is unreachable (15 minutes).
- The ESP32 never drives the safety MCU's reset and boot pins except to update it, and only after
  the MCU agrees (heater off and cold), or to finish its own update that the MCU agreed to.

## Link to the safety MCU

UART at 115200 8N1, point to point. The ESP32 asks, the MCU answers: one request, one reply. The
codec is `common/link/`, shared by both sides.

```
ESP32 -> MCU:  7A  len  seq  op  payload...          crc_hi crc_lo
MCU -> ESP32:  7B  len  seq  op  result  payload...  crc_hi crc_lo
```

`len` counts every byte before the CRC; a frame is at most 64 bytes. The CRC is CRC16-Modbus,
high byte first. `seq` (1-255) is echoed in the reply, and result codes are the app protocol's.

| Op | Request | Reply |
|---|---|---|
| `01` HELLO | the ESP32's link version | Info: version, MCU kind, firmware version, capabilities, parameter count, reset reason, start-up check results, the power-up test's failed checks and the peak current of its last test pulse |
| `02` POLL | the desired state: start number, mode, power, fuel and fan trims, flags (a board firmware update holds starts) | Status: heater state, fault, flags, start number acted on, measurements, the fault log's newest entry number |
| `03` DETAIL | | slower measurements: stage temperatures, glow and fan voltage and current, pump current, CO, the Hall edge count, the pump fault and the last stroke's peak and decay currents, the fan's target speed, the count of strokes with no current rise and the pump's + wire in the last of them |
| `20`-`26` | parameters: describe, get, set, apply, discard, defaults, help | |
| `30` FAULT_RESET | | clears a latched fault once its cause is gone |
| `31` GLOW_NEW_PLUG | | a new glow plug is fitted: its recorded type goes (Status flag bit 6 reports a start that ran with a plug-type warning) |
| `32` FAULT_LOG | the first entry wanted, counted back from the newest (0) | the log's entry count, then up to 4 entries of 14 bytes, newest first |
| `33` FAULT_LOG_CLEAR | `C` `L` | empties the fault log |
| `34` SNAPSHOT | 0 the newest latched fault, 1 the newest failed self-test | the inputs of that moment, 54 bytes (PROTOCOL.md, Snapshots, part 2); `12` while there is none. RAM only (LNK-13) |
| `35` CHECKUP | | the last check up since the MCU reset (CHK-5): its step, the step it ended in, the fault that ended it, the plug check, the stroke count, the self-test's failed checks, the fan holds (speed asked, mean measured), the fan current at Fan max, the plug resistance, voltage and current, the stroke's peak and the PMP-15 line, the lowest supply, the heat exchanger and the board at its start; 36 bytes. POLL mode 4 starts it |
| `36` LATCH_TEST | none to read it, `L` `T` to start it | the last latch test since the MCU reset (OVH-18): the step, the step it runs or ended in, the power-up test's latch step (not run, ran, skipped; OVH-19), the failed checks, the pump current and + wire with the latch armed, the + wire with the heartbeat stopped, and both with the latch tripped; 16 bytes. A refused start has no record |
| `40` UPDATE_PREPARE | | agrees to an update; refuses starts until reset |

**Timing.** The ESP32 polls every 100 ms; the MCU replies within 20 ms. Three missed replies and the
ESP32 reports "no reply from the heater".

**Start number.** Every POLL repeats the whole desired state, so a lost frame costs nothing. The
ESP32 increments a start number for each new start a user or the thermostat asks for. The MCU
starts only on a number it has not acted on, while it is off. A repeated poll never starts the
heater twice, a heater that stopped by itself stays off, and after an MCU reset the first number it
sees counts as already acted on. The MCU reports a run from the reply that acts on its number, so
the ESP32 takes "off" with its own number acknowledged as the end of the run it asked for (a
refusal, a run that ended, or an MCU reset that took the number without a start).

**Dead-man.** If the MCU accepts no POLL for 2 s while the heater runs, it burns off and cools down
on its own, then stays off until a new start number arrives. HELLO and the other requests do not
count: an ESP32 that gets no replies sends only HELLO, so a link that is down in one direction also
ends the run. A stop asked while the MCU does not answer is answered "stored": the ESP32 sends it in
the first POLL when the MCU answers again.

**Board firmware update.** While the board receives and installs its own update, the POLL flag tells
the MCU, and the MCU refuses starts too (Status flag "refusing starts").

**Versioning.** HELLO carries the link major. Either side refuses to run with a major it does not
know.

## Burn sequence (safety MCU)

`stm32/core/burn.*` runs the heater from measurements and says what the fan, pump and glow stages
should do, one pass of the safety loop at a time:

```
off -> pre-check -> fan check -> preheat -> ignition -> warm-up -> running -> burn-off -> cooldown -> off
                                   ^            | no flame
                                   +-- purge <--+  (one retry, then a start fault, or a sensor
                                                    fault when no attempt raised the reading)
off -> fan only -> off          off -> pre-check -> priming -> off
```

- The fan must turn before anything else: the glow plug only heats with measured airflow, and a
  fan that does not reach its speed counts as a stall.
- Glow on-time is capped per attempt and per 10 minutes, so a start that would exceed the cap
  waits.
- Flame is seen as a rise of the heat exchanger temperature; a fall from the run's peak is a
  flame-out. Less fuel cools the heat exchanger by itself, so for 10 minutes after a fuel cut the
  peak follows it down at up to 10 C a minute: a power cut is not a flame-out, a flame that dies
  cools much faster and still is. Every stop after fuel has gone in burns off and cools down; a fan stall stops
  everything at once.
- A stalled fan tries again after 5 s: a run that had fuel cools down, an earlier start or a
  fan-only run carries on. After two retries the next stall locks the fan out until a fault reset;
  the count forgets after 10 minutes of normal turning.
- A heat exchanger sensor that does not see the chamber reads as no flame. Thus each ignition
  attempt must raise the reading by a third of the flame rise. When no attempt of the start does,
  the start ends with a sensor fault, not a start failure (OVH-7). Each rise counts only when it
  holds 5 s: near the cold end of the scale one count is more than 1 K.
- An open heat exchanger sensor reads -30 C or colder (OVH-6). At a start from off, a reading
  below 0 C and 20 K below the board thermistor is an open sensor too: on the first board the open input
  averaged one count from the table's -30 C point.
- Overheat (firmware limit or the hardware latch), CO, an open sensor or the supply out of range
  end the run with a fault. The latch and CO faults need a fault reset once their cause is gone.
- The board thermistor out of range (no reading) refuses every start and stops a run, as an open
  heat exchanger sensor does; a burn still burns off and cools down (TS-1).
- After a reset with a hot heat exchanger, it cools down first; nothing restarts by itself. A fault
  reset that finds it hot (after a fan lockout) cools it down too; a fan still jammed locks out
  again.
- Fuel follows air, from the ignition on: the fan and the fuel move together at 2.5 % of the power line
  each second at most, and the fuel rises only as far as the measured fan speed carries it. A fan that
  falls behind for 1 s takes the fuel down with it at once (FAN-11). Under 900 rpm for 5 s with fuel, it
  counts as a stall (FAN-14).
- A hot board (its thermistor above 85 C) holds the fan back: the allowed fan current falls with
  the temperature, and the run is capped at the highest power level whose fan current fits. Still
  too hot at the lowest level, it stops.
- The input current, glow + fan + pump + logic (each stage's average switch current, the logic's
  7.5 W over the supply), stays at or below 11 A over 10 s (`stm32/core/budget.*`): the glow's
  power is held to what the budget leaves after the others (less 0.2 A of headroom), and should
  the fan, pump and logic alone leave the fan less than its recorded current, the run is capped as
  for a hot board.

Every timing and limit is a named parameter (`burn_params`). The defaults are provisional until
they are tuned on a real heater.

`stm32/core/glow.*` turns the sequencer's glow request into pulses, once per 5 ms PWM period. The
plug is switched straight from the supply, so every pulse width is fixed before it starts, from the
current read in the last pulse scaled by the supply since:

- A 150 us probe first, and again after any gap over 50 ms.
- Per pulse: short pulses at high current (0.3 ms above 100 A, 1.5 ms above 22 A), 15 A rms, at
  most 99 % duty. Duties too low for a readable pulse become 150 us pulses at a lower rate.
- The power asked (90 W, 75 W on a low supply), reached by a gentle start from about 2.5 V.
- A heat budget for the switching transistors (I² x t, drained only while the plug is off; a heat
  start waits until half of it is free). It starts empty after an MCU reset only (a fault reset
  keeps it), with no extra fan run before the first glow (GLW-21).
- Current between pulses (the low side stuck on) or repeated high-side trips: glow off at once
  and a fault that needs a reset. No airflow, a hot board or no board reading: no glow. The
  Hall speed reads 0 when no edge comes within three of its last periods (20 ms to 300 ms), so a
  fan that stops at once stops the glow in the next pass (GLW-14).

`stm32/core/fan.*` drives the fan's low-side switch (25 kHz) from the speed the sequencer wants:

- A speed loop on the Hall reading, at most 10 V average at the motor whatever the supply. Its
  integral does not grow while the fan turns more than a quarter below its command (spinning up,
  slowed or blocked).
- The start limit: the duty rises from 0 over at least 1 s, and while the fan turns below half its
  command the motor current (the shunt's average switch current divided by the duty) is held at or
  below 6 A, so a frozen fan never reaches the fan's one-time 8 A fuse. Below 10 % duty the
  estimate is too coarse and the ramp runs on time alone.
- Faults: a stalled motor (current, no Hall edges, 1 s), current at zero duty (the switch stuck
  on), and speed with no command, or 20 % over it for 0.5 s, once the fan has had 30 s to slow
  down. A stall stops everything at once and the sequencer retries it (the stage clears the stall
  itself once the fan is asked for 0); the others stop the fuel and burn off.
- The shunt's reading has no amplifier (1 mV is 67 mA), and the ADC's own sampling current lifts it
  by some mV. `stm32/board/board.c` takes the reading at rest (no duty, not turning) as its zero,
  up to 25 mV (about 1.7 A); a larger reading at rest is current.

`stm32/core/checks.*` tests the interlocks themselves, in 1 ms steps the hardware layer carries
out (heartbeat modes, the glow enable, single short pump pulses, the latch reset line):

- After every reset: with the overheat latch still tripped, a pump pulse draws no current; the
  latch is re-armed (only with a plausible, cool sensor, 500 ms after power-up) and confirmed; a
  static heartbeat, high or low, does not pass for a running one; with everything right, a pump
  pulse does draw current. Any failure refuses starts until the next reset: the ESP32 logs the
  HELLO check bits and refuses with `2F` "the start-up self-test failed: the board needs checking".
- Before every start that may stroke the pump or heat the plug (the pre-check): with the heartbeat
  stopped, neither + side is on, and the glow enable alone does not switch the plug on; with the
  heartbeat running, the pump's high side is up without a fault, and the plug's + side reads the
  supply with no current flowing. A failure ends the start with a pump or glow fault.

The heartbeat, which enables both high sides, otherwise runs from the fan check through burn-off
and while priming.

`stm32/core/pump.*` turns the fuel rate into strokes, one millisecond at a time: 38 ms strokes at a
12 V equivalent duty whatever the supply, at most 6 Hz (10 Hz priming), the first only once the
heartbeat has run 20 ms with the high side reporting no fault. It stops the pump and the heartbeat
for the overcurrent cut, current still flowing 10 ms after a stroke or appearing between strokes,
and two full strokes in a row with no current rise (an open coil). It counts each such stroke and
keeps the pump's + wire reading of the last one for DETAIL. A high-side fault gets one heartbeat
restart per run; a second locks out. The overcurrent cut is the ADC's watchdog, armed from a stroke's first
pulse until 10 ms after its last: above 3.3 A on two scans in a row (40 us), its interrupt sets
PUMP_CMD low and stops the heartbeat itself, then the driver latches the fault.

`stm32/core/plug.*` finds the glow plug's type before a start heats it, from the resistance the
first glow probe measures. A 12 V plug on a 24 V supply starts, and the duty sets its power
(GLW-13). There is no plug-type setting. On a cold plug (no glow for 10 minutes since the last
glow or reset, heat exchanger near the board's temperature or below 40 C) it tells a 12 V plug from a 24 V one and records the type
in a small flash record. A warm start needs a recorded type and a reading that fits it: on a 24 V
supply, no start without them; on a 12 V supply, a warning. A 24 V plug on a 12 V supply heats
less: a warning. A plug outside every range never starts ("glow plug not recognized").

`stm32/core/faultlog.*` is the safety MCU's fault log, its last 32 entries, which the link reads
newest first (FAULT_LOG) and Status numbers (the newest entry's number, 1-255, 0 when empty):

- An entry when the sequencer's fault or stop reason changes to one not noted since it last had
  none: a run or a start that ended with a fault, a fault latched while off, a retried fan stall, a
  dead-man stop; and each further cause while a fault is latched (the fault shown stays the first
  until a fault reset, so the log is where a second cause shows). Each is noted once until the burn
  has no fault again.
- An entry at boot for every reset but a power-up with the heater cold: the watchdog, a software or
  pin reset, a power loss mid-run (the heat exchanger still hot). The same reason twice in a row
  makes one.
- Each holds the fault and its reason (or the reset's), the step it happened in, the uptime, and the
  heat exchanger, supply and board temperature then.
- In flash: 16-byte slots (the entry and a CRC) in the parameter page past the parameter image,
  written only with the heater off, like every saved value. A run's entries reach flash once it is
  off; an MCU reset or a power loss before that loses them (the reset's own entry still shows). A
  torn slot fails its CRC and is skipped. A parameter save erases the page and writes the 32
  entries back after the image; a full log (112 slots) does the same with the image flash holds, at
  most once an hour of uptime, so a reset loop never wears the page out. FAULT_LOG_CLEAR empties the
  log with a marker slot, not an erase.

`stm32/core/params.*` is the heater's parameter table, which the apps show through the link: the
pump and fan ranges, the start-up and shut-down timings, the glow power and the overheat limits,
each with a name, unit, range, step and help text. Changes are staged, then applied together only
with the heater off, after a check of the rules between them (no minimum above its maximum);
"apply and save" has the hardware layer write the table to flash (with a version and a CRC). At a
reset, a value out of its range takes its default and the others load; a bad CRC or version, or
values that break a rule between them, leave all the defaults. A setting the saved table does not
hold (one a newer build added) takes its default; only a missing fuel rate or fan speed (Pump min
and max, Fan min and max, the setup's figures) counts as defaults. The defaults are the 2 kW heater's
fan and pump lines, the leaner of the two sizes. In these cases HELLO reports the check bit
`LINK_CHECK_PARAMS_DEFAULT` until the next apply that saves, and the ESP32 then asks for the setup
again before a start. The glow time caps, the glow's minimum fan speed and the
pump's 6 Hz ceiling are not settings.

`stm32/board/` runs the core on the chip through a small hardware interface (`hal.h`): the ADC
counts become volts, amps and temperatures (the thermistor curves are generated tables, since the
chip has no maths library), and a 1 ms tick schedules the self-tests and pump strokes (1 ms), the
glow planner (once per 5 ms glow period) and the safety loop pass (10 ms). Only a completed pass
re-arms the heartbeat's burst and refreshes the watchdog. Saved data goes to flash only with the
heater off.

**The ADC schedule.** The one ADC scans every channel back to back, for ever, into a DMA buffer
(20 us a scan), and nothing else starts a conversion: the main loop copies the buffer each
millisecond; the glow timer picks GLOW_ISENSE 105-125 us into each pulse (settled, inside the
shortest 150 us pulse) and GLOW_ISENSE and VIN in the gap just before the next pulse, and the
planner runs on those once per period; the analog watchdogs watch every PUMP_ISENSE conversion
during strokes. A stopped ADC is restarted from its first channel, so no reading lands in another
channel's place. NTC_ADC and VIN_SENSE are the mean of the last 32 copies (OVH-14, PWR-9): ripple
on VDDA moves one sample by up to 16 counts. The current inputs stay single samples, so the fast
cuts keep their speed.

`stm32/hal/` is that interface on the STM32G030's registers (no vendor HAL, no C library), with the
start-up code, the linker script and `main`. It runs on the first rev A2 boards. Some details still
need a check on the chip, each marked UNVERIFIED in the code: among them the interrupt latencies
of the ADC.

`stm32/bringup/` is the bring-up image (`build.sh bringup`): the production start-up, board layer
and core, plus a text console on the link UART that sits between the board layer and the chip's
UART read and watchdog refresh (and watches the glow period's timed readings, the pump cut's
arming and the CO heater pin). It shows the raw and converted readings, the reset reason, the
option bytes, flash pages and the CO alarm, and runs bench actions: a fixed fan duty or speed, the
heartbeat alone, a few pump strokes, one stroke with the overcurrent cut's threshold lowered (to see
it act on a dummy load), one glow probe pulse, the CO heater held off, the pre-start self-test, runs
of the sequencer
through the link's POLL handler, and the watchdog tests. Each action is asked for explicitly and
time-limited, and reaches the stages only through the core's bench requests (compiled in only with
`SAFETY_BENCH`), which the core honours only while the burn is off and no self-test runs, through
the same stage drivers and rules as a run; a glow request is one probe pulse, cleared by the core.

`stm32/core/monitor.*` checks the MCU itself; either fault latches (fault 15, its reason in the
fault detail) and ends a run as any fault does:

- VDDA, from VREFINT every millisecond, outside 3.0-3.6 V on every reading for 10 ms (one stray
  conversion is not a fault): every enable off and the heartbeat stopped at once. After a reset a
  rail still rising only holds everything off and the power-up test waits; one not up within
  500 ms is the fault.
- Once a second, the safety loop's tick against the LSI (the watchdog's oscillator) through the
  RTC's sub-second counter: more than 20 % apart is the fault, since the glow caps and every other
  timing are counted in that tick.

`stm32/core/safety.*` joins them all to the link: the start-number rule, the dead-man, the status and
the update handshake.

## Firmware updates and signing

The C6 build verifies every update against the key in its running image's signature block
(ECDSA P-256, Secure Boot V2 format), so the first image, flashed over USB, must be signed too.
`tools/signing_key.sh` signs and verifies images; the project's release key stays off this
repository, and `keys/` holds its public half. `tools/release.sh` builds, signs and writes the
release manifest.

**The safety MCU** is updated by the ESP32 with the image its own build carries (`mcu_update.*` on
`stm32_boot.*`): by itself whenever the MCU reports another version, with the heater off and cold
(3 tries, 1 and 10 minutes apart, then alert bit 14 until the board restarts; `link_client.h`), or
at once from Home Assistant's "Update safety chip firmware". That image is `stm32/build/safety.bin`
from the same checkout (`safety_link`'s `mcu_firmware:`; the release tools build it first), and the
ESPHome build refuses one that is missing, older than its sources, has no vector table, or whose
HELLO text is not the version in `stm32/core/safety.h`. An update:

- `UPDATE_PREPARE` first: only with the heater off and cold, and the MCU then refuses starts until
  it resets. The ESP32 holds STM_BOOT high, pulses STM_NRST, and talks to the STM32's ROM
  bootloader on the same UART at 8E1 (ST AN3155). This needs the option bytes' nBOOT_SEL at 0.
- It checks the chip id (0x466) and reads the option bytes, erases only the image's pages (never
  pages 30 and 31: the saved parameters and the plug record), reads every 256-byte block back, and
  writes page 0 last, so a half-written image has no vector table and never runs. Go starts it; it
  is done when HELLO reports the new version.
- A failure before the erase restarts the old firmware. After it, the MCU waits in its bootloader
  with every output off, and the update can be run again: the ESP32 remembers it over a restart
  and takes the MCU without `UPDATE_PREPARE` once it has been silent for 5 s.
- Writing the option bytes (the watchdog in hardware, boot from the BOOT0 pin) is a separate step,
  not part of an update. The first install on a blank STM32 does it before the image (WDG-13, WDG-17).

A blank STM32 can also be programmed over SWD (`stm32/tools/program.py`: the image,
then the option bytes, then an option reload, all by register writes as RM0454 describes), and
`factory_test.py` runs the bring-up console's checks on a fixture before the production image goes
on; each board's report is named by its unique id.

## CO alarm

`common/co/` judges the MiCS-5524 metal-oxide sensor on the safety MCU, with integer maths only.
It warms the sensor up, learns its clean-air resistance, and alarms on the resistance ratio. On an
alarm the MCU stops the heater and latches the fault; an implausible reading latches a sensor fault,
an alert only (CO-2): the heater runs on without CO protection. It is not a certified CO alarm.

The safety core owns it and the board feeds it a reading a second, with the sensor's heater on from
power-up (off a few seconds once, 10 minutes after power-up, to check it). Whether a sensor is installed is the
"CO sensor installed" parameter alone, on by default and set at the factory. It is a factory value,
not a setting: the link does not list it (index and count skip the read-only entries), so no app,
Home Assistant or the HTTP API sees or changes it, and a parameter reset keeps it. The apps show
it as the CO sensor state (Telemetry byte 30, 0 not fitted). Only the bring-up console writes it
(`par 0x52 0`, apply, save, on a board built without the sensor). A
sensor fault (an open or broken sensor on a board that has one) is judged from 10 minutes after
power-up, raises alert bit 11, stops nothing, and is never read as "no sensor". Setting it to "not fitted" is refused
while the alarm is on. Below -30 C the state reads "too cold" and the alarm still acts. The learnt
clean-air resistance is kept in a small log in the plug record's flash page, so the page is rarely
erased. DETAIL carries the state and a rough ppm reading.

## Tests

- `esp32/components/flamekeeper/tests/run.sh`: the core on the host, with sanitizers, against a
  simulated heater and a simulated safety MCU, and the safety-MCU updater against a simulated STM32
  ROM bootloader (NACKs, page erase, option bytes, lost bytes, a power loss mid-write).
- `stm32/tests/run.sh`: the safety core (`stm32/core/`): the burn sequencer against a heater model
  (whole cycles, every way a run ends, the glow caps and the airflow rule), and end to end with the
  ESP32's real link client over a byte wire (dead-man, a link down in one direction, an MCU reset
  mid-run or with a start in flight).
- Stress, also in `stm32/tests/run.sh` with fixed seeds: `fuzz_link.cpp` fuzzes both ends of the
  link (the parser, the server dispatch and the safety core behind it, the link client and the
  record decoders), and `test_soak.cpp` runs the whole safety MCU for hours of simulated time per
  seed under random user actions, link loss and noise, MCU resets and injected faults, checking the
  safety rules after every call (no glow without airflow, the glow caps, fuel only with the
  heartbeat and air, no start without a new start number, latched faults, the dead-man, VDDA and
  the tick check, the input budget, ...).
  `stm32/tests/stress.sh [fuzz|soak]` runs the long versions (`SOAK_SEEDS`, `SOAK_HOURS`,
  `FUZZ_ITERS`; libFuzzer when the compiler has it), and `test_soak --shrink SEED` cuts a failing
  seed down to a regression test.
- `common/*/tests/run.sh`: the link codec and the CO alarm.
- `stm32/tools/check_named_bits.sh` (run by `stm32/tests/run.sh`): every register write in the
  driver names its bits, from ST's device header (`stm32/hal/st/`) or `stm32/hal/g030_fields.h`.
- `esp32/tools/boot_test.sh`: boots a compiled image in Espressif's QEMU and fails on a crash or a
  restart. A C6 build checks its own signature at start-up, so pass the signed app with `--app`.
  The C6's log goes to USB Serial/JTAG, which QEMU does not emulate, so a clean C6 run ends with
  exit code 2 (no crash, setup not confirmed).
