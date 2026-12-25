# App protocol

How apps talk to the board: the Flamekeeper phone apps (iOS, Android). The same records and
commands travel over two transports:

| Transport | Used by | Carries |
|---|---|---|
| Bluetooth LE, one GATT service | the phone apps near the heater, and the first setup | each record in its own characteristic |
| Wi-Fi, one WebSocket on the board | the phone apps on the same network, and through the internet relay | each record in an encrypted binary frame, behind a one-byte record type |

So there is one set of record layouts, opcodes and result codes, one command handler
(`esp32/components/flamekeeper/ble_protocol.cpp`) and one encoder; only the transport code
differs. A phone paired once over Bluetooth also gets its Wi-Fi key over that link, so it switches
between the two without the user entering anything again. The internet relay forwards the Wi-Fi
frames unchanged: they are encrypted end to end between the app and the board. The board also
serves a page of its own and an HTTP API, described in
[HTTP API and the board's page](#http-api-and-the-boards-page).

Home Assistant is the third way in, off until the user turns it on from an app. It uses ESPHome's
native API and its entities, which are thin wrappers over the same controller calls, so it can do
the same things with the same checks.

The app cannot tell which heater backend is behind the board, only what that heater can do
(capability bits) and which values it reports (unknown values have a fixed marker).

A new board has Wi-Fi and Home Assistant switched off. The user turns them on from the app over
Bluetooth; there is no access point, captive portal or Improv.

The layouts are in `esp32/components/flamekeeper/ble_protocol.h` and `.cpp`, which stay the code's
own truth, and `esp32/components/flamekeeper/tests/dump_vectors.cpp` prints their exact bytes as
JSON (records, results, a Wi-Fi sign-in and encrypted frames, the relay's keys, pushes and live
records) for a client's decoders to be tested against.

## Principles

1. **An app is one more input, not a second controller.** Every command becomes the same call a
   Home Assistant entity makes on the shared controller (`Controller::request(command, source)`),
   so it meets the same checks, is refused for the same reasons, and Home Assistant sees the
   resulting state at once. Neither transport talks to a heater backend.
2. **Nobody in radio range or on the network may run a fuel-burning heater without having been let
   in.** Everything except the Info read needs a bonded phone over an encrypted, authenticated BLE
   link (LE Legacy passkey pairing with the board's PIN, MITM protection), or an app signed in
   over Wi-Fi with a key it got from the board. A new phone needs the board's PIN, and pairing
   attempts are rate-limited. The HTTP API (and the board's page, which uses it) needs a token an
   app made, unless an app sets that none is required, and is off until an app switches it on.
3. **No transport weakens a safety behaviour.** Stop-on-restart, starts only from off and the
   priming limits all stay in the controller and the safety MCU and apply whatever the source. The
   board is always in control of its heater: there is no other controller on the line. A dropped
   BLE link or WebSocket changes nothing on the heater. The Home Assistant failsafe covers runs
   started from Home Assistant ([below](#home-assistant-failsafe)).
4. **Small, fixed binary records, little-endian.** One read or notification carries a whole
   record.

## Versioning

Info byte 0 is the protocol major (1). From firmware 1.0.0 every change is backward compatible:

- The app protocol, the HTTP API and the Home Assistant entities change only by addition: new
  opcodes, new fields at the end of a record, new settings. Nothing that a release has shipped is
  changed or removed. An app ignores the opcodes, fields and codes that it does not know.
- Apps already released accept extra bytes at the end of Info, State, Telemetry, the Result record
  and most replies: a new field goes there. These replies have an exact length check and must not
  grow: `WIFI_KEY` (49 bytes), `HA_STATUS` (1), `HA_KEY` (32), `HTTP_API_STATUS` (1) and
  `PUSH_PREFS_GET` (4). New data for them needs a new opcode.
- The `HISTORY_READ` records (12 bytes) and the `LOG_READ` records (16 bytes) carry no record
  length, so they must not grow. A longer record needs a new opcode.
- An update keeps the settings, the pairings and the history.
- A change that older apps cannot ignore is a new major. An app that does not know the major shows
  "update the app" and sends nothing (the service UUID stays the same so it can say so).
- The link between the two chips is not a public interface and can change in place. A new board
  firmware must still update a safety MCU that runs firmware from any 1.x release.

The WebSocket path `/api/v1` and subprotocol `flamekeeper.v1` are fixed names.

**Records revision and the frozen core.** Info flags bits 4-7 are the records revision. It stays 4 in
every 1.x firmware, because released apps (iOS 1.2, Android 1.1 and older) compare it exactly: with
any other number they read Info alone and show no reading and no control. A new field at the end of
a record does not raise it: an app tests the record's length before it reads the field, ignores the
bytes that it does not know, and learns of a new function from its capability bit. The **frozen core** never
changes, so an app that does not know the protocol major can still offer the board firmware update:
Info's 16-byte head (protocol major, board, flags,
capabilities with bit 8, Wi-Fi and Home Assistant state, version, build, pairing wait), the
Command and Result framing (request id, opcode, code, then data or text), `UPDATE_BEGIN`,
`UPDATE_STATUS`, `UPDATE_FINISH` and `UPDATE_ABORT` (`90`-`93`) with their arguments and answers,
and the data writes on `1006`. So a board too old (or too new) for the app can always be brought up
to date. A test pins every part of it.

## Encoding

Little-endian. Fixed-point values are integers with the scale given. "Unknown or not reported by
this heater" is `0x8000` for `i16`, `0xFFFF` for `u16`, `0xFF` for `u8`, `0x80000000` for `i32`,
`0xFFFFFFFF` for `u32`. Temperatures are always °C (the app converts for display).

## Bluetooth LE

### Advertising

| | Content |
|---|---|
| Advertisement | Flags; the Flamekeeper service UUID |
| Scan response | The heater's name alone, as the Complete Local Name (AD type `09`): `len+1`, `09`, the name's UTF-8 bytes (0-29) |
| Connections | Up to 3 at once; advertising continues while a slot is free |

Advertising is ESPHome's shared one, so other services may add their own UUIDs to it. Apps find
boards by the Flamekeeper UUID, never by name, and take the board's host name from
`WIFI_STATUS`, never from the advertised name. A new phone may pair at any time.

The heater's name is the one `SET_NAME` stored on the board, else the board's default: "Flamekeeper "
and the last four hex digits of its Bluetooth identity address (`BOARD_IDS`), upper case, such as
`Flamekeeper A1B2`. It is both the scan response and the GAP Device Name, and a
rename shows at once, with no restart and no dropped link; bonds do not depend on it, so no phone
pairs again. Phones may cache the Device Name (iOS's `CBPeripheral.name`): apps show Info's name.
A passive (background) scan gets no scan response, so no name. The network names (the mDNS host
name, the ESPHome name) and Home Assistant's device name do not follow it.

A connection that is not encrypted with a bond 30 s after it connected, or after its last
accepted pairing request, is dropped, so strangers cannot hold the slots.

### GATT layout

Base UUID `81ceXXXX-024c-414c-9ca7-e0972fed52ee` (random, owned by this project).

| UUID (`81ceXXXX`) | Name | Properties | Security |
|---|---|---|---|
| `1000` | **Flamekeeper service** (primary) | | |
| `1001` | Info | read | none |
| `1002` | State | read, notify | encrypted + authenticated, bonded |
| `1003` | Telemetry | read, notify | encrypted + authenticated, bonded |
| `1004` | Command | write (with response) | encrypted + authenticated, bonded |
| `1005` | Result | indicate | encrypted + authenticated, bonded |
| `1006` | Update data | write without response | encrypted + authenticated, bonded ([Board firmware updates](#board-firmware-updates)) |

Also present: GAP (0x1800; Device Name = the heater's name), GATT (0x1801, with Service
Changed), Device Information (0x180A, unencrypted: Manufacturer "Flamekeeper", Model Number
"Flamekeeper Pro" (its hardware revision, rev A2, is Info byte 1), Firmware Revision = the ESPHome project version and build date).

Access without the required security fails with the standard ATT error (Insufficient
Authentication `0x05` or Insufficient Encryption `0x0F`); a phone's OS then starts pairing by
itself (refused while the [rate limit](#mechanism) makes it wait).

**MTU.** Records are up to 132 bytes (a result or event; State and Telemetry are shorter) and
notifications are not split; a command is up to 99 bytes (`WIFI_SET` with a 32-byte SSID and a
63-byte password) and must go in one write (long writes are refused). So the app must negotiate an ATT
MTU of at least 135 before subscribing (iOS does this itself; Android calls `requestMtu(247)`).
The board offers 247. With a smaller MTU, notifications are cut by the stack; reads still work
through Read Blob.

**A record that grows grows its GATT maximum.** Each stack-answered characteristic (Info, State,
Telemetry) is declared with its record's size as its maximum (`flamekeeper_ble.cpp`,
`build_table_`), never a literal: Bluedroid refuses a characteristic whose value is longer than its
declared maximum, the whole table then fails to build, and no phone sees the service. The build
also checks every record against the stack's attribute limit (517) and every notified record
against one notification at the offered MTU (244 bytes).

### Info (`1001`)

Readable by anyone in range. 17 to 46 bytes: 16 fixed, then the heater's name.

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | protocol major (1) |
| 1 | u8 | board: 2 Flamekeeper Pro, rev A2 |
| 2 | u8 | flags: bit 0 new pairings are locked after failed ones (the [rate limit](#mechanism)); bit 1 the PIN was changed by the user; bit 2 the heater is set up ([Setup](#setup)): until it is, every run is refused; bit 3 0; bits 4-7 the records revision ([Versioning](#versioning)), always 4. Bit 0 is Bluetooth's: always 0 in Info over Wi-Fi |
| 3 | u16 | capabilities, below |
| 5 | u8 | Wi-Fi: 0 off (never set up, or switched off), 1 connecting, 2 connected, 3 cannot connect |
| 6 | u8 | Home Assistant: 0 off, 1 on and waiting, 2 connected |
| 7 | u8 | firmware version: major |
| 8 | u8 | firmware version: minor |
| 9 | u8 | firmware version: patch |
| 10 | u32 | firmware build time, UTC Unix seconds (tells builds of one version apart) |
| 14 | u16 | while flags bit 0 is set, the seconds until a new pairing is accepted again; otherwise 0 |
| 16 | u8 | n, the name's length in bytes, 0-29 |
| 17 | n bytes | the heater's name in effect, UTF-8: the one `SET_NAME` stored, else the board's default (as on the air, see [Advertising](#advertising)) |
| 17+n | 3 × u8 | the safety MCU's firmware version: major, minor, patch (0.0.0 until it answers) |

Capability bits (what the heater behind this board can do; a missing bit means the app hides the
control and the matching command is refused with `13`):

| Bit | |
|---|---|
| 0 | fan-only mode |
| 1 | temperature mode (thermostat) |
| 2 | fuel priming |
| 3 | stop priming early (without setting Off) |
| 4 | a wired room sensor port (a DS18B20 on the harness): room source 3 |
| 5 | room temperature source can be chosen |
| 6 | Home Assistant can be switched on and off from the app (always set) |
| 7 | Bluetooth room thermometers: `SENSOR_*` and room source 2 |
| 8 | board firmware updates from the app over Bluetooth: `UPDATE_*` (this build checks signatures) |
| 9 | the internet relay and push notifications: `RELAY_*`, `PUSH_*` ([Internet relay](#internet-relay)) |
| 10 | a Home Assistant room temperature sensor is set up in this build (room source 1 can have a value) |
| 11 | the heater keeps a fault log: `HEATER_LOG`, State byte 32 |
| 12 | the board has its web page and HTTP API (`HTTP_API_*`, [HTTP API and the board's page](#http-api-and-the-boards-page)) |
| 13 | remote support access (`SUPPORT_*`, [Remote support access](#remote-support-access)) |
| 14 | room temperature readings through the HTTP API: room source 5. The board has it also while the API is off |
| 15 | unused (0) |

Over Bluetooth Info is a plain read, never notified; over Wi-Fi the board sends it again whenever
it changes.

### State (`1002`)

What is asked of the heater and what the controller is doing. 40 bytes. Notified on every change
(at most 4 per second, coalesced).

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | flags: bit 0 heater answering; bit 1 the last stop came from the failsafe; bit 2 the safety chip's start-up self-test failed: every start is refused until `FAULT_RESET` (heater off) runs it again, which an app offers as "Test again"; bit 3 carbon is burning off now (the heat exchanger above "Carbon burns off above" while the [carbon buildup](#carbon-buildup) is above 0); bit 4 board firmware update running (from `UPDATE_BEGIN` until it ends or is dropped); bit 5 a phone is connected through the internet relay; bit 6 thermostat pause: a heat run the thermostat holds off because the room is warm enough (from its stop, through that cooldown, until it starts the heater again; also a run that begins warm enough), never set otherwise. A running heater is not paused in the 60 s after a person changes the target; bit 7 [remote support access](#remote-support-access) is on |
| 1 | u8 | requested mode: 0 off, 1 heat, 2 fan only, 3 priming, 4 check up ([Check up](#check-up)) |
| 2 | u8 | heat mode: 0 power level, 1 temperature |
| 3 | u8 | power, 1-100 %: the fixed power demand (1 % the low end of the heater's range, 100 % its maximum, a straight line between), and the fan speed in fan-only mode. Every power on the board uses this scale: `SET_POWER`, a timer's power, the thermostat's power settings (their limits in `PARAM_INFO`), Home Assistant's Power number and the HTTP API. 0 is refused (out of range) |
| 4 | i16 | target temperature, 0.1 °C |
| 6 | i16 | room temperature in use, 0.1 °C |
| 8 | u8 | room temperature source in use: 1 Home Assistant (capability bit 10), 2 a Bluetooth thermometer (capability bit 7), 3 the wired sensor (capability bit 4), 4 the intake air (Telemetry byte 2; every board), 5 the HTTP API (capability bit 14). Until one is chosen: 2. No other source stands in for it |
| 9 | u8 | heater state, below |
| 10 | u8 | controller status, below |
| 11 | u8 | fault, below (0 none) |
| 12 | u8 | the run (a heat run) was started from, kept while it stops and cools down: 0 no run (also fan only and priming), 1 Home Assistant, 2 a phone over Bluetooth, 3 the board itself (its own controls, a low-fuel or low-battery action), 4 a phone app over Wi-Fi, 5 frost protection, 6 a timer, 7 a phone through the internet relay, 9 the web page or HTTP API, 10 a wired input (AUX1 or AUX2; [AUX wires](#aux-wires)) (8 and 12 are not used) |
| 13 | u8 | heater parameter changes staged and not applied yet; board settings apply at once and never count |
| 14 | u16 | priming seconds left (0 when not priming) |
| 16 | u16 | failsafe seconds left before it stops the heater; `0xFFFF` while Home Assistant is connected, the heater is off, or the run was not started from Home Assistant |
| 18 | u16 | alerts active, [below](#alerts) |
| 20 | u8 | automatic starts: bit 0 frost protection on; bit 1 disarmed after a problem (`AUTO_REARM` arms them again); bit 2 the board knows the time from a real source (not an estimate after a power cut: timers can run); bit 3 at least one timer enabled |
| 21 | u8 | fuel left, % of the tank; `0xFF` with no tank size set |
| 22 | u8 | flags: bit 0 a stop waits for the heater: it was asked while the heater did not answer (`SET_MODE` off answered `01`), and the heater gets it when it answers again. The bit clears in the same State as the heater state leaves 0 (unknown). Bits 1-7 0 |
| 23 | u8 | the timer slot whose run this is, `0xFF` when the run is not a timer's |
| 24 | u32 | when the current run stops by itself, UTC Unix seconds: its timer's end, or the end `RUN_UNTIL` set (0: no end) |
| 28 | u32 | this run's identity, 0 with no run: a random number per board boot in the high 16 bits, the runs started since that boot (from 1) in the low 16. Opaque to the app: a different value is a different run. **A run is a heat run**: it starts when the heater goes into heat (out of off) and lasts until the heater is really off, through stopping and cooling down, whatever changes on the way (power, target, heat mode, thermostat cycles). Fan only and priming are not runs (the id is 0). A start during the cooldown is a new run. How long it has run is in [Telemetry](#telemetry-1003) (it changes every second, State does not) |
| 32 | u8 | the heater's fault log: its newest entry's number (0 empty); read it again when this changes |
| 33 | u32 | `START_AT`'s start to come, UTC Unix seconds (0: none) |
| 37 | u16 | its run's minutes (0 with none, or a run with no end); its mode: `START_AT_GET` |
| 39 | u8 | the [carbon buildup](#carbon-buildup), % of the alert level, 0-250 (250: 250 % or more); `0xFF` with "Track carbon buildup" off |

**Heater state** (the backend maps its own states onto these): 0 unknown (no reply), 1 off,
2 starting, 3 heating, 4 fan only, 5 stopping, 6 cooling down, 7 priming, 8 updating the heater's
firmware, 9 paused: the heater is off while the thermostat holds a heat run because the room is
warm enough (flags bit 6). While the heater stops or cools down at a pause, the state stays 5 or 6
(with flags bit 6); once it is off, it is 9, not 1. The same states are in Telemetry, the
[live card](#live-card) record and the [history](#history-of-readings) samples.

**Controller status:** 0 idle, 1 starting / sending a change (also a start accepted that the heater
has not reported yet: it still says off), 2 running, 3 priming, 4 stopping, 5 no reply from the
heater (normally also while the heater's firmware is being updated: heater state 8 says so). The Home Assistant "Controller status"
text is the English name of this code.

**Fault** (the reason, why the heater stopped or refused a start, is in Telemetry byte 19):

| Code | Fault | Code | Fault |
|---|---|---|---|
| 1 | supply voltage (direction not reported) | 8 | flame-out / fuel shortage |
| 2 | supply voltage low | 9 | temperature sensor |
| 3 | supply voltage high | 10 | start failure |
| 4 | glow plug | 11 | CO above limit |
| 5 | fuel pump | 12 | board temperature sensor (BOARD_NTC) |
| 6 | overheat | 13 | heater ↔ board communication |
| 7 | fan | 14 | not used (a CO sensor fault is alert bit 11 only) |
| | | 15 | the safety MCU's own supply or clock failed (reasons 21-23): the board needs a check |
| | | 255 | other (see the reason) |

### Telemetry (`1003`)

Measurements. 59 bytes. Notified at most once a second while the heater is not off, and at most
every 10 s otherwise.

| Offset | Type | Field |
|---|---|---|
| 0 | i16 | heat exchanger temperature, 0.1 °C |
| 2 | i16 | intake air temperature, 0.1 °C |
| 4 | u16 | supply voltage, 0.01 V |
| 6 | u16 | fan speed, rpm |
| 8 | u16 | fan voltage (the fan's drive), 0.01 V |
| 10 | u16 | fuel pump frequency, 0.01 Hz |
| 12 | u16 | glow plug power, W: what the plug took, the mean of the last second (each pulse's width x the plug's voltage x its current, both read in the pulse) |
| 14 | u16 | glow plug voltage, 0.01 V, read in the pulse |
| 16 | u16 | glow plug current, 0.01 A, read in the pulse |
| 18 | u8 | power the heater is running at, on State byte 3's 1-100 % scale. Ignition: where its ramp is on the power line, up to the Ignition power. Warm-up and heating: the power of the fuel line, before the fuel trims (bytes 42 and 47). Fan only: the fan's own power, after the board-hot and budget caps. 0 in every other step (off, the start checks, preheat, purge, burn-off, cooldown, priming): nothing is on the power line |
| 19 | u8 | reason: why the heater stopped or refused a start, the safety MCU's code (`stm32/core/burn.h` `BURN_WHY_*`), 0 none |
| 20 | u16 | CO, ppm |
| 22 | i16 | altitude, m: the heater's own, else the board's pressure sensor plus the Altitude offset setting (0x121) |
| 24 | u16 | barometric pressure, 0.1 hPa, from the board's own sensor |
| 26 | u32 | heater running time, lifetime, s |
| 30 | u8 | CO sensor: 0 not fitted, 1 warming up, 2 learning clean air, 3 ok, 4 alarm, 5 sensor fault, 6 too cold to trust |
| 31 | u32 | how long this run (State bytes 28-31) has run, s: it stops counting when the stop is asked, and holds through stopping and cooling down; 0 with no run |
| 35 | i16 | room temperature from the wired sensor, 0.1 °C, its offset added (`0x8000`: none found, or no good reading for 10 minutes). An app shows it in the room source list whenever it has one |
| 37 | i16 | room temperature from Home Assistant, 0.1 °C, its offset added (`0x8000`: none, or Home Assistant not connected) |
| 39 | i16 | room temperature from the chosen Bluetooth thermometer, 0.1 °C, its offset added (`0x8000`: none, or more than 10 minutes old) |
| 41 | i8 | the altitude's fuel trim, % (negative = less fuel; `0x80`: Altitude fuel trim off, or no altitude yet) |
| 42 | i8 | the fuel trim as the pump gets it, %: the Fuel trim setting plus the altitude's, held to ±30, then less what the pump's 6 Hz limit cuts off (it scales the pump rate of a heat run, before the overheat trim of byte 47). Outside a heat run, the trim the heater is sent |
| 43 | i16 | the smoothed altitude the trim follows, m (`0x8000`: none yet) |
| 45 | u8 | the target power, on byte 18's scale, by phase: starting until the flame (reasons 2-4), the Ignition power setting; from the flame on, the set power, in temperature mode the power the thermostat wants, before its ramp; stopping and cooling down, the Fan cooldown setting (the fan heads for it); the fan speed in fan only; 0 when off or priming |
| 46 | u8 | why byte 18 is, or is not, byte 45: the power reason, below |
| 47 | u8 | the overheat fuel trim as applied, % of the pump rate (0: none): the heat exchanger is above the Overheat derate setting. It is less than the setting's line asks when Pump min holds the rate up |
| 48 | i16 | board temperature (the safety MCU's thermistor), 0.1 °C (`0x8000` unknown) |
| 50 | u16 | glow plug target power, W: what the safety MCU asks of the plug, after the input budget (byte 46's reason 10). Byte 12 is less while the plug starts gently, and when the plug cannot take it (a 24 V plug on 12 V, the current limits) |
| 52 | i16 | room temperature from the HTTP API, 0.1 °C, its offset added (`0x8000`: none, more than 10 minutes old, or the API is off). Firmware before 1.0.4 sends 52 bytes, without it |
| 54 | u8 | what the thermostat's power (byte 45) is made of, the code: 0 no parts now, 1 the sum of the parts, 2 held at the Thermostat max power setting, 3 held at Thermostat min power, 4 no room temperature (byte 45 is the Power without room temperature setting). An app treats a code it does not know as 0 |
| 55 | u8 | the power asked of the heater, after the thermostat's ramp, %: while it differs from byte 45 in the run, the ramp moves it. In the warm-up it is the Ignition power setting, held until the run |
| 56 | u8 | the minimum part, %: Thermostat min power |
| 57 | i8 | the thermostat part, %, from the difference to the target: negative above the target |
| 58 | u8 | the boost part, %: what Boost below target (setting 0x111) has added |

**The thermostat's parts (bytes 54-58).** With codes 1 to 3, bytes 56, 57 and 58 add up to byte 45
exactly. At a limit (2, 3), the thermostat part is what is left of it inside the limit. With code 4, bytes
56-58 are 0. The code is 0, and bytes 55-58 have no meaning, while the thermostat does not set the
power: power mode, before the flame, stopping, cooling down, paused, fan only, priming and off. A record
shorter than 59 bytes has no parts (firmware 1.0.4 and older): the app shows none.

Power reasons (byte 46). When more than one applies, the first in this order is given: 12, 13, 1,
11, 2, 3, 4, 5, 9, 10, 8, 7, 6, 0. In the warm-up, 7 comes before 5 (safety MCU 0.1.40 and newer).

| Code | Meaning |
|---|---|
| 0 | at the target power |
| 1 | not heating: off, priming, or the heater does not answer |
| 2 | starting: self-test, checks and preheat, before any fuel |
| 3 | ignition: fuel at the ignition power until the flame |
| 4 | purge between two ignition attempts |
| 5 | warm-up: from the ignition point to the target power |
| 6 | ramping to the target power, up or down; in temperature mode also the thermostat's own ramp (the Thermostat ramp up and ramp down settings) |
| 7 | the fan is behind: the fuel is held to what the measured fan speed carries (in the warm-up and the run; in the ignition the reason stays 3) |
| 8 | overheat fuel trim: the heat exchanger is above the Overheat derate setting (the trim in byte 47) |
| 9 | the board is too hot: the power is capped to cool it |
| 10 | input current limit: the power is capped to keep the supply current in its budget |
| 11 | stopping: burn-off and cooldown, no fuel |
| 12 | stopped by a fault |
| 13 | thermostat pause: the room is warm enough (State flags bit 6) |

Every field has its "not reported" marker; the app shows a placeholder for it. A heater that does
not measure a value (an intake sensor, CO) always gives the marker; the fan and glow plug values
come once the heater answers.

## Commands and results

### Command (`1004`) and Result (`1005`)

The app writes one command per write:

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | request id, 1-255, chosen by the app and echoed in the result |
| 1 | u8 | opcode |
| 2 | ... | arguments |

The write itself is answered at once (ATT write response). The outcome follows as an indication
on Result, which the app must have enabled (if it hasn't, commands are refused with ATT error
`0xFD`, CCCD improperly configured). Indications go out one at a time per phone; results and
events wait in a short queue (8) for the previous confirmation, so the app sends its next command
after the previous result:

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | request id (0 = unsolicited event, below) |
| 1 | u8 | opcode (for events: event code) |
| 2 | u8 | result |
| 3 | ... | data: for refusals the reason as UTF-8 text, the same text Home Assistant's log shows |

### Opcodes

| Op | Name | Arguments | Same as in Home Assistant |
|---|---|---|---|
| `01` | SET_MODE | u8 0 off, 1 heat, 2 fan only | Heater climate mode |
| `02` | SET_HEAT_MODE | u8 0 power level, 1 temperature | Heat mode select |
| `03` | SET_POWER | u8 1-100 % (0: out of range) | Power number |
| `04` | SET_TARGET | i16 0.1 °C, 5.0-35.0 °C (outside: `12`) | Heater climate target temperature |
| `06` | SET_ROOM_SOURCE | u8 1 Home Assistant, 2 a Bluetooth thermometer (capability bit 7), 3 the wired sensor (capability bit 4), 4 the intake air, 5 the HTTP API (capability bit 14); 5 while the API is off: `REFUSED`; a missing capability: `NOT_SUPPORTED`; another value: `OUT_OF_RANGE` | Room temperature source select. The choice stays until a factory reset |
| `07` | PRIME_START | u8 `A5` = "the user confirmed they are at the heater" | Prime fuel pump button |
| `08` | PRIME_STOP | | Stop priming button (or Off) |
| `09` | FAULT_RESET | | Reset heater fault button: clears a fault latched until a user reset, if its cause is gone, and clears a fault shown that needs no reset (a refused start) at once. `2F` at once when the heater shows no fault; otherwise `00` when asked, and event `06` brings the heater's own answer. After a failed start-up self-test (Info checks bit 1, starts refused), with the heater off: `00`, the safety chip restarts and runs the whole self-test again (about 2 s, then the link comes back); it passes and starts work, or it fails and refuses as before. An open exchanger sensor must read again first, else `2F` with its text. An app offers this as "Test again". The board's USB port has it for provisioning: the line `selftest` runs only a failed self-test again, never clears a fault, and answers one log line, `SELFTEST {"mcu_hellos","refused"}`; the result comes in the `STATUS` line |
| `0A` | HEATER_LOG | u8 first entry wanted, counted back from the newest (0 = the newest) | (none), [The heater's fault log](#the-heaters-fault-log) |
| `0B` | HEATER_LOG_CLEAR | | (none) |
| `0F` | EXCHANGER_MARKS | | (none), [Exchanger marks](#exchanger-marks) |
| `10` | GAUGE_MARKS | | (none), [Gauge marks](#gauge-marks) |
| `11` | SETUP | the heater's specifications, 13 bytes | (none), [Setup](#setup) |
| `12` | HEATER_UPDATE | | (none): "Try again" for alert bit 14, on any link. The board's update of the safety MCU (rev A2, [Board firmware updates](#board-firmware-updates)) now, a new round of 3 tries; bit 14 goes off while it tries and comes on again (event `08`) if the round fails. `13` on a board that does not update its own heater controller, `20` unless the heater is off and cold (off, no run asked, the heat exchanger below 50 °C; the safety MCU also checks, and if it refuses, the board asks again a minute later), `22` while an update (the heater's or the board's) runs, `2F` when the heater already runs the board's version, `21` when the heater does not answer and there is no unfinished update of the board's own to take up |
| `13` | CHECKUP_START | u8 `A5` = "the user confirmed they are at the heater" | (none), [Check up](#check-up) |
| `14` | CHECKUP_STATUS | | (none): 40 bytes, [Check up](#check-up) |
| `0E` | HISTORY_READ | u32 first record wanted, u8 most records (1-10) | (none), [History of readings](#history-of-readings) |
| `0D` | BOARD_IDS | | (none); answers u8 n ‖ the board's serial number, n bytes of printable ASCII (n = 0: this board has none) ‖ u8[6] Wi-Fi MAC ‖ u8[6] Bluetooth address (the public identity address), both most significant byte first, as printed. Signed in only, on any link; never in Info. The serial is the one production writes into the eFuse user-data block (printable ASCII, zero-padded, at most 32) on a board it provisions with a board key ([The PIN](#the-pin)); a board without that key has none |
| `0C` | SET_NAME | the heater's name, its UTF-8 bytes, 0-29 (the whole argument; 0 bytes puts the board's default back) | Heater name text; refused with `12` for more than 29 bytes, bytes that are not UTF-8 (cut short, overlong, surrogates, above U+10FFFF) or control characters (U+0000-001F, U+007F-009F). Stored on the board (a factory reset clears it); Info, the Bluetooth name and the HTTP API's status follow at once |
| `20` | PARAM_DESCRIBE | u8 index | |
| `21` | PARAM_GET | u16 id | |
| `22` | PARAM_SET | u16 id, i32 value | the parameter's number entity |
| `23` | PARAM_APPLY | | Save settings to heater button: applies the staged changes and saves them in the heater |
| `24` | PARAM_DISCARD | | Discard setting changes button |
| `25` | PARAM_GROUP | u8 index | (none): one settings menu, see [Parameters](#parameters) |
| `26` | PARAM_HELP | u16 id | (none): what a parameter does |
| `27` | PARAM_DESCRIBE_ID | u16 id | (none): `PARAM_DESCRIBE` for one parameter by id |
| `30` | FORGET_ME | u8 flags (optional): bit 0 also removes this device's Bluetooth bond (Bluetooth only, else `28`; other bits `12`) | (this phone removes the board: its app keys are deleted (Wi-Fi, relay and push all hang on them), over any transport; its Bluetooth bond stays, see [Pairing again](#mechanism), unless flags bit 0 asks: then the board removes its bond once the result is confirmed and closes the link (the production bench, which leaves the board with no pairing). Over Wi-Fi or the relay the result goes out first, then the board closes the connection; over Bluetooth the app closes the link) |
| `31` | FACTORY_RESET | u8 `A5` = "the user confirmed the reset" | (Bluetooth only: the [factory reset](#factory-reset), as from the button; the result goes out before the restart) |
| `32` | WIFI_KEY | | (Bluetooth only: issues this phone's Wi-Fi key: u8[16] id, u8[32] secret, u8 slot; see [Wi-Fi keys](#wi-fi-keys)) |
| `33` | PAIRINGS | | (none); answers u8 phone app keys in use (the support key not counted), u8 app key slots (8), u8 Bluetooth bonds, u8 bond slots (8). The boot log has the same numbers (`Pairings: N of 8 app keys, M of 8 bonds`), which `provision.py read` returns as `log.pairings` |
| `40` | PIN_SET | u32 new PIN, 0-999999 | (none) |
| `50` | WIFI_STATUS | | (Wi-Fi signal sensor) |
| `51` | WIFI_SET | u8 SSID length, SSID, u8 password length, password | (none) |
| `52` | WIFI_OFF | | (none) |
| `60` | HA_STATUS | | (none) |
| `61` | HA_SET | u8 0 off, 1 on | (none) |
| `62` | HA_KEY | | (none) |
| `63` | HA_KEY_NEW | | (none) |
| `70` | CLOCK_SET | u32 UTC Unix seconds (the time alone) | (none), [Clock](#clock) |
| `71` | CLOCK_GET | | (none) |
| `72` | METERS | | (Fuel used / Burner hours / Glow plug hours sensors), [Fuel](#fuel-meters-and-tank) |
| `73` | TANK_SET | u8 fuel in the tank, 0-100 % (100: filled up) | Fuel tank filled button (100) |
| `74` | ALERTS_CLEAR | u16 alert bits | Clear alerts button |
| `75` | AUTO_REARM | | Turn automatic starts back on button |
| `76` | TIMER_GET | u8 slot | (none), [Timers](#timers) |
| `77` | TIMER_SET | u8 slot, timer record | (none) |
| `78` | TIMER_DELETE | u8 slot | (none) |
| `79` | LOG_READ | u32 first sequence number wanted | (none), [Event log](#event-log) |
| `7A` | GLOW_HEALTH | | (none), [Glow plug health](#glow-plug-health) |
| `7B` | GLOW_NEW_PLUG | | New glow plug installed button |
| `7D` | RUN_UNTIL | u32 end, UTC Unix seconds (0: no end) | (none), [Run end](#run-end) |
| `7E` | START_AT | u32 start, UTC Unix seconds (0: cancel), u16 run minutes (0: no end, 1-1440), u8 mode (1 heat, 2 fan only), u8 heat mode (0 power, 1 temperature), u8 power %, i16 target ×10 °C | (none), [Start at](#start-at) |
| `7F` | LOG_DETAIL | u32 event log sequence number, u8 part (0 the readings, 1 the burn window, 2 the safety MCU's record) | (none), [Snapshots](#snapshots) |
| `85` | SOOT_RESET | | Reset carbon buildup button, [Carbon buildup](#carbon-buildup) |
| `84` | TIME_ZONE_SET | u8 n, POSIX time zone (1-63 bytes), u8 m, its IANA name (0-40 bytes) | (none), [Clock](#clock) |
| `80` | SENSOR_SCAN | u8 seconds: 0 stops, or 5-60 | (none), [Bluetooth thermometers](#bluetooth-thermometers) |
| `81` | SENSOR_FOUND | u8 index | (none) |
| `82` | SENSOR_USE | u8[6] address, u8 kind | (none) |
| `83` | SENSOR_STATUS | | (none) |
| `86` | SENSOR_DETAILS | | (none): the chosen thermometer's advertised name and model |
| `87` | AUX_GET | u8 wire | (none), [AUX wires](#aux-wires) |
| `88` | AUX_SET | u8 wire, the wire's record (8 bytes) | (none) |
| `89` | AUX_STATUS | | (none) |
| `8A` | AUX_SWITCH | u8 wire, u8 on (0 or 1) | (none) |
| `8B` | HA_ROOM_STATUS | | (none), [Bluetooth thermometers](#bluetooth-thermometers): the Home Assistant room sensor |
| `8C` | HA_ROOM_SET | u8 n, the entity id (n bytes of ASCII, 0-100; n = 0 clears it) | Room temperature sensor text: the same setting. `12` for an id that is not `domain.object_id` (lower-case letters, digits, `_`), `13` on a board without Home Assistant |
| `8E` | START_AT_GET | | (none), [Start at](#start-at) |
| `8D` | PUMP_SIZE_SET | u16 pump size (0.0001 mL per stroke), u8 how (0 the rates stay, 1 prorate them) | (none), [Pump size](#pump-size) |
| `90` | UPDATE_BEGIN | u32 image size, u8[32] SHA-256 of the image (Bluetooth only) | (none), [Board firmware updates](#board-firmware-updates) |
| `91` | UPDATE_STATUS | | (none) |
| `92` | UPDATE_FINISH | | (none) |
| `93` | UPDATE_ABORT | | (none) |
| `A0` | RELAY_STATUS | | (Relay text sensor), [Internet relay](#internet-relay) |
| `A1` | RELAY_SET | u8 0 off, 1 on, u8 n, host (n bytes, at most 63; n = 0 the default) | (none) |
| `A2` | PUSH_PREFS | u16 alert mask, u8 event mask, u8 flags | (none), [Push notifications](#push-notifications) |
| `A3` | PUSH_PREFS_GET | | (none) |
| `A4` | SUPPORT_STATUS | | (none), [Remote support access](#remote-support-access) |
| `A5` | SUPPORT_SET | u8 hours: 0 off, 24 or 168 on | (none) |
| `A6` | RELAY_KEY | | (none), [Live card](#live-card) |
| `B0` | HTTP_API_STATUS | | (none); answers u8 flags: bit 0 on, bit 1 a token exists, bit 2 no token is required, bit 3 the board has `B4`; bits 4-7 0 |
| `B1` | HTTP_API_SET | u8 0 off, 1 on (off deletes the token; on starts with the token required) | (none) |
| `B2` | HTTP_API_TOKEN_NEW | | (none); answers the token, 22 ASCII characters; refused with `2F` while off |
| `B3` | HTTP_API_TOKEN_REVOKE | | (none) |
| `B4` | HTTP_API_TOKEN_REQUIRED | u8 1 the token is required (the default), 0 not | (none); boards with bit 3 of `HTTP_API_STATUS`. Refused with `2F` while off |

**Heat during fan only.** `SET_MODE` heat while the heater runs fan only (from any app, Home
Assistant's climate, the HTTP API or a wired input) is a new start: the board runs every start
check first, as from off, and a refusal there leaves fan only running. Then it answers `00`, stops
the fan (the safety MCU goes from fan only straight to off) and sends the heat start once the
heater reports off; the full start sequence follows. A start that the safety MCU refuses leaves the
heater off, with event `0A` and its reason, as for any start from off. State shows mode heat from
the answer on. The run is the heat run of the source that asked for heat (State byte 12). Fan only
during heat, and priming during any run, are refused with `20` (off first). A heat timer,
`START_AT` heat and frost protection that come due during fan only take it over the same way.

`PRIME_START` without the `A5` byte is refused: priming runs fuel into a cold heater and the app
must ask the user first. The controller's own checks are the same as for the Home Assistant button.

### Results

| Code | Meaning |
|---|---|
| `00` | OK: done, or accepted and under way |
| `01` | stored, not acting yet, as the same entity change from Home Assistant. A stop while the heater does not answer gets `01` with the text "the heater does not answer: it gets the stop when it answers": State byte 22 bit 0 shows it until the heater answers |
| `10` | unknown opcode |
| `11` | wrong argument length |
| `12` | argument out of range |
| `13` | not supported by this heater or build (capability missing) |
| `20` | refused: the heater is not off / not idle |
| `21` | refused: the heater does not answer |
| `22` | refused: busy (a heater or board firmware update, or a parameter apply in progress) |
| `23` | refused: confirmation missing |
| `24` | sign-in refused: key unknown or revoked (Wi-Fi) |
| `27` | refused: key table full |
| `28` | refused: only over Bluetooth (`WIFI_KEY`, `UPDATE_BEGIN`) |
| `2A` | refused: the image does not fit the board's update slot |
| `2B` | refused: the image received does not match its SHA-256 (or bytes are missing) |
| `2C` | refused: the image is not signed by a key this board trusts, or is not a valid image for it |
| `2D` | refused: the heater was never set up ("set up needed: finish the heater's setup in the app"), [Setup](#setup) |
| `2E` | refused: a setting does not match the heater; the text names it and the reading ("Low battery cut-off is 11.5 V but the supply reads 25.1 V: correct it in Settings"), [Setup](#setup) |
| `2F` | refused, other reason (see the text) |
| `30` | refused: remote support access may not send this command ([Remote support access](#remote-support-access)) |

Apps treat any result code they don't know as a refusal and show the text.

### Events

Unsolicited events (request id 0) go to every subscribed phone and signed-in app:

| Event | Result byte | Data |
|---|---|---|
| `01` parameters applied and saved in the heater | `00` ("saved in the heater"), `2F` (the heater refused the changes, or could not save them), `12` (the heater refused one value: that value is dropped, its `PARAM_GET` value is the heater's again, and the others carry on: a later `01` with `00` follows) | u16 the parameter refused (as `PARAM_GET`'s id; 0 with `00` and `2F`), then text |
| `03` parameter value changed (by the heater, another phone or Home Assistant) | `00` | u16 id |
| `04` failsafe stopped the heater | `00` | reason text |
| `05` Wi-Fi change finished | `00` connected, `2F` failed and the old settings are back | `00`: u8[4] IPv4 address, SSID; `2F`: reason text |
| `06` the heater answered a fault reset | `00` cleared, or the heater's refusal | text |
| `08` an alert came on | `00` | u8 alert bit, then the text the app shows (UTF-8, to the end) |
| `09` setup finished ([Setup](#setup)) | `00` the heater is set up; otherwise why not (the heater refused, or did not confirm within 60 s) | text |
| `0A` the heater refused a start | `2F` | u8 why (the safety MCU's reason code, as Telemetry byte 19; 0 none), then the text the app shows |
| `0B` the check up's step | `00` | u8 step (`CHECKUP_STATUS` byte 0), no text: at each new step and at the end. Read `CHECKUP_STATUS` on it |

Codes `02` and `07` are not sent and not reused.

Event `0A` comes when the safety MCU answers a start with a refusal. Its why codes and texts:
24 "the glow plug driver is cooling: try again in a few minutes" (more than half of the glow budget
is used), 25 "the heater is still hot: it must cool down first", 26 "the glow plug needs a pause
(24 V glow limit)", 27 "the safety chip takes no starts: its self-test runs or failed" (its power-up
test runs or failed, a board check failed, or an update is prepared; it also makes a fault log
entry); another code gives that reason's text as for a fault, and no code gives "the
heater refused the start". The event log gets kind 20. A run that ends this way is not "stopped
by itself"; an automatic start (timer, frost protection, `START_AT`) turns automatic starts off
with the text.

### The heater's fault log

Capability bit 11: the safety MCU's own record of its last 32 faults, dead-man stops and resets,
kept over its resets. `HEATER_LOG` takes the first entry wanted, counted back from the newest (u8,
0 = the newest), and returns the number of entries in the log (u8), then up to 8 entries, newest
first, of 14 bytes each:

| Bytes | Field |
|---|---|
| 0 | kind: 1 a fault, or a stop for a reason without one (code 0); 2 a reset of the safety MCU |
| 1 | code: the fault (as State's), or the reset's reason (0 unknown, 1 power-up, 2 watchdog, 3 reset pin, 4 brown-out, 5 bootloader, 6 software) |
| 2 | why: the heater's own reason code (as Telemetry byte 19, `stm32/core/burn.h` `BURN_WHY_*`); 0 for a reset |
| 3 | the heater's step it happened in (`BURN_STEP_*`: 0 off, 1 fan check, 2 preheat, 3 ignition, 4 purge, 5 warm-up, 6 running, 7 burn-off, 8 cooldown, 9 fan only, 10 priming, 11 pre-start self-test, 12 fan retry, 13 check up: fan, 14 check up: glow plug, 15 check up: fan sweep, 16 check up: pump stroke, 17 check up: fan run-on); for a reset, the step it started in (8: hot, it cools down) |
| 4 | its number, 1-255, one more for each entry, wrapping past 0 |
| 5 | the board's temperature, °C (i8, `0x80` unknown) |
| 6-7 | the heat exchanger, 0.1 °C (i16) |
| 8-9 | the supply, 0.01 V (u16) |
| 10-13 | seconds since the safety MCU's last reset (u32) |

State byte 32 is the newest entry's number (0: empty): read the log again when it changes.
`HEATER_LOG_CLEAR` empties it, in the safety MCU too.

### Parameters

The heater's parameters and the board's own settings (thermostat tuning, altitude trim, and the
rest below) come as one table that the board describes, so the app needs no list of its own and
never learns the backend. The heater's own parameters come first, then the board's settings, which
every board has. A heater with no parameters of its own (or one not described yet) has only the
board's part of the table.

`PARAM_DESCRIBE(index)` for index 0 .. count-1 returns, in the result data (`PARAM_DESCRIBE_ID(id)`
the same for one parameter found by its id, `12` for an unknown id):

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | index |
| 1 | u8 | count (parameters in the table) |
| 2 | u16 | id (stable for this board; used by GET and SET) |
| 4 | u8 | flags: bit 0 the heater must be off to apply it (a heater setting without it also applies while the heater runs, runs fan only or primes, never while it starts or stops: FAN-13); bit 1 board setting, applied at once (no APPLY needed); bit 2 read-only; bit 3 the default is known (offset 21) |
| 5 | u8 | unit: 0 none, 1 s, 2 %, 3 Hz, 4 rpm, 5 °C (a temperature), 6 W, 7 m, 8 min, 9 on/off, 10 °C difference (a band or offset: x1.8 in °F, no +32), 11 L (a volume: an app may show US gallons, x0.264172), 12 mL (shown as is), 13 V, 14 h, 15 % of 90 W (an app may show the watts: value x 0.9 W), 16 mL per stroke, 17 kΩ. An app shows an unknown unit as a plain number |
| 6 | u8 | decimals (display value = raw / 10^decimals) |
| 7 | u8 | group, below (the settings menu it is in) |
| 8 | u8 | level: 0 basic (always shown), 1 advanced (in the Advanced menus), 2 expert (only with Expert mode on); an app shows an unknown level as expert |
| 9 | i32 | minimum |
| 13 | i32 | maximum |
| 17 | i32 | step |
| 21 | i32 | default, raw like minimum and maximum (0 when flags bit 3 is clear). An app may offer "back to the default" with it |
| 25 | | name, UTF-8, the Home Assistant entity name (at most 40 bytes) |

**Settings menus.** `PARAM_GROUP(index)` for index 0 .. count-1 returns the groups that have
parameters on this board, in the order the app shows them: u8 index, u8 count (groups on this
board), u8 group code, then the group's name (UTF-8, to the end).

| Code | Group | | Code | Group |
|---|---|---|---|---|
| 1 | Thermostat | | 7 | Altitude |
| 2 | Fuel pump | | 8 | Fuel use |
| 3 | Fan | | 9 | Frost protection |
| 4 | Start-up | | 10 | Room temperature |
| 5 | Glow plug | | 11 | Battery |
| 6 | Shut-down | | 12 | Maintenance |
| | | | 0 | Other (last) |

Menu order: Thermostat, Frost protection, Room temperature, Fuel use, Battery, Fuel pump, Fan,
Start-up, Glow plug, Shut-down, Altitude, Maintenance, Other.

The name comes from the board; the code is stable, so an app may pick an icon by it (and a plain
one for a code it does not know).

`PARAM_HELP(id)` returns `u16 id` and the parameter's description as UTF-8 to the end: one or two
plain sentences on what it does and what raising or lowering it changes, at most 120 bytes. Empty
when the board has none for it (yet: on a board with a safety MCU the texts come over its link in
the first seconds after start-up). Descriptions don't change while the board runs, so an app may
fetch one when the user first opens it.

`PARAM_GET(id)` returns `u16 id, u8 flags (bit 0 value known, bit 1 change staged), i32 value in
the heater (or board), i32 staged value`. `PARAM_SET` stages a heater parameter (applies a board
setting at once) exactly as the number entity does. `PARAM_APPLY` (no arguments) applies every
staged change and saves it in the heater, with the outcome as event `01`; `PARAM_DISCARD` drops
the staged changes. The heater checks the staged set as a whole and may refuse it.

### Exchanger marks

`EXCHANGER_MARKS` returns the heat exchanger temperatures that matter on this board, as they are
set now, for an app's exchanger bar (13 bytes): u8 flags, then 6 × i16 in 0.1 °C, `0x7FFF` where
this heater has no such threshold or it is not known yet (a safety MCU's parameters come over its
link in the first seconds).

| Offset | Field |
|---|---|
| 0 | flags: bit 0 the board has an overheat cut-out in hardware, which stops the heater whatever the firmware does; bits 1-7 0 |
| 1 | cooldown end: after a stop the fan cools the heater below it |
| 3 | glow plug off: in warm-up the glow plug goes off above it |
| 5 | carbon builds below ("Carbon builds below"; `0x7FFF` with "Track carbon buildup" off) |
| 7 | carbon burns off above ("Carbon burns off above"; `0x7FFF` with tracking off) |
| 9 | derate: above it the fuel is cut back, more the hotter it runs (OVH-15) |
| 11 | overheat stop: above it the firmware stops the heater |

They change only when a setting does: an app reads them again after an accepted `PARAM_SET` or
`PARAM_APPLY`.

### Gauge marks

`GAUGE_MARKS` returns the fuel pump's and the fan's ranges as they are set on this board, for an
app's pump and fan gauges (17 bytes): u8 flags (0), then 8 × u16, `0xFFFF` where this heater has no
such setting or it is not known yet.

| Offset | Field |
|---|---|
| 1, 3, 5 | pump minimum, maximum and limit, 0.01 Hz |
| 7, 9, 11 | fan minimum, maximum and limit, rpm |
| 13, 15 | fan-only minimum and maximum, rpm: only where fan only has a range of its own |

The minimum and maximum are what the heater runs at the lowest and the highest power; the limit is
where the scale ends: the heater's own limit setting where it has one, otherwise the top of the
maximum setting's range. Read with the exchanger marks, and again after an accepted `PARAM_SET` or
`PARAM_APPLY`. A board without this opcode answers `10` (unknown opcode).

### Check up

A short run that the safety MCU drives itself, for the setup's "everything plugged in" step, before
priming: no fuel burns, the plug never gets hot. About 50 s on the default fan line.

1. Self-test: the interlock test that comes before every start (State: starting).
2. Fan: up to Fan min (`0x10`); the plug may glow only once the fan turns at 1000 rpm or more
   (GLW-14). State: fan only, from here to the end.
3. Glow plug: 5 s with its soft start (GLW-3), the fan at Fan min. Its first pulse is the plug check
   (GLW-10 to GLW-13): a cold heater finds and stores its plug type here. A plug the check refuses
   glows no more. The glow counts in the start's glow limits (GLW-1, GLW-21); above 85 °C on the board
   it does not glow (GLW-15), and the glow plug part cannot be judged.
4. Fan sweep: Fan min held 5 s, the ramp to Fan max (`0x11`) at 5 % a second (FAN-11), Fan max held
   5 s. The plug cools in the air.
5. Pump: one stroke, the fan at Fan max.
6. Purge: the fan at Fan max for 10 s, then off.

- `CHECKUP_START(A5)`: over Bluetooth only (`28`); `23` without `A5`. The board's USB port starts it
  too, for provisioning: the line `checkup a5` (source 12), with every start check but the set-up
  (`2D`): the safety MCU runs it on its default parameters, and at its end the board clears the plug
  type that the plug check stored, at any end. `checkup stop` stops it, `checkup` reads it; each
  answers one log line, `CHECKUP {"record","refused"}`: the `CHECKUP_STATUS` bytes in hex, and null
  or `{"code","text"}`: the command's refusal, else the last start's (the board's result code, or the
  safety MCU's reason from byte 2), kept until the next start. Refused as any start from off
  (`20` not off, still hot, a latched fault, the supply, the fuel stop, an update, the start checks'
  own texts); a refusal of the safety MCU comes as event `0A`, and the check up ends with why 3.
  State's mode is 4 from the start to the end.
- `SET_MODE` off, from anyone, stops it at once (why 1). Heat mode, power and target do not touch it;
  `SET_MODE` heat or fan only answers `20` until it ends.
- A fault stops it as any run (a fan that stalls or does not spin up, a plug or pump fault, the
  supply), with no retry: why 2.

`CHECKUP_STATUS` answers 40 bytes, readable at any time. The result stays until the next check up or
a board restart. Unknown values: `0xFFFF` (u16), `0x8000` (i16).

| Byte | Type | Content |
|---|---|---|
| 0 | u8 | step: 0 none since the board started, 1 self-test, 2 fan, 3 glow plug, 4 fan sweep, 5 pump, 6 purge, 7 done, 8 ended early |
| 1 | u8 | with 8, why: 1 stopped, 2 a fault, 3 the start was refused; else 0 |
| 2 | u8 | with why 2, the heater fault (Telemetry's fault codes); with why 3, the safety MCU's why (event `0A`); else 0 |
| 3 | u8 × 5 | verdicts: self-test, fan, glow plug, temperature sensors, pump. 0 not judged yet, 1 fine, 2 look again, 3 cannot judge (the check up ended first, or no reading) |
| 8 | u16 | the self-test's failed checks (bits as `self_test` in State); 0 until the self-test ends |
| 10 | u16 | Fan min: the speed asked, rpm |
| 12 | u16 | ...the speed measured, rpm: the mean of the hold's last 3 s |
| 14 | u16 | Fan max: the speed asked, rpm |
| 16 | u16 | ...the speed measured, rpm |
| 18 | u16 | the fan current at Fan max, 0.01 A |
| 20 | u16 | the glow plug's resistance, mΩ: the supply over the first pulse's current |
| 22 | u16 | the plug current in the last pulse, 0.01 A |
| 24 | u16 | the plug voltage in the last pulse, 0.01 V |
| 26 | u8 | the plug type its resistance says: 0 neither, 1 a 12 V plug (under 0.8 Ω), 2 a 24 V plug (1.1-2.6 Ω) |
| 27 | u8 | 1: the plug-type warning (GLW-13: a 24 V plug on 12 V, or a warm plug with no stored type) |
| 28 | i16 | the heat exchanger at the start, 0.1 °C |
| 30 | i16 | the board temperature at the start, 0.1 °C |
| 32 | u16 | the stroke's peak current, mA |
| 34 | u16 | the lowest supply during the check up, 0.01 V |
| 36 | u16 | the pump line: the peak a stroke must reach, mA (PMP-15) |
| 38 | u8 | the fan line: % of the speed asked |
| 39 | u8 | 0 |

The verdicts:

- Self-test: fine with no failed check; look again with one (the check up stops there).
- Fan: fine when both holds measure within the fan line (byte 38) of the speed asked (CHK-2); look
  again otherwise, or when a stall or a fan fault ended it.
- Glow plug: fine when the plug check passes; look again on its warning or refusal (a resistance in
  neither range: open, shorted or the wrong plug), or a glow fault.
- Temperature sensors, from the start's readings: fine when both read and the heat exchanger is below
  40 °C or within 10 K of the board (GLW-11); look again when one is open or out of range, or the heat
  exchanger is below 0 °C and more than 20 K under the board (OVH-6); 3 cannot judge: the heat
  exchanger is still warm (40 °C or more, and more than 10 K above the board).
- Pump: fine with one stroke at or above the pump line (byte 36); look again otherwise, or on a pump
  fault.

## Wi-Fi transport (WebSocket)

Once the user has put the board on their network ([Wi-Fi setup](#wi-fi-setup-from-the-app)), it
runs an HTTP server on port 80. Its WebSocket is the phone apps' Wi-Fi transport:

| Route | |
|---|---|
| `GET /api/v1` | WebSocket upgrade, subprotocol `flamekeeper.v1` |

The phone apps send the same command bytes over it and get the same records as over Bluetooth.
The board's page and the HTTP API are described in their own section,
[HTTP API and the board's page](#http-api-and-the-boards-page). The board answers only requests
whose `Host` header is its IP address or its mDNS name (`<name>.local`), otherwise `421`, so a web
page open in a browser on the network cannot reach it through DNS rebinding. A WebSocket handshake
is refused (no `101`) unless its `Origin` header is absent (a native client) or the phone apps' web
view (`capacitor://localhost` on iOS, `https://localhost` or `http://localhost` on Android). A web
page, the board's own included, therefore cannot open a WebSocket to the board. The board
advertises `_flamekeeper._tcp` over mDNS (TXT: protocol major, board), so apps find it on the
network as they find it over Bluetooth by the service UUID.

The connection is plain HTTP; the protocol encrypts and authenticates every frame itself
([below](#what-this-protects)). That keeps the same frames usable through the internet relay,
which only forwards bytes it cannot read.

### Frames

Every WebSocket message is one binary frame: a one-byte record type, then the record. Types
`01`-`05` are the low byte of the matching characteristic UUID, and the records are byte for byte
the Bluetooth ones.

| Type | Direction | Content | When |
|---|---|---|---|
| `01` | board → app | Info, in the clear | on connect, and whenever it changes |
| `10` | board → app | Hello: 16 random bytes (the board's nonce), in the clear | on connect, after Info |
| `11`, `12` | both | sign-in messages, below, in the clear | |
| `02` | board → app | State, encrypted | once signed in, then on change (at most 4 per second) |
| `03` | board → app | Telemetry, encrypted | once signed in, then as the Telemetry notification |
| `04` | app → board | Command, encrypted | once signed in |
| `05` | board → app | Result and events, encrypted | the answer to each command, and the unsolicited events |

**Encrypted frames:** type byte (in the clear, authenticated) ‖ AES-128-GCM ciphertext of the
record ‖ 16-byte tag. The nonce is the direction's 4-byte salt ‖ a 64-bit little-endian frame
counter that starts at 0 in each direction and is not sent (TCP keeps frames in order). A frame
that does not verify, a text frame, an unknown type, a command before signing in or a second
sign-in closes the connection (close code 1008).

Results are not queued as on Bluetooth, but apps still wait for a command's result before sending
the next one, so they behave the same on both transports. The board takes a set number of
WebSocket connections at once (its `max_sessions` setting, 4 by default); one that has not signed
in after 30 s is closed; a WebSocket ping every 20 s finds dead ones.

### Wi-Fi keys

Over Wi-Fi a phone app signs in with a **Wi-Fi key**: a 16-byte id and a 32-byte secret from the
board's hardware RNG, kept in NVS. The board keeps a table of 8, one per bonded phone:

- **Obtained** over Bluetooth, from a bonded phone (`WIFI_KEY`). The user enters nothing more: the
  PIN was entered once, for Bluetooth pairing. The answer is u8[16] id, u8[32] secret, then u8
  slot: the key's place in the table, 0-7 (`FF` unknown). A new key for the same phone keeps its
  slot. The event log names a relay session's phone by this slot (kind 14), so an app knows its
  own sessions.
- **Kept by the app** in the iOS Keychain or Android Keystore.
- **When the table is full**, keys of phones no longer bonded are dropped first; a bonded phone is
  not refused.
- **Revoked by** `FORGET_ME`, its bond dropped to make room for a new phone, or a factory reset.

A connection signed in with a key that is then revoked is closed at once. A sign-in, good or
failed, changes nothing on the board.

A bonded phone asks for its key right after pairing, so from then on it uses Bluetooth or Wi-Fi,
whichever reaches the board. One key per bond: asking again replaces it. The key crosses no
network: the Bluetooth link is encrypted with the bond.

### Sign-in with a key

| Step | Frame | Content |
|---|---|---|
| 1 | `10` board → app | the board's nonce Nb (16 bytes) |
| 2 | `11` app → board | u8 method 0 ‖ key id (16) ‖ the app's nonce Na (16) ‖ HMAC-SHA256(secret, `"fk1 app"` ‖ Nb ‖ Na) |
| 3 | `12` board → app | u8 result (`00`, or `24` key unknown) ‖ on `00`: HMAC-SHA256(secret, `"fk1 board"` ‖ Nb ‖ Na) ‖ u8 the key's slot (0-7, as `WIFI_KEY` gives it; read it after the HMAC matched) |

The app checks the board's answer, so it knows it reached the board that issued its key and not
something else on the network. Both sides then derive the session keys: HKDF-SHA256(key = secret,
salt = Nb ‖ Na, info = `"fk1 session"`) gives 40 bytes: the app → board key (16), the board → app
key (16), and the two 4-byte nonce salts (app → board first). The board then sends State and
Telemetry. Any other sign-in method closes the connection.

### What this protects

- **Someone who listens** to the network learns nothing: not a key, not the commands or the
  state.
- **Someone who can change traffic** (a compromised device on the network, a hostile access point)
  cannot sign in, cannot forge, replay or reorder frames, and cannot pose as the board to a phone
  app. They can cut connections.
- The board is for the home network. Reaching it from outside goes through the
  [internet relay](#internet-relay), never through a forwarded port.

## Wi-Fi setup from the app

A new board has Wi-Fi switched off until the user sets it up from the app over Bluetooth, with the
network name and its password; the app can change them later. There is no fallback access point,
no captive portal and no Improv. A board with no Wi-Fi settings, or after a factory reset, does not
use its Wi-Fi radio at all.

| Op | Over | Arguments | Result data |
|---|---|---|---|
| `50` WIFI_STATUS | both | | u8 state (as Info byte 5) ‖ i8 signal, dBm ‖ u8[4] IPv4 address ‖ u8 n ‖ the host name, n bytes (ASCII, at most 31; always given, whatever the state: the board answers at `<host>.local` and serves `ws://<host>.local/api/v1`) ‖ SSID (the rest) |
| `51` WIFI_SET | both | u8 SSID length (1-32) ‖ SSID ‖ u8 password length (0 open network, 8-63) ‖ password | |
| `52` WIFI_OFF | both | | |

- `WIFI_SET` answers `00` at once, then, half a second later, the board drops its current
  connection and tries the new network. Event `05` follows: connected (with the address) once the
  board has connected again, on the new network, or failed. **A change never strands the board:**
  the old settings stay until the new network connects, and if it has not within 60 s the board
  goes back to them. They are also kept in flash during the trial, so a restart in the middle of it
  goes back to them too.
- Over Wi-Fi, the app's own connection drops when the board switches networks. The app finds the
  board again by mDNS on the new network, or over Bluetooth, and reads `WIFI_STATUS`.
- The Wi-Fi password is never readable back, over any transport or in Home Assistant.
- `WIFI_OFF` forgets the network and switches Wi-Fi off; Home Assistant, the board's page and
  Wi-Fi apps lose the board until it is set up again. The app asks the user first.

## HTTP API and the board's page

A small HTTP API on the board's port 80, for people who automate with curl, Shortcuts or Node-RED
and for their own clients, and the board's own web page, which uses it. Both are **one switch, off
by default**, set from an app (`HTTP_API_SET`). The apps' WebSocket (`/api/v1`) does not depend on
it.

**The definition.** Every endpoint, its parameters (types, units, ranges), the status fields and
the errors are declared once, in `esp32/components/flamekeeper/http_api_table.h`. The board routes
and checks requests from that table, and a host tool writes the OpenAPI 3.1 description from the
same table to [`esp32/api/openapi.json`](esp32/api/openapi.json); the host tests fail when the
committed copy is stale (`tests/run.sh --write-api` writes it again). That file is the reference for
the endpoints; this section gives the rules around them.

**Endpoints** (under `/api/http/v1`): `GET /status` (state, live readings, the current run, fault,
alerts, fuel and the limits the board enforces), `POST /mode` (off, heat or fan, with optional
`minutes` for the run's end), `POST /heat-mode`, `POST /power`, `POST /target`, `POST /room-temperature`, `POST /alerts/clear`
and `POST /update` ([a signed firmware image](#updates-over-the-http-api)). Bodies and answers are JSON,
except that image; temperatures are °C. Never through it:
priming, fault reset, a carbon buildup reset, a new glow plug, heater parameters, and every
access or security setting (Wi-Fi, Home Assistant, the relay, push, the PIN, the API's own switch,
its token and whether it is required).

**The token.** One token, 16 bytes from the board's RNG, shown as 22 characters (base64url, no
padding), sent as `Authorization: Bearer <token>`, never in the URL. `HTTP_API_TOKEN_NEW` makes one
and replaces the old one at once; `HTTP_API_TOKEN_REVOKE` and switching off delete it, as does a
factory reset. The board keeps the token in NVS. The board's page asks for it once (pasted from the
app) and keeps it in the browser. Anyone who
sees the traffic on the local network can copy it: plain HTTP is accepted for this API, and the
app says so next to the switch.

**No token required.** An app can set that the API and the page need no token
(`HTTP_API_TOKEN_REQUIRED` 0): then everyone on the local network can read the heater, control it
and install a signed firmware image. The token is required by default, also after an update from a firmware without the setting. It
is required again after the API goes off and on, and after a factory reset. While no token is
required:

- the board ignores an `Authorization` header, right or wrong, so a client that sends one continues
  to work;
- the token stays saved. It works again when the token is required again. `HTTP_API_TOKEN_NEW` and
  `HTTP_API_TOKEN_REVOKE` work as before and do not change the setting;
- every `POST` must have `Content-Type: application/json`, else `400` `bad_parameter` (`/update` has
  its own type, always). A form on another website cannot send that type;
- the `Host` and `Origin` checks below apply unchanged;
- the page opens with no token prompt.

**Every write is an app's command.** Each endpoint but `/update` becomes the opcode an app sends (`SET_MODE`,
`RUN_UNTIL`, `SET_HEAT_MODE`, `SET_POWER`, `SET_TARGET`, `ALERTS_CLEAR`) through the same command
handler, with source 9 ("Web page or API"). So it meets the same checks and refusals; a refusal is
`409` with the result code and its text. A run started here has no Home Assistant failsafe, like an
app's.

**Errors** are JSON, `{"error": <name>, "text": ...}`, with a name a client can test:
`bad_parameter` 400, `bad_token` 401, `other_origin` 403, `no_such_endpoint` 404,
`upload_stalled` 408, `refused` 409, `wrong_host` 421, `too_many_wrong_tokens` 429, `off` and `busy` 503. While switched off
every API path answers `503 off`, before any token check. Wrong tokens and codes are paced for the
whole board: at most 5 a second, then `429` (a 128-bit token cannot be guessed, so there is no
lockout that would let anyone block the right one).

**Other websites.** As for the WebSocket, the `Host` header must be the board's name or address
(`421` otherwise, against DNS rebinding). A request with an `Origin` other than the board's own page
is refused (`403`); a browser never sends the token header by itself, and the board answers no
CORS preflight. The answers have `Cross-Origin-Resource-Policy: same-origin`. So another website
that is open in a browser on the same network cannot read the status, send a command or send an image, also
with no token required.

**The page.** While the switch is on, `GET /` serves the board's page (`esp32/web/`, embedded at
compile time by `flamekeeper_net/web_page.py`, about 12 KB gzipped). It is one page with no outside
file, light or dark as the system, and it uses only this API. Its content security policy
allows only the board's own origin and the page's inline script by its sha256, computed when it is
embedded; inline event handlers are refused at build time. While the switch is off, `GET /`
answers `404` with one line: "This board's web page is off. Switch it on in the Flamekeeper app:
Settings › API." Every other path answers a bare `404`.

**Requests and the main loop.** The HTTP server's task hands one request at a time to the main loop
and waits up to 2 s for the answer (`503 busy` otherwise). Requests use the server's sockets
(`http_sockets`), not the WebSocket session limit; a body over 512 bytes is refused. Only
`POST /update` is different: a task of its own reads the image, so the other connections continue.

## Home Assistant on demand

Home Assistant is off on a new board and is switched on from the app (capability bit 6).

| Op | Over | Arguments | Result data |
|---|---|---|---|
| `60` HA_STATUS | both | | u8 state (as Info byte 6) |
| `61` HA_SET | both | u8 0 off, 1 on | |
| `62` HA_KEY | both | | the 32-byte API encryption key (the app shows it as base64 and a QR code) |
| `63` HA_KEY_NEW | both | | the new key; Home Assistant must be given it again |

- **Off** means ESPHome's API does not listen and mDNS does not announce it, so Home Assistant
  neither finds nor reaches the board. The Home Assistant failsafe then never applies (no run can
  start from Home Assistant), and the "Home Assistant" room temperature source has no reading.
- **Switching on** creates the API key on the board if there is none and shows it in the app. The
  user adds the board in Home Assistant (it is announced over mDNS) and pastes the key there.
  Because the board already has a key, nobody else on the network can add it first.
- Switching on or off restarts the board (ESPHome's API cannot start or stop while running), so
  `HA_SET` is refused while the heater is not off (`20`).
- Over Bluetooth Info is not notified, so an app follows the state (waiting → connected) with
  `HA_STATUS`.

## Pairing and security

### Mechanism

- **LE Legacy pairing, passkey entry**, MITM protection required, bonding; the link is encrypted
  with AES-CCM. The board does not offer LE Secure Connections, so a phone falls back to Legacy;
  a pairing without MITM protection (Just Works) is refused.
- **Passkey entry, the board as "display only".** The phone shows a 6-digit entry box; the
  passkey is the board's [PIN](#the-pin).
- **At any time.** A new phone may pair whenever it likes, the bond table full or not; there is no
  pairing window to open. Nothing the board remembers refuses a phone that proves the PIN.
- **Rate limit.** Pairing attempts are counted for the whole board, never per address (an
  attacker changes address freely). After an accepted pairing request the next waits 2 s, so
  pairings started side by side are slowed too. The first three failed pairings (a wrong PIN, or
  any other failure of a pairing the board accepted) since the last good one cost 2 s each, so a
  typing mistake costs nothing; each further one makes the next pairing wait 10 s from that
  failure, doubling each time up to 5 minutes. A good pairing, or an hour without a failure,
  clears the count. The count is kept in memory only: a restart or power cycle clears it. A request
  that comes too soon is refused at the security request (`esp_ble_gap_security_rsp(..., false)`);
  the phone sees a failed pairing and can try again once the wait is over. While a wait from
  failures runs, Info flags bit 0 is set and Info offset 14 counts down its seconds, so an app can
  tell "too many wrong PINs, wait N" from a wrong PIN (the phone's own error is the same for both).
  A bonded phone reconnecting only encrypts with its stored key, so it is never delayed. The
  numbers are named constants (`PAIRING_LIMITS` in `esp32/components/flamekeeper/pairing.h`).
- **Pairing again.** A phone that forgot the board in its own settings pairs again with the PIN
  over its old bond (Legacy over Legacy). `FORGET_ME` therefore keeps the bond: a phone whose
  user removed the board in the app, but whose OS still holds the bond, reconnects without the PIN
  and asks for a new key (`WIFI_KEY`) as after a pairing; one whose user also forgot the board in
  the OS settings pairs again with the PIN. Dropping the board's bond instead would leave a phone
  that still holds its own unable to connect until its user forgets the board in the OS settings. A bond made before this board used Legacy pairing (LE
  Secure Connections, recognised by its key's zero EDIV and Rand) cannot be paired over (the stack
  refuses the downgrade), so when its phone asks to pair, the board removes that bond and the
  phone's Wi-Fi key and refuses that one request; the phone's next try pairs afresh. That refusal
  does not count toward the rate limit.
- **Bond table:** 8 phones. When a new phone completes a pairing with the table full (the stack
  keeps one spare place for it), the board drops the phone that connected longest ago, with its app
  keys; the phone just paired is never the one dropped. Nothing is dropped before a pairing has
  succeeded, so nobody without the PIN can push a phone out. The board remembers which bonded
  phones connected most recently in NVS, as a list of bond addresses that is written only when a
  phone other than the most recent one connects (one phone in daily use writes nothing); a bond
  missing from the list counts as the oldest.
- Bonds, keys, the user's PIN, the Wi-Fi password and the Home Assistant key live in NVS and survive
  firmware updates. A factory reset clears them.

Why Legacy and a rate limit: with a fixed passkey, LE Secure Connections gives away one bit of it
per failed attempt (the passkey is confirmed bit by bit), so about 20 tries reveal it and no rate
limit helps. In Legacy passkey entry the phone must commit to a whole PIN before the board reveals
anything, so each attempt is one guess in a million and failures do not add up to anything; the
rate limit then keeps guessing slow. Legacy's own weakness is accepted for now: someone who records
a pairing over the air, or tricks a user into pairing with a fake board, can work out the PIN from
it.

### The PIN

The board ships with a 6-digit PIN printed on its label; a factory reset brings the same PIN back;
the user can change it from the app; Home Assistant does not show it. The PIN is the Bluetooth
passkey. It only lets new phones in: phones already paired keep working when it changes.

**Derivation.** The serial is not secret (it is on the label, in the Device Information service
and in Home Assistant), and anything in the firmware is in every update image, so the PIN cannot be
a function of the serial alone. Instead:

1. Production holds a **master key** on the provisioning machine. It is never on a board, in the
   firmware or in this repository.
2. For each board, production writes the serial into an eFuse user-data block and burns
   **board key = HMAC-SHA256(master key, serial)** into an ESP32-C6 eFuse key block with purpose
   `HMAC_UP`. Software cannot read that block: only the C6's HMAC peripheral can use it, so not
   even a malicious firmware update can copy it out.
3. **Label PIN** = HMAC(board key, `"fk1 pin"` ‖ counter), reduced to 000000-999999 without bias
   (rejection sampling). The board computes it with the HMAC peripheral (`esp_hmac_calculate()`);
   production computes the same value from the master key and the serial, and prints it on the
   label with a QR code (`flamekeeper://pair?s=<serial>&k=<PIN>`).
4. A lost label can be recomputed by whoever holds the master key, from the serial.
5. The board logs a **key check**, the first four bytes of HMAC(board key, `"fk1 key check"`), in
   hex. Production computes the same value and compares, which proves the burned key without a
   pairing. It tells nothing about the PIN. `esp32/tools/provision.py` does these steps.

**A board with no board key** (not provisioned yet) has the fixed PIN 123456. The board never
logs a PIN. Its label (`provision.py label --no-key --board N`) has the same QR text, with `BOARD-N`
in place of the serial.

**Changing it:** `PIN_SET` from any app that is in. The new PIN is kept in NVS and used for new
pairings from then on; Info byte 2 bit 1 says it was changed. A factory reset deletes it, so the
label's PIN applies again.

### Setup

A heater must be set up before it runs. Until it is (Info flags bit 2), the board refuses every
start, heat, fan only and priming, from every source (the apps, Home Assistant, the HTTP API,
timers, frost protection, the board's own controls), with `2D` "set up needed: finish the heater's
setup in the app"; off and stop are always accepted. Its specifications read "not known" (`PARAM_GET`
flags bit 0 clear) until then: Pump size (`0x130`), Low battery cut-off (`0x160`), Altitude fuel
trim (`0x120`), and the heater's fuel rate and fan speed, low and high. The board holds no presets: the apps do. Home Assistant has a "Setup" text
sensor ("Set up", or the reason a run needs setup first). A factory reset makes the board not set up
again, unless its own configuration says it is (a board set up before it left the bench).

`SETUP` writes them all at once, every value checked first; any value out of range writes nothing:

| Offset | Type | Value |
|---|---|---|
| 0 | u16 | fuel rate low, 0.01 Hz |
| 2 | u16 | fuel rate high, 0.01 Hz |
| 4 | u16 | fan speed low, rpm |
| 6 | u16 | fan speed high, rpm |
| 8 | u16 | pump size, 0.0001 mL per stroke |
| 10 | u16 | low battery cut-off, 0.1 V (0 off) |
| 12 | u8 | altitude fuel trim, 0 off, 1 on |

The board takes either system and needs no setting for it: it measures the supply. **A supply
above 18.0 V is a 24 V system**, otherwise 12 V (from the supply reading, Telemetry offset 4); an
app that names the system uses this same rule.

Refusals: `12` naming the value and its range (a heater value in its parameter's own range and step;
low must be below high), `20` the heater is not off, `21` it does not answer, `22` setting changes are
staged (save or discard them first) or an update runs. Accepted, the board writes its own settings,
stages the heater's fuel rate and fan speed and applies them: `00` when the heater has none of these
(it is set up at once), `01` while the heater saves them. Event `09` gives the outcome: `00` set up;
otherwise the heater refused or did not confirm within 60 s, and the board stays not set up (send
`SETUP` again). Which heater parameters hold the fuel rate and fan speed is the board's own (the
pump and fan settings `GAUGE_MARKS` reads).

**Checked at every start.** From off, every start (heat, fan only, priming) compares the low
battery cut-off with the supply the board measures: a cut-off of 18.0 V or more is a 24 V system's,
below it a 12 V system's, and one for the other system (it would never trip, or never let the heater
start) is refused with `2E`, naming both ("Low battery cut-off is 11.5 V but the supply reads 25.1 V:
correct it in Settings"). With the cut-off off, or no supply reading, it does not check. A running
heater is never affected. There is no glow plug voltage setting: a heater with a safety MCU finds
the plug's type itself: at a cold start, or at any start that reads below 1.1 Ω (only a 12 V plug
reads that low). A plug it does not recognise refuses the start (fault reason 19, "glow plug not
recognised"); a 24 V plug on a 12 V supply, or a warm start on a 12 V supply before the type is
found, starts with alert bit 12.

### Pump size

`PUMP_SIZE_SET` sets Pump size (`0x130`, the same raw value: 0.0001 mL per stroke) with u8 how:

- **0:** the same as `PARAM_SET 0x130`: keep the current settings. The heater's fuel rates stay as
  they are.
- **1:** prorate the settings to the new pump. The board also sets the heater's Pump min and Pump
  max (the parameters `GAUGE_MARKS` reads) and Prime rate to old x old size / new size, at each
  parameter's step, so the fuel per hour stays the same. Pump min and max are checked first (each
  in its range, min below max): one out of range writes nothing. The prime rate is held to its
  range (it only fills the line). With the heater off, the board stages them and applies them (the
  heater saves them), and sets the size only when the heater confirms. A refused apply sets nothing.

Answers: `00` (how 0, or a heater that confirms at once), `01` while the heater saves the rates
(event `01`, parameters applied, gives the outcome; the size follows it, with event `03` for
`0x130`). Refusals: `12` naming the size or the rate, or how above 1; `13` the heater has no pump
rate parameters, or the pump size is not known yet (a heater not set up); `20` the heater is not
off; `21` it does not answer; `22` setting changes are staged, or a setup or update runs. Fuel per
hour is the app's to show: L/h = Hz x pump size (mL per stroke) x 3.6.

### Factory reset

Two ways start it, with the same effect. With the board running, hold BOOT 10 to 30 s and let go
(the reset starts on release; held through a reset or power-up, BOOT is the ESP32's download mode
instead): the board stops the heater, then restarts. Or a phone paired over Bluetooth sends
`FACTORY_RESET` with `A5` (the app asks the user first). It is refused:

- over Wi-Fi, the relay or the HTTP API (`28`): only a phone paired with the PIN, within Bluetooth
  range, resets the board; Home Assistant has no factory reset;
- without `A5` (`23`);
- unless the heater is off and stopped (`20`): not in a heat run or fan-only, a run a wired input
  started, starting, stopping, cooling down or priming;
- during a firmware update (`22`): the heater's, a board update being installed, or a new board
  firmware in its first minute (a restart then would roll it back). A board firmware upload still
  being received is dropped.

Accepted, it answers `00`, and about 3 s later (up to 8 s, see Settings below) the board restarts;
a repeat before then answers `00` too. The phone that sent it has lost its bond and keys like every
other: its app removes the board, and its own Bluetooth bond is stale, so the user forgets the board
in the phone's Bluetooth settings before pairing again with the label's PIN. What the reset clears:

- **Access:** every Bluetooth bond and Wi-Fi key deleted, the PIN back to the label's, Wi-Fi
  settings deleted and Wi-Fi off, Home Assistant off and its key deleted.
- **Settings:** every board setting back to its default (heat mode, power, target, room
  temperature source, thermostat tuning, altitude trim, fuel and fan trims), and the safety MCU's
  heater parameters back to its defaults, since they are stored on the board. The board waits up
  to 8 s for the safety MCU to confirm; without that it asks again after the restart, every 10 s,
  until the MCU answers. A heater whose parameters are not kept on the board owes nothing.
- **Setup:** the board is not set up again ([Setup](#setup)), unless its own configuration says it is.
- **Everything else it stored, cleared too:** timers and frost protection, `START_AT`, the chosen
  Bluetooth thermometer, the time zone, the fuel meters and tank level, the lifetime and
  maintenance counters (glow plug baseline, carbon buildup), the event log, the relay's key pair and
  settings, the push settings. Only the firmware is kept, and the clock until the next power cut.

### What an app that is in can do

Everything Home Assistant can do through the entities listed above, plus the Wi-Fi settings, the
PIN, the Home Assistant switch and key, and board firmware updates (from the app over Bluetooth only). All phone apps
are equal; there are no roles.

### Home Assistant failsafe

The failsafe applies only to a run that was **started from Home Assistant**. Such a run stops when
Home Assistant has been unreachable for 15 minutes. A run started from an app or from the board's
own controls runs until someone stops it, whether or not Home Assistant is there.

- A run's source is the source of the command that started it (off → heat, fan or priming). Later
  changes (power, target) from any source keep it. A new start after the heater is off
  sets it again.
- The source is not kept over a restart: after a restart the board never resumes heating anyway.

## Automatic starts, fuel and alerts

The board does these itself, so they work with no app connected; the app sets them up and shows
them.

### Settings (board settings in the parameter table)

| Id | Name | Unit | Range, default | Group, level |
|---|---|---|---|---|
| `0x130` | Pump size | mL per stroke, 4 decimals | 0.0100-0.0800, 0.0220 | Fuel use, advanced |
| `0x131` | Tank size | L, 1 decimal | 0-200.0, 0 = no tank tracking | Fuel use, basic |
| `0x132` | Low fuel alert at | % | 0-50, 20 (0 = none) | Fuel use, basic |
| `0x133` | Stop the heater at | % | 0-50, 10 (0 = never) | Fuel use, basic |
| `0x140` | Frost protection | on/off | off | Frost protection, basic |
| `0x141` | Frost protection temperature | °C, 1 decimal | 1.0-15.0, 5.0 | Frost protection, basic |
| `0x142` | Frost protection stop above | °C difference, 1 decimal | 0.5-10.0, 3.0 | Frost protection, basic |
| `0x143` | Frost protection power | % | 1-100, 50 | Frost protection, basic |
| `0x151` | Home Assistant temperature offset | °C difference, 1 decimal | -5.0-+5.0, 0 | Room temperature, advanced |
| `0x152` | Bluetooth thermometer offset | °C difference, 1 decimal | -5.0-+5.0, 0 | Room temperature, advanced |
| `0x153` | Wired sensor temperature offset | °C difference, 1 decimal | -5.0-+5.0, 0 | Room temperature, advanced |
| `0x154` | Intake air temperature offset | °C difference, 1 decimal | -10.0-+10.0, 0 | Room temperature, advanced |
| `0x155` | Web API temperature offset | °C difference, 1 decimal | -5.0-+5.0, 0 | Room temperature, advanced |

The pump size default is 0.022 mL per stroke (one stroke per Hz), the pump most heaters come with,
2 kW heaters too. "Max heater power in temperature mode" is **Thermostat max power** (`0x113`, basic): the most
power the thermostat asks for, lower for a quieter heater.

### Clock

Timers, scheduled starts and the day and 30-day meters need the local time. The board keeps
UTC from three sources and its own time zone as a setting.

**The time zone** is the board's setting: a POSIX `TZ` string the board runs on (so daylight saving
changes happen without a phone), with the zone's IANA name beside it as a label. `TIME_ZONE_SET`
sets both; the app sends it when it sets up a board that has no zone, from its time-zone setting,
and from the schedule page's Sync. On connecting, a phone sends it only to refresh the rule of the
zone the board already has: when the board's IANA name is the one the phone would send but its
offsets or next change no longer match the phone's rules (a POSIX string describes one year's
pattern, and some zones change theirs), the app sends the same name with a fresh POSIX string, and
only if that string differs. A zone of another name is never set because a phone connects. Timers and `START_AT`
are in the heater's local time in that zone, whatever zone a phone is in; changing the zone keeps
each timer's wall-clock time. With no zone set the board runs on UTC. A factory reset clears it.
Home Assistant never sets it.

**The time** comes from NTP while Wi-Fi is up (asked at start and every hour), Home Assistant while
it is connected, and every app connection (`CLOCK_SET`), ranked in that order: a source sets the
clock unless the clock is trusted and a higher-ranked one set it within the last 24 hours. All three
give UTC. The clock survives a board restart (an update, a crash), but the time kept over a restart
holds no rank: any source corrects it at once. Over a power cut, the board keeps
the last trusted time (saved every 10 minutes) and restores it as an **estimate**: it keeps the event
log and the history in order, but timers, `START_AT` and `RUN_UNTIL` do not run on it (alert bit 5
while timers are on) until a real source sets the clock. Timer starts missed meanwhile are logged
(kind 15) when it does, and are not started late. A correction during a run keeps the minutes left of
its end (`RUN_UNTIL`, a timer's run).

The event log gets "clock set" (kind 13) when the clock was unknown or estimated, or moved by more
than 60 s; routine syncs are not logged.

- `CLOCK_SET`: u32 UTC Unix seconds. Refused with `12` for a time before 2025.
- `TIME_ZONE_SET`: u8 n, a POSIX `TZ` string such as `CET-1CEST,M3.5.0,M10.5.0/3` (quoted names for
  zones whose abbreviations are not letters: `<+0530>-5:30`) ‖ u8 m, the IANA name (`Europe/Berlin`;
  printable ASCII, a label the board does not read). Refused with `12` for a string the board cannot
  read or a length out of range.
- `CLOCK_GET` answers: u32 UTC (0: not known) ‖ u8 source (0 none, 1 an app, 2 Home Assistant, 3 NTP,
  4 the time saved before a power cut) ‖ u8 flags (bit 0 the clock is trusted, bit 1 a zone is set)
  ‖ i32 the zone's offset from UTC now, s (daylight saving included) ‖ u32 its next transition, UTC
  (0: none within a year) ‖ i32 the offset after it, s ‖ u8 n, the POSIX string ‖ u8 m, the IANA name.

**Same zone as the phone** (the schedule page's warning and Sync): the IANA names are equal, or the
offset now, the next transition and the offset after it all equal the phone's own. Never the POSIX
text: two spellings of one rule differ.

### Fuel meters and tank

The board counts fuel from the pump: every pump stroke (one per Hz) is "Pump size" mL.
Burner time counts while the heater is starting or heating; glow plug time while the plug draws
power. Priming counts as fuel but not as burner time.

`METERS` returns 23 × u32, fuel in mL and times in seconds:

| Offset | Field |
|---|---|
| 0, 4, 8 | this run (or the last one, while off): fuel, burner time, glow plug time |
| 12, 16 | last 30 days (today and the 29 days before): fuel, burner time |
| 20, 24, 28 | lifetime: fuel, burner time, glow plug time |
| 32 | fuel used since the tank was last set (`TANK_SET`) |
| 36 + 8 × i | day i, today first (0 today, 1 yesterday, .. 6): fuel, burner time |

A day is a local date, midnight to midnight in the board's time zone. The app's rows: "Today" is
day 0, "7 days" the sum of days 0-6. The 30-day and day values are `0xFFFFFFFF` while the board
does not know the time (they need it to place fuel in days). Meters survive restarts (saved every 5 minutes while running
and at every stop). A factory reset clears them with everything else the board stored.

**Tank:** with a "Tank size", fuel left (State byte 21) is size minus the fuel used since
`TANK_SET`, in %. Setting a tank size where it was 0 counts the tank as full (the fuel burned
before tracking is not counted) and logs a tank set to 100 % from the board (source 3): the apps show it as
the fill time. `TANK_SET(100)` is "Tank filled" (Home Assistant: the Fuel tank filled
button); another value says how full it is now.

- At or below "Low fuel alert at": alert bit 0.
- At or below "Stop the heater at" (when not 0): a run is stopped and starts are refused, from
  every source, with `2F` "fuel too low to run: fill the tank, then tap Tank filled"; alert bit 1. Both
  clear with `TANK_SET` above them.

The estimate drifts with the pump (a few %): the app says "about".

### Frost protection

With "Frost protection" on, the board starts the heater when the room temperature falls to the
frost protection temperature, and stops it again once the room is "stop above" warmer:

- Only from off or fan only (no heat run or priming; out of fan only as [heat during fan only](#opcodes)), with a known room temperature, automatic starts armed, and
  every check a start from an app passes. Source 5 in State.
- The run is a power-mode heat run at "Frost protection power" (a fixed power, not the
  thermostat); it stops when the room reaches temperature + stop above, and the user's own heat
  mode, target and power are put back.
- No room temperature (the chosen source has no reading): no start, alert bit 6.
- An Off from a person during a frost run turns frost protection off (the setting), so it does
  not start again at once; the app shows it.

### Timers

8 slots, each a weekly timer (days and a start time) or a one-off (a date and time). Record, 15
bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | bit 0 enabled; bit 1 one-off (else weekly) |
| 1 | u8 | weekly: days, bit 0 Monday … bit 6 Sunday |
| 2 | u16 | weekly: start, minutes after local midnight (0-1439) |
| 4 | u32 | one-off: start, UTC Unix seconds |
| 8 | u16 | how long, minutes (1-1440); 0 until someone stops it |
| 10 | u8 | mode: 1 heat, 2 fan only |
| 11 | u8 | heat mode: 0 power, 1 temperature |
| 12 | u8 | power, 1-100 % (power mode, and the fan speed in fan-only mode); a heat-by-temperature timer does not use it and takes any value 0-100 |
| 13 | i16 | target, 0.1 °C (temperature mode) |

`TIMER_GET(slot)` returns u8 slot, u8 slots (8), the record (all zero: empty). `TIMER_SET(slot,
record)` stores one (`12` for a field out of range), `TIMER_DELETE(slot)` empties it.

- At its start (local time, needing the clock), a timer starts the heater as set, if it is off,
  automatic starts are armed, and every start check passes. Source 6. While the heater cools down
  from an earlier run it waits, until the end of its time.
- At the end of its time it stops the run, if that run is still its own, and the user's own heat
  mode, target and power are put back (as after a frost run). One whose how long is 0 has no end
  of its own: it runs until someone stops it (State byte 24 is 0), and may still start up to an
  hour after its time.
- A heat run or priming already on (from anyone): the timer does nothing, and stops nothing. So
  does fan only for a fan-only timer. A heat timer takes fan only over (from anyone): the fan
  stops, heat starts as [heat during fan only](#opcodes), and the run is the timer's.
- An Off from a person ends that occurrence; the timer stays.
- A one-off is disabled once its time has passed (run or not); weekly ones repeat.
- A board restart in the middle of a timer's time does not resume it.
- Timers enabled but the time not known: alert bit 5.

### Run end

`RUN_UNTIL(end)` (the app's "stop in X min") gives the current run an end, whoever started it (an
app, Home Assistant, the heater's own controls, a timer). At `end` the board stops it as a timer's
end does (stop source 6, not "stopped by itself"). State bytes 24-27 show the end; byte 23 still
names a timer only for a timer's run.

- Only while a run is on: otherwise `2F` "the heater is not running". An end needs the board's
  clock (`2F` without it; the app sets it on connecting), and must be in the next 24 hours (`12`).
- A new `RUN_UNTIL` replaces the end, a timer's included; `0` removes it (the run goes on until
  stopped).
- The run's end clears it, however it ends. A board restart stops the heater (stop-on-restart), so
  no end is kept over a restart.

### Start at

`START_AT(start, minutes, mode, heat mode, power, target)` (the app's "start in X min", the mirror
of `RUN_UNTIL`). The last 7 bytes are the timer record's, in its order. At `start` the board starts
a run in that mode as a one-off timer's start does (run source 6), and puts the user's heat mode,
target and power back after it. It stops the run `minutes` after `start`, as a timer's run ends;
minutes 0: no end, the run goes on until someone stops it. State bytes 33-38 show the start to
come; `START_AT_GET` returns the same 11 bytes `START_AT` takes (all 0 with none: read it when
byte 33 changes). Once it runs, bytes 24-27 show the end (0 with none) and byte 23 stays `0xFF`
(no timer slot). Automatic-start rules apply as for a one-off timer: none while disarmed, and a
refused or failed start disarms; a start that finds the heater still cooling down waits for it
until the run's end (with no end: up to an hour after `start`). A heat start that finds fan only
takes it over, as a heat timer does.

- Only while the requested mode is off: otherwise `20`. It needs the board's clock and automatic
  starts turned on (`2F` while disarmed: `AUTO_REARM` first); `start`
  ahead and within the next 24 hours, minutes 0-1440, and the mode fields as `TIMER_SET` checks
  them (`12`). `start` 0 cancels and is never refused (the other fields are not checked).
- One per board: a new one replaces it.
- Cleared when it starts its run, when any other run starts first (a phone, Home Assistant, the
  heater's controls, a timer, frost protection, a prime), and by a factory reset.
- Kept over a restart while still ahead. One whose time passed while the board was off or did not
  know the time is dropped, not started late.

### Automatic starts and problems

Frost protection and timers stay armed across a board restart and start fresh when due. When an
automatic start is refused or fails, or the heater stops by itself during an automatic run (a
fault, a flame-out), **both are disarmed** (State byte 20 bit 1, alert bit 3) until someone sends
`AUTO_REARM` (an app, or the Home Assistant button), or until a run a person started heats for 5
minutes without a break (OVH-13): a phone over any link, Home Assistant, the HTTP API, the heater's
own controls or a wired input; not a timer, frost protection or `START_AT`. The disarmed state
survives restarts. They never retry by themselves. A start that only waits for the cooldown is not
a failure.

### Alerts

State bytes 18-19, one bit per alert; event `08` goes to every app when one comes on, and a push
to the phones that want it ([Push notifications](#push-notifications)).

| Bit | Alert | Clears |
|---|---|---|
| 0 | fuel low (at or below "Low fuel alert at") | `TANK_SET` above it |
| 1 | fuel too low to run: stopped, starts refused | `TANK_SET` above "Stop the heater at" |
| 2 | burn problem: a heater fault, the heater stopped by itself, or the heat exchanger cooling while it burns on steady fuel (the flame may be failing; a fading flame stops the run); not in fan only or priming (bit 13) | `ALERTS_CLEAR` |
| 3 | automatic starts disarmed after a problem | `AUTO_REARM` |
| 4 | the Bluetooth thermometer has sent no reading for 10 minutes; or the wired sensor, the intake air or the HTTP API, the chosen room source, has none for 10 minutes (its own text; at once when the API is switched off after that time) | when it sends one |
| 5 | timers enabled, but the board does not know the time | when the time is set |
| 6 | frost protection on, but no room temperature | when there is one |
| 7 | battery low: the heater was stopped, starts refused | the supply 0.5 V above the cut-off |
| 8 | the glow plug's resistance has drifted: it may be wearing out | `ALERTS_CLEAR`, or `GLOW_NEW_PLUG` |
| 9 | the carbon buildup reached 100 %: "carbon buildup is high: run the heater above 200 °C for about 20 min" (the two settings' values) | the buildup at 0 again: burning hot, or `SOOT_RESET`; "Track carbon buildup" off |
| 10 | CO alarm: the heater was stopped | the heater's fault reset, once the air is clean |
| 11 | CO sensor fault: the heater runs without CO protection. It stops nothing and refuses no start | the sensor reading plausible again, and the fault reset |
| 12 | glow plug type: a run started with a plug warning, on a 12 V supply: a 24 V plug (it heats less), or a plug not checked cold since it was installed (on 24 V such a start is refused) | `GLOW_NEW_PLUG` |
| 13 | fault with the burner off: fan only, priming or the check up stopped by itself with a heater fault or a reason, such as a lost link to the heater (nothing burns in them, so no burn problem); the text "fan only stopped by itself (reason)", "priming stopped by itself (fault)" or "the check up stopped by itself (fault)", or a heater fault's text. A stop by itself with no fault and no reason raises no alert (the log has it) | `ALERTS_CLEAR` |
| 14 | safety chip update failed: the board's own update of the safety MCU (below) failed 3 times in a row; the text says whether the heater runs its previous firmware or cannot run until it succeeds. Rev A2 only | `HEATER_UPDATE` ("Try again") starts a new round and clears it while it tries; an update that works; the board's next start tries again |

`ALERTS_CLEAR(mask)` clears only the bits that say so (bits 2, 8 and 13); the others follow their
cause.

**The order of urgency**, most urgent first: 10, 11, 2, 7, 1, 13, 14, 12, 6, 3, 5, 4, 0, 9, 8. Every
display of more than one alert uses this order: Home Assistant's "Alerts" text sensor (the names
joined by ", ", for its own notifications), and the apps' banners and lists.

**Burn problem** detection: any fault the heater reports; the heater going to off by itself
during a run (not asked by anyone; in fan only or priming this is bit 13 instead, faults included),
such as the safety MCU's own flame-out stop (OVH-11); and a fading flame (a blocked
exhaust or air intake, fuel running out, coking), which smokes before any fault: the heat exchanger
15 °C below its highest reading of the last 5 minutes while the pump and the fan have been steady
for 10 minutes (no pump cut of more than 0.15 Hz, no fan rise of more than 10 %; it needs the
pump rate). If it then falls 25 °C below where the fading began, still on steady fuel, the board
stops the run (source board), raises the alert again with "the heater was stopped" and turns the
automatic starts off (bit 3), so frost protection or a timer does not start it into the same
fault. A recovery to within 7.5 °C ends the fading without a stop. (A heater burning normally at
steady fuel dips 5-10 °C every half hour or so: the 15 °C line stays clear of those.) The warning
and the stop each need two readings in a row (10 s apart) past their line, so one odd reading
neither raises the alert nor stops the heater.

### Bluetooth thermometers

Capability bit 7. The board listens for these thermometers' adverts (nothing to pair): BTHome v2
(Shelly BLU H&T and others; not encrypted ones), Xiaomi LYWSD03MMC and similar with the pvvx or ATC
custom firmware, Govee (H5072, H5074, H5075, H5101, H5102, H5104, H5174, H5177, H5179), SwitchBot
Meter, Meter Plus, Outdoor Meter and Meter Pro, RuuviTag (the RuuviTag and RuuviTag Pro in raw
mode, data formats 5 and 3, and in the older tags' "weather station" mode, formats 2 and 4; also
format 6), Qingping (CGG1, CGDK2, CGP1W and others), and Xiaomi models on their own firmware that
send their readings unencrypted (Mi Temperature and Humidity Monitor LYWSDCGQ; the LYWSD03MMC on its
own firmware encrypts them and needs the pvvx/ATC firmware). Listening is active: each thermometer's scan response (its
name, and for some makes the reading) comes with its advert. Its share of the radio's time is set
by the board's state: all of it while `SENSOR_SCAN` runs; with a thermometer
chosen 20 %, 50 % while its reading steers a heat run (heat by temperature, room source 2), and all
of it once the chosen one has been silent for 2 minutes (1 while it steers) until it is heard again
or lost; none with no thermometer chosen. The scan's period (156.875 ms) is no near divisor of the
usual advertising periods, so no thermometer stays unheard for long. A thermometer that advertises
every second or few shows up within seconds of a scan; one that sends once a minute (Shelly BLU H&T)
needs the scan to run a minute.

- `SENSOR_SCAN(seconds)`: 5-60 s: with no search running, starts looking for that long, with an
  empty list; during a search, moves its end to that long from now and keeps the list. 0 stops the
  search at once; the list stays. `00` at once; the app then reads the list with `SENSOR_FOUND` as
  it fills. An app that searches while its page is open sends `SENSOR_SCAN(30)` when the page opens
  and every 20 s, and `SENSOR_SCAN(0)` when it closes; a lost link ends the search within 30 s.
- `SENSOR_FOUND(index)`: u8 index, u8 count, u8 flags (bit 0 still scanning, bit 1 the chosen
  one), u8[6] address (as printed: `A4:C1:38:…` is `A4` first), u8 kind (1 BTHome, 2 Xiaomi with
  custom firmware, 3 Govee, 4 SwitchBot, 5 RuuviTag, 6 Qingping, 7 Xiaomi), i8 RSSI dBm, i16
  temperature 0.1 °C, u8 humidity %, u8 battery % (`0xFF` not in its adverts), then its name
  (UTF-8, at most 20 bytes; may be empty). With nothing found, index 0 returns just index, count 0
  and flags. Up to 16 are listed.
- `SENSOR_USE(address, kind)`: chooses it (kept over restarts) and stops a search (the list
  stays); all-zero address forgets it. It does not change the room source: `SET_ROOM_SOURCE(2)`
  does.
- `SENSOR_STATUS`: the chosen one, as in `SENSOR_FOUND` without the first three bytes and the
  name: u8[6] address (zero: none chosen), u8 kind, i8 RSSI, i16 temperature 0.1 °C (as the sensor
  sends it, no offset), u8 humidity, u8 battery; then u16 seconds since it was last heard (`0xFFFF`
  never).
- `SENSOR_DETAILS`: the chosen one's make and model, so an app can name it: u8[6] address (zero:
  none chosen), u8 kind, u8 model (SwitchBot's model byte from its service data, bit 7 masked off:
  `0x54` 'T' Meter, `0x69` 'i' Meter Plus, `0x77` 'w' Outdoor Meter, `0x34` '4' Meter Pro, `0x35` '5'
  Meter Pro CO2, each also seen with bit 5 flipped; `0xFF` for every other make), u8 n, then the name it advertises (n bytes, UTF-8, at most 20; 0 until an
  advert or scan response carrying it is heard), then u8 m and the model as its maker names it (m
  bytes, UTF-8, at most 16; 0 when the board cannot tell it, and the app then shows no model):
  Govee from the advertised name (`Govee_H5074_9D56`, `GVH5075_1A2B`) or from the advert's form
  when only one model sends it (H5074, H5179); SwitchBot from the model byte (`Meter`, `Meter
  Plus`, `Outdoor Meter`, `Meter Pro`, `Meter Pro CO2`); Xiaomi on its own firmware from the
  MiBeacon product id (`LYWSDCGQ`, `LYWSD02`, `LYWSD03MMC`, `CGG1`, `MHO-C401`); a Shelly BLU H&T
  from its name (`SBHT-…`). A RuuviTag, a Qingping and a Xiaomi on custom firmware give none. A
  board without it answers `10`; the app then names the make from the kind alone.

No reading for 10 minutes: the reading is dropped (alert bit 4) and the room temperature is unknown.

**Room temperature from one source:** the wired sensor, a Bluetooth thermometer, Home Assistant,
the intake air or the HTTP API, chosen with `SET_ROOM_SOURCE` or Home Assistant's select; the Bluetooth thermometer until one is
chosen (a new board, or after a factory reset). The app's setup chooses the first of the wired
sensor, the Bluetooth thermometer and Home Assistant that it finds. Only the chosen source is used:
while it has no reading the room temperature is unknown, and the thermostat runs the heater at
"Power without room temperature" (`0x11B`). Each source's offset setting is added to its readings.
The intake air is the board's own sensor in the heater's air intake (Telemetry byte 2), on every
board. It is not a precise room reading: the heater's own heat warms it, most of all while it runs.
The app's setup never chooses it; the apps show that warning wherever it is chosen. With no reading the room temperature is unknown, as for any source, and 10 minutes without one raises alert bit 4. Telemetry has no
field for it with its offset: an app adds "Intake air temperature offset" (`0x154`) to byte 2.

**The wired sensor** is one DS18B20 on the harness: pin 1 GND, pin 2 5 V (on at all times), pin 3
DATA (1-Wire, 4.7 k pull-up on the board). Three wires: no parasite power. The board searches for it
every 5 s until it finds one (with more than one on the wire, the first of the search), then reads it
every 5 s; after 3 failed reads in a row it searches again. Like a Bluetooth reading, a reading is
dropped after 10 minutes; the chosen wired sensor with no reading for 10 minutes raises alert bit 4.

**The HTTP API** (source 5, capability bit 14) takes readings from a thermometer of the user's own:
`POST /api/http/v1/room-temperature` `{"celsius": 20.5}`, -40 to 60, with the API's token and origin
rules. A reading is not an app command: it makes no event log entry. The board keeps it also while
another source is chosen (Telemetry byte 52), and the answer says if it is `in_use`. It is dropped
after 10 minutes. Source 5 can be chosen only while the API is on; when the API is switched off, the
choice stays and the reading is unknown at once.

**The Home Assistant sensor** is set in Home Assistant, on the heater's device page: the text
setting "Room temperature sensor" takes an entity id such as `sensor.bedroom_temperature` (empty:
none). The board keeps it; a board's YAML can give one (`room_temperature_entity`) that applies until
one is set there. On a change, the board drops its Home Assistant connection once, so Home Assistant
connects again within seconds and sends the new entity's state. `HA_ROOM_STATUS` tells an app what
to show: u8 flags (bit 0 Home Assistant connected, bit 1 a sensor set, bit 2 a reading in), i16
temperature 0.1 °C as Home Assistant sends it, with no offset (`8000`: none), u8 n, the entity id
(n bytes, at most 100; 0: none set). `HA_ROOM_SET` sets the entity from an app, any link: it does
exactly what the text setting does (stored, the text shows it, the connection dropped once), and
answers `00` with no data.

## Maintenance, battery, CO and the event log

### Settings

| Id | Name | Unit | Range, default | Group, level |
|---|---|---|---|---|
| `0x160` | Low battery cut-off | V, 1 decimal | 0 or 9.0-28.0, 11.5 (0 = off) | Battery, basic |
| `0x178` | Track carbon buildup | on/off | on | Maintenance, basic |
| `0x170` | Carbon buildup full after | h | 5-500, 50 | Maintenance, basic |
| `0x171` | Carbon clear time | min | 10-30, 20 | Maintenance, advanced |
| `0x179` | Track glow plug wear | on/off | on | Maintenance, basic |
| `0x173` | Glow plug wear alert at | % | 5-80, 30 | Maintenance, advanced |
| `0x174` | Carbon builds below | °C | 100-220, 135 | Maintenance, advanced |
| `0x175` | Carbon burns off above | °C | 180-250, 200 | Maintenance, advanced |

The app asks for the pump size (`0x130`) at onboarding: 0.022 mL per stroke, the pump most heaters
come with (2 kW heaters too), or another size marked on the pump, with the choice to prorate the
pump settings (`PUMP_SIZE_SET` how 1) or keep them (how 0). A wrong size makes every fuel figure
wrong by the same share.

### Low battery

With "Low battery cut-off" set (the app asks for it at onboarding: 11.5 V suits a 12 V lead-acid
or LiFePO4 battery, 23.0 V a 24 V one):

- **Starts are refused** from every source while the supply is below the cut-off + 0.2 V, with `2F`
  "battery low (11.3 V): charge it first". A refused automatic start disarms frost protection and
  timers, as any refused automatic start.
- **A run is stopped** (a normal stop: burn-off and cooldown) when the supply stays below the
  cut-off for 30 s while heating or in fan-only mode, or below the cut-off − 1.0 V
  while starting (the glow plug's 8-10 A pulls any battery down; only a collapsing one goes that
  low). The cooldown after a stop is never cut short. Alert bit 7.
- Bit 7 clears when the supply is back 0.5 V above the cut-off.

### Glow plug health

At every start the board reads the glow plug's hot resistance (glow voltage / current, the median
over the plug's last 10 s on, once it has been on 15 s). The first 3 starts after a new plug (or
the first ever) set the plug's baseline. When 3 starts in a row read more than "Glow plug wear alert at"
% away from it, above or below, alert bit 8 (a plug wearing out usually reads higher). With "Track
glow plug wear" off there is no alert (one raised clears); the readings and the baseline are still
taken, so the record is there when it is switched on again. Where the heater reports the
plug's drive only as averages, the figure is good only for comparing a plug with itself.

`GLOW_HEALTH` returns u16 baseline in mΩ (`0xFFFF` none yet), u16 last reading in mΩ (`0xFFFF`
none), u16 starts read since the new plug, u8 n, then the last n readings (u16 mΩ each, oldest
first, at most 16). `GLOW_NEW_PLUG` forgets the readings and starts a new baseline.

### Carbon buildup

These heaters soot up (a carbon buildup) when they burn cool for long. With "Track carbon buildup" on, the board counts
a **carbon buildup** by the heat exchanger's temperature, while the heater burns steadily (heating,
from 5 minutes after it began; starting, warm-up, fan only, stopping and cooling down never count):

- **Under "Carbon builds below"** it grows: "Carbon buildup full after" hours there make 100 %, which raises alert
  bit 9. The bit stays until the buildup is at 0 again.
- **Above "Carbon burns off above"** it clears: "Carbon clear time" minutes there clear 100 %, and
  the time halves for every 15 °C above it, never under 5 minutes for a full clear. Any time
  counts: 10 minutes of a 20-minute clear take half off. State flag bit 3 is set meanwhile.
- **In between**, neither.

State byte 39 has it as a % of the alert level. It survives restarts (saved with the meters, and as
soon as a hot burn clears it). With "Track carbon buildup" off nothing grows or clears, bit 9 is off,
State byte 39 reads `0xFF` and `EXCHANGER_MARKS` has no carbon marks; the value is kept and counts on
when it is switched on again.

`SOOT_RESET` (Home Assistant's "Reset carbon buildup" button) sets it to 0 and clears bit 9: for a
heater cleaned by hand, or one that cannot get hot enough to burn it off. Each time it reaches 0,
by burning or by the reset, the event log gets kind 16 (a = 0 burnt off, 1 reset), so an app can
say when it was last cleared.

There is no burn-off run: State byte 22 is 0, and the live card never has kind 3.

### CO

The rev A2 board's CO sensor (MiCS-5524) is read and judged by the safety MCU. On CO above limit
it stops the heater itself and latches fault 11, cleared only by `FAULT_RESET` once the air is
clean again. A CO sensor fault (Telemetry byte 30 = 5: an open reading, or a failed heater check,
judged from 10 minutes after power-up) is an alert only: the heater runs without CO protection.
It stays until the reading is plausible again and a `FAULT_RESET`. The ESP32 reports it
(Telemetry byte 30, CO in ppm), raises alert bit 10 or 11, refuses starts while the CO alarm is
latched, and asks for off itself if the MCU reports a CO alarm and the heater still runs.
A board without a CO sensor reports Telemetry byte 30 as 0 (not fitted) and CO as unknown.

Alarm thresholds: 300 ppm for 60 s, or 1000 ppm for 10 s (from the sensor's curve, Rs/R0 about
0.03 at 300 ppm and 0.01 at 1000 ppm: an alarm for really high CO only). Not a certified CO alarm:
the apps say so next to the reading.

### Event log

The board keeps its last 128 events (starts, stops and who asked, faults, alerts, automatic
starts, low battery, carbon buildup cleared, glow plug readings, tank and clock changes, restarts, relay
sessions), over restarts. Each has a sequence number that only grows, so an app reads only what is
new:

`LOG_READ(first)` returns u32 newest sequence number (0: empty), u8 n, then n records (at most 7)
from `first` on (or the oldest kept, if `first` is older). Record, 16 bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | sequence number |
| 4 | u32 | UTC Unix seconds (0: the board did not know the time) |
| 8 | u8 | kind, below |
| 9 | u8 | source (the State byte 12 codes, 11 the support tool and 12 a tool on the USB port; 0 the board itself) |
| 10 | u16 | a |
| 12 | u32 | b |

| Kind | Event | a | b |
|---|---|---|---|
| 1 | run started: the heater goes into heat, out of off, fan only or priming | mode (1 heat) | heat mode (0 at power, 1 to temperature) |
| 2 | stop asked | the mode it stops (1 heat, 2 fan only, 3 priming, 4 check up; 0 it was off) | |
| 3 | the heater stopped by itself | fault (0 none) | |
| 4 | heater fault | fault | the heater's own code |
| 5 | alert | alert bit | the reason it was raised ([Snapshots](#snapshots)) |
| 6 | board started | reset reason (ESP-IDF's code) | |
| 7 | automatic starts disarmed | | |
| 8 | automatic starts re-armed | 0 by `AUTO_REARM`; 1 by itself, when a run a person started heated steadily (the source is that run's) | |
| 9 | low battery stop | | supply, mV |
| 10 | not used | | |
| 11 | glow plug reading | | mΩ |
| 12 | tank set | % | |
| 13 | clock set | clock source | the correction, s (i32: new minus old; 0 when it was not known) |
| 14 | relay session | phone key slot | 0 opened, 1 closed |
| 15 | timer skipped: the clock was not trusted | timer slot | the start it missed, UTC |
| 16 | carbon buildup cleared (it reached 0) | 0 burnt off, 1 reset (`SOOT_RESET`) | |
| 17 | [remote support access](#remote-support-access) | 0 turned on, 1 turned off, 2 ended by itself (its time is over), 3 a support session opened, 4 it closed | the hours (turned on) |
| 18 | mode changed: off to fan only, priming or a check up, heat to fan only, or the heat mode while heating | the new mode (1 heat, 2 fan only, 3 priming, 4 check up) | heat mode when a is 1 (0 at power, 1 to temperature), else 0 |
| 19 | the safety MCU's power-up test failed (rev A2), once for each new result | its failed checks (the checks that `self_test` names in the [HTTP API](#http-api-and-the-boards-page)): bit 0 latch hold, 1 latch re-arm, 2 static heartbeat, 3 pump high-side fault, 4 pump no current, 5 pump high side on without the heartbeat, 6 pump high side off with it, 7 glow high side on with the enable low, 8 glow high side on without the heartbeat, 9 glow high side off, 10 glow low side stuck, 11 timeout, 12 heat exchanger sensor open | 0 |
| 20 | the heater refused a start (event `0A`); source: the run's | the safety MCU's why code (24 glow budget, 25 still hot, 26 the 24 V glow window, 27 no starts, else as Telemetry byte 19) | 0 |
| 21 | a check up ended; source: the phone | 7 done, 8 ended early | why (`CHECKUP_STATUS` byte 1) × 256 + a bit per part to look at again (bit 0 self-test … bit 4 pump) |

Each accepted change of mode makes one entry, with who asked: kind 1 (heat starts), 18 (any other
change) or 2 (off); a stop the heater makes itself is kind 3. Power, target and thermostat cycles
make none: a thermostat pause and its restart are the same run, with no kind 1 or 2.

An app shows unknown kinds as "event n".

### Snapshots

When the board logs an alert (kind 5), a heater fault (kind 4), "the heater stopped by itself"
(kind 3) or a failed self-test (kind 19), it also keeps a snapshot: why, and the readings at that moment. Entries logged in the same
step (a heater fault and the alert it raises) share one snapshot. The board keeps the last 16, over
restarts, written to flash only on those events; a factory reset clears them.

**Reasons** (an alert record's `b`, and a snapshot's reason byte; an app shows an unknown one as
"reason n"):

| Code | Reason | Code | Reason |
|---|---|---|---|
| 1 | a heater fault (alert bit 2) | 10 | timers without the time (bit 5) |
| 2 | the heater stopped by itself (bit 2) | 11 | frost protection without a room temperature (bit 6) |
| 3 | not used | 12 | battery low (bit 7) |
| 4 | the flame is fading: warning (bit 2) | 13 | glow plug drift (bit 8) |
| 5 | the flame faded: the heater was stopped (bit 2) | 14 | carbon buildup high (bit 9) |
| 6 | fuel low (bit 0) | 15 | CO alarm (bit 10) |
| 7 | fuel too low to run (bit 1) | 16 | CO sensor fault (bit 11) |
| 8 | automatic starts disarmed (bit 3) | 17 | glow plug type (bit 12) |
| 9 | the Bluetooth thermometer not heard (bit 4) | 18 | fan only or priming stopped with a fault (bit 13) |
| | | 19 | safety chip update failed (bit 14) |
| | | 20 | the safety MCU's power-up test failed (event 19; no alert) |

`LOG_DETAIL(seq, part)` answers for any log entry a kept snapshot covers; otherwise `12` ("no
readings were kept for this entry"). Part 0, the readings, 97 bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | the first log sequence number the snapshot covers |
| 4 | u8 | reason, above (the first entry's) |
| 5 | 40 bytes | [State](#state-1002), as it was then |
| 45 | 52 bytes | the first 52 bytes of [Telemetry](#telemetry-1003), as they were then (a kept record: it does not grow) |

For reasons 2 and 18 (and an alert logged with them) the State and Telemetry are the run's last
ones before it stopped, not the stopped heater's.

Part 1, the heat exchanger window the burn check judged, only for reasons 4 and 5 (otherwise
`12`), 40 bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | i16 | the window's top, whole °C (`0x8000` none) |
| 2 | u8 | n, the samples kept (at most 30, 10 s apart, oldest first) |
| 3 | u8[30] | each sample, whole °C below the top (255: 255 or more); past n, 0 |
| 33 | u8 | samples since the last fuel cut or air rise (or since heating began), at most 30 |
| 34 | u8 | the fuel reference, 0.1 Hz (`0xFF` none) |
| 35 | u16 | the air reference, rpm (`0xFFFF` none) |
| 37 | u16 | seconds the fuel and air had been steady |
| 39 | u8 | 0 |

Part 2, the safety MCU's record (rev A2), for reasons 1, 2, 18 and 20 when the safety MCU sent
one (otherwise `12`, "no safety chip record was kept for this entry"), 54 bytes. The safety MCU
takes it in the millisecond a fault latches or a self-test fails, so it shows the inputs the
decision was made on. It keeps the newest of each kind in RAM only; the board reads it once and
keeps it here. The counts are raw:

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | kind: 1 run fault, 2 power-up test, 3 pre-start test |
| 1 | u8 | run fault: the fault (State fault codes); test: 0 |
| 2 | u8 | run fault: the reason (Telemetry byte 19); test: 0 |
| 3 | u8 | run fault: the sequencer step (0 off, 1 fan check, 2 preheat, 3 ignition, 4 purge, 5 warm-up, 6 running, 7 burn-off, 8 cooldown, 9 fan only, 10 priming, 11 pre-start test, 12 fan retry, 13 check up: fan, 14 check up: glow plug, 15 check up: fan sweep, 16 check up: pump stroke, 17 check up: fan run-on); test: the stage that failed (1 latch hold, 2 wait for the latch re-arm, 3 latch pulse, 4 latch confirm, 5 static high, 6 static low, 7 heartbeat running; 8 pre-start stopped, 9 glow without the heartbeat, 10 heartbeat, 11 glow on) |
| 4 | u16 | run fault: the pump stage's fault (0 none, 1 overcurrent, 2 low side, 3 open coil, 4 high side); test: its failed checks (event 19's a) |
| 6 | u8 | run fault: the safety MCU's fault log entry; test: 0 |
| 7 | u8 | lines: bit 0 OVERHEAT_N (1 the latch armed), bit 1 PUMP_HS_FLT_N (1 no high-side fault), bits 2-3 the heartbeat asked (0 stopped, 1 static high, 2 static low, 3 running), bit 4 the pump command on, bit 5 GLOW_EN, bit 6 LATCH_RESET, bit 7 the CO sensor heater. The outputs are those of the millisecond before |
| 8 | u32 | ms since the safety MCU's reset |
| 12 | u16 | ms the heartbeat had run without a break (60000 at most) |
| 14 | u16 x 10 | that millisecond's ADC scan, 12-bit counts of VDDA: GLOW_V, GLOW_I, PUMP_V, FAN_I, PUMP_I, NTC, BOARD, VIN, VREFINT, CO |
| 34 | u16 | the pump's peak, mA: the stroke in progress (run fault) or the test pulse (test) |
| 36 | u16 | the heat exchanger NTC, its 1 s mean, 1/16 count |
| 38 | u16 | VIN, the mean of 32 scans, counts |
| 40 | u16 | the last full stroke's peak, mA (`0xFFFF` none yet) |
| 42 | u16 | the current 30 ms after it, mA (`0xFFFF` none) |
| 44 | u16 | strokes with no current since the reset |
| 46 | u16 | the fan, rpm |
| 48 | u16 | the fan's target, rpm |
| 50 | u16 | run fault: seconds in that step; test: 0 |
| 52 | u16 | VDDA, mV, as the safety MCU read it |

A count is volts as count / 4095 x VDDA. PUMP_V and GLOW_V are the + wires / 19; VIN is the supply x
6.8 / 106.8; PUMP_I is 0.45 V/A, GLOW_I 9 mV/A (between pulses), FAN_I 15 mV/A. Example: PUMP_V
near the supply / 19 with the heartbeat running says the pump's high side is up; near 0, it is off.

### History of readings

The board samples the heater every 15 s while it is not off (starting, heating, fan only,
stopping, cooling down, priming) and for an hour after each run, so the chart shows the heat
exchanger, the room and the supply settling (those samples have state 1, off), and every 300 s
while it is off otherwise; nothing while the heater does not answer or updates. It keeps the records in a ring a restart does not clear: an
update or a crash keeps it, a power cut empties it. Boards with a `history` flash partition (rev
A2) also keep it in flash, writing each record as it comes, which a power cut does not clear. A
record that a power cut catches half written is lost: the board keeps its number and never sends it.
Every record has the next number, and **a number never means two records**: over a restart the
numbering goes on; over a power cut it goes on from the flash (rev A2), or jumps ahead of the last
number the board kept (every 10 minutes) on boards without flash, so the records the cut lost leave
a gap. The oldest drop out as the ring fills. Apps fetch what they do not have yet and keep the long
copy themselves. A board without history answers `HISTORY_READ` with `13`; there is no capability
bit for it.

| Board | In memory | In flash |
|---|---|---|
| ESP32 (8,000 bytes of RTC slow memory) | 665 records: 2.8 h running, or 2.3 days off | none |
| Rev A2 (16,000 bytes of LP SRAM; 1 MB partition) | 1,331 records, 5.5 h | 81,600 records: 340 h running, or 283 days off |

The hour after a run takes 240 records of these: after one long run the ESP32 ring holds its last
1.8 hours and the hour after it, and a day off takes 288 more. Markers take a few more: one per run,
one where the slow rate starts, and a checkpoint every 200 samples (50 minutes running, 16.7 hours
off), so that the oldest records the ring holds can always be placed in time.

`HISTORY_READ` (`0E`): u32 first record wanted, u8 most records (1-10; more gives 10). Signed in only, on any
link. Answers u32 first (the first record in this answer: the one asked for, or the oldest kept
if that is gone) ‖ u32 next (the number the next record will get) ‖ u8 interval, s (15: a marker's
interval when its bytes 8-9 are 0) ‖ u8 n ‖
n records of 12 bytes, in order. n = 0 when nothing is newer. Ask again from first + n until first
reaches next; one request at a time. A `first` above the number asked for means the records between
are gone (dropped out, or lost to a power cut).

A record, little-endian:

| Offset | Type | Field |
|---|---|---|
| 0 | u16 | bits 0-11: heat exchanger, 0.1 °C from -40.0 °C (value / 10 - 40; 4095 unknown); bits 12-15: the heater's state (as State's), or 15: a marker |
| 2 | u8 | fan, 25 rpm steps |
| 3 | u8 | fuel pump, 0.05 Hz steps |
| 4 | u8 | glow plug, W: what it took (Telemetry byte 12) |
| 5 | u8 | glow plug, 0.1 A steps |
| 6 | i8 | intake air, °C |
| 7 | i8 | room, 0.5 °C steps |
| 8 | u8 | supply, 0.125 V steps |
| 9 | u8 | power the heater runs at, % (Telemetry byte 18's scale) |
| 10 | u8 | glow plug target power, W (Telemetry byte 50) |
| 11 | u8 | carbon monoxide, 5 ppm steps (254: 1270 ppm or more), while the CO sensor reads (OK or alarm); 255 otherwise (no sensor, warming up, learning, too cold, sensor fault) |

Unknown readings are 255 in the u8 fields and -128 in the i8 ones. A **marker** (state 15) gives
the time of the sample that follows it: bytes 2-5 are its UTC time (u32, 0 while the board does not
know the time), byte 6 why, byte 7 bit 0 the time is an estimate (the board's clock was not
trusted: restored after a power cut), bytes 8-9 the segment's interval in s (u16; 0 for the
answer's interval, 15; 300 at the slow rate), bytes 10-11 are 0. Every marker starts a segment: its first sample is at
the marker's time, then one every interval exactly. Why:

| why | Meaning |
|---|---|
| 0 | A run began: State's run id changed to a new one. The only marker that starts a run |
| 1 | The clock was set |
| 2 | The board started (the heater running, off, or within the hour after a run) |
| 3 | The samples start again with no new run: the board's loop missed a sample (two intervals late), the heater stopped answering and answers again, or it left off with no new run id |
| 4 | Checkpoint: after every 200 samples since the last marker, so that the ring always holds a time. The segment and the run go on; its sample is one interval after the one before |
| 5 | The slow rate starts: the hour after a run is over, or the heater answers again while off |

**Runs.** A run is everything from one why 0 marker to the next, whatever the markers between
(1-4), up to the first sample in fan only or priming: the same run as State's run id and the live
card. A run is a heat run: it begins when heat is accepted while the heater is not heating (off,
stopping, cooling down, fan only or priming), and a switch to fan only ends it with no marker (the
samples' heater state shows it). A thermostat pause is the same run: the samples go on at 15 s
through it, the heater state 5 or 6 while it stops and 9 once it is off, with no why 3 or why 5
marker at the pause and no why 0 at the restart. The run lasts from its first start until a stop
by the user, a timer, a fault or any other stop that is not the thermostat's. Fan only and priming are sampled at 15 s like a run, but belong to
no run and get no why 0 marker; a start of fan only out of off gets a why 3 marker. A run's id is new after every board restart, but a
run under way when the board restarted has no id until it ends (State's run id is 0), so it carries
on after its why 2 marker with no why 0. A start the heater never acted on leaves no records and no
marker.

The hour after a run belongs to the run's segment, at the same 15 s; a new run that starts within it
gets its why 0 marker there, and a restart within it (an update) carries on to the hour's end after
a why 2 marker when the board's clock is trusted. **Samples at the slow rate (300 s) belong to no
run**: the run before ends where they start. A start the heater has not acted on yet adds no marker;
its why 0 comes when the heater leaves off, and a heat run asked in fan only or priming gets its why 0
when the heater leaves fan only or priming. Thus a run's first sample is never in fan only or priming. A segment whose
marker has UTC 0 (the board did not know the time) is placed from the next marker: when the clock is
set during the run, that marker (why 1) comes 0-15 s after the segment's last sample.

## AUX wires

A board may have two AUX wires, AUX1 and AUX2 (numbered 0 and 1 here). Each has one job, chosen in
the app: an input, an output, or none (the default). Each is a protected switch to ground and a
voltage sense (0-30 V, a signal that brings its own voltage); AUX2 also reads the wire back, so only
AUX2 reads a contact to ground. A wire used as an input keeps its switch off.

**Rules.** An input starts and stops the heater through the same checks as every other source:
a start from an input is refused for the same reasons (set up, CO, fuel, battery, cooldown) and runs
it starts have run source 10. An input's stop is a normal stop (burn-off and cooldown). Nothing an
input does overrides a safety stop. An output turns off at most once every 2 s (relay coils): a
turn-off that comes sooner waits. A change on an input counts once it has held for the wire's hold
time; the first reading after a restart is no change (nothing starts at power-up).

**Functions.**

| # | Function | What it does |
|---|---|---|
| 0 | none | the switch off, nothing read |
| 1 | thermostat contact | **closing** starts a heat run if the heater is off or runs fan only (as `SET_MODE` heat, below) and automatic starts are armed (a start that finds it cooling down waits while the contact stays closed). **Open** stops any heat run, whoever started it, and refuses heat starts (`2F`, "the thermostat contact on AUX2 is open"). Fan only and priming are neither stopped nor refused. |
| 2 | start/stop switch | held: on starts a heat run (also out of fan only), off stops any run. Push-button (flag bit 1): each press stops a running heater or starts a heat run. |
| 3 | run only while present (ignition) | absent: every start refused (`2F`, "the ignition input on AUX1 is off"), and a run stopped once it has been absent for the hold time |
| 4 | stop when present | present: any run stopped, every start refused (`2F`, "the AUX2 input holds the heater off"). Flag bit 2 (alarm): its arrival also disarms automatic starts (alert bit 3, reason "an external alarm on AUX2"). |
| 5 | voltage reading | the wire's voltage, nothing else |
| 16 | on while the heater burns | starting and heating; run-on (time, s) after |
| 17 | on while the fan runs | starting, heating, fan only, stopping, cooling down |
| 18 | fault or alarm | a heater fault, the CO alarm or CO sensor fault, or alert bits 2, 10 or 11. Flag bit 3 (buzzer): 0.5 s on, 2 s off. |
| 19 | low fuel or low battery | flag bits 4-5: 0 either, 1 fuel (alert bits 0 or 1), 2 battery (alert bit 7) |
| 20 | switch | `AUX_SWITCH` or Home Assistant only; off after a restart |

**Record** (8 bytes, per wire, kept on the board until a factory reset):

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | function (above) |
| 1 | u8 | flags: bit 0 invert (inputs: absent counts as present); bit 1 push-button (2); bit 2 alarm (4); bit 3 buzzer (18); bits 4-5 which (19); bit 6 dry contact (1, 2 and 4, AUX2 only: the wire closed to ground is present) |
| 2 | u16 | inputs 1-4: hold time, 0.1 s, 1-600 (the app's defaults: 5, and 300 for ignition); function 16: run-on, s, 0-600 |
| 4 | u16 | inputs 1-4 without bit 6: threshold, 0.1 V, 10-280 (present at or above it; the app's default 60) |
| 6 | u16 | 0 |

Fields a function does not use are kept as given.

- `AUX_GET(wire)` answers u8 wire, u8 wires (on this board), the record.
- `AUX_SET(wire, record)`: `12` for a field out of range, an unknown function, a reserved field not
  0, or a dry contact on a wire without the read-back; `20` to change the function of a wire that
  can start the heater (1, 2) while a run with source 10 is on.
- `AUX_STATUS` answers u8 wires, then two entries (AUX1, AUX2) of 4 bytes: u8 function, u8 flags
  (bit 0 input present, bit 1 output on, bit 2 output fault: the read-back finds the wire not at
  ground while the switch is on, bit 3 reads a dry contact), u16 voltage 0.01 V (`0xFFFF` none:
  not an input, or no reading).
- `AUX_SWITCH(wire, on)`: function 20 only; `13` otherwise and on a board without the wires.

**A board without the wires** answers wires = 0, keeps the records `AUX_SET` stores (checked as if
AUX2 had the read-back), and drives and reads nothing: the app shows the page with a note.

**Home Assistant** (a board with the wires): "AUX1 voltage" and "AUX2 voltage" (unknown unless the
wire is an input), "AUX1" and "AUX2" (the function and its state in words), "AUX1 switch" and "AUX2
switch" (function 20 only, otherwise refused).

## Board firmware updates

The phone app installs a new build of the board's own firmware (not the heater's), downloaded from
the release manifest for its board, **over Bluetooth only**: near the heater, on one bonded,
encrypted connection. The [HTTP API](#updates-over-the-http-api) also takes an image. The board accepts only images signed by the project's release key, checks
them before switching to them, and falls back to the previous build if the new one does not come
up. (Flashing from a computer with ESPHome, and the safety MCU's own update through the ESP32, are
separate.)

**The safety MCU's own firmware** (rev A2) comes inside the board's. The board installs it by
itself whenever the MCU reports another version: with the heater off, its heat exchanger below
50 °C, and no board update running; the MCU itself also refuses unless it is off and cold. While it
runs (seconds), heater state is 8 and a start is refused with `22`; frost protection and timers
wait and start once it ends. A failed try is tried again 1 and then 10 minutes later; after the
third, alert bit 14 comes on and the board stops trying until it restarts, or until an app sends
`HEATER_UPDATE` ("Try again"). A board that lost power
mid-update takes it up again by itself once it is back.

**Releases.** One manifest per board, keyed by board (`rev-a2`), at
`https://firmware.flamekeeper.app/<board>/manifest.json`:

```json
{"board": "rev-a2", "version": "1.2.3", "build": 1795000000, "size": 1512345,
 "sha256": "<64 hex>", "url": "https://firmware.flamekeeper.app/rev-a2/1.2.3.bin",
 "notes": "...", "min_protocol": [1, 0]}
```

`version` and `build` are what Info bytes 7-13 report once it runs. The app offers the update when
the manifest's version is newer than Info's (or the same version with a later build), and only if
it speaks `min_protocol`'s major. The image is the signed app image as published; `sha256` and
`size` are over its exact bytes.

**Rules.**

- Over Bluetooth only: `UPDATE_BEGIN` over Wi-Fi or the relay is refused with `28` ("firmware
  updates go over Bluetooth"). `UPDATE_STATUS`, `UPDATE_FINISH` and `UPDATE_ABORT` are allowed over
  every transport (FINISH only installs bytes that the board has: from Bluetooth or the HTTP API).
- Only with the heater off: `UPDATE_BEGIN` is refused with `20` unless the heater state is off, or
  the heater does not answer at all (a board that cannot reach its heater can still be fixed).
- While an update runs (State flag bit 4), every heater start is refused with `22`, from every
  source; frost protection and timers wait for it rather than disarming.
- One update at a time, known by its size and SHA-256. `UPDATE_BEGIN` with the same image resumes
  it from wherever it is, from any phone; a different image is refused with `22` until the kept one
  is dropped: after 5 minutes without data (State bit 4 clears; starts are allowed again), by
  `UPDATE_ABORT` from any phone, or by a restart of the board (the next `UPDATE_BEGIN` starts from
  0).
- An upload over the HTTP API is one such update, with a SHA-256 of zeros in `UPDATE_STATUS`: while it
  runs, `UPDATE_BEGIN` is refused with `22`, and `UPDATE_ABORT` stops it.
- The board accepts a signed older version. Only the app and the manifest compare versions.
- Any bonded phone may update. Starting one changes nothing on the heater.

**Commands.**

| Op | Result data (`00`) | Refusals, in the order they are checked |
|---|---|---|
| `90` UPDATE_BEGIN (u32 size, u8[32] SHA-256) | u32 offset to send from (0, or where the kept update with the same size and SHA-256 stands), u16 the largest image bytes per data write on this connection (ATT MTU − 7, at most 508) | `13` (capability bit 8 missing), `11` (not 36 bytes), `28` (not over Bluetooth), `22` (an update is being installed); then the same image resumes with `00`; `22` (the heater's firmware is being updated), `20` (heater not off), `12` (size 0), `2A` (larger than the update slot), `22` (another image is kept), `2F` (the slot could not be prepared) |
| `91` UPDATE_STATUS | u8 state, u32 size, u32 bytes received, u8[32] SHA-256, u8 last result | `13`, `11` |
| `92` UPDATE_FINISH | (none): the board restarts about 1 s after this result | `13`, `11`, `2F` (no update under way), `22` (being installed), `2B` (bytes still missing: the update is kept, send the rest), `20` (heater not off: kept), `2B` (the SHA-256 does not match: dropped), `2C` (not signed by a trusted key, or not a valid image: dropped), `2F` (could not be installed: dropped) |
| `93` UPDATE_ABORT | (none): drops a kept update | `13`, `11` |

UPDATE_STATUS states: 0 none, 1 receiving, 2 every byte received, 3 checking and installing.
Last result (kept until the next `UPDATE_BEGIN`, over restarts): 0 nothing yet, 1 the build
installed by the last update is running, 2 the last update was installed but the board went back to
the previous build (it did not come up), 3 the last update was dropped or refused.

**Data.** App → board on characteristic `1006`, write without response, never answered:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | offset of these bytes in the image |
| 4 | ... | image bytes (at most the chunk size `UPDATE_BEGIN` gave, and the app's own MTU − 7) |

The board takes a write only while receiving, at exactly the offset it expects next, with at least
1 image byte and not past the size, and writes it to the update slot as it arrives (there is no
second copy). Any other write is ignored, silently. A slot write that fails drops the update
(state 0, last result 3).

**The exchange: stop and wait.**

1. `UPDATE_BEGIN`; the board answers the offset to send from and the chunk size.
2. A block: from that offset, up to 16 data writes in order, each one chunk (the last write of the
   image may be shorter), without waiting between them beyond what the phone's Bluetooth stack
   makes it wait. A block is counted in writes, not bytes: each write is one event in the BLE
   stack's queue, which the thermometer scanner shares (3,840 bytes at MTU 247).
3. `UPDATE_STATUS` right after the block's last write. Bluetooth delivers a connection's writes in
   order and the board handles them in order, so the answer counts every write of the block that
   arrived.
4. On the status:
   - state 1 (receiving): the next block starts at `received`; data that did not arrive is simply
     sent again. When `received` has not grown over 3 blocks in a row, the update has stalled: the
     app sends `UPDATE_ABORT` and says so.
   - state 2 (every byte received): `UPDATE_FINISH`.
   - state 0 (dropped by the board): `UPDATE_BEGIN` again (from 0), at most 3 times in a run.
   - state 3 (being installed): wait, as for no answer.
   - no answer, or the link drops: wait for a Bluetooth link, then `UPDATE_BEGIN` again with the
     same image (it resumes).
5. `UPDATE_FINISH` checks that every byte arrived and their SHA-256, then the signature and the
   image itself (this takes a few seconds), selects the new build, answers, and restarts.

A 1.5 MB image takes a few minutes. While an update runs the app holds the phone to Bluetooth.

**After `UPDATE_FINISH`.** The board restarts into the new build: Bluetooth advertising is back in
about 5 s, Wi-Fi in about 10-20 s. The app reconnects on any link and reads Info: the new version
and build mean it is running. The new build confirms itself after 60 s of running normally; one
that crashes or restarts before then is replaced by the previous build at its next start (ESP-IDF
app rollback), which can take a few restarts: the app keeps trying to reconnect for 2 minutes, then
reads Info and `UPDATE_STATUS` (last result 2 = went back).

An update that starts from firmware 1.0.0 to 1.0.3 can report last result 1 (installed) at once, also
when the board then goes back. The version and build in Info tell which build runs.

### Updates over the HTTP API

`POST /api/http/v1/update` installs an image from a computer or a script, with one request:

```sh
curl -H "Authorization: Bearer $TOKEN" -H "Content-Type: application/octet-stream" \
  --data-binary @1.0.4.bin http://flamekeeper.local/api/http/v1/update
```

`esp32/tools/http_update.py` does the same and waits for the result. The body is the signed image as
published, with its `Content-Length`. The API must be on, and the token applies as for the rest of the
API: with no token required, an update needs none. The rules above apply (heater off, starts refused,
one update at a time, the signature, the way back), and the image goes to the same update slot. There
is no resume and no SHA-256: the signature covers the image.

- The answer comes at the end: `200` `{"ok": true}` when the image is installed. The board restarts
  about 1 s later.
- `400` `bad_parameter`: no `Content-Type: application/octet-stream`, or no body.
- `401`, `403`, `421`, `429` and `503` as for the rest of the API; `503` `busy` also while the board
  handles another upload. After a refusal, the board reads the rest of that upload for up to 5 s: an
  immediate second try can get `busy`.
- `409` `refused`, with `result`: `13` this build takes no updates, `20` heater not off, `22` another
  update runs or a new build is in its first minute, `2A` too big for the update slot, `2C` not signed
  by a trusted key or not a valid image, `2F` stopped by a phone, or not written to flash. In JSON,
  `result` is a decimal number (`20` is 32).
- `408` `upload_stalled`: no data for 15 s, or more than 5 minutes in all. A request that stops before
  its first body byte ends after about 5 s, with a `408` that has no JSON body.

After every answer but `200`, and after a cut connection, the board has dropped the upload, runs its
firmware as before and accepts starts again.

**The result after the restart** is in `GET /status`: `firmware` and `firmware_build` (the version and
build of the manifest), and `update`: `state` (`none`, `receiving`, `installing`, or `confirming` in the
first minute of a new build), `percent`, and `last` (`none`, `installed`, `went_back` when the image did
not start and the board runs its previous build, `dropped`).

### Signing

ESPHome's signed OTA (`esp32: signed_ota_verification`), with the image signed outside
the build (`esp32/tools/signing_key.sh`, used by `esp32/tools/release.sh` and
`esp32/tools/flash_signed.sh`); the private key never enters the build and reaches the signing
tool only through a pipe. ECDSA P-256 in the Secure Boot V2 signature format: the board trusts the
key in its running image's signature block, so its first USB image must be signed too. Every update
path checks it, including ESPHome's own OTA from a computer, so a board only ever installs builds
signed with that key. The public key is in `esp32/keys/`.

## Internet relay

The relay lets a paired phone reach its board from anywhere, and lets the board send push
notifications, through a server both can reach (`relay.flamekeeper.app` by default). Its wire
format, close codes, limits and push registrations are in the relay's own protocol document
([flamekeeper-heater/relay](https://github.com/flamekeeper-heater/relay), `PROTOCOL.md`); this
section keeps only what the board does. The relay is **off by default**; the user switches it on
from the app (`RELAY_SET`). With it off, the board talks only to devices on its network, apart from
asking public time servers for the time (SNTP to 0.pool.ntp.org, 1.pool.ntp.org and
time.cloudflare.com, once Wi-Fi is up and then hourly, with the DNS lookups for their names). The
relay only forwards:
every app frame stays the end-to-end encrypted Wi-Fi frame, so the relay cannot read or send
commands, State or settings.

**The board's identity.** At the first `RELAY_SET 1` the board makes a P-256 key pair from its
hardware random generator and keeps it on the board. Its **board id** is the first 16 bytes of
SHA-256 of the 65-byte uncompressed public key, written as 26 lowercase base32 characters
(RFC 4648 alphabet `a-z2-7`, no padding, the last character's two spare bits zero). Example: the
generator point G gives `ngf6uy64isruizr76fbjv2qqqq`. A factory reset deletes the key pair, the
on switch and the host, so the id changes and every phone is cut off with the reset.

**Per phone key** ([Wi-Fi keys](#wi-fi-keys)), both derived by
the phone itself from its key's secret, so nothing new crosses Bluetooth:

- relay token `T = HKDF-SHA256(key = secret, salt = empty, info = "fk1 relay")`, 32 bytes: the
  phone's ticket to open a channel. The board gives the relay `SHA-256(T)` per slot (the roster).
- push key `P = HKDF-SHA256(key = secret, salt = empty, info = "fk1 push")`, 16 bytes: decrypts that
  phone's pushes.

The phone key **slot** is the key's place in the board's table of phone keys (0-7).

### Commands

| Op | Result data (`00`) |
|---|---|
| `A0` RELAY_STATUS | u8 on, u8 state, u8[16] board id (zeros before the key pair exists), u32 seconds since the board last connected to the relay (`0xFFFFFFFF` never), u8 phones connected through it, u8 n, the host (n = 0 the default) |
| `A1` RELAY_SET (u8 on, u8 n, host) | (none). On makes the key pair if there is none and connects; off closes the relay connection and every phone on it (the result goes out first). Allowed over the relay too: the app warns first that the phone loses the heater until it is near it again |
| `A6` RELAY_KEY | u8[65] the board's relay public key (04 ‖ X ‖ Y), with which it signs the live card records; `2F` before the key pair exists. Its SHA-256, first 16 bytes, is the board id |

Relay states: 0 off, 1 connecting (or waiting to retry), 2 connected, 3 refused by the relay
(its sign-in failed), 4 no internet (Wi-Fi down, or the host does not answer). Home Assistant has a
"Relay" text sensor with the same words. A host is a name or an address with an optional `:port`
(letters, digits, `.`, `-`, `:`; at most 63 bytes), otherwise `12`. The board keeps it, dials it and
signs it (AUTH) as the relay sees the URL: lower case, without a default `:443` (`Relay.Example.com:443`
becomes `relay.example.com`), and the default host as n = 0. RELAY_STATUS returns it that way.

### The board's connection

The board keeps one outbound WebSocket over TLS while the relay is on and Wi-Fi is up
(`wss://<host>/v1/board/<id>`, subprotocol `flamekeeper-relay.v1`). TLS checks the server's
certificate against the root certificates of the authorities behind Cloudflare's edge
certificates (and most other public sites), compiled into the firmware.

- **Sign-in:** the board answers the relay's CHALLENGE at once with AUTH (its public key and an
  ECDSA P-256 SHA-256 signature over `"fk1 relay board"` ‖ the challenge ‖ u8 host length ‖ the
  host as the board dialled it, with `:port` if any). The relay answers a good sign-in with READY
  (`00 08`, no data) and closes a bad one with 4002. Only after READY does the board send what it
  must not lose (held pushes, a card's end). No READY within 10 s of the connection: the board
  closes and tries again.
- **Roster:** right after AUTH, and again whenever a phone key is issued or revoked (`WIFI_KEY`,
  `FORGET_ME`, a factory reset) or the support key comes or goes ([Remote support
  access](#remote-support-access)), the board sends ROSTER: each key's slot and `SHA-256(T)`. An
  empty roster is sent too.
- **Keepalive:** a text `ping` every 45 s, which the relay answers with `pong`; two unanswered
  close and reconnect.
- **Reconnect:** after a failure, 2 s, then doubling to 5 minutes, ±20 % at random; back to 2 s
  after 10 minutes connected. After close code 4001 (another board took this id) it waits 60 s.
- Nothing goes out while no phone is on it except `ping`, the roster when it changes, pushes and
  live card records.
- **Leave:** when the relay is turned off (`RELAY_SET` off) or before a factory reset deletes the
  key, a signed-in board sends LEAVE (`00 09`, no data), then closes with 1000 once it is sent. The
  board sends no CLOSE for the phones on it: the phones get 4007 ("Reach from anywhere is off") from
  the relay, which also forgets the board: no offline notice follows. A board that is not signed in
  sends nothing. When the board loses Wi-Fi or changes the host, it closes the phones' channels with
  1000 on its side and does not send LEAVE.

**A phone's session on a channel** is a Wi-Fi session ([Frames](#frames), [Sign-in with a
key](#sign-in-with-a-key)) with two differences: Info is not sent in the clear first (the board
sends Hello when the relay opens the channel); and the key must be the one in the slot the relay
named when it opened the channel, otherwise `24` and the channel closes. After the sign-in the board sends Info sealed (type `01`),
then State and Telemetry as usual. Everything else is the same: the same commands with the same
checks (run source 7), the same limits, and no firmware updates (`28`). Up to 3 channels; a close
from either side ends that session (the board sends 1000 for a normal end, 1008 for a protocol
error, 4100 when the phone's key was removed).

## Remote support access

A paired phone can let a support person reach the board through the relay for a limited time, so
that support can read the heater's state, history and settings. **A support session reads and
never writes.** It is **off by default**, and the board holds every rule below; the apps only show
it.

**Turning it on.** Only a paired phone does it: `SUPPORT_SET` with 24 or 168 hours over Bluetooth,
or with a phone key over Wi-Fi or the relay. The HTTP API and the support tool get `30` for every
`SUPPORT_SET`, on or off; Home Assistant has no path to it. The relay must be on (`RELAY_SET`) with the default host (the code
holds no host), otherwise `2F`. It is one key at
a time: while it is on, `SUPPORT_SET` with hours is refused (`22`), so nothing extends it; off, then
on, gives a new code and a new time. The key takes a free phone key slot while it is on (`27` when
all 8 are in use) and is never saved with the phone keys.

**The code.** The board makes 16 random bytes, the seed `s`, and shows the user a code to send to
support: 35 bytes, `01` (version) ‖ the board id (16 bytes, raw) ‖ `s` ‖ the first 2 bytes of
SHA-256 of the 33 bytes before, written as 56 Crockford base32 characters (alphabet
`0123456789ABCDEFGHJKMNPQRSTVWXYZ`, most significant bit first) in 14 groups of 4 joined by `-`. A
reader drops `-` and spaces, takes any case, reads `O` as `0` and `I` or `L` as `1`, and refuses a
code with another length, version or check. From `s`, the board and the support tool both derive:

- key id = HKDF-SHA256(key = `s`, salt = empty, info = `"fk1 support id"`), 16 bytes;
- secret = HKDF-SHA256(key = `s`, salt = empty, info = `"fk1 support secret"`), 32 bytes.

From there the support tool is a phone key on the relay: relay token from the secret, a channel on
the board id, and the sign-in of [Sign-in with a key](#sign-in-with-a-key) (the slot byte of the
reply is `FF`). The board refuses the support key on its own network (`24`): relay only. The
support key never gets pushes or live cards. `vectors.json` (`support`) has a worked example.

**What the support tool may send: reads only.** The board keeps a list of the commands that only
read, and refuses every other command from the support key with `30` before it runs, also a command
added later until it is put on the list: `0A`, `0D`, `0E`, `0F`, `10`, `20`, `21`, `25`, `26`,
`27`, `50`, `60`, `71`, `72`, `76`, `79`, `7A`, `7F`, `81`, `83`, `86`, `87`, `89`, `8B`, `8E`, `91`,
`A0`, `A4`, `B0`. Info, State and Telemetry come as to a phone. Thus the support tool never starts
or stops the heater (the fan and priming included), and changes no setting, run setting, timer,
clock, tank level, name, key, network, Home Assistant, relay, push or HTTP API setting; it clears
no log or alert, sets nothing up, resets nothing, updates no firmware, and cannot turn support
access on or off. Its sessions have source 11 in the event log.

**The end.** The board counts the time down and ends it by itself: the key is deleted at once and an
open support session closes (relay close 4100). Off from a phone ends it the same way, and so does a
factory reset. The count survives restarts and power cuts and never grows: the board saves the time
left each 10 minutes as 10 minutes less than it is, and while its clock is trusted
([Clock](#clock)) the time the board was off counts too (the end time is then fixed).

| Op | Result data (`00`) |
|---|---|
| `A4` SUPPORT_STATUS | u8 flags (bit 0 on, bit 1 a support session is signed in now, bit 2 the end time is known), u8 hours (24 or 168; 0 off), u32 seconds left, u32 end, UTC (0 while the clock is not trusted), u8 n, the code (n = 69 ASCII characters to a phone while it is on; n = 0 when it is off, and always to the support tool and the HTTP API) |
| `A5` SUPPORT_SET (u8 hours) | as `A4`; on answers the new code. Off answers `00` also when it is off. Phones only |

**What the user sees.** State flag bit 7 while it is on; the event log (kind 17): turned on, turned
off (and by whom), ended by itself, and each support session's start and end (no relay session
record, kind 14, for it); and a push to the phones when a support session signs in (event 7, class
1). Relay counts of phones (State bit 5, `RELAY_STATUS`) leave the support session out.

## Push notifications

The board decides what to notify, filters it per phone and encrypts it per phone; the relay only
adds the phone's push token and hands it to the push service. The relay sees when and how urgent,
never what.

### Preferences, per phone key

`PUSH_PREFS` (u16 alert mask, u8 event mask, u8 flags) and `PUSH_PREFS_GET` (the same four bytes,
as stored) act on the phone's own key: the key it signed in with over Wi-Fi or the relay, or over
Bluetooth the key issued to that bonded phone (`24` if it has none: ask `WIFI_KEY` first). They are
kept on the board with the key and deleted with it; a new key starts with the defaults.

- Alert mask: the [alert bits](#alerts). Default every alert but bit 4 (`0x7FEF`). The CO alarm
  (bit 10) is a preference like the others, on by default: a phone that clears it gets no CO alarm
  push (the alarm still stops the heater and shows in the apps).
- Event mask: bit 0 frost protection started the heater, 1 frost protection's run ended, 2 a timer
  started the heater, 3 a timer's run ended, 4 someone else started the heater (another phone, Home
  Assistant, the heater's own controls), 5 someone else stopped it (or Home Assistant's failsafe),
  6 the board restarted; bit 7 is ignored. Default none. Events 0-5 are about runs, heat runs
  only: fan only and priming push nothing and get no live card. Event 7, a support session signed in
  ([Remote support access](#remote-support-access)), goes to every phone with notifications on,
  whatever its event mask.
- Flags: bit 0 notifications on: with it off, no alert or event is pushed to this phone, the CO
  alarm included (the live card follows bit 1 alone); bit 1 the live card on; bit 2
  live cards for the board's own runs (timer, frost protection); bit 3 live cards for
  others' runs (another phone, Home Assistant, the heater's own controls). Default `0x01`: live
cards are off until the user turns them on. Bits 4-7
  are 0 (else `12`). A run this phone started always gets its card while bit 1 is on.

### What is pushed

- **An alert bit rising** (one push per rise), and the events a phone asked for.
- **Coalescing:** what rises within 3 s of the first goes out as one push, led by the most urgent.
- **Hold-off:** a bit that rises again within 60 minutes of its last push (6 hours for bit 4) is
  not pushed again; never for bits 10 and 11.
- **CO alarm repeats:** while bit 10 stays on, again 5 and 10 minutes after the first, unless an
  app signs in to the board meanwhile.
- **Relay down:** the board keeps the latest push per alert bit and sends it as soon as it is
  signed in to the relay again, if the alert is still on, flagged delayed and with its original
  time.
- **Who:** every slot with a phone key whose preferences take it; the relay drops the blobs of
  phones that have no push registration.

Class (the urgency the relay sees and maps to the phone's interruption levels): 3 alarm (bit 10),
2 urgent (bits 11, 7, 1, 2, 3, 6, 13, 14), 1 notice (bits 0, 5, and event 7), 0 quiet (bits 8, 9, 12, 4 and every other
event). A push's class is its most urgent item's.

### The blob

Per slot: `blob = nonce (12 random bytes) ‖ AES-128-GCM(P, nonce, payload, AD = board id (16 bytes,
raw) ‖ class) ‖ tag (16)`. The class is in the associated data, so a relay that changes it breaks
the tag. Payload, 27 bytes before the text:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | sequence number: the event log record of the leading item (only grows, over restarts) |
| 4 | u32 | UTC Unix seconds of that record (0: the board did not know the time) |
| 8 | u8 | class |
| 9 | u8 | what leads: 0 an alert, 1 an event |
| 10 | u8 | its code: the alert bit, or the event bit (event mask) |
| 11 | u8 | run source (State byte 12) behind it (events; 0 for an alert) |
| 12 | u16 | alerts active now |
| 14 | u8 | flags: bit 0 delayed (the relay was down), bits 1-2 repeat number (CO alarm) |
| 15 | u8 | fuel left, % (`0xFF` unknown) |
| 16 | u16 | supply, 0.01 V (`0xFFFF` unknown) |
| 18 | i16 | room temperature, 0.1 °C (`0x8000` unknown) |
| 20 | i16 | target temperature, 0.1 °C (`0x8000` unknown) |
| 22 | u32 | the run's end, UTC: its timer's, or `RUN_UNTIL`'s (0 none) |
| 26 | u8 | n, then n bytes of UTF-8 text (at most 48): the alert's reason, as event `08`; for bit 13 only what follows its first ": " (the reason or the fault). A longer text is cut after its last whole word that fits, with no ellipsis |

The longest blob is 12 + 27 + 48 + 16 = 103 bytes; with 8 phones a PUSH stays under 1 KB.

## Live card

The phone's live card (an iOS Live Activity) follows a run while the app is closed: the board sends
LIVE to the relay, which turns it into the card's pushes. The LIVE header (event, flags, run id,
the slots it is for) is the relay's to read; the record after it is not encrypted, and the relay
passes it to the phones' cards unread.

**Signature.** The record is followed by 64 bytes (r ‖ s): ECDSA P-256 SHA-256 by the board's relay
key over `"fk1 live"` (8 ASCII bytes) ‖ the board id (the 16 raw bytes, SHA-256 of the public key,
not its text form) ‖ the record (37 bytes, its run id and seq included), 61 bytes in all; the record
and its signature are 101 bytes. Thus a relay, or anyone who can push to
the card, cannot forge or change a record. A turned-off relay keeps the key; a factory reset makes a
new one, and the phone pairs again anyway. The apps:

- **The key.** A phone reads `RELAY_KEY` over Bluetooth or Wi-Fi only, never through the relay, and
  again when the board id changes. It keeps the key only when its SHA-256 starts with the board id.
- **A record that does not check** (a bad signature, no signature, or a heater with no stored key)
  is dropped. Widgets keep their last state; a live card shows only the heater's name and asks to
  open the app.
- **Replay.** A signature does not stop the relay from sending an older genuine record again. The
  record carries its run id and seq (offsets 29 and 33, signed). For the run id of the last record
  it accepted, an app drops a record whose seq is lower. An equal seq is accepted only when it is
  the same record (the app can draw it again). A record of another run id (an older run) passes
  this rule as a new card: only its signed time shows it as old data. The phone shows the record's
  own time (offset 0, signed). A widget whose record is more than 15 minutes old shows as out of
  date (the relay's lost contact comes at 6 minutes), and a widget takes the newer of the app's own
  state and the relay's record. Thus a replayed record shows as old data with its old time, never
  as now.

**When.** A card's run begins when the heater leaves off for starting, heating or fan only (never
priming or a firmware update) and ends when it is off again with nothing asked of it (State's mode
off), or another run begins. A thermostat pause is not an end: the card stays on with the heater
state 9 and asked bit 1, its updates and heartbeat going on, until the thermostat starts the heater
again (the same card) or the run ends.

- `start` (event 0) once, important.
- `update` (1) on a change of state, asked, run kind, run source, fault, alerts, target, power or
  run end, or the room by 0.5 °C; otherwise every 120 s. Important on a change of state or asked, a
  new alert bit or a new fault.
- `end` (2) at off with nothing asked, important, with the final content; flags bit 1 when the run ended after a
  fault or with alert bit 1, 2, 7, 10 or 13 on (the relay then keeps the ended card longer).
- At most one LIVE every 20 s, or 5 s for a start, an important change, or a change of target,
  power, run kind or run end: a change inside the window waits and goes with the latest content at
  its end. An end never waits.
- Relay down: nothing is queued. When the board is signed in again, it sends the current content at
  once as an important update (the relay may have ended the card meanwhile), or the end if the run
  ended meanwhile.
- Board restart (an update, a crash; not a power cut): the card is kept in memory a restart leaves
  alone. Once the heater answers after the restart (or 30 s on), a heater still running carries the
  same card on (same run id, an important update at the first sign-in), and a heater found off gets
  the run's end at the first sign-in, with its content as of then. A restart in a thermostat pause
  ends the run too: the board brings the heater to off after any restart and does not start it
  again. An owed end always goes before
  a new card's start.

**Who.** Every slot with a phone key whose `PUSH_PREFS` flags have bit 1: the phone that started
the run (its key slot: the phone whose `SET_MODE` started it, over any
transport) always; a timer's or frost protection's run with flags bit 2; any other source with
bit 3. The relay drops the slots with no card and no start token.

**Record**, 37 bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | UTC Unix seconds of the content (0: the board does not know the time) |
| 4 | u8 | heater state (State byte 9) |
| 5 | u8 | run kind: 0 heat by temperature, 1 heat by power (a card follows a heat run only; 2, fan only, is never sent; 3 is not used) |
| 6 | u8 | run source (State byte 12) |
| 7 | u8 | fault (State byte 11) |
| 8 | u16 | alerts (State 18) |
| 10 | i16 | room temperature, 0.1 °C (`0x8000` unknown) |
| 12 | i16 | target temperature, 0.1 °C (`0x8000` unknown) |
| 14 | u8 | power, % (State byte 3) |
| 15 | u32 | the run's end, UTC (State 24-27: its timer's or `RUN_UNTIL`'s; 0 none) |
| 19 | u32 | 0 (not used) |
| 23 | u32 | when the run started, UTC (0 unknown) |
| 27 | u8 | fuel left, % (`0xFF` unknown) |
| 28 | u8 | asked: bit 0 off is asked (State's mode off): with the heater stopping or cooling down, the run is ending (the user, a timer, the failsafe, or a stop of the heater's own); bit 1 the thermostat has paused the heater (State byte 0 bit 6): heat is still asked and it starts again by itself. Neither: what State's mode asks is under way |
| 29 | u32 | run id: the same as the LIVE header's |
| 33 | u32 | seq: this run's LIVE count, 1 for the start, 1 more for each LIVE of the run, the end included. A board restart keeps it with the card. A LIVE that the relay socket did not take goes again with the same seq |

`dump_vectors.cpp` has a record, one with everything unknown, the signed bytes and the signature
by the relay vectors' key (`liveSignedBytes`, `liveSignature`, `RELAY_KEY` in `relayKeyResult`), and
whole start, update and end frames for slot 2 (`liveStart`, `liveUpdate`, `liveEnd`).

## Where it is in the code

- `esp32/components/flamekeeper_ble/`: its own GATT application and attribute table on ESPHome's
  `esp32_ble` event queue (Bluedroid), so the stack enforces the permissions above. GATT and GAP
  callbacks only queue events; the main loop handles them, as every other entity change runs.
  ESPHome's `esp32_ble_server` runs next to it for Device Information.
- `esp32/components/flamekeeper/ble_protocol.*` (records, command handler) and `pairing.*` (rate
  limit, PIN) are plain C++ with no ESPHome or ESP-IDF headers, host-tested in
  `esp32/components/flamekeeper/tests/`. A command becomes a `Controller` request with its source,
  exactly as an entity change becomes one with source "Home Assistant".
- **Wi-Fi transport:** `esp32/components/flamekeeper_net/`, on ESP-IDF's `esp_http_server` (with
  `CONFIG_HTTPD_WS_SUPPORT`), serving the page and the WebSocket. The server task only queues
  frames; the main loop runs the sessions. Records come from the same `encode_*()` functions and
  every command goes to the same `handle_command()` as on Bluetooth. The sign-in, the key table and
  the frame encryption are plain C++ on mbedTLS (`flamekeeper/wifi_session.*`, `access.*`,
  `crypto.*`), host-tested with the mbedTLS sources ESP-IDF ships.
- **Board firmware updates:** `flamekeeper/board_update.*` (plain C++, host-tested: offsets,
  resume, the heater-off rule, timeouts, the checks at the end, rollback detection) writes through
  ESPHome's OTA backend (`EspUpdateFlash` in `board_services.cpp`), which checks the signature and
  selects the new build; ESPHome's `safe_mode` confirms it after 60 s, ESP-IDF's app rollback brings
  the old one back otherwise. Built only with `signed_ota_verification`.
- **Internet relay:** `flamekeeper/relay.*` (identity, ids, tokens, the channel-0 messages) and
  `relay_client.*` (sign-in, roster, channels, back-off, status) are plain C++, host-tested. The
  socket is `flamekeeper_net/relay_socket.*`: esp-tls in a task that exists only while a connection
  is wanted; the server is checked against `flamekeeper_net/relay_roots.pem` through ESP-IDF's
  bundle verifier; mbedTLS buffers are dynamic. Relay channels are sessions of the Wi-Fi transport,
  so every command and record path is the same code.
- **Remote support access:** `flamekeeper/support.*`, plain C++, host-tested: the code, the key and
  the countdown; the rights are `support_allowed()` in `ble_protocol.cpp`.
- **Push notifications and the live card:** `flamekeeper/push.*`, plain C++, host-tested: it reads
  the event log (alerts, runs started and stopped, board started), so every trigger has the log
  record's sequence number and time; preferences are bound to the key id they were set for.
- **Board settings:** `flamekeeper/board_services.*`, owned by the hub and used by both
  transports: the PIN source, the key storage, Wi-Fi setup with the 60 s revert,
  Home Assistant on demand, factory reset (ESPHome's preferences reset, every bond removed).
- **Wi-Fi setup:** ESPHome refuses a `wifi:` block with no network, so the board's profile names a
  placeholder network with `enable_on_boot: false`; the radio stays off until `WIFI_SET` saves the
  app's network (ESPHome's `save_wifi_sta()`) and enables Wi-Fi.
- **Home Assistant on demand:** the hub sets up before the API; with Home Assistant off it marks the
  API failed, so it never listens, and takes its `_esphomelib` service out of mDNS. The key is set
  with `APIServer::save_noise_psk()` and read back from ESPHome's preferences.
