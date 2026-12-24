# Flamekeeper firmware

Open-source firmware for the **Flamekeeper Pro**, a replacement controller board (ECU) for diesel
air heaters. The current hardware revision is rev A2. The board has two processors:

- an **ESP32-C6** that runs everything the user sees: the phone app over Bluetooth LE and Wi-Fi,
  a small web page and HTTP API, Home Assistant, the thermostat, timers and frost protection;
- an **STM32G030 safety MCU** that owns the burn: the start and stop sequences, the glow plug,
  fuel pump and fan, and every fault check. The ESP32 can only ask it for things.

This repository holds the ESP32 firmware (ESPHome on ESP-IDF) and the C code shared with the
safety MCU (the link protocol between the two, and the CO alarm).

> **Status: in development.** The first rev A2 boards are built and run a heater, with the safety
> MCU firmware on their STM32. The app protocol may still change. The install steps below have
> not been tried on a real board.

## What it does

- Heat by power level or to a room temperature, fan only, and fuel priming.
- Frost protection, timers, fuel and hour meters, maintenance reminders and an event log.
- Room temperature from a wired DS18B20 sensor, a Bluetooth thermometer (BTHome, Xiaomi, Govee,
  SwitchBot, RuuviTag), Home Assistant or a thermometer of your own through the HTTP API.
- The Flamekeeper app over Bluetooth, or over Wi-Fi with every frame encrypted end to end; optional
  access from anywhere through an internet relay that cannot read the traffic.
- Home Assistant through ESPHome's native API, off until switched on from the app.
- Signed firmware updates from the app.

## Layout

| Path | |
|---|---|
| `esp32/flamekeeper-rev-a2.yaml` | The board configuration (rev A2). Build this. |
| `esp32/packages/flamekeeper.yaml` | Everything shared: the hub, Bluetooth, Wi-Fi and every Home Assistant entity. |
| `esp32/components/` | The ESPHome components. `flamekeeper/` is the core: plain C++ with host tests. |
| `esp32/tools/` | Signing, release, network flashing and a QEMU boot test. |
| `esp32/keys/` | The project's public release key. |
| `stm32/` | The safety MCU firmware: its core (`core/`: the burn sequencer, the glow pulse planner, the fan controller, the pump stroke driver, the interlock self-tests, the glow plug type check, the parameter table and the link glue), host-tested against a heater model; the board layer (`board/`) and the STM32G030 driver (`hal/`), which run on the first rev A2 boards. |
| `common/` | C99 shared with the safety MCU: the link codec (`link/`), the CO alarm (`co/`), the STM32G030's flash map and option bits (`g030/`), and the host tests' checks (`test/`). |
| [PROTOCOL.md](PROTOCOL.md) | The app protocol, over Bluetooth LE and Wi-Fi. |
| [DESIGN.md](DESIGN.md) | How the firmware is put together, and the link to the safety MCU. |
| [REQUIREMENTS.md](REQUIREMENTS.md) | The requirements that the board puts on the firmware. The ids in code comments (`PMP-7`, `GLW-1`) refer to it. |

## Build

You need [uv](https://docs.astral.sh/uv/) (or Python with `pip install esphome==2026.10.2`) and
`arm-none-eabi-gcc`. ESPHome is pinned to 2026.10.2.

The ESP32 image carries the safety MCU's firmware and installs it on the STM32, so build that first,
from the same checkout:

```bash
stm32/build.sh
cd esp32
uv run --with esphome==2026.10.2 esphome compile flamekeeper-rev-a2.yaml
```

The ESPHome build stops if `stm32/build/safety.bin` is missing, older than any of its sources, or
not the version in `stm32/core/safety.h`: run `stm32/build.sh` again. The image ends up in
`esp32/.esphome/build/flamekeeper/build/`. The board's own web page (`esp32/web/`) is built in;
it and the HTTP API it uses are switched on from the app ([PROTOCOL.md](PROTOCOL.md), "HTTP API and
the board's page"; the endpoints in [esp32/api/openapi.json](esp32/api/openapi.json)).

## Install on your board

A board takes only firmware signed with the key that signed the firmware it is running. Official
releases are signed with the project's key, and the app installs them. If you install your own
build, you sign it with your own key, and from then on your board accepts only builds signed with
that key. To go back to official releases, flash an official image over USB.

1. **Make a signing key** (once) and keep it safe:

   ```bash
   openssl ecparam -name prime256v1 -genkey -noout -out ~/flamekeeper-signing-key.pem
   export FLAMEKEEPER_SIGNING_KEY=~/flamekeeper-signing-key.pem
   ```

2. **Build and sign:**

   ```bash
   stm32/build.sh
   cd esp32
   uv run --with esphome==2026.10.2 esphome compile flamekeeper-rev-a2.yaml
   tools/signing_key.sh sign v2 .esphome/build/flamekeeper/build/firmware.ota.bin signed.bin
   ```

3. **First install, over USB.** Switch the heater off. Remove both the heater's supply and the
   USB-C cable, hold the board's BOOT button, then connect the supply and the USB-C cable and
   release the button once esptool connects: a board on its supply does not restart when you only
   plug in USB. Write the factory image (bootloader, the 8 MB partition table, and the app) and your
   signed app over it. The board stays in the loader after the write until you remove the supply
   and the USB-C cable again. Updates over the air keep that table; a new one needs this step
   again.

   ```bash
   uv run --with esphome==2026.10.2 esptool --chip esp32c6 write-flash 0x0 .esphome/build/flamekeeper/build/firmware.factory.bin
   uv run --with esphome==2026.10.2 esptool --chip esp32c6 write-flash 0x10000 signed.bin
   ```

   `tools/usb_flash.py build --out DIR` does step 2 and `tools/usb_flash.py write --from DIR` this
   write in one step, with no unsigned app on the board at any time (`--help`).

4. **Set it up from the app.** Open the Flamekeeper app near the heater and pair with the PIN on the
   board's label. Wi-Fi and Home Assistant stay off until you switch them on there.

5. **Later updates.** A release build updates from the app, or from a computer through the board's
   HTTP API (signed images only; switch the API on in the app). Both need the heater off:

   ```bash
   FLAMEKEEPER_API_TOKEN=... tools/http_update.py <board address> signed.bin   # or: published
   ```

   A development build (`flamekeeper-rev-a2-dev.yaml`: the same board with
   ESPHome's native OTA) also takes updates from a computer on the network, with the heater off:

   ```bash
   tools/flash_signed.sh flamekeeper-rev-a2-dev.yaml <board address>
   ```

   A board that runs a release build gets the development build over USB (step 3) or through the HTTP API.

6. **The safety MCU's firmware** comes inside the ESP32's, and the board installs it by itself
   when the safety MCU runs another version, with the heater off and cold (up to 3 tries, then the
   "Safety chip update failed" alert until the board restarts, or Try again in the app). Home
   Assistant's "Update safety chip firmware" starts it at once. The heater stays off until the safety MCU reports the new version.

Holding BOOT for 10 seconds while the board runs is a factory reset: every paired phone, setting
and network is forgotten. The firmware and its signing key stay. The board refuses it while a
safety MCU update runs or waits for its confirmation. A phone paired over Bluetooth can
start the same reset from the app while the heater is off (`FACTORY_RESET`, PROTOCOL.md).

## Safety MCU firmware

Needs `arm-none-eabi-gcc` (no vendor HAL or C library). It runs on the first rev A2 boards; the
details not yet checked on the chip are marked UNVERIFIED in the code. The ESP32
image embeds `stm32/build/safety.bin` and updates the STM32 through its ROM bootloader over the link
UART; `esp32/tools/release.sh` and `flash_signed.sh` rebuild it from the same checkout before they
compile. A blank chip gets its option bytes and first image from the ESP32 at the first power-up
after the USB install (WDG-17). The alternative is SWD with
`stm32/tools/program.py`.

```bash
stm32/build.sh           # stm32/build/safety.elf and .bin, and the flash and RAM use
stm32/build.sh bringup   # the bring-up image: stm32/build/bringup.elf and .bin
```

The registers come from ST's device header for the STM32G030 and ARM's Cortex-M0+ core header,
copied unchanged into `stm32/hal/st/` (Apache-2.0, see its README); no vendor HAL.

The bring-up image is for a new board's first power-up, not for a heater in use: the same firmware
with a text console on the link UART (J_DEBUG pins 6 and 7, 115200 8N1) that shows every reading
and runs single, time-limited uses of each stage through the same drivers and interlocks.
`stm32/bringup/console.h` lists its commands; `stm32/bringup/bringup.py` drives it from a USB-UART.

## Production

Two tools in `stm32/tools/`, neither tried on a chip yet. They need an SWD probe (ST-Link, CMSIS-DAP
or J-Link) on J_DEBUG pins 1-5 (GND, V3V3, SWDIO, SWCLK, NRST), with the ESP32 kept off the
STM32's boot pin, and [pyocd](https://pyocd.io), which uv fetches:

```bash
uv run --with pyocd python3 stm32/tools/program.py stm32/build/bringup.bin   # a blank board
uv run --with pyocd python3 stm32/tools/factory_test.py /dev/cu.usbserial-XXXX
python3 stm32/tools/program.py --dry-run stm32/build/safety.bin              # every step, no probe
python3 -I -B -m unittest discover -s stm32/tools/tests                      # their tests
```

- **`program.py`** mass-erases a blank chip, writes the image, reads it back, sets the option bytes
  to the watchdog and boot settings the firmware checks (the IWDG started by hardware, boot from
  the BOOT0 pin) and reloads them. On a board whose parameter pages (30 and 31) hold data it stops
  unless told `--keep-saved` (only the image's pages are erased) or `--wipe-saved`. Read-out
  protection stays off; `--rdp-level1` exists, but a protected board can no longer be read over
  SWD or updated by the ESP32, and unprotecting it erases everything.
- **`factory_test.py`** runs a board with the bring-up image on a test fixture (the loads and
  stand-ins are listed in `factory.toml`, with every window) through the checks that need no hand
  measurement: power-up, reset reason, option bytes, the watchdog reset, the clock, every ADC
  channel, the interlocks and heartbeat, the fan, one glow probe, a pump stroke, the overcurrent
  cut, the CO sensor and a link HELLO. It stops at the first failure of a protective check. If
  every step passes it writes the production image with `program.py` and checks its HELLO.
  `--no-flash` leaves the bring-up image on.
- **The report** is named by the chip's 96-bit unique id, in `./factory-reports/` as `.json` (every
  check's value and window, the configuration and its SHA-256, the production image's SHA-256
  and the option bytes read back), `.txt` (the same for people) and `.log` (the console
  transcript).

The ESP32-C6 gets its serial number and board key (PROTOCOL.md, The PIN) from
`esp32/tools/provision.py`, a uv script that brings its own esptool:

```bash
esp32/tools/provision.py selftest                  # the PIN and the burn commands on virtual eFuses
esp32/tools/provision.py plan --serial auto        # the dry run on the connected board
esp32/tools/provision.py read                      # read a board back
esp32/tools/provision.py next-serial               # the next free serial
esp32/tools/provision.py burn --serial S --confirm-mac MAC     # permanent: the serial and the board key
esp32/tools/provision.py verify --serial S --confirm-mac MAC   # check a burned board again
esp32/tools/provision.py retest                    # the start-up self-test again, on 12 V
esp32/tools/provision.py checkup --yes             # the check up: fan, glow plug and pump run
esp32/tools/provision.py latchtest                 # the overheat cut, with a person's hand
esp32/tools/provision.py label --serial FKA2-2650-0001   # a lost label (needs the master key)
```

- **`plan`** reads the board (chip, MAC addresses, eFuses, the firmware in flash, its boot log),
  checks that the user-data block and key block 5 are free, runs the burn commands on a blank
  virtual ESP32-C6 and gives the label: PIN, QR text and name. It writes nothing. It uses a public
  test master key unless told `--key keychain`; the test key's PINs are not real ones.
- **The burn** writes the serial into the user-data block, burns the board key into key block 5
  (purpose `HMAC_UP`, read- and write-protected) and write-protects the serial. It takes the
  master key from the keychain only, the board's MAC
  in `--confirm-mac`, every check of `plan`, and a board that is not on the local never-burn list.
  It reads the board back and compares its logged key check with the master key's.
- **A burn that was cut** (the cable came out) leaves a board that the burn refuses. When the answer
  has `can_finish`, `burn --finish` with the same serial completes it.
- **The register** (`register.jsonl`, outside the repository) gives each serial to one board only.
  `register copy-to FOLDER` keeps a second copy in a folder of your choice; `register status`
  compares the two. To put a lost register back, copy the second one to
  `~/Library/Application Support/Flamekeeper/provision/register.jsonl`.
- **`latchtest`** proves the overheat cut of a board on its bench plugs (USB, 12 V, the pump or
  10 Ohm, the sensor's stand-in; REQUIREMENTS.md, OVH-18). It says when to close the exchanger
  sensor's two pins and when to open them, and does the rest. A test that does not pass leaves the
  board refusing starts.
- **`--json`** gives one object on stdout for other programs; the exit codes are in the file's
  header. The master key stays in the macOS keychain (`master-key create`, then `master-key backup`
  to an offline copy; `master-key check` compares the copy, `master-key restore` puts it back).

## Tests

```bash
esp32/components/flamekeeper/tests/run.sh   # the core, on your computer
stm32/tests/run.sh                          # the safety core, and end to end with the ESP32 side
common/link/tests/run.sh                    # the link codec
common/co/tests/run.sh                      # the CO alarm
esp32/tools/boot_test.sh --app esp32/signed.bin esp32/.esphome/build/flamekeeper   # boots it in QEMU
```

The core tests build mbedTLS from the copy ESPHome downloads, so compile the board once first.
`dump_vectors.cpp` in the core's tests prints golden vectors (exact bytes for records, sign-in and
encrypted frames) for testing an app against.

## Licence

GPL-3.0. See [LICENSE](LICENSE). `stm32/hal/st/` holds ST's and ARM's headers under their own
Apache-2.0 licences (`LICENSE-ST.md`, `LICENSE-CMSIS.txt`).
