# Agent notes

Firmware for the Flamekeeper heater ECU. Read [README.md](README.md) for the layout and build,
[DESIGN.md](DESIGN.md) for the architecture and the safety MCU link, [PROTOCOL.md](PROTOCOL.md) for
the app protocol, [REQUIREMENTS.md](REQUIREMENTS.md) for the requirements that the board puts on the
firmware.

## Commands

```bash
esp32/components/flamekeeper/tests/run.sh       # core host tests (needs one board compile first, for mbedTLS)
stm32/tests/run.sh                              # safety core, and end to end with the ESP32 side
common/link/tests/run.sh && common/co/tests/run.sh
stm32/build.sh && cd esp32 && uv run --with esphome==2026.10.2 esphome compile flamekeeper-rev-a2.yaml
esp32/tools/boot_test.sh --app SIGNED.bin esp32/.esphome/build/flamekeeper   # exit 2 is a clean C6 run
```

Run the host tests after any change under `components/flamekeeper/` or `common/`, and compile the
board after any change to the ESPHome components or YAML.

## Rules

- **Safety first.** The safety MCU owns the burn; the ESP32 only asks. Never add a path that starts
  the heater without an explicit request, resumes heating after a restart, or bypasses the
  controller. Every request goes through `Controller`, whatever its source.
- **Never drive the safety MCU's reset or boot pins** outside the update path, and only after
  `UPDATE_PREPARE` succeeds.
- **Keep the core plain C++** (`components/flamekeeper/`): no ESPHome or ESP-IDF headers in files the
  host tests build. ESPHome glue goes in the hub and the platform files.
- **Backward compatibility from 1.0.0** (PROTOCOL.md, Versioning). The app protocol, the HTTP API
  and the Home Assistant entities change only by addition: new opcodes, new fields at the end of a
  record, new settings. Nothing that a release has shipped is changed or removed. An update keeps
  the settings, the pairings and the history. The link between the two chips can change in place,
  but a new board firmware must still update a safety MCU that runs firmware from any 1.x release.
- **Golden vectors.** `esp32/components/flamekeeper/tests/dump_vectors.cpp` produces the bytes app
  developers test against. A change to its output is a protocol change: say so in the commit message.
- **ESPHome is pinned** to 2026.10.2 (`esp32/tools/common.sh`, README.md). `board_services.cpp`
  reads one ESPHome preference id directly; check it before moving to a newer ESPHome.
- **No secrets in the repository.** No signing keys, Wi-Fi credentials or API keys; the board gets
  those at setup.
- **Docs stay short.** README.md for people building and installing, DESIGN.md and PROTOCOL.md for
  how it works. The code and its tests carry the details.

## Commit messages and comments

Commit messages and code comments use ASD-STE100 Simplified Technical English: short sentences
(20 words at most for an instruction, 25 for a description), active voice, simple tenses, one name
for one thing, no idiom, no contraction, no Latin abbreviation.

- **Header:** `topic: what changed`. One short line (72 characters at most), lowercase topic, verb
  in the past tense: `bluetooth: added a rate limit to passkey pairing`. Use a topic the log
  already has (`git log --format=%s | cut -d: -f1 | sort -u`) when one fits.
- **Body:** optional and short. No pronoun: "Added X", "Changed Y", "Fixed Z". Give the reason only
  when the change does not show it.
- **Nothing private or personal:** no person, role, approval or decision, no review, audit or
  ticket number from outside this repository, no branch name, no commit id.
- **Comments** tell what the code does now, or why. No history ("now", "no longer", "used to",
  "previously") and nothing about the change that added the line: that belongs in the commit
  message. Keep comments short and exact. Requirement ids such as `PMP-7` and `GLW-1` stay: they refer to
  [REQUIREMENTS.md](REQUIREMENTS.md).
