#!/usr/bin/env -S uv run --quiet --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["esptool==5.4.0", "bitstring<5"]
# ///
"""The first flash of a rev A2 board's ESP32-C6 over USB: a build once, then a write for each board.

  usb_flash.py build --out DIR [--version X.Y.Z] [--allow-dirty]
      Builds the safety MCU image (stm32/build.sh) and the rev A2 profile from this checkout, signs
      the app with the release key (signing_key.sh; FLAMEKEEPER_SIGNING_KEY names another key) and
      checks the signature and the app slot. Writes DIR/build.json and the four pieces: bootloader,
      partition table, otadata and the signed app. A new build replaces DIR as a whole, and only
      once it is complete; DIR must be empty, missing or an earlier build of this tool.
  usb_flash.py build --out DIR --version X.Y.Z --app SIGNED
      No build: the pieces of the last build, with SIGNED as the app (release.sh --usb gives its
      signed release image). SIGNED must hold that build's app and verify with the release key.
  usb_flash.py write --from DIR [--port P]
      Reads the chip and its eFuses (read only), refuses a board with secure boot or flash
      encryption on, writes the four pieces in one esptool call, reads each one back, then restarts
      the board into the app (a reset through the USB port with DTR low).

No command writes an eFuse. The unsigned app is never written: a board that stops in the middle of
a write holds no app that refuses the signed updates. Program the safety MCU (stm32/tools/program.py)
before the first write: SWCLK is the safety MCU's BOOT0 pin, and a running ESP32 image drives it.

A blank ESP32 restarts for ever, and its USB port goes away for a moment at each restart: the write
waits for the port and tries again until it catches the chip. If that fails, hold SW_BOOT through a
power cycle (the supply and USB both off, then on), release it once the port shows (provision.py
ports) and write again (docs: the first USB install). After the write the
tool restarts the chip into the app. A chip that SW_BOOT put in its download mode stays in its
loader until the supply and USB are both off, then on again; a USB replug alone does not restart a
board on its supply. A board that runs this firmware enters the download mode through its USB port
by itself, and starts the app after the write.

Each command takes --json: one JSON object on stdout ("format": 1), for every exit code, with
"result" and "problems" [{"code", "text"}]. Progress goes to stderr; it never holds the PIN or a boot
log line (the tool reads no boot log). Exit codes as provision.py: 0 ok, 1 refused (see "problems"),
2 usage, 3 no board, port error or another run ("board-busy") (nothing written), 6 internal error; and 8: the write or its read-back
failed once the write began, so the flash may hold a part of the pieces (write again).
"""

from __future__ import annotations

import hashlib
import json
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import provision  # noqa: E402  (its helpers for the port, the eFuses, the exit codes)
from provision import Stop, note  # noqa: E402

ROOT = HERE.parent.parent  # the repository
ESP32 = ROOT / "esp32"
PROFILE = "flamekeeper-rev-a2.yaml"
BUILD = ESP32 / ".esphome/build/flamekeeper/build"
SAFETY_BIN = ROOT / "stm32/build/safety.bin"
FORMAT = 1
PIECES = {"bootloader/bootloader.bin": "bootloader", "partition_table/partition-table.bin": "partition-table",
          "ota_data_initial.bin": "otadata", "flamekeeper.bin": "app"}


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def bash(script: str, what: str) -> None:
    """Runs a step of the shared tools (common.sh) with their output on stderr."""
    r = subprocess.run(["bash", "-c", f'set -euo pipefail; HERE="{HERE}"; . "$HERE/common.sh"; {script}'],
                       stdout=sys.stderr, stderr=sys.stderr)
    if r.returncode != 0:
        raise Stop(1, "build", f"{what} failed (exit {r.returncode}): see the output above")


def git(*args: str) -> str:
    return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True, check=True).stdout.strip()


def flash_args() -> tuple[list[str], list[tuple[int, str]]]:
    """The esptool settings and (offset, file) pairs of the ESP-IDF build (build/flash_args)."""
    lines = (BUILD / "flash_args").read_text().split("\n")
    settings = lines[0].split()
    pairs = [(int(off, 16), name) for off, name in (line.split() for line in lines[1:] if line.strip())]
    return settings, pairs


# --- build --------------------------------------------------------------------------------------


def cmd_build(args) -> dict:
    out = Path(args.out).resolve()
    if out.exists() and any(out.iterdir()) and not (out / "build.json").exists():
        raise Stop(2, "out-not-empty", f"{out} holds files that are not a build of this tool: give a new folder")
    if args.version and not re.fullmatch(r"\d+\.\d+\.\d+", args.version):
        raise Stop(2, "usage", "--version is MAJOR.MINOR.PATCH")
    commit = git("rev-parse", "HEAD")
    dirty = bool(git("status", "--porcelain", "--untracked-files=no"))
    if dirty and not args.allow_dirty:
        raise Stop(1, "dirty", "the checkout has changes that are not committed: commit them (or --allow-dirty)")

    if args.app:
        if not args.version:
            raise Stop(2, "usage", "--app needs --version: the version of the release that SIGNED is")
        app = Path(args.app).resolve()
        if not app.read_bytes().startswith((BUILD / "firmware.ota.bin").read_bytes()):
            raise Stop(1, "app-mismatch", f"{app} does not hold the app of the last build: build again")
    else:
        note("building the safety MCU image")
        bash("build_safety_mcu", "the safety MCU build")
    m = re.search(rb"Flamekeeper safety ([0-9.]+)", SAFETY_BIN.read_bytes())
    safety_version = m.group(1).decode() if m else None
    if not args.app:
        note(f"building {PROFILE}")
        version_arg = f'-s firmware_version "{args.version}"' if args.version else ""
        bash(f'cd "$ROOT/esp32" && uv run --quiet --with "esphome==$ESPHOME_VERSION" esphome -q {version_arg} '
             f'-s update_public_key "$KEYS/release_public.bin" compile {PROFILE}', "the ESPHome build")
    info = json.loads((BUILD.parent / "build_info.json").read_text())
    firmware_version = args.version or read_version()

    settings, pairs = flash_args()
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = Path(tempfile.mkdtemp(prefix=out.name + ".", dir=out.parent))
    try:
        images = []
        for offset, name in pairs:
            kind = PIECES.get(name)
            if kind is None:
                raise Stop(1, "build", f"the build's flash_args lists {name}, which this tool does not know")
            dest = tmp / f"{kind}.bin"
            if kind == "app":
                if args.app:
                    shutil.copyfile(args.app, dest)
                else:
                    note("signing the app")
                    bash(f'"$HERE/signing_key.sh" sign v2 "{BUILD / "firmware.ota.bin"}" "{dest}"', "signing")
                bash(f'"$HERE/signing_key.sh" verify v2 "{dest}"', "the signature check")
                bash(f'fits_app_slot "{dest}" "{BUILD.parent}"', "the app slot check")
            else:
                shutil.copyfile(BUILD / name, dest)
            images.append({"name": kind, "offset": f"0x{offset:x}", "file": dest.name, "bytes": dest.stat().st_size,
                           "sha256": sha256(dest), "signed": kind == "app"})
        result = {"commit": commit, "dirty": dirty, "firmware_version": firmware_version,
                  "safety_version": safety_version, "esphome": info.get("esphome_version"),
                  "flash_settings": settings, "images": images, "signature": "verified"}
        (tmp / "build.json").write_text(json.dumps({"format": FORMAT, **result}, indent=1) + "\n")
        if out.exists():
            shutil.rmtree(out)
        tmp.rename(out)
    finally:
        if tmp.exists():
            shutil.rmtree(tmp)
    return {"result": "ok", "problems": [], **result, "out": str(out)}


def read_version() -> str | None:
    """The profile's default firmware_version (packages/flamekeeper.yaml), when --version is not given."""
    m = re.search(r'firmware_version:\s*"([0-9.]+)"', (ESP32 / "packages/flamekeeper.yaml").read_text())
    return m.group(1) if m else None


# --- write --------------------------------------------------------------------------------------


def load_build(folder: Path) -> dict:
    try:
        b = json.loads((folder / "build.json").read_text())
    except (OSError, ValueError) as e:
        raise Stop(1, "no-build", f"no build in {folder} ({e}): run usb_flash.py build --out {folder}")
    for img in b["images"]:
        path = folder / img["file"]
        if not path.exists() or path.stat().st_size != img["bytes"] or sha256(path) != img["sha256"]:
            raise Stop(1, "build-mismatch", f"{path} does not match build.json: build again")
    return b


CHIP_TRIES = 4
PORT_WAIT_S = 8  # a blank ESP32's port is there for about 5 s, then gone for about 0.5 s


def wait_restart(port: str) -> None:
    """Waits until the port is new: gone, then back. A blank ESP32 restarts all the time, and esptool
    catches it just after a restart. Ends after PORT_WAIT_S in any case."""
    end = time.monotonic() + PORT_WAIT_S
    gone = False
    while time.monotonic() < end:
        there = any(p["port"] == port for p in provision.usb_ports())
        if there and gone:
            time.sleep(0.2)
            return
        gone = gone or not there
        time.sleep(0.05)


def cmd_write(args) -> dict:
    folder = Path(args.from_dir).resolve()
    build = load_build(folder)
    port = args.port or provision.find_port()
    for left in reversed(range(CHIP_TRIES)):  # nothing is written yet: a new try is safe
        note(f"reading the chip on {port} (it restarts in its download mode)")
        r = provision.run_tool("esptool", ["--port", port, "--after", "no-reset", "chip-id"], check=False)
        text = r.stdout + r.stderr
        m = re.search(r"(ESP32-[A-Z0-9]+)", text)
        if r.returncode == 0 and m:
            break
        if left:
            note("no answer: waiting for the chip's next restart")
            wait_restart(port)
    else:
        raise Stop(3, "no-download-mode", f"the chip on {port} did not enter its download mode: hold SW_BOOT "
                   f"through a power cycle (supply and USB off, then on), release it once the port shows, and run "
                   f"again ({text.strip()[-200:]})")
    out = {"port": port, "chip": m.group(1), "chip_revision": None, "mac": None, "efuse": None,
           "build": {k: build[k] for k in ("commit", "firmware_version", "safety_version")}, "images": []}
    if rev := re.search(r"revision (v[0-9.]+)", text):
        out["chip_revision"] = rev.group(1)
    if out["chip"] != "ESP32-C6":
        restart_into_app(port)
        return {"result": "refused", "problems": [{"code": "chip", "text": f"{out['chip']}: not an ESP32-C6"}], **out}
    r = provision.run_tool("espefuse", ["--chip", provision.CHIP, "--port", port, "--before", "no-reset", "summary",
                                        "--format", "json"], check=False)
    if r.returncode != 0:
        raise Stop(3, "efuse-read", f"the eFuse read failed, nothing written: {(r.stderr or r.stdout).strip()[-300:]}")
    fields = provision.efuse_json(r.stdout)
    out["mac"] = provision.mac_text(fields)
    state = provision.efuse_state(fields)
    out["efuse"] = {k: state[k] for k in ("secure_boot", "flash_encryption", "key5_empty", "block3_empty")}
    problems = []
    if state["secure_boot"]:
        problems.append({"code": "secure-boot", "text": "secure boot is on: this tool does not write such a board"})
    if state["flash_encryption"]:
        problems.append({"code": "flash-encryption", "text": "flash encryption is on: this tool does not write "
                                                             "such a board"})
    if problems:
        restart_into_app(port)
        return {"result": "refused", "problems": problems, **out}

    pairs = [a for img in build["images"] for a in (img["offset"], str(folder / img["file"]))]
    note(f"writing {len(build['images'])} pieces")
    for step, args in (("write", ["--after", "no-reset", "write-flash", *build["flash_settings"], *pairs]),
                       ("verify", ["--after", "no-reset", "verify-flash", *pairs])):
        r = provision.run_tool("esptool", ["--chip", provision.CHIP, "--port", port, "--before", "no-reset", *args],
                               check=False)
        if r.returncode != 0:  # the flash may hold a part of the pieces: write again
            raise Stop(8, f"{step}-failed", f"esptool {step} failed once the write began: write the board again "
                       f"({(r.stderr or r.stdout).strip()[-300:]})", **out)
        if step == "write":
            note("reading them back")
    out["images"] = [{k: img[k] for k in ("name", "offset", "bytes", "sha256")} | {"verified": True}
                     for img in build["images"]]
    restart_into_app(port)
    return {"result": "ok", "problems": [], **out}


def restart_into_app(port: str) -> None:
    """Restarts the chip into the app through its USB Serial/JTAG port: RTS pulses the reset while DTR
    stays low. esptool's hard reset pulses RTS only, and DTR, left high from its open, makes the
    chip start in its download mode again."""
    import serial

    note("restarting the board into the app")
    conn = serial.Serial(None, 115200)
    conn.port = port
    conn.dtr = False
    conn.rts = False
    conn.open()
    conn.rts = True  # the reset, with DTR low: a normal start
    time.sleep(0.2)
    conn.rts = False
    try:
        conn.close()
    except (serial.SerialException, OSError):
        pass  # the port goes away with the restart


# --- output -------------------------------------------------------------------------------------


def text_report(out: dict) -> str:
    lines = [f"Result: {out.get('result')}"]
    lines += [f"  problem [{p['code']}]: {p['text']}" for p in out.get("problems", [])]
    if out.get("command") == "build" and out.get("images"):
        lines.append(f"Build {out['commit'][:12]}{' (dirty)' if out['dirty'] else ''}: firmware "
                     f"{out['firmware_version']}, safety MCU {out['safety_version']}, ESPHome {out['esphome']}")
    if out.get("command") == "write" and out.get("chip"):
        lines.append(f"Board on {out['port']}: {out['chip']} {out['chip_revision'] or ''}, MAC {out['mac']}")
        if e := out.get("efuse"):
            lines.append("  eFuses: " + ", ".join(f"{k} {v}" for k, v in e.items()))
    for img in out.get("images", []):
        lines.append(f"  {img['offset']:>8} {img['name']}: {img['bytes']} bytes, SHA-256 {img['sha256']}"
                     f"{', verified' if img.get('verified') else ''}")
    if "out" in out:
        lines.append(f"In {out['out']}")
    return "\n".join(lines)


def main() -> int:
    ap = provision.Parser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--json", action="store_true", help="one JSON object on stdout")
    sub = ap.add_subparsers(dest="command", required=True)
    p = sub.add_parser("build")
    p.add_argument("--out", required=True)
    p.add_argument("--version", help="the firmware version (MAJOR.MINOR.PATCH); default the profile's")
    p.add_argument("--allow-dirty", action="store_true", help="build a checkout with changes that are not committed")
    p.add_argument("--app", help="no build: the last build's pieces with this signed app (release.sh --usb)")
    p = sub.add_parser("write")
    p.add_argument("--from", dest="from_dir", required=True)
    p.add_argument("--port")
    if "--json" in sys.argv[1:]:  # accepted before or after the command
        sys.argv.remove("--json")
        sys.argv.insert(1, "--json")
    as_json = "--json" in sys.argv[1:2]
    command = next((a for a in sys.argv[1:] if a in ("build", "write")), None)
    code = 0
    try:
        args = ap.parse_args()
        command = args.command
        if command == "write":
            provision.lock_board("usb_flash.py write")
        out = {"build": cmd_build, "write": cmd_write}[command](args)
        if out.get("result") == "refused":
            code = 1
    except Stop as e:
        out = {"result": "error" if e.code in (3, 6, 8) else "refused", "problems": [e.problem], **e.extra}
        code = e.code
    except Exception as e:  # noqa: BLE001 - reported as exit 6
        out, code = {"result": "error", "problems": [{"code": "internal", "text": f"{type(e).__name__}: {e}"}]}, 6
    out = {"format": FORMAT, "command": command, **out}
    print(json.dumps(out, indent=1) if as_json else text_report(out))
    return code


if __name__ == "__main__":
    sys.exit(main())
