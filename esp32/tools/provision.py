#!/usr/bin/env -S uv run --quiet --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["esptool==5.4.0", "bitstring<5"]
# ///
"""Board provisioning: the serial number and the board key of an ESP32-C6 board (PROTOCOL.md, The PIN).

For each board, production writes the serial into the eFuse user-data block (BLOCK3) and burns
board key = HMAC-SHA256(master key, serial) into eFuse key block 5 with purpose HMAC_UP. The label
PIN and its QR code come from the same key. The master key is in the macOS keychain, never in a file
of this repository.

  provision.py plan --serial S|auto [--port P] [--key test|keychain] [--log-seconds N]
      The dry run: reads the board, checks that it can take the serial and the key, runs the burn
      commands on virtual eFuses and gives the label. Writes nothing to the board, the keychain or
      the register.
  provision.py read [--port P] [--log-seconds N]
      Reads the board back: chip, MAC addresses, eFuse state, firmware in flash, boot log.
  provision.py label --serial S [--key keychain|test] [--bluetooth B]
      The PIN, the QR text and the name for a serial, with no board (a lost label).
  provision.py label --no-key --board N [--bluetooth B]
      The label of a board with no board key: the fixed PIN 123456, and "BOARD-N" in place of the
      serial (no key check).
  provision.py next-serial
      The next free serial from the register.
  provision.py ports
      The connected ESP32-C6 USB ports, their MAC addresses and whether each is on the never-burn list
      (no port is opened).
  provision.py master-key status|create|backup FILE|restore FILE|check FILE
      create refuses while the register has boards: a new key gives wrong PINs for them. restore puts a
      backup into an empty keychain, check compares a backup with the keychain by the key id.
  provision.py register status|copy-to FOLDER
      The number of lines, the second copy and whether it is the same. copy-to sets the folder of the
      second copy (not in a git repository: it holds MAC addresses) and brings it up to date; each
      verified burn then adds its lines there. A lost register: put the copy back as register.jsonl.
  provision.py burn --serial S --confirm-mac MAC [--finish] [--port P] [--yes] [--log-seconds N]
      Adds a line to the register ("verified": false), burns the serial and the board key with the
      keychain master key, reads the board back and adds a verified line. Thus next-serial never
      gives the serial again, also when the port is lost. A board that does not read back as
      expected exits 6, with no label; "no-read-back": it does not answer, and verify checks it
      later. After a burn that wrote nothing, burn takes the same serial for the same board. Exits 5
      before it opens a port when BURN_ENABLED is False. Each answer has "write_started": false when no
      eFuse was written. A burn that was cut leaves a board that burn refuses: "can_finish" true says
      that --finish completes it. --finish needs the register's line of this serial and board, and
      eFuse blocks that are empty or hold what the burn writes. "cannot-take-key": no burn can.
  provision.py verify --serial S --confirm-mac MAC [--port P] [--log-seconds N]
      Reads a burned board and checks the serial, key block 5 and the key check in its boot log.
      When all are right, adds a verified line to the register (once for each serial). Writes no
      eFuse. Refused (exit 1) when a check fails or the register gives the serial to another board.
  provision.py retest [--port P]
      Runs the safety MCU's failed start-up self-test again (heater off), with no restart of the
      ESP32, and gives the new result and the supply voltage. For a board that got its 12 V after
      USB. Exit 1 when the test fails again ("no-supply" below 9 V) or the firmware refuses it.
  provision.py latchtest [--port P]
      The safety-chain test of a board on its bench plugs, with USB and 12 V, the pump (or 10 Ohm)
      and the heat-exchanger sensor's stand-in on. It restarts the safety MCU and runs its self-test
      first, so it needs no retest before it. The person closes the sensor's two pins when told, with
      100 Ohm, and opens them when told; the board does the rest (OVH-18). It ends with "verdict":
      passed (exit 0), failed (exit 1, with the part) or not_tested (exit 1, 3, 6 or 7, with the
      reason: no 12 V, no pump, a sensor that never read hot, a test cut short). A test that fails or
      is cut leaves the board refusing starts until it passes or restarts. With --json, each step is
      one JSON line on stderr: {"step", "text"}.
      Needs firmware 1.0.4 or later.
  provision.py selftest
      Checks the PIN computation, the register's rules and the burn commands, a cut burn included, on
      virtual eFuses (tests/provision_selftest.py). No board.

Each command takes --json: one JSON object on stdout ("format": 1), for every exit code, with
"result" and "problems" [{"code", "text"}]. Progress goes to stderr; it never holds the PIN, the QR
text or a boot log line. "warnings" has the form of "problems" and does not change the result.
Exit codes: 0 ok, 1 refused (see "problems"), 2 usage, 3 no board, a port error or a port that
another program holds ("port-in-use"), 4 master key missing or keychain refused, 5 burn locked, 6
burn step failed, wrong read-back, simulation, internal error or an answer that is not valid JSON
("broken-answer"), 7 no STATUS, CHECKUP, SELFTEST or LATCHTEST answer (read --no-restart, checkup,
retest, latchtest).

One run at a time: plan, read, burn, verify, checkup, retest, latchtest and usb_flash.py write hold a
lock from before the first access to a port until they end. A second run opens no port and stops with exit 3,
"board-busy".

The board key is never shown and never written to a file: espefuse reads it from a pipe. The PIN is
in the output for the label only. The test master key is public: SHA-256("flamekeeper test master
key"); its PINs are not real ones, and the burn refuses it.

Local files (FLAMEKEEPER_PROVISION_DIR, default ~/Library/Application Support/Flamekeeper/provision):
register.jsonl, one line for each burned board; board.lock, the run that uses the board; never-burn, one MAC address on each line (the
development boards).

The board is read first from the running firmware: the tool sends "status" on the USB port and
the firmware answers with one STATUS line (board_services.cpp), with no restart ("source":
"status"). A firmware with no answer is read the slow way: esptool reads in download mode, then the
board restarts and the tool reads its boot log. read --no-restart reads STATUS only (exit 7 with
no answer); its "mcu_install" gives the safety MCU's first install (none, running, no_answer, done,
failed, with the job's text), null on a firmware without it. "supply_v" in "log" is the supply that
the safety MCU measures, null when unknown. From firmware 1.0.4, "log" also has "co" (the CO sensor:
not_fitted, warming_up, learning, ok, alarm, sensor_fault, too_cold), "fault" and "fault_reason" (0:
none), "alerts" (a bit for each alert, PROTOCOL.md), "pin_changed" (the board uses a PIN set by a
person, not the label's) and "safety_reset" (why the safety MCU last started); null when unknown.

The firmware also takes "checkup a5", "checkup stop" and "checkup" on the USB port (PROTOCOL.md,
Check up): one CHECKUP line with the CHECKUP_STATUS record in hex and the refusal. The checkup
command drives them: it starts the check up, reads it each second up to its end, and stops it on
SIGINT.
"""

from __future__ import annotations

import argparse
import base64
import contextlib
import datetime as dt
import fcntl
import hashlib
import hmac
import json
import os
import re
import secrets
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zlib
from pathlib import Path

FORMAT = 1
CHIP = "esp32c6"
# Production burns the serial and the board key. Set to False to lock the burn (exit 5).
BURN_ENABLED = True

KEY_BLOCK = "BLOCK_KEY5"  # flamekeeper-rev-a2.yaml pin_efuse_key: 5
KEY_PURPOSE = "KEY_PURPOSE_5"
SERIAL_BLOCK = "BLOCK_USR_DATA"  # BLOCK3, read by the firmware (board_services.cpp, board_ids)
SERIAL_MAX = 24  # bytes 25-30 of BLOCK3 are the CUSTOM_MAC field: they stay 0
SERIAL_RE = re.compile(r"^[A-Z0-9][A-Z0-9-]{3,23}$")
# The serial that "auto" gives: board, ISO year and week, number in that week.
SERIAL_PREFIX = "FKA2"
ESPRESSIF_USB = (0x303A, 0x1001)  # the native USB-Serial-JTAG port of the ESP32-C6
BT_OFFSET = 2  # ESP-IDF, four universal MAC addresses: Bluetooth = base MAC, last byte + 2

KEYCHAIN_SERVICE = "Flamekeeper PIN master key"
KEYCHAIN_ACCOUNT = "production"
TEST_MASTER_KEY = hashlib.sha256(b"flamekeeper test master key").digest()
PASSKEY_LIMIT = 1_000_000


class Stop(Exception):
    """Ends a command with an exit code and a problem; extra goes into the output."""

    def __init__(self, code: int, problem: str, text: str, **extra):
        super().__init__(text)
        self.code = code
        self.problem = {"code": problem, "text": text}
        self.extra = extra


class Parser(argparse.ArgumentParser):
    def error(self, message: str):
        raise Stop(2, "usage", message)


def note(text: str) -> None:
    say(text, sys.stderr)


def say(text: str, stream) -> None:
    """Prints a line. When the program that read this tool's output is gone, the work goes on with no output."""
    try:
        print(text, file=stream, flush=True)
    except BrokenPipeError:
        os.dup2(os.open(os.devnull, os.O_WRONLY), stream.fileno())


# --- Keys, PIN, label ---------------------------------------------------------------------------


def board_key(master: bytes, serial: str) -> bytes:
    return hmac.new(master, serial.encode("ascii"), hashlib.sha256).digest()


def label_pin(key: bytes) -> str:
    """HMAC(board key, "fk1 pin" || counter), as pairing.cpp label_pin computes it."""
    limit = 0xFFFFFFFF - (0xFFFFFFFF % PASSKEY_LIMIT)
    for counter in range(256):
        r = int.from_bytes(hmac.new(key, b"fk1 pin" + bytes([counter]), hashlib.sha256).digest()[:4], "big")
        if r < limit:
            return f"{r % PASSKEY_LIMIT:06d}"
    raise Stop(6, "no-pin", "256 rejections in a row")


def key_check(key: bytes) -> str:
    """The value the board logs as "Board key check" (pairing.cpp key_check)."""
    return hmac.new(key, b"fk1 key check", hashlib.sha256).digest()[:4].hex()


def master_id(master: bytes) -> str:
    return hmac.new(master, b"fk1 key id", hashlib.sha256).digest()[:4].hex()


def label_of(serial: str, pin: str, bluetooth: str | None, check: str | None) -> dict:
    out = {"serial": serial, "pin": pin, "qr": f"flamekeeper://pair?s={serial}&k={pin}", "name": None,
           "key_check": check}
    if bluetooth:
        b = bytes.fromhex(bluetooth.replace(":", ""))
        out["name"] = f"Flamekeeper {b[4]:02X}{b[5]:02X}"  # board_services.cpp name()
    return out


def label(master: bytes, serial: str, bluetooth: str | None) -> dict:
    key = board_key(master, serial)
    return label_of(serial, label_pin(key), bluetooth, key_check(key))


def keyless_label(board: int, bluetooth: str | None) -> dict:
    """A board with no board key: the fixed PIN (pairing.h UNPROVISIONED_PIN), the board number as the serial."""
    serial = f"BOARD-{board}"
    check_serial(serial)
    return label_of(serial, "123456", bluetooth, None)


def check_serial(serial: str) -> None:
    if not SERIAL_RE.match(serial):
        raise Stop(2, "bad-serial", f"a serial is A-Z, 0-9 and '-', 4 to {SERIAL_MAX} characters: {serial!r}")


def serial_bytes(serial: str) -> bytes:
    return serial.encode("ascii").ljust(32, b"\0")


# --- Master key ---------------------------------------------------------------------------------


def keychain_key() -> bytes | None:
    r = subprocess.run(["security", "find-generic-password", "-s", KEYCHAIN_SERVICE, "-a", KEYCHAIN_ACCOUNT, "-w"],
                       capture_output=True, text=True)
    if r.returncode == 44:  # not found
        return None
    if r.returncode != 0:
        raise Stop(4, "keychain", "the keychain refused to give the master key")
    key = base64.b64decode(r.stdout.strip())
    if len(key) != 32:
        raise Stop(4, "keychain", "the master key in the keychain is not 32 bytes")
    return key


def master_key(source: str) -> tuple[bytes, dict]:
    if source == "test":
        return TEST_MASTER_KEY, {"source": "test", "id": master_id(TEST_MASTER_KEY)}
    key = keychain_key()
    if key is None:
        raise Stop(4, "no-master-key", "no master key in the keychain (provision.py master-key create)")
    return key, {"source": "keychain", "id": master_id(key)}


def store_key(key: bytes) -> None:
    """Puts the master key in the keychain. The command goes through stdin, so the key is never in the
    arguments of a process."""
    line = (f'add-generic-password -s "{KEYCHAIN_SERVICE}" -a "{KEYCHAIN_ACCOUNT}" '
            f"-w {base64.b64encode(key).decode()}\n")
    subprocess.run(["security", "-i"], input=line, capture_output=True, text=True)
    if keychain_key() != key:
        raise Stop(4, "keychain", "the keychain refused the key")


def backup_key(path: Path) -> bytes:
    """The key in a file of master-key backup. Its id line proves the copy."""
    m = None
    try:
        m = re.fullmatch(r"Flamekeeper PIN master key, id ([0-9a-f]{8})\n([A-Za-z0-9+/=]+)\n?", path.read_text())
        key = base64.b64decode(m.group(2), validate=True) if m else b""
    except (OSError, ValueError) as e:
        raise Stop(1, "bad-backup", f"{path} cannot be read as a backup: {type(e).__name__}") from None
    if len(key) != 32 or master_id(key) != m.group(1):
        raise Stop(1, "bad-backup", f"{path} does not hold a whole master key")
    return key


def cmd_master_key(args) -> dict:
    if args.action in ("backup", "restore", "check") and not args.file:
        raise Stop(2, "usage", f"master-key {args.action} FILE")
    key = keychain_key()
    if args.action == "status":
        return {"present": key is not None, "id": master_id(key) if key else None}
    if args.action in ("create", "restore") and key is not None:
        raise Stop(1, "exists", "a master key is already in the keychain: never replace it")
    if args.action == "create":
        if register():
            raise Stop(1, "register-has-keys", "the register holds boards that were burned with a master key: a new one "
                       "gives wrong PINs for them. Put the backup back: master-key restore FILE")
        key = secrets.token_bytes(32)
        store_key(key)
        return {"present": True, "id": master_id(key), "text": "made a new master key: back it up offline"}
    path = Path(args.file)
    if args.action == "restore":
        key = backup_key(path)
        used = {x["key_id"] for x in register() if x.get("key_id")}
        if used and master_id(key) not in used:
            raise Stop(1, "other-master-key", f"the backup holds the key {master_id(key)}, and the register's boards "
                                              f"were burned with {', '.join(sorted(used))}")
        store_key(key)
        return {"result": "ok", "present": True, "id": master_id(key), "text": "the master key is in the keychain again"}
    if key is None:
        raise Stop(4, "no-master-key", "no master key in the keychain")
    if args.action == "check":
        other = master_id(backup_key(path))
        if other != master_id(key):
            raise Stop(1, "other-master-key", f"the backup holds the key {other}, the keychain {master_id(key)}")
        return {"result": "ok", "present": True, "id": other, "text": "the backup holds the keychain's master key"}
    if path.exists():
        raise Stop(2, "exists", f"{path} exists")
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(f"Flamekeeper PIN master key, id {master_id(key)}\n{base64.b64encode(key).decode()}\n")
    return {"present": True, "id": master_id(key), "file": str(path)}


def check_key_id(serial: str, key_info: dict) -> None:
    """The register's boards keep the master key that they were burned with: another one gives a wrong PIN."""
    used = {x["key_id"] for x in register() if x["serial"] == serial and x.get("key_id")}
    if used - {key_info["id"]}:
        raise Stop(1, "other-master-key", f"{serial} was burned with the master key {', '.join(sorted(used))}, and the "
                                          f"keychain holds {key_info['id']}: put that key's backup back")


# --- Local files --------------------------------------------------------------------------------


def local_dir() -> Path:
    d = os.environ.get("FLAMEKEEPER_PROVISION_DIR")
    return Path(d) if d else Path.home() / "Library/Application Support/Flamekeeper/provision"


LOCK_FDS: list[int] = []  # the board lock of this run; its esptool and espefuse calls hold it too


def lock_board(command: str) -> None:
    """One run at a time with a board, for the whole command: two on one port break each other's
    transfer. One lock for all ports, because a port can come back with another name. It ends with
    the run and its tool calls, in any case. Taken before any port is opened."""
    path = local_dir() / "board.lock"
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        holder = os.pread(fd, 200, 0).decode(errors="replace").strip()
        os.close(fd)
        raise Stop(3, "board-busy", f"another run uses the board ({holder or 'starting'}): this one opened no port. "
                                    "Wait until it ends, then run again")
    os.ftruncate(fd, 0)
    os.pwrite(fd, f"{command}, pid {os.getpid()}, from {dt.datetime.now():%H:%M:%S}".encode(), 0)
    LOCK_FDS.append(fd)


def register_file() -> Path:
    return local_dir() / "register.jsonl"


def read_register(path: Path) -> list[dict]:
    if not path.exists():
        return []
    out = []
    for n, line in enumerate(path.read_text(errors="replace").splitlines(), 1):
        if not line.strip():
            continue
        try:
            entry = json.loads(line)
            if not isinstance(entry["serial"], str) or not isinstance(entry["mac"], str):
                raise ValueError
        except (ValueError, KeyError, TypeError):
            raise Stop(1, "bad-register", f"line {n} of {path} cannot be read: {line[:60]!r}. The serial in it can be in "
                       "use. Correct the line from the second copy or from the boards' records, then run again") from None
        out.append(entry)
    return out


def register() -> list[dict]:
    return read_register(register_file())


def append_lines(path: Path, lines: list[str]) -> None:
    """Adds whole lines and waits until the disk has them: a serial that is lost is given again."""
    with open(path, "a+b") as f:
        if f.tell():
            f.seek(-1, os.SEEK_END)
            if f.read(1) != b"\n":
                f.write(b"\n")
        f.write("".join(x + "\n" for x in lines).encode())
        f.flush()
        os.fsync(f.fileno())


def register_copy() -> Path | None:
    """The register's second copy, in the folder that "register copy-to" set."""
    path = local_dir() / "register-copy"
    return Path(path.read_text().strip()) / "register.jsonl" if path.exists() else None


def missing_in_copy(copy: Path) -> list[str]:
    have = {json.dumps(x) for x in read_register(copy)}
    return [line for x in register() if (line := json.dumps(x)) not in have]


def copy_register() -> list[dict]:
    """Adds the lines that the second copy does not have. It never stops a burn: gives a warning."""
    copy = register_copy()
    if copy is None:
        return [{"code": "no-register-copy", "text": "the register has no second copy: register copy-to FOLDER"}]
    try:
        if not copy.parent.is_dir():
            raise OSError(f"no folder {copy.parent}")
        append_lines(copy, missing_in_copy(copy))
    except (OSError, Stop) as e:
        return [{"code": "register-copy", "text": f"the register's second copy was not written: {e}"}]
    return []


def cmd_register(args) -> dict:
    if args.action == "copy-to":
        if not args.folder:
            raise Stop(2, "usage", "register copy-to FOLDER")
        folder = Path(args.folder).expanduser().resolve()
        if not folder.is_dir():
            raise Stop(2, "usage", f"no folder {folder}")
        if any((d / ".git").exists() for d in (folder, *folder.parents)):
            raise Stop(1, "in-repository", f"{folder} is in a git repository, and the register holds MAC addresses: "
                                           "choose another folder")
        append_lines(folder / "register.jsonl", missing_in_copy(folder / "register.jsonl"))
        local_dir().mkdir(parents=True, exist_ok=True)
        (local_dir() / "register-copy").write_text(f"{folder}\n")
    copy = register_copy()
    ok = None
    if copy is not None:
        try:
            ok = copy.exists() and {json.dumps(x) for x in read_register(copy)} == {json.dumps(x) for x in register()}
        except (OSError, Stop):
            ok = False
    return {"result": "ok", "lines": len(register()), "copy": str(copy) if copy else None, "copy_ok": ok}


def never_burn_file() -> Path:
    return local_dir() / "never-burn"


def never_burn() -> set[str]:
    path = never_burn_file()
    if not path.exists():
        return set()
    return {line.split("#")[0].strip().lower() for line in path.read_text().splitlines() if line.split("#")[0].strip()}


def list_warnings() -> list[dict]:
    """A missing never-burn list protects no board: say it."""
    if never_burn_file().exists():
        return []
    return [{"code": "no-never-burn-list", "text": f"there is no never-burn list ({never_burn_file()}): no development "
                                                   "board is protected"}]


def next_serial(today: dt.date | None = None) -> str:
    y, w, _ = (today or dt.date.today()).isocalendar()
    head = f"{SERIAL_PREFIX}-{y % 100:02d}{w:02d}-"
    used = [int(e["serial"][len(head):]) for e in register()
            if e["serial"].startswith(head) and e["serial"][len(head):].isdigit()]
    return f"{head}{max(used, default=0) + 1:04d}"


# --- esptool and espefuse -----------------------------------------------------------------------


def run_tool(module: str, args: list[str], check: bool = True) -> subprocess.CompletedProcess:
    r = subprocess.run([sys.executable, "-m", module, *args], capture_output=True, text=True, pass_fds=LOCK_FDS)
    if check and r.returncode != 0:
        raise Stop(3, "tool", f"{module} {' '.join(args[:6])} failed: {(r.stderr or r.stdout).strip()[-400:]}")
    return r


def efuse_json(text: str) -> dict:
    return json.loads(text[text.index("{"):])


def wait_ports(seconds: float = 1.5) -> list[dict]:
    """The USB ports, looked for again for `seconds` while there is none: a blank ESP32 restarts all
    the time, and its port goes away for about 0.5 s every 5 s."""
    end = time.monotonic() + seconds
    while not (ports := usb_ports()) and time.monotonic() < end:
        time.sleep(0.1)
    return ports


def find_port() -> str:
    ports = wait_ports()
    if len(ports) != 1:
        raise Stop(3, "port", f"{len(ports)} ESP32-C6 USB ports found: connect one board, or give --port",
                   ports=ports)
    return ports[0]["port"]


def usb_ports() -> list[dict]:
    """The ESP32-C6 native USB ports. Their USB serial number is the chip's MAC: no port is opened."""
    from serial.tools import list_ports

    out = []
    for p in list_ports.comports():
        if (p.vid, p.pid) == ESPRESSIF_USB:
            sn = (p.serial_number or "").lower()
            out.append({"port": p.device, "mac": sn if re.fullmatch(r"([0-9a-f]{2}:){5}[0-9a-f]{2}", sn) else None})
    return sorted(out, key=lambda x: x["port"])


def check_port_free(port: str) -> None:
    """Stops when another program holds the port: it would break the transfer. lsof opens no port."""
    lsof = shutil.which("lsof", path=os.environ.get("PATH", "") + ":/usr/sbin")
    if lsof is None:
        return
    names = [port, port.replace("/dev/cu.", "/dev/tty.")]
    r = subprocess.run([lsof, "-F", "pc", *dict.fromkeys(names)], capture_output=True, text=True)
    pids = re.findall(r"^p(\d+)\nc(.*)$", r.stdout, re.M)
    if holders := [f"{name} (pid {pid})" for pid, name in pids if int(pid) != os.getpid()]:
        raise Stop(3, "port-in-use", f"{', '.join(holders)} uses {port}: close it there, then run again")


def efuse_state(fields: dict) -> dict:
    block3 = bytes(int(x, 16) for x in fields[SERIAL_BLOCK]["value"].split())
    n = 0
    while n < 32 and 0x21 <= block3[n] <= 0x7E:
        n += 1
    serial = block3[:n].decode() if n and not any(block3[n:]) else None
    key5 = fields[KEY_BLOCK]
    key5_value = key5["value"]
    empty = None if "?" in str(key5_value) else not any(int(x, 16) for x in key5_value.split())
    purpose = str(fields[KEY_PURPOSE]["value"])
    return {
        "serial": serial,
        "block3_empty": not any(block3),
        "serial_locked": not fields[SERIAL_BLOCK]["writeable"],
        "key5_purpose": purpose,
        "key5_empty": empty,
        "key5_used": (purpose != "USER" or not empty or not key5["readable"] or not key5["writeable"]
                      or not fields[KEY_PURPOSE]["writeable"]),
        "key5_protected": not key5["readable"] and not key5["writeable"],
        "secure_boot": bool(fields["SECURE_BOOT_EN"]["value"]),
        "flash_encryption": bin(int(fields["SPI_BOOT_CRYPT_CNT"]["raw_value"], 16)).count("1") % 2 == 1,
    }


def mac_text(fields: dict) -> str:
    return str(fields["MAC"]["value"]).split()[0].lower()


def bluetooth_of(mac: str) -> str:
    b = bytearray(bytes.fromhex(mac.replace(":", "")))
    b[5] = (b[5] + BT_OFFSET) & 0xFF
    return ":".join(f"{x:02x}" for x in b)


# --- Firmware in flash --------------------------------------------------------------------------


def parse_partitions(table: bytes) -> list[dict]:
    out = []
    for i in range(0, len(table) - 31, 32):
        magic, ptype, sub, offset, size = struct.unpack_from("<HBBII", table, i)
        if magic != 0x50AA:
            break
        out.append({"type": ptype, "subtype": sub, "offset": offset, "size": size,
                    "label": table[i + 12:i + 28].split(b"\0")[0].decode(errors="replace")})
    return out


def boot_slot(otadata: bytes, n_ota: int) -> int | None:
    """The OTA slot that boots (ESP-IDF bootloader): the valid entry with the highest sequence."""
    best = None
    for base in (0, 0x1000):
        seq, = struct.unpack_from("<I", otadata, base)
        crc, = struct.unpack_from("<I", otadata, base + 28)
        if seq not in (0, 0xFFFFFFFF) and zlib.crc32(otadata[base:base + 4], 0xFFFFFFFF) == crc:
            best = seq if best is None else max(best, seq)
    return None if best is None or n_ota == 0 else (best - 1) % n_ota


def parse_app(header: bytes) -> dict | None:
    if len(header) < 256 or header[0] != 0xE9:
        return None
    magic, = struct.unpack_from("<I", header, 32)
    if magic != 0xABCD5432:
        return None

    def text(off: int, n: int) -> str:
        return header[off:off + n].split(b"\0")[0].decode(errors="replace")

    # ESPHome puts its own version in the descriptor; the firmware's version is in the boot log.
    date = f"{text(128, 16)} {text(112, 16)}".strip()
    return {"project": text(80, 32), "esphome": text(48, 32), "idf": text(144, 32), "date": date or None}


def read_flash(port: str, offset: int, size: int, work: Path, last: bool) -> bytes:
    out = work / f"flash_{offset:x}.bin"
    run_tool("esptool", ["--chip", CHIP, "--port", port, "--before", "no-reset",
                         "--after", "hard-reset" if last else "no-reset",
                         "read-flash", hex(offset), hex(size), str(out)])
    return out.read_bytes()


def firmware(port: str, work: Path) -> dict | None:
    parts = parse_partitions(read_flash(port, 0x8000, 0xC00, work, last=False))
    apps = [p for p in parts if p["type"] == 0]
    ota = [p for p in apps if 0x10 <= p["subtype"] < 0x20]
    otadata = next((p for p in parts if p["type"] == 1 and p["subtype"] == 0), None)
    slot = None
    if otadata and ota:
        slot = boot_slot(read_flash(port, otadata["offset"], 0x2000, work, last=False), len(ota))
    chosen = next((p for p in ota if p["subtype"] == 0x10 + slot), None) if slot is not None else None
    chosen = chosen or (apps[0] if apps else None)
    if chosen is None:
        read_flash(port, 0, 16, work, last=True)
        return None
    app = parse_app(read_flash(port, chosen["offset"], 0x100, work, last=True))
    return None if app is None else {"slot": chosen["label"], **app}


# --- Boot log -----------------------------------------------------------------------------------

ANSI = re.compile(r"\x1b\[[0-9;]*m")


def parse_log(lines: list[str]) -> dict:
    out = {"project_version": None, "pin_source": None, "key_check": None, "safety_mcu": None,
           "safety_version": None, "safety_checks": None, "safety_options": None, "self_test": None,
           "self_test_failed": None, "self_test_peak_ma": None, "first_install": None,
           "pairings": None}
    in_link = False
    for line in lines:
        if m := re.search(r"Project flamekeeper\..+ version (\S+)", line):
            out["project_version"] = m.group(1)
        # "efuse": the PIN from the board key; "fixed": no board key, the fixed PIN 123456.
        if "holds no board key" in line or "PIN: fixed (not provisioned)" in line:
            out["pin_source"] = "fixed"
        elif "PIN: from the eFuse board key" in line and out["pin_source"] is None:
            out["pin_source"] = "efuse"
        # The newest count wins: the line comes again when a bond comes or goes.
        if m := re.search(r"Pairings: (\d+) of (\d+) app keys, (\d+) of (\d+) bonds", line):
            out["pairings"] = dict(zip(("app_keys", "app_key_slots", "bonds", "bond_slots"), map(int, m.groups())))
        if m := re.search(r"Board key check: ([0-9a-f]{8})", line):
            out["key_check"] = m.group(1)
        # The newest HELLO: the safety MCU's version and its own checks (bit 0: the option bytes, WDG-4).
        if m := re.search(r"HELLO: (.+?), checks 0x", line):
            out["safety_mcu"] = m.group(1).strip()
        if m := re.search(r"HELLO: Flamekeeper safety (\d+\.\d+\.\d+), checks 0x([0-9A-Fa-f]{2})", line):
            out["safety_version"] = m.group(1)
            out["safety_checks"] = int(m.group(2), 16)
            out["safety_options"] = "wrong" if out["safety_checks"] & 1 else "ok"
        # The power-up self-test word, the failed checks by name and the peak pump current.
        if m := re.search(r"self-test 0x([0-9A-Fa-f]{4}) \(([^)]*)\), peak (\d+) mA", line):
            out["self_test"] = int(m.group(1), 16)
            out["self_test_failed"] = [] if m.group(2) == "none" else m.group(2).split()
            out["self_test_peak_ma"] = int(m.group(3))
        # The first-install record (WDG-17) as it was before this start: what the last probe did.
        if m := re.search(r"First install record before this start: (.+)$", line):
            out["first_install"] = m.group(1).strip()
        elif (m := re.search(r"First install record: (.+)$", line)) and out["first_install"] is None:
            out["first_install"] = m.group(1).strip()
        if "Safety MCU link" in line:
            in_link = True
        elif in_link and (m := re.search(r"MCU: (.+)$", line)):
            # The config dump comes before the link's first HELLO: "not answering" there says nothing.
            if out["safety_mcu"] is None and m.group(1).strip() != "not answering":
                out["safety_mcu"] = m.group(1).strip()
            in_link = False
    return out


def open_quiet(port: str, end: float, restart: bool = False):
    """Opens the port, or gives None at time `end`. The board restarts into its app with `restart`,
    and does not restart without it."""
    import serial

    while time.monotonic() < end:
        try:
            # The C6's USB Serial/JTAG resets the chip while DTR is low and RTS is high. macOS raises
            # both lines at the open, then pyserial sets DTR first and RTS second. Thus DTR stays high
            # until RTS is low, or goes low first when the restart is wanted.
            conn = serial.Serial(None, 115200, timeout=0.2)
            conn.port = port
            conn.dtr = not restart
            conn.rts = False
            conn.open()
            conn.dtr = False
            return conn
        except (serial.SerialException, OSError):
            time.sleep(0.3)  # the USB port comes back after a restart
    return None


SELF_TEST_NAMES = ["latch_hold", "latch_rearm", "static_heartbeat", "pump_hs_fault", "pump_no_current", "pump_hs_short",
                   "pump_hs_no_output", "glow_hs_short", "glow_hb_hold", "glow_hs_no_output", "glow_ls_short", "timeout",
                   "hx_open", "latch_trip", "latch_release", "pump_hs_latch"]  # check_names.h, bit 0 first
KEY_PURPOSES = {0: "USER", 8: "HMAC_UP"}  # esp_efuse_purpose_t; others by number


def status_board(port: str, st: dict, seconds: float) -> dict:
    """The board, in the shape of read_board, from the firmware's STATUS answer."""
    mcu = st["mcu"] if st["mcu_hellos"] else None
    m = re.search(r"Flamekeeper safety (\d+\.\d+\.\d+)", mcu or "")
    checks = st["mcu_checks"] if mcu else None
    log = {"seconds": seconds, **parse_log([])}
    log.update(project_version=st["version"] or None, pin_source=st["pin"], key_check=st["key_check"],
               safety_mcu=mcu, safety_version=m.group(1) if m else None, safety_checks=checks,
               safety_options=None if checks is None else "wrong" if checks & 1 else "ok",
               pairings={k: st[k] for k in ("app_keys", "app_key_slots", "bonds", "bond_slots")})
    log.update({k: st.get(k) for k in ("co", "fault", "fault_reason", "alerts", "pin_changed")},
               safety_reset=st.get("mcu_reset"))
    if mcu:
        log.update(self_test=st["self_test"], self_test_peak_ma=st["self_test_peak_ma"], supply_v=st.get("supply_v"),
                   self_test_failed=[n for i, n in enumerate(SELF_TEST_NAMES) if st["self_test"] >> i & 1])
    bluetooth = bluetooth_of(st["mac"])
    b = bytes.fromhex(bluetooth.replace(":", ""))
    purpose = KEY_PURPOSES.get(st["key_purpose"], str(st["key_purpose"]))
    return {"port": port, "chip": "ESP32-C6", "chip_revision": None, "mac": st["mac"], "bluetooth": bluetooth,
            "default_name": f"Flamekeeper {b[4]:02X}{b[5]:02X}",
            "efuse": {"serial": st["serial"] or None, "block3_empty": st["block3_empty"],
                      "serial_locked": st["serial_locked"], "key5_purpose": purpose, "key5_empty": st["key_empty"],
                      "key5_used": purpose != "USER" or not st["key_empty"] or st["key_protected"],
                      "key5_protected": st["key_protected"],
                      "secure_boot": st["secure_boot"], "flash_encryption": st["flash_encryption"]},
            "firmware": None, "log": log, "never_burn": st["mac"] in never_burn(), "source": "status",
            "mcu_install": st.get("mcu_install"), "latch_hold": st.get("latch_hold"), "latch_test": st.get("latch_test")}


def usb_status(port: str, seconds: float, first: float = 4) -> dict | None:
    """Asks the running firmware for its STATUS on the USB port, with no restart. None when no
    answer comes within `first` seconds (an older firmware, or no app running). Asks again until the
    safety MCU's self-test has a result, for at most `seconds`. A port that goes away (the board
    restarts) is opened again."""
    start = time.monotonic()
    st = None
    while (now := time.monotonic()) - start < (seconds if st is not None else first):
        conn = open_quiet(port, now + first)
        if conn is None:
            break
        try:
            with conn:
                st = ask_status(conn, port, start, seconds, first, st)
            break
        except OSError:
            time.sleep(0.3)
    if st is None:
        return None
    return status_board(port, st, round(time.monotonic() - start, 1))


def ask_status(conn, port: str, start: float, seconds: float, first: float, st: dict | None) -> dict | None:
    """The newest STATUS answer on an open port: see usb_status."""
    buf, asked = b"", 0.0
    while True:
        now = time.monotonic()
        done = st is not None and log_complete(status_board(port, st, 0)["log"])
        if done or now - start >= (seconds if st is not None else first):
            return st
        if now - asked >= 1:
            conn.write(b"status\n")
            asked = now
        buf += conn.read(4096)
        *lines, buf = buf.split(b"\n")
        for line in lines:
            text = ANSI.sub("", line.decode(errors="replace"))
            if (i := text.find("STATUS {")) >= 0:
                try:
                    st = json.loads(text[i + 7:])
                except ValueError:
                    pass


def read_running(port: str | None, log_seconds: float, restart: bool = True) -> dict:
    """The board from the running firmware's STATUS (no restart), else read_board (restarts it).
    With restart False, never read_board: exit 7 when no STATUS comes."""
    port = port or find_port()
    note(f"asking the board on {port} for its status")
    board = usb_status(port, log_seconds)
    if board is None and not restart:
        raise Stop(7, "no-status", f"no STATUS answer on {port}: a firmware without the command, or none running")
    usb_mac = next((p["mac"] for p in usb_ports() if p["port"] == port), None)
    if board and usb_mac and board["mac"] != usb_mac:
        # Firmware 1.0.2 gives a wrong MAC in STATUS; the USB serial number is the chip's own.
        if not restart:
            note(f"STATUS gives MAC {board['mac']}, the USB port {usb_mac}: the MAC of the USB port is used")
            bt = bluetooth_of(usb_mac)
            b = bytes.fromhex(bt.replace(":", ""))
            board.update(mac=usb_mac, bluetooth=bt, default_name=f"Flamekeeper {b[4]:02X}{b[5]:02X}",
                         never_burn=usb_mac in never_burn())
            return board
        note(f"STATUS gives MAC {board['mac']}, the USB port {usb_mac}: reading the eFuses")
        board = None
    return board or read_board(port, log_seconds)


def log_complete(lg: dict) -> bool:
    """The boot log holds all that the tool reads: the PIN line, the pairings and a HELLO with the
    result of the power-up self-test. A HELLO sent while the test runs gives no failed check and a
    peak of 0 mA; a passed test always has a peak (PMP-13)."""
    return (lg["pin_source"] is not None and lg["pairings"] is not None and lg["self_test"] is not None
            and (lg["self_test"] != 0 or lg["self_test_peak_ma"] > 0))


def boot_log(port: str, seconds: float) -> dict:
    """Restarts the board into its app and reads the log until it is complete (log_complete), for
    at most `seconds`. The lines stay here: a development board logs its PIN."""
    import serial

    lines: list[str] = []
    end = time.monotonic() + seconds
    conn = open_quiet(port, end, restart=True)
    if conn is None:
        return {"seconds": seconds, **parse_log([])}
    buf = b""
    with conn:
        while time.monotonic() < end:
            try:
                buf += conn.read(4096)
            except (serial.SerialException, OSError):
                break
            *done, buf = buf.split(b"\n")
            if done:
                lines += [ANSI.sub("", x.decode(errors="replace")) for x in done]
                if log_complete(parse_log(lines)):
                    break
    return {"seconds": round(seconds - max(0.0, end - time.monotonic()), 1), **parse_log(lines)}


# --- Read -------------------------------------------------------------------------------------


def read_board(port: str | None, log_seconds: float) -> dict:
    port = port or find_port()
    note(f"reading the board on {port} (it restarts)")
    r = run_tool("esptool", ["--port", port, "--after", "no-reset", "chip-id"], check=False)
    text = r.stdout + r.stderr
    m = re.search(r"(ESP32-[A-Z0-9]+)", text)
    if r.returncode != 0 and not m:
        raise Stop(3, "no-board", f"no answer on {port}: {text.strip()[-300:]}")
    chip = m.group(1) if m else None
    board = {"port": port, "chip": chip, "chip_revision": None, "mac": None, "bluetooth": None,
             "default_name": None, "efuse": None, "firmware": None, "log": None, "never_burn": False}
    if chip != "ESP32-C6":
        run_tool("esptool", ["--port", port, "--before", "no-reset", "--after", "hard-reset", "chip-id"], check=False)
        return board
    if m := re.search(r"revision (v[0-9.]+)", text):
        board["chip_revision"] = m.group(1)
    fields = efuse_json(run_tool("espefuse", ["--chip", CHIP, "--port", port, "--before", "no-reset",
                                              "summary", "--format", "json"]).stdout)
    board["mac"] = mac_text(fields)
    board["bluetooth"] = bluetooth_of(board["mac"])
    b = bytes.fromhex(board["bluetooth"].replace(":", ""))
    board["default_name"] = f"Flamekeeper {b[4]:02X}{b[5]:02X}"
    board["efuse"] = efuse_state(fields)
    board["never_burn"] = board["mac"] in never_burn()
    with tempfile.TemporaryDirectory() as work:
        board["firmware"] = firmware(port, Path(work))
    board["log"] = boot_log(port, log_seconds)
    return board


def board_problems(board: dict, serial: str) -> list[dict]:
    p = []

    def add(code: str, text: str) -> None:
        p.append({"code": code, "text": text})

    if board["chip"] != "ESP32-C6":
        add("not-c6", f"the chip is {board['chip'] or 'unknown'}, not an ESP32-C6")
        return p
    e = board["efuse"]
    if not e["block3_empty"]:
        add("block3-not-empty", f"the user-data block already holds {('the serial ' + e['serial']) if e['serial'] else 'data'}")
    if e["serial_locked"]:
        add("block3-locked", "the user-data block is write-protected")
    if e["key5_used"]:
        add("key5-used", f"key block 5 is in use (purpose {e['key5_purpose']})")
    if board["never_burn"]:
        add("never-burn", "this board is on the never-burn list (a development board)")
    # A burn that wrote nothing leaves its line: the same serial for the same board is allowed again.
    if any(x["serial"] == serial and x["mac"] != board["mac"] for x in register()):
        add("serial-used", f"the register gives the serial {serial} to another board")
    if other := next((x["serial"] for x in register() if x["mac"] == board["mac"] and x["serial"] != serial), None):
        add("board-in-register", f"this board is already in the register, with the serial {other}")
    return p


# --- Burn commands ------------------------------------------------------------------------------


def burn_steps(serial: str) -> list[dict]:
    return [
        {"step": 1, "what": "serial", "efuse": SERIAL_BLOCK, "bytes_hex": serial_bytes(serial).hex(" "),
         "args": ["burn-block-data", SERIAL_BLOCK, "{serial_file}"]},
        {"step": 2, "what": "board key", "efuse": KEY_BLOCK, "purpose": "HMAC_UP",
         "value": "secret: HMAC-SHA256(master key, serial), never shown", "read_protect": True, "write_protect": True,
         "args": ["burn-key", KEY_BLOCK, "{key_pipe}", "HMAC_UP"]},
        {"step": 3, "what": "lock the serial", "efuse": f"WR_DIS ({SERIAL_BLOCK})",
         "args": ["write-protect-efuse", SERIAL_BLOCK]},
    ]


def efuse_target(port: str) -> list[str]:
    return ["--port", port]


def read_efuses(port: str) -> dict:
    """The eFuse fields as espefuse reads them. The board then waits in its download mode."""
    r = run_tool("espefuse", ["--chip", CHIP, *efuse_target(port), "summary", "--format", "json"], check=False)
    if r.returncode != 0:  # no output of the call in the text: an unprotected key can be in it
        raise Stop(3, "efuse-read", f"the eFuses on {port} were not read")
    return efuse_json(r.stdout)


def steps_left(fields: dict, serial: str, key: bytes) -> list[int] | None:
    """The burn steps that a half-done burn of this serial and key still needs: [] when it is
    complete, None when the board holds other data or a state that these steps cannot complete.
    espefuse burns the blocks from high to low: the key, the serial, then the purpose and the locks."""
    block3, key5 = fields[SERIAL_BLOCK], fields[KEY_BLOCK]
    data = bytes(int(x, 16) for x in block3["value"].split())
    if data != serial_bytes(serial) and (any(data) or not block3["writeable"]):
        return None
    serial_steps = ([] if any(data) else [1]) + ([3] if block3["writeable"] else [])
    purpose = str(fields[KEY_PURPOSE]["value"])
    if not key5["readable"]:  # the read-back proves this key with its key check
        return serial_steps if purpose == "HMAC_UP" and not key5["writeable"] else None
    value = bytes(int(x, 16) for x in key5["value"].split())
    if any(value) and value != key or not key5["writeable"] or purpose not in ("USER", "HMAC_UP"):
        return None
    return [1, 2, 3] if block3["writeable"] else None


def run_steps(serial: str, key: bytes, target: list[str], yes: bool, only: list[int] | None = None) -> None:
    """Runs the burn steps (or those in `only`) in one espefuse call: one entry to download mode. espefuse checks every
    step first and burns them together at the end (batch mode). target is ["--virt",
    "--path-efuse-file", F] for the simulation; only cmd_burn gives a port. The key goes through a
    pipe, never into a file."""
    with tempfile.TemporaryDirectory() as work:
        os.chmod(work, 0o700)
        serial_file = Path(work) / "serial.bin"
        serial_file.write_bytes(serial_bytes(serial))
        pipe = Path(work) / "key"
        os.mkfifo(pipe, 0o600)
        steps = [s for s in burn_steps(serial) if only is None or s["step"] in only]
        args = [a.format(serial_file=serial_file, key_pipe=pipe) for step in steps for a in step["args"]]

        def feed() -> None:
            with open(pipe, "wb") as f:
                f.write(key)
        writer = threading.Thread(target=feed, daemon=True)
        if any(s["efuse"] == KEY_BLOCK for s in steps):
            writer.start()
        cmd = [sys.executable, "-m", "espefuse", "--chip", CHIP, *target, *(["--do-not-confirm"] if yes else []), *args]
        r = subprocess.run(cmd, capture_output=yes, text=True, pass_fds=LOCK_FDS)
        if writer.is_alive():  # espefuse stopped before it read the key: open the pipe to free the writer
            fd = os.open(pipe, os.O_RDONLY | os.O_NONBLOCK)
            writer.join(timeout=5)
            os.close(fd)
        if r.returncode != 0:
            out = r.stdout or ""
            why = (r.stderr or out).strip()[-300:]
            # The step whose command ran last; after "Check all blocks for burn" every step burns together.
            ran = [s for s in steps if f'=== Run "{s["args"][0]}" command ===' in out]
            if "Check all blocks for burn" in out:
                where = "the burn"
            elif ran:
                where = f"step {ran[-1]['step']} ({ran[-1]['what']})"
            else:
                where = "the burn steps"
            raise Stop(6, "burn-step", f"{where} failed: {why}")


def simulate(serial: str) -> dict:
    """The burn steps on a blank virtual ESP32-C6, with a throwaway key: proves the commands and
    the state after them."""
    with tempfile.TemporaryDirectory() as work:
        path = str(Path(work) / "efuse.bin")
        try:
            run_steps(serial, secrets.token_bytes(32), ["--virt", "--path-efuse-file", path], yes=True)
            fields = efuse_json(run_tool("espefuse", ["--chip", CHIP, "--virt", "--path-efuse-file", path,
                                                      "summary", "--format", "json"]).stdout)
        except Stop as e:
            return {"result": "failed", "text": str(e), "after": None}
    e = efuse_state(fields)
    after = {"serial": e["serial"], "key5_purpose": e["key5_purpose"], "key5_readable": fields[KEY_BLOCK]["readable"],
             "serial_locked": e["serial_locked"]}
    ok = (after["serial"] == serial and after["key5_purpose"] == "HMAC_UP" and not after["key5_readable"]
          and after["serial_locked"])
    return {"result": "ok" if ok else "failed", "text": "the virtual eFuses hold the serial and a protected key"
            if ok else "the virtual eFuses do not hold what the steps write", "after": after}


def shown_steps(serial: str) -> list[dict]:
    out = []
    for s in burn_steps(serial):
        s = dict(s)
        s["command"] = "espefuse --chip esp32c6 --port PORT " + " ".join(s.pop("args")).format(
            serial_file="<32-byte serial file>", key_pipe="<key pipe>")
        out.append(s)
    return out


# --- Commands -----------------------------------------------------------------------------------


def resolve_serial(arg: str, mac: str) -> tuple[str, bool]:
    if arg == "auto":
        return next((x["serial"] for x in register() if x["mac"] == mac), None) or next_serial(), True
    check_serial(arg)
    return arg, False


def cmd_plan(args) -> dict:
    if args.serial != "auto":
        check_serial(args.serial)
    master, key_info = master_key(args.key)
    board = read_running(args.port, args.log_seconds)
    serial, assigned = resolve_serial(args.serial, board["mac"])
    problems = board_problems(board, serial)
    sim = simulate(serial)
    if sim["result"] != "ok":
        problems.append({"code": "simulation", "text": sim["text"]})
    return {"mode": "dry-run", "result": "refused" if problems else "ok", "problems": problems, "warnings": list_warnings(),
            "serial": serial, "serial_assigned": assigned, "key": key_info, "board": board,
            "writes": shown_steps(serial), "simulation": sim, "label": label(master, serial, board["bluetooth"])}


CHECKUP_STEPS = {1: "self-test", 2: "fan", 3: "glow plug", 4: "fan sweep", 5: "pump stroke", 6: "purge",
                 7: "done", 8: "ended early"}  # CHECKUP_STATUS byte 0
CHECKUP_LIMIT_S = 150  # the check up is about 50 s: past this the tool stops it


def usb_answer(conn, buf: bytearray, ask: bytes, tag: str, wait: float, port: str | None = None) -> dict | None:
    """Sends one line and gives the firmware's `tag` answer, or None within `wait` seconds. With `port`,
    no answer is a Stop: exit 6 for an answer that is not valid JSON, exit 7 for none."""
    conn.write(ask + b"\n")
    broken = None
    end = time.monotonic() + wait
    while time.monotonic() < end:
        buf += conn.read(4096)
        while b"\n" in buf:
            line, _, rest = bytes(buf).partition(b"\n")
            buf[:] = rest
            text = ANSI.sub("", line.decode(errors="replace"))
            if (i := text.find(tag + " {")) >= 0:
                try:
                    return json.loads(text[i + len(tag) + 1:])
                except ValueError:
                    broken = text[i:].strip()
    if port and broken:
        raise Stop(6, "broken-answer", f"the board on {port} gave an answer that the tool cannot read: {broken}")
    if port:
        raise Stop(7, f"no-{tag.lower()}", f"no {tag} answer on {port}: a firmware without the command")
    return None


def cmd_checkup(args) -> dict:
    """Runs the check up through the firmware's USB commands (CHK-1), with no restart. SIGINT stops
    it, and the tool waits for its end."""
    if not args.yes:
        raise Stop(1, "not-confirmed", "the fan turns, the plug glows and the pump strokes: confirm with --yes")
    port = args.port or find_port()
    conn = open_quiet(port, time.monotonic() + 4)
    if conn is None:
        raise Stop(3, "port", f"cannot open {port}")
    signal.signal(signal.SIGTERM, signal.default_int_handler)  # it stops the check up as SIGINT does
    try:
        with conn:
            return drive_checkup(conn, port)
    except OSError as e:
        raise Stop(3, "port", f"the USB port went away: {e}. The check up can still run, for about a minute: switch the "
                              "12 V supply off") from None


def drive_checkup(conn, port: str) -> dict:
    buf, ended = bytearray(), False
    ck, start, shown, stop_at = None, time.monotonic(), None, None
    try:
        while True:
            try:
                now = time.monotonic()
                if stop_at is None and now - start > CHECKUP_LIMIT_S:
                    note("check up: no end in time, stopping it")
                    stop_at = now - 5
                if stop_at is not None and now - stop_at >= 5:  # again each 5 s until it ends
                    stop_at = now
                    ck = usb_answer(conn, buf, b"checkup stop", "CHECKUP", 2) or ck
                elif ck is None:
                    ck = usb_answer(conn, buf, b"checkup a5", "CHECKUP", 4, port)
                    if ck["refused"] is not None:
                        ended = True
                        return {"result": "refused", "checkup": ck,
                                "problems": [{"code": "checkup-refused", "text": ck["refused"]["text"]}]}
                else:
                    time.sleep(1)
                    ck = usb_answer(conn, buf, b"checkup", "CHECKUP", 2) or ck
                if ck is None and stop_at is not None:
                    raise Stop(6, "checkup-no-answer", "the board did not answer the stop. The check up can still run, "
                                                       "for about a minute: switch the 12 V supply off")
                step = int(ck["record"][:2], 16)
                if step != shown and step in CHECKUP_STEPS:
                    note(f"check up: {CHECKUP_STEPS[step]}")
                    shown = step
                if step in (7, 8) or step == 0 and stop_at is not None:  # 0: the stop came before the start
                    ended = True
                    return {"result": "ok", "problems": [], "checkup": ck}
            except KeyboardInterrupt:
                signal.signal(signal.SIGINT, signal.SIG_IGN)  # the stop must reach the board
                signal.signal(signal.SIGTERM, signal.SIG_IGN)
                note("check up: stopping it")
                stop_at = time.monotonic() - 5
    finally:
        if not ended:  # an error here must not leave the fan, the plug and the pump on
            with contextlib.suppress(OSError):
                conn.write(b"checkup stop\n")


RETEST_LIMIT_S = 40  # the test takes about 2 s; the firmware reads the MCU's result again each 30 s


def cmd_retest(args) -> dict:
    """Runs the safety MCU's failed start-up self-test again, and waits for its result."""
    port = args.port or find_port()
    conn = open_quiet(port, time.monotonic() + 4)
    if conn is None:
        raise Stop(3, "port", f"cannot open {port}")
    try:
        with conn:
            return drive_retest(conn, port)
    except OSError as e:
        raise Stop(3, "port", f"the USB port went away: {e}") from None


def drive_retest(conn, port: str) -> dict:
    buf = bytearray()
    asked = usb_answer(conn, buf, b"selftest", "SELFTEST", 4, port)
    if asked["refused"] is not None:
        return {"result": "refused", "problems": [{"code": "retest-refused", "text": asked["refused"]["text"]}]}
    note("the safety MCU runs its self-test again")
    end = time.monotonic() + RETEST_LIMIT_S
    while time.monotonic() < end:
        time.sleep(1)
        st = usb_answer(conn, buf, b"status", "STATUS", 2)
        if st and st["mcu_hellos"] > asked["mcu_hellos"] and st["supply_v"] is not None:
            board = status_board(port, st, 0)
            if log_complete(board["log"]):
                problems = self_test_problems(board["log"])
                return {"result": "refused" if problems else "ok", "problems": problems, "board": board}
    raise Stop(6, "retest-no-result", f"no self-test result in {RETEST_LIMIT_S} s")


LATCHTEST_LIMIT_S = 120  # the self-test 8 s, the person 3 x 30 s, the rest under 10 s
LATCHTEST_STEPS = {
    "self_test": "The safety chip restarts and tests itself. Leave the pins open.",
    "pump_armed": "The board tests the pump.",
    "close_pins": "CLOSE the sensor's two pins now, with 100 Ohm across them, and keep them closed.",
    "pump_tripped": "The overheat latch tripped. Keep the pins closed.",
    "open_pins": "OPEN the pins now.",
    "power_up_test": "The pins are open. The board runs its last test.",
}
# What a pass does not prove (OVH-18): no pin reads the pump's low switch by itself.
LATCHTEST_GAP = ("the low pump switch's own cut (U_PUMP_AND pins 3 and 6): the high switch holds the pump off in this "
                 "test, so an open joint there does not show")
LATCHTEST_FAILS = {
    "latch_trip": "the pins were closed and the overheat latch did not trip",
    "latch_release": "the overheat latch did not stay tripped",
    "latch_hold": "the pump got current with the overheat latch tripped",
    "pump_hs_latch": "the pump's + wire was on with the overheat latch tripped",
    "latch_rearm": "the latch did not arm again",
    "static_heartbeat": "the pump got current with no running heartbeat",
    "pump_hs_short": "the pump's + wire was on with the heartbeat stopped",
    "pump_hs_no_output": "the pump's + wire was off with the latch armed",
    "pump_hs_fault": "the pump's high switch reports a fault",
    "pump_no_current": "the pump lost its current during the test",
    "timeout": "the test did not end in time",
}
LATCHTEST_TIMEOUTS = {
    "self_test": "the self-test did not end: open the sensor's pins, then run it again",
    "close_pins": "the pins were not closed in time",
    "pump_tripped": "the sensor never read hot: keep the pins closed until the tool tells you to open them",
    "open_pins": "the pins were not opened in time",
}


def latchtest_verdict(lt: dict) -> tuple[str, str, str]:
    """passed, failed or not_tested; a code; which part, or why."""
    at = lt["at"]
    failed = [n for i, n in enumerate(SELF_TEST_NAMES) if lt["failed"] >> i & 1]
    if lt["step"] == "passed":
        if lt["latch_hold"] == "ran":
            return "passed", "passed", ""
        return "not_tested", "latch-hold-skipped", "the board skipped the test of the tripped latch"
    if lt["refused"]:
        return "not_tested", "refused", lt["refused"]["text"]
    if not failed:
        return "not_tested", "stopped", "the safety chip restarted during the test"
    if failed == ["timeout"] and at in LATCHTEST_TIMEOUTS:
        return "not_tested", "timeout", LATCHTEST_TIMEOUTS[at]
    if failed == ["pump_no_current"] and at in ("self_test", "pump_armed"):
        return "not_tested", "no-pump", "the pump draws no current: connect it, or 10 Ohm (with one connected, the board is faulty)"
    if failed == ["hx_open"]:
        return "not_tested", "sensor-open", "the exchanger sensor reads open: fit its 47 kOhm stand-in"
    return "failed", failed[0].replace("_", "-"), "; ".join(LATCHTEST_FAILS.get(n, n) for n in failed)


def cmd_latchtest(args) -> dict:
    """Runs the latch test (OVH-18) through the firmware's USB commands, with no restart of the ESP32."""
    try:
        return run_latchtest(args)
    except Stop as e:  # no answer: nothing is proven
        e.extra["verdict"] = "not_tested"
        raise


def run_latchtest(args) -> dict:
    port = args.port or find_port()
    conn = open_quiet(port, time.monotonic() + 4)
    if conn is None:
        raise Stop(3, "port", f"cannot open {port}")
    buf = bytearray()
    try:
        with conn:
            lt = usb_answer(conn, buf, b"latchtest a5", "LATCHTEST", 4, port)
            end, shown = time.monotonic() + LATCHTEST_LIMIT_S, None
            while lt["step"] not in ("passed", "failed") and lt["refused"] is None:
                if lt["step"] != shown and lt["step"] in LATCHTEST_STEPS:
                    shown = lt["step"]
                    text = LATCHTEST_STEPS[shown]
                    note(json.dumps({"step": shown, "text": text}) if args.json else text)
                if time.monotonic() > end:
                    raise Stop(6, "latchtest-no-result", f"no latch test result in {LATCHTEST_LIMIT_S} s")
                time.sleep(0.2)
                lt = usb_answer(conn, buf, b"latchtest", "LATCHTEST", 2) or lt
    except OSError as e:  # the cable, or the board's power
        raise Stop(3, "port", f"the USB port went away: {e}") from None
    verdict, code, text = latchtest_verdict(lt)
    out = {"result": "ok" if verdict == "passed" else "refused", "verdict": verdict, "latchtest": lt, "problems": []}
    if verdict == "passed":
        out["gap"] = LATCHTEST_GAP
    else:
        out["problems"] = [{"code": f"latchtest-{code}", "text": text}]
    return out


def self_test_problems(lg: dict) -> list[dict]:
    if not lg["self_test"]:
        return []
    if lg["supply_v"] < 9:  # PMP-13: the pump check needs 9 V or more
        return [{"code": "no-supply", "text": f"the self-test needs 12 V: the board's supply is {lg['supply_v']:.1f} V"}]
    return [{"code": "self-test", "text": f"the self-test failed: {', '.join(lg['self_test_failed'])} "
                                          f"(peak {lg['self_test_peak_ma']} mA, supply {lg['supply_v']:.1f} V)"}]


def cmd_read(args) -> dict:
    return {"result": "ok", "board": read_running(args.port, args.log_seconds, restart=not args.no_restart)}


def cmd_label(args) -> dict:
    if args.no_key:
        if args.board is None or args.board < 1 or args.serial is not None:
            raise Stop(2, "usage", "label --no-key takes --board N and no --serial")
        return {"result": "ok", "label": keyless_label(args.board, args.bluetooth)}
    if args.serial is None:
        raise Stop(2, "usage", "label takes --serial S, or --no-key --board N")
    check_serial(args.serial)
    master, key_info = master_key(args.key)
    if args.key == "keychain":
        check_key_id(args.serial, key_info)
    return {"result": "ok", "key": key_info, "label": label(master, args.serial, args.bluetooth)}


def cmd_ports(args) -> dict:
    listed = never_burn()
    return {"result": "ok", "ports": [{**p, "never_burn": p["mac"] in listed} for p in wait_ports()],
            "warnings": list_warnings()}


def cmd_next_serial(args) -> dict:
    return {"result": "ok", "serial": next_serial()}


write_started = False  # the burn's answer gives it: False when no eFuse was written


@contextlib.contextmanager
def no_interrupt():
    """No SIGINT, SIGTERM or SIGHUP for this tool and the espefuse that it starts: a write that is cut
    leaves a half-burned board."""
    kept = {s: signal.signal(s, signal.SIG_IGN) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        yield
    finally:
        for s, handler in kept.items():
            signal.signal(s, handler)


def check_same_board(board: dict) -> None:
    """The board can change during the checks: its MAC is the USB serial number of the port."""
    end = time.monotonic() + 5  # the port goes away for a moment when the board restarts
    while (mac := next((p["mac"] for p in usb_ports() if p["port"] == board["port"]), None)) is None:
        if time.monotonic() > end:
            break
        time.sleep(0.1)
    if mac != board["mac"]:
        raise Stop(1, "wrong-board", f"the board on {board['port']} is now {mac or 'gone'}, not {board['mac']}: nothing "
                                     "was written")


def half_burned(board: dict, serial: str, key: bytes) -> list[int] | None:
    """steps_left of the board, when the register gives it this serial. It restarts the board."""
    if not any(x["serial"] == serial and x["mac"] == board["mac"] for x in register()):
        return None
    fields = read_efuses(board["port"])
    if conn := open_quiet(board["port"], time.monotonic() + 5, restart=True):
        conn.close()
    if mac_text(fields) != board["mac"]:
        raise Stop(1, "wrong-board", f"the board on {board['port']} is now {mac_text(fields)}, not {board['mac']}")
    return steps_left(fields, serial, key)


def finish_advice(board: dict, serial: str, key: bytes) -> tuple[bool, list[dict]]:
    """Whether burn --finish completes this board (can_finish), and the problem to add when no burn can."""
    e = board["efuse"]
    if board["never_burn"] or efuse_blank(e) or not any(
            x["serial"] == serial and x["mac"] == board["mac"] for x in register()):
        return False, []
    try:
        steps = half_burned(board, serial, key)
    except Stop as stop:
        note(f"{stop}: it is not known if the burn can be finished")
        return False, []
    return bool(steps), [CANNOT_TAKE_KEY] if steps is None else []


CANNOT_TAKE_KEY = {"code": "cannot-take-key", "text": "This board cannot take a key. Do not ship it with one."}


def cmd_burn(args) -> dict:
    global write_started
    if not BURN_ENABLED:
        raise Stop(5, "burn-locked", "the burn is locked in this build (BURN_ENABLED): use plan")
    check_serial(args.serial)
    master, key_info = master_key("keychain")
    check_key_id(args.serial, key_info)
    key = board_key(master, args.serial)
    sim = simulate(args.serial)
    if sim["result"] != "ok":
        raise Stop(6, "simulation", sim["text"])
    port = args.port or find_port()
    check_port_free(port)
    board = read_running(port, 0)
    if board["mac"] != args.confirm_mac.lower():
        raise Stop(1, "wrong-board", f"--confirm-mac {args.confirm_mac} is not this board ({board['mac']})")
    warnings = list_warnings()
    problems = board_problems(board, args.serial)
    only = None
    if args.finish:
        problems = [p for p in problems if p["code"] not in ("block3-not-empty", "block3-locked", "key5-used")]
        if not problems:
            if not any(x["serial"] == args.serial and x["mac"] == board["mac"] for x in register()):
                problems = [{"code": "not-in-register", "text": f"the register does not give {args.serial} to this board"}]
            elif (only := half_burned(board, args.serial, key)) is None:
                problems = [CANNOT_TAKE_KEY]
            elif not only:
                problems = [{"code": "already-burned", "text": "the burn is complete: run verify"}]
    if problems:
        can_finish, more = (False, []) if args.finish else finish_advice(board, args.serial, key)
        return {"mode": "burn", "result": "refused", "problems": problems + more, "can_finish": can_finish,
                "warnings": warnings, "board": board}
    check_port_free(port)
    check_same_board(board)
    add_to_register(args.serial, board, key_info, False)  # before the first write: the serial is taken
    stopped = None
    write_started = True
    try:
        with no_interrupt():
            run_steps(args.serial, key, efuse_target(port), yes=args.yes, only=only)
    except Stop as e:  # the port can go away after the write: the board tells what it holds
        stopped = e.problem["text"]
        note(f"{stopped}: reading the board")
    extra = {"mode": "burn", "serial": args.serial, "key": key_info, "warnings": warnings}
    after = read_after_burn(board, args.log_seconds)
    if after is None:
        raise Stop(6, "no-read-back", f"{stopped or 'the burn ended'}, and the board does not answer: it can hold the "
                                      f"serial {args.serial}. Connect it again and run verify", **extra)
    if stopped and efuse_blank(after["efuse"]):
        write_started = False
        raise Stop(6, "burn-step", f"{stopped}. The board reads back blank: nothing was written", board=after, **extra)
    lab = label(master, args.serial, after["bluetooth"])
    problems = burned_problems(after, args.serial, lab)
    if problems:
        can_finish, more = finish_advice(after, args.serial, key)
        problems += more
        raise Stop(6, problems[0]["code"], "the board was burned but does not read back as expected: " +
                   "; ".join(p["text"] for p in problems), problems=problems, can_finish=can_finish, board=after, **extra)
    add_to_register(args.serial, after, key_info, True)
    warnings += copy_register()
    return {"mode": "burn", "result": "ok", "problems": [], "warnings": warnings, "serial": args.serial, "key": key_info,
            "board": after, "label": lab}


def read_after_burn(board: dict, seconds: float) -> dict | None:
    """Restarts the board, so that its app reads the new key, and reads it. None when it does not answer."""
    end = time.monotonic() + 15
    while time.monotonic() < end:
        # By the MAC: the port can come back with another name.
        port = next((p["port"] for p in usb_ports() if p["mac"] == board["mac"]), None)
        if port and (conn := open_quiet(port, time.monotonic() + 1, restart=True)):
            conn.close()
            time.sleep(1)  # the port goes away and comes back
            try:
                return read_running(port, seconds)
            except Stop as e:
                note(e.problem["text"])
        time.sleep(0.3)
    return None


def efuse_blank(e: dict) -> bool:
    return e["block3_empty"] and not e["serial_locked"] and not e["key5_used"]


def burned_problems(board: dict, serial: str, lab: dict) -> list[dict]:
    """What a burned board reads back wrong: the serial, key block 5 or the key check in its boot log."""
    e = board["efuse"]
    problems = []
    if e["serial"] != serial or not e["serial_locked"]:
        problems.append({"code": "serial-not-burned", "text": "the board does not read back the serial"})
    if e["key5_purpose"] != "HMAC_UP" or not e["key5_protected"]:
        problems.append({"code": "key-not-burned", "text": "key block 5 is not a protected HMAC key"})
    if board["log"]["key_check"] != lab["key_check"]:
        problems.append({"code": "key-check", "text": f"the board's key check is {board['log']['key_check']}, "
                                                      f"not {lab['key_check']}"})
    return problems


def add_to_register(serial: str, board: dict, key_info: dict, verified: bool) -> None:
    entry = {"serial": serial, "mac": board["mac"], "date": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
             "firmware": board["log"]["project_version"], "key_id": key_info["id"], "verified": verified}
    local_dir().mkdir(parents=True, exist_ok=True)
    append_lines(register_file(), [json.dumps(entry)])


def cmd_verify(args) -> dict:
    """Checks a burned board again and adds a verified line to the register. Writes no eFuse."""
    check_serial(args.serial)
    master, key_info = master_key("keychain")
    check_key_id(args.serial, key_info)
    board = read_running(args.port, args.log_seconds)
    if board["mac"] != args.confirm_mac.lower():
        raise Stop(1, "wrong-board", f"--confirm-mac {args.confirm_mac} is not this board ({board['mac']})")
    if any(x["serial"] == args.serial and x["mac"] != board["mac"] for x in register()):
        return {"mode": "verify", "result": "refused", "board": board, "problems": [
            {"code": "serial-used", "text": f"the register gives the serial {args.serial} to another board"}]}
    lab = label(master, args.serial, board["bluetooth"])
    problems = burned_problems(board, args.serial, lab)
    if problems:
        can_finish, more = finish_advice(board, args.serial, board_key(master, args.serial))
        return {"mode": "verify", "result": "refused", "problems": problems + more, "can_finish": can_finish,
                "serial": args.serial, "key": key_info, "board": board}
    if not any(x["serial"] == args.serial and x.get("verified") for x in register()):
        add_to_register(args.serial, board, key_info, True)
    return {"mode": "verify", "result": "ok", "problems": [], "warnings": copy_register(), "serial": args.serial, "key": key_info, "board": board,
            "label": lab}


def cmd_selftest(args) -> dict:
    """The tool's own test (tests/provision_selftest.py): no board, no keychain, no real register."""
    sys.path.insert(0, str(Path(__file__).resolve().parent / "tests"))
    import provision_selftest

    return provision_selftest.run(sys.modules[__name__])


def text_report(out: dict) -> str:
    lines = []
    if out.get("mode") == "dry-run":
        lines.append(f"DRY RUN: nothing written. Result: {out['result']}")
    elif "result" in out:
        lines.append(f"Result: {out['result']}")
    for p in out.get("problems", []):
        lines.append(f"  problem [{p['code']}]: {p['text']}")
    lines += [f"  warning [{w['code']}]: {w['text']}" for w in out.get("warnings", [])]
    if out.get("can_finish"):
        lines.append("  The burn was cut: run burn --finish with the same serial to complete it")
    if b := out.get("board"):
        lines.append(f"Board on {b['port']}: {b['chip']} {b['chip_revision'] or ''}, MAC {b['mac']}, "
                     f"Bluetooth {b['bluetooth']}, {b['default_name']}")
        if e := b.get("efuse"):
            lines.append(f"  eFuses: serial {e['serial'] or '(none)'}, user block {'empty' if e['block3_empty'] else 'used'}"
                         f"{', locked' if e['serial_locked'] else ''}; key 5 {e['key5_purpose']}"
                         f"{', protected' if e['key5_protected'] else ''}; secure boot {'on' if e['secure_boot'] else 'off'}, "
                         f"flash encryption {'on' if e['flash_encryption'] else 'off'}")
        if f := b.get("firmware"):
            lines.append(f"  Firmware in flash ({f['slot']}): {f['project']}, ESPHome {f['esphome']}, IDF {f['idf']}")
        if lg := b.get("log"):
            lines.append(f"  Boot log ({lg['seconds']} s): version {lg['project_version']}, PIN {lg['pin_source']}, "
                         f"key check {lg['key_check']}, safety MCU {lg['safety_mcu']}, "
                         f"safety {lg['safety_version']} option bytes {lg['safety_options']}")
            if lg.get("self_test") is not None:
                lines.append(f"  Self-test: {', '.join(lg['self_test_failed']) or 'passed'}, "
                             f"peak pump current {lg['self_test_peak_ma']} mA")
            if b.get("latch_hold") == "skipped":
                lines.append("  Latch step of the self-test: SKIPPED, not passed (the latch was armed): run latchtest")
            if lg.get("co") is not None:
                fault = f"{lg['fault']}, reason {lg['fault_reason']}" if lg["fault"] else "none"
                lines.append(f"  CO: {lg['co'].replace('_', ' ')}; fault {fault}; alerts 0x{lg['alerts']:04x}; "
                             f"the safety MCU started by {(lg['safety_reset'] or 'unknown').replace('_', ' ')}")
            if lg.get("pin_changed"):
                lines.append("  The PIN was CHANGED: the label's PIN does not pair. Reset the board to factory settings")
            if lg.get("first_install"):
                lines.append(f"  First install record: {lg['first_install']}")
        if b.get("never_burn"):
            lines.append("  On the never-burn list.")
    for w in out.get("writes", []):
        lines.append(f"Would write {w['step']}: {w['what']} -> {w['efuse']}: {w.get('bytes_hex') or w.get('value')}")
        lines.append(f"    {w['command']}")
    if s := out.get("simulation"):
        lines.append(f"Simulation on virtual eFuses: {s['result']}: {s['text']}")
    if k := out.get("key"):
        lines.append(f"Master key: {k['source']} ({k['id']}){'  TEST KEY: not a real PIN' if k['source'] == 'test' else ''}")
    if lab := out.get("label"):
        lines.append(f"Label: serial {lab['serial']}, PIN {lab['pin']}, name {lab['name']}, key check {lab['key_check']}")
        lines.append(f"  QR: {lab['qr']}")
    if "serial" in out and "label" not in out:
        lines.append(f"Serial: {out['serial']}")
    for port in out.get("ports", []):
        lines.append(f"  {port['port']}  MAC {port['mac'] or 'unknown'}"
                     f"{'  on the never-burn list' if port['never_burn'] else ''}")
    if "gap" in out:
        lines.append(f"This test cannot see {out['gap']}.")
    for k in ("present", "id", "file", "text", "lines", "copy", "copy_ok"):
        if k in out:
            lines.append(f"{k}: {out[k]}")
    if v := out.get("verdict"):
        why = "; ".join(p["text"] for p in out["problems"])
        lines = [x for x in lines if not x.startswith("  problem [")]
        lines.append(v.replace("_", " ") + (f": {why}" if why else ""))
    return "\n".join(lines)


def main() -> int:
    ap = Parser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--json", action="store_true", help="one JSON object on stdout")
    sub = ap.add_subparsers(dest="command", required=True)

    def board_opts(p):
        p.add_argument("--port")
        p.add_argument("--log-seconds", type=float, default=30)

    p = sub.add_parser("plan")
    p.add_argument("--serial", required=True)
    p.add_argument("--key", choices=["test", "keychain"], default="test")
    board_opts(p)
    p = sub.add_parser("read")
    board_opts(p)
    p.add_argument("--no-restart", action="store_true", help="STATUS only: never restart the board (exit 7 with no answer)")
    p = sub.add_parser("label")
    p.add_argument("--serial")
    p.add_argument("--no-key", action="store_true", help="a board with no board key")
    p.add_argument("--board", type=int, help="with --no-key: the board number (1 or more)")
    p.add_argument("--key", choices=["test", "keychain"], default="keychain")
    p.add_argument("--bluetooth", help="the board's Bluetooth address, for the name")
    sub.add_parser("next-serial")
    sub.add_parser("ports")
    p = sub.add_parser("master-key")
    p.add_argument("action", choices=["status", "create", "backup", "restore", "check"])
    p.add_argument("file", nargs="?")
    p = sub.add_parser("register")
    p.add_argument("action", choices=["status", "copy-to"])
    p.add_argument("folder", nargs="?")
    p = sub.add_parser("burn")
    p.add_argument("--finish", action="store_true", help="complete a burn of this serial that was cut")
    p.add_argument("--serial", required=True)
    p.add_argument("--confirm-mac", required=True)
    p.add_argument("--yes", action="store_true", help="no espefuse prompt (the caller asked first)")
    board_opts(p)
    p = sub.add_parser("verify")
    p.add_argument("--serial", required=True)
    p.add_argument("--confirm-mac", required=True)
    board_opts(p)
    sub.add_parser("selftest")
    p = sub.add_parser("checkup")
    p.add_argument("--port")
    p.add_argument("--yes", action="store_true", help="the user confirmed the check up")
    p = sub.add_parser("retest")
    p.add_argument("--port")
    p = sub.add_parser("latchtest")
    p.add_argument("--port")
    handlers = {"plan": cmd_plan, "read": cmd_read, "label": cmd_label, "next-serial": cmd_next_serial,
                "ports": cmd_ports, "master-key": cmd_master_key, "register": cmd_register, "burn": cmd_burn,
                "verify": cmd_verify, "selftest": cmd_selftest, "checkup": cmd_checkup, "retest": cmd_retest,
                "latchtest": cmd_latchtest}
    return run(ap, "provision.py", handlers, ("plan", "read", "burn", "verify", "checkup", "retest", "latchtest"),
               text_report)


def run(ap: Parser, tool: str, handlers: dict, locks: tuple, report) -> int:
    """Runs the command and prints its answer. `locks`: the commands that use the board. Gives the exit code."""
    if "--json" in sys.argv[1:]:  # accepted before or after the command
        sys.argv.remove("--json")
        sys.argv.insert(1, "--json")
    as_json = "--json" in sys.argv[1:2]
    command = next((a for a in sys.argv[1:] if a in handlers), None)
    code = 0
    try:
        args = ap.parse_args()
        command = args.command
        if command in locks:
            lock_board(f"{tool} {command}")
        out = handlers[command](args)
        if out.get("result") == "refused":
            code = 1
    except Stop as e:
        out = {"result": "error" if e.code in (3, 4, 6, 8) else "refused", "problems": [e.problem], **e.extra}
        code = e.code
    except Exception as e:  # noqa: BLE001 - reported as exit 6
        out, code = {"result": "error", "problems": [{"code": "internal", "text": f"{type(e).__name__}: {e}"}]}, 6
    if command == "burn":
        out["write_started"] = write_started
    out = {"format": FORMAT, "command": command, **out}
    say(json.dumps(out, indent=1) if as_json else report(out), sys.stdout)
    return code


if __name__ == "__main__":
    sys.exit(main())
