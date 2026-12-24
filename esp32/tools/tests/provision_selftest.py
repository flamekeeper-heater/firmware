"""The self-test of provision.py (provision.py selftest): no board, no keychain, and a temporary folder
in place of the real register. P is the provision module that runs."""

from __future__ import annotations

import argparse
import contextlib
import datetime as dt
import fcntl
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

SERIAL, MAC = "FKA2-2650-0001", "aa:bb:cc:dd:1a:29"
BLANK = {"serial": None, "block3_empty": True, "serial_locked": False, "key5_purpose": "USER", "key5_empty": True,
         "key5_used": False, "key5_protected": False}


@contextlib.contextmanager
def temp_dir():
    kept = os.environ.get("FLAMEKEEPER_PROVISION_DIR")
    with tempfile.TemporaryDirectory() as work:
        os.environ["FLAMEKEEPER_PROVISION_DIR"] = work
        try:
            yield
        finally:
            if kept is None:
                del os.environ["FLAMEKEEPER_PROVISION_DIR"]
            else:
                os.environ["FLAMEKEEPER_PROVISION_DIR"] = kept


def fake_board(P) -> dict:
    return {"port": "PORT", "chip": "ESP32-C6", "mac": MAC, "bluetooth": P.bluetooth_of(MAC), "efuse": BLANK,
            "log": {"project_version": "1.0.3", "key_check": None}, "never_burn": False}


@contextlib.contextmanager
def fakes(P, **more):
    """A burn with no board: the test master key, and a port that holds the fake board."""
    board = fake_board(P)
    new = {"master_key": lambda source: (P.TEST_MASTER_KEY, {"source": "test", "id": P.master_id(P.TEST_MASTER_KEY)}),
           "read_running": lambda *args: board, "simulate": lambda serial: {"result": "ok"},
           "check_port_free": lambda port: None, "usb_ports": lambda: [{"port": "PORT", "mac": MAC}],
           "read_after_burn": lambda *args: None, **more}
    kept = {k: getattr(P, k) for k in new}
    vars(P).update(new)
    try:
        yield board
    finally:
        vars(P).update(kept)


def burn(P, finish: bool = False) -> dict:
    """The burn's answer, or its problem's code in "stop"."""
    P.write_started = False
    try:
        return P.cmd_burn(argparse.Namespace(serial=SERIAL, port="PORT", confirm_mac=MAC, yes=True, log_seconds=0,
                                             finish=finish))
    except P.Stop as e:
        return {"stop": e.problem["code"], **e.extra}


def lost_port_burn(P) -> str | None:
    """A burn that writes the eFuses and then loses the port: the serial must stay taken."""
    def lost(*args, **kwargs):
        raise P.Stop(6, "burn-step", "the port was lost")
    with fakes(P, run_steps=lost) as board:
        out = burn(P)
        if out.get("stop") != "no-read-back" or not P.write_started:
            return f"the burn ended with {out}, write_started {P.write_started}"
        if P.next_serial(dt.date(2026, 12, 7)) == SERIAL:
            return "next-serial gives the serial again"
        if P.board_problems(board, SERIAL):
            return "the same board cannot take its serial again"
        if [p["code"] for p in P.board_problems({**board, "mac": "aa:bb:cc:dd:00:00"}, SERIAL)] != ["serial-used"]:
            return "another board can take the serial"
    return None


def other_board(P) -> str | None:
    """Another board comes on the port after the checks: nothing is written, and no serial is taken."""
    wrote = []
    with fakes(P, run_steps=lambda *args, **kwargs: wrote.append(1),
               usb_ports=lambda: [{"port": "PORT", "mac": "aa:bb:cc:dd:00:00"}]):
        out = burn(P)
        if out.get("stop") != "wrong-board" or wrote or P.write_started or P.register():
            return f"the burn ended with {out}, {len(wrote)} writes"
    return None


def cut_register(P) -> str | None:
    """A register line that was cut: no serial is given, and the line is named."""
    whole = json.dumps({"serial": SERIAL, "mac": MAC, "verified": True})
    P.register_file().write_text(whole + "\n" + whole[:30])
    try:
        return f"next-serial gave {P.next_serial(dt.date(2026, 12, 7))} with a cut register"
    except P.Stop as e:
        if e.problem["code"] != "bad-register" or "line 2" not in e.problem["text"]:
            return f"a cut register ended with {e.problem}"
    # A whole last line with no line end: the next line does not join it.
    P.register_file().write_text(whole)
    P.append_lines(P.register_file(), [whole])
    return None if len(P.register()) == 2 else "a new line joined the last one"


def half_burned(P) -> str | None:
    """A burn that was cut, on virtual eFuses: burn --finish completes each state, and refuses a board
    with another key."""
    key = P.board_key(P.TEST_MASTER_KEY, SERIAL)
    work = Path(os.environ["FLAMEKEEPER_PROVISION_DIR"])
    (work / "key").write_bytes(key)
    (work / "other").write_bytes(bytes(range(32)))
    (work / "serial").write_bytes(P.serial_bytes(SERIAL))
    put_serial = ["burn-block-data", P.SERIAL_BLOCK, str(work / "serial")]
    burn_key = ["burn-key", P.KEY_BLOCK, str(work / "key"), "HMAC_UP"]
    states = {
        "key only": (["burn-block-data", P.KEY_BLOCK, str(work / "key")], "ok"),
        "key and serial": (["burn-block-data", P.KEY_BLOCK, str(work / "key"), *put_serial], "ok"),
        "no read protection": ([*burn_key, "--no-read-protect", "--no-write-protect", *put_serial], "ok"),
        "serial not locked": ([*burn_key, *put_serial], "ok"),
        "complete": ([*burn_key, *put_serial, "write-protect-efuse", P.SERIAL_BLOCK], "already-burned"),
        "another key": (["burn-block-data", P.KEY_BLOCK, str(work / "other"), *put_serial], "cannot-take-key"),
    }
    for name, (args, want) in states.items():
        path = work / f"{name}.bin"
        target = ["--virt", "--path-efuse-file", str(path)]
        P.run_tool("espefuse", ["--chip", P.CHIP, *target, "--do-not-confirm", *args])

        def after(*_, target=target):
            e = P.efuse_state(P.efuse_json(P.run_tool("espefuse", ["--chip", P.CHIP, *target, "summary", "--format",
                                                                   "json"]).stdout))
            return {**fake_board(P), "efuse": e, "log": {"project_version": "1.0.3", "key_check": P.key_check(key)}}
        P.register_file().unlink(missing_ok=True)
        with fakes(P, efuse_target=lambda port, target=target: target, mac_text=lambda fields: MAC,
                   open_quiet=lambda *args, **kwargs: None, read_running=after, read_after_burn=after):
            P.add_to_register(SERIAL, fake_board(P), {"id": P.master_id(P.TEST_MASTER_KEY)}, False)
            plain = burn(P)
            out = burn(P, finish=True)
        code = "ok" if out.get("result") == "ok" else out["problems"][0]["code"] if "problems" in out else out["stop"]
        if plain.get("result") != "refused" or plain["can_finish"] != (want == "ok") or code != want:
            return f"{name}: can_finish {plain.get('can_finish')}, then burn --finish gave {code}"
    return None


def second_run(P) -> str | None:
    """A read during another run must stop with no port opened."""
    lock = os.open(P.local_dir() / "board.lock", os.O_RDWR | os.O_CREAT, 0o600)
    codes = []
    for held in (True, False):
        fcntl.flock(lock, fcntl.LOCK_EX if held else fcntl.LOCK_UN)
        r = subprocess.run([sys.executable, P.__file__, "--json", "read", "--no-restart", "--port", "/dev/no-board"],
                           capture_output=True, text=True)
        codes.append(json.loads(r.stdout)["problems"][0]["code"])
    os.close(lock)
    return None if codes[0] == "board-busy" and codes[1] != "board-busy" else f"a second run ended with {codes}"


def cut_answer(P) -> str | None:
    """A refusal that the board cut short must not read as a firmware without the command."""
    class Cut:
        def write(self, data):
            pass

        def read(self, n):
            return b'[I][board:899]: CHECKUP {"record":"00","refused":{"code":47,"text":"the latch test did n}\r\n'

    try:
        P.usb_answer(Cut(), bytearray(), b"checkup a5", "CHECKUP", 0.05, "PORT")
    except P.Stop as e:
        code = e.problem["code"]
        return None if code == "broken-answer" else f"a cut answer gave {code}"
    return "a cut answer was accepted"


def run(P) -> dict:
    with temp_dir():
        return checks(P)


def checks(P) -> dict:
    # The same values as tests/test_provision.cpp.
    lab = P.label(P.TEST_MASTER_KEY, "FKA2-2650-0001", "aa:bb:cc:dd:1a:2b")
    problems = []
    if (lab["pin"], lab["key_check"], lab["name"]) != ("743717", "e8252f62", "Flamekeeper 1A2B"):
        problems.append({"code": "pin", "text": f"the PIN computation differs from the firmware's: {lab}"})
    keyless = P.keyless_label(7, None)
    if (keyless["pin"], keyless["qr"]) != ("123456", "flamekeeper://pair?s=BOARD-7&k=123456"):
        problems.append({"code": "keyless", "text": f"the keyless label is wrong: {keyless}"})
    if P.next_serial(dt.date(2026, 12, 7))[:10] != "FKA2-2650-":
        problems.append({"code": "auto-serial", "text": "the auto serial has the wrong week"})
    for bad in ("fk-1", "FK_0001", "F" * 25):
        try:
            P.check_serial(bad)
            problems.append({"code": "serial-check", "text": f"{bad!r} was accepted"})
        except P.Stop:
            pass
    lg = P.parse_log(["[W][board:405]: eFuse key 4 holds no board key (not provisioned): using the fixed PIN",
                    "[C][safety_link:080]: Safety MCU link:", "[C][safety_link:080]:   MCU: not answering",
                    "[I][safety_link:075]: HELLO: Flamekeeper safety 0.1.24, checks 0x01 (option bytes), "
                    "self-test 0x0000 (none), peak 0 mA",
                    "[I][flamekeeper_ble:445]: Pairings: 1 of 8 app keys, 1 of 8 bonds",
                    "[I][flamekeeper_ble:445]: Pairings: 0 of 8 app keys, 0 of 8 bonds"])
    if (lg["safety_mcu"], lg["safety_version"], lg["safety_checks"], lg["safety_options"]) != (
            "Flamekeeper safety 0.1.24", "0.1.24", 1, "wrong") or lg["pin_source"] != "fixed" or lg["pairings"] != {
            "app_keys": 0, "app_key_slots": 8, "bonds": 0, "bond_slots": 8}:
        problems.append({"code": "log", "text": f"the boot log lines are not read: {lg}"})
    # A provisioned board's boot log as the release build (logger level INFO) prints it: no CONFIG lines.
    provisioned = ["[I][board:407]: PIN: from the eFuse board key. Board key check: e8252f62",
                   "[I][safety_link:126]: HELLO: Flamekeeper safety 0.1.37, checks 0x0A (self_test params_default), "
                   "self-test 0x0010 (pump_no_current), peak 11 mA",
                   "[C][board:420]: Board services:", "[C][board:421]:   PIN: from the eFuse board key",
                   "[C][board:431]:   Board key check: 00000000"]
    lg = P.parse_log([x for x in provisioned if x[1] in "EWI"])
    # The read ends with the PIN, the pairings and a finished self-test; not on a HELLO from a running test.
    pairings = "[I][flamekeeper_ble:443]: Pairings: 0 of 8 app keys, 0 of 8 bonds"
    running = "[I][safety_link:126]: HELLO: Flamekeeper safety 0.1.37, checks 0x00 (none), self-test 0x0000 (none), peak 0 mA"
    if (P.log_complete(lg) or not P.log_complete(P.parse_log(provisioned[:2] + [pairings]))
            or P.log_complete(P.parse_log([provisioned[0], running, pairings]))):
        problems.append({"code": "log-complete", "text": "the end of the boot log reading is wrong"})
    st = json.loads('{"version":"1.0.2","mac":"aa:bb:cc:dd:1a:29","serial":"FKA2-2650-0001","block3_empty":false,'
                    '"serial_locked":true,"key_block":5,"key_purpose":8,"key_empty":false,"key_protected":true,'
                    '"secure_boot":false,"flash_encryption":false,"pin":"efuse","key_check":"e8252f62","app_keys":0,'
                    '"app_key_slots":8,"bonds":0,"bond_slots":8,"mcu_hellos":2,"mcu":"Flamekeeper safety 0.1.37",'
                    '"mcu_checks":10,"self_test":16,"self_test_peak_ma":11}')
    b = P.status_board("PORT", st, 0.4)
    if (P.burned_problems(b, "FKA2-2650-0001", lab) or not P.log_complete(b["log"])
            or b["log"]["self_test_failed"] != ["pump_no_current"] or b["bluetooth"] != "aa:bb:cc:dd:1a:2b"
            or b["log"]["pin_changed"] is not None):  # a firmware that does not say it
        problems.append({"code": "status", "text": f"the STATUS answer is not read: {b}"})
    if (lg["pin_source"], lg["key_check"], lg["self_test"], lg["self_test_failed"], lg["self_test_peak_ma"]) != (
            "efuse", "e8252f62", 0x10, ["pump_no_current"], 11):
        problems.append({"code": "log-info", "text": f"the INFO boot log gives no key check: {lg}"})
    for code, test in (("second-run", second_run), ("lost-port-burn", lost_port_burn), ("cut-register", cut_register),
                       ("other-board", other_board), ("half-burned", half_burned), ("cut-answer", cut_answer)):
        with temp_dir():
            if wrong := test(P):
                problems.append({"code": code, "text": wrong})
    sim = P.simulate("FKA2-2650-0001")
    if sim["result"] != "ok":
        problems.append({"code": "simulation", "text": sim["text"]})
    return {"result": "refused" if problems else "ok", "problems": problems, "simulation": sim}
