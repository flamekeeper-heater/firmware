#!/usr/bin/env python3
"""Installs a signed firmware image on a board through its HTTP API (POST /update, PROTOCOL.md).

  http_update.py BOARD IMAGE
      BOARD is the board's address or name (flamekeeper.local). IMAGE is a signed image
      (release.sh writes it to dist/), or "published": the current release for rev A2, which the
      tool downloads and checks against its manifest.

The web page and API must be on in the app, and the heater off. FLAMEKEEPER_API_TOKEN holds the
token from the app; it is not necessary while no token is required. The board checks the signature
and refuses all other images. It accepts a signed older version.

After the upload, the tool waits until the new build has run for 1 minute. Exit codes: 0 installed,
1 refused, failed or went back to the previous build, 2 usage.
"""

import hashlib
import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

MANIFEST = "https://firmware.flamekeeper.app/rev-a2/manifest.json"
WAIT_S = 240  # the restart, Wi-Fi and the first minute, or some failed starts and the way back


def fail(text: str):
    sys.exit(f"http_update: {text}")


def published() -> bytes:
    def get(url: str) -> bytes:
        request = urllib.request.Request(url, headers={"User-Agent": "flamekeeper-http-update"})
        with urllib.request.urlopen(request, timeout=60) as r:
            return r.read()

    manifest = json.loads(get(MANIFEST))
    image = get(manifest["url"])
    if len(image) != manifest["size"] or hashlib.sha256(image).hexdigest() != manifest["sha256"]:
        fail("the published image does not match its manifest")
    print(f"published release {manifest['version']}")
    return image


def call(board: str, path: str, *options: str) -> tuple[int, dict]:
    """One request. curl reads an answer that comes before the end of the upload. The status is 0
    when the board gives no answer. The token goes through stdin, not the command line."""
    token = os.environ.get("FLAMEKEEPER_API_TOKEN")
    r = subprocess.run(["curl", "-sS", "--connect-timeout", "5", "-w", "\n%{http_code}", "-H", "@-", *options,
                        f"http://{board}/api/http/v1{path}"],
                       input=f"Authorization: Bearer {token}\n" if token else "", capture_output=True, text=True)
    body, _, code = r.stdout.rpartition("\n")
    try:
        return int(code), json.loads(body)
    except ValueError:
        return 0, {"error": "no answer", "text": r.stderr.strip() or "not a Flamekeeper HTTP API"}


def main() -> None:
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    board, image = sys.argv[1:]
    code, before = call(board, "/status", "-m", "10")
    if code != 200:
        fail(f"{code} {before['error']}: {before['text']}")
    if before.get("update") is None:
        fail("the firmware on this board takes no update through its HTTP API (1.0.4 or later does)")
    print(f"{board} runs {before['firmware']}")
    with tempfile.TemporaryDirectory() as tmp:
        if image == "published":
            image = f"{tmp}/image.bin"
            Path(image).write_bytes(published())
        elif not Path(image).is_file():
            fail(f"no file {image}")
        print(f"sending {Path(image).stat().st_size} bytes")
        code, answer = call(board, "/update", "-m", "330", "-H", "Content-Type: application/octet-stream",
                            "--data-binary", f"@{image}")
    if code != 200:
        fail(f"{code} {answer['error']}: {answer['text']}")
    print("installed; the board restarts, then checks the new build for 1 minute")
    end = time.monotonic() + WAIT_S
    while time.monotonic() < end:
        time.sleep(3)
        code, now = call(board, "/status", "-m", "10")
        if code != 200:
            continue
        # A signed older version, before 1.0.4, has no "update" in its status.
        if "update" not in now or now["update"]["last"] == "installed":
            print(f"{board} runs {now.get('firmware', 'a version before 1.0.4')}")
            return
        if now["update"]["last"] == "went_back":
            fail(f"the new build did not start: the board went back to {now['firmware']}")
    fail("the board gave no result in time; read its status")


if __name__ == "__main__":
    main()
