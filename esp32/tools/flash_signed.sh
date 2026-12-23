#!/usr/bin/env bash
# Builds a board profile (and the safety MCU firmware that it carries), signs it with the release
# key and installs it over the network with the ESPHome OTA. Use this to flash a board that runs a
# development build with signed updates. Such a board refuses every unsigned image.
#
#   flash_signed.sh PROFILE.yaml [DEVICE]
#
# PROFILE.yaml is esp32/flamekeeper-rev-a2-dev.yaml: only the development build has ESPHome's native
# OTA, on the board and in the image it installs (http_update.py installs a release build). DEVICE is
# an address or name (default: the device that ESPHome finds). The board must run a build signed
# with the same key. Flash only with the heater off.

set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
. "$HERE/common.sh"

die() { echo "flash_signed: $*" >&2; exit 1; }
[[ $# -ge 1 && -f $1 ]] || die "usage: $0 PROFILE.yaml [DEVICE]"
yaml=$(cd "$(dirname "$1")" && pwd)/$(basename "$1")
dir=$(dirname "$yaml")
profile "$yaml" || die "unknown profile $(basename "$yaml")"
[[ -f $KEYS/release_public.bin ]] || die "no public key in $KEYS (run tools/signing_key.sh create first)"

esphome() { (cd "$dir" && uv run --quiet --with "esphome==$ESPHOME_VERSION" esphome "$@"); }
if $safety_mcu; then
  build_safety_mcu || die "the safety MCU firmware did not build"
fi
esphome -s update_public_key "$KEYS/release_public.bin" compile "$(basename "$yaml")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
signed="$tmp/signed.bin"
"$HERE/signing_key.sh" sign "$scheme" "$dir/.esphome/build/$name/build/firmware.ota.bin" "$signed"
fits_app_slot "$signed" "$dir/.esphome/build/$name" || die "the signed image does not fit the board"
args=(upload "$(basename "$yaml")" --file "$signed")
[[ -n ${2:-} ]] && args+=(--device "$2")
esphome -s update_public_key "$KEYS/release_public.bin" "${args[@]}"
