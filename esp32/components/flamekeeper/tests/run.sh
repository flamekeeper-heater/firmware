#!/bin/sh
# Builds and runs the host tests of the shared core: the controller (checks, run source, Home
# Assistant failsafe, room temperature), the protocol codec and command handler, the pairing
# rate limit and label PIN, the Wi-Fi key tables, the Wi-Fi sign-in and frames, the HTTP API and its
# OpenAPI description, and the safety-MCU updater.
#
# The Wi-Fi tests use the mbedTLS sources that ESP-IDF supplies (the board uses the same library).
# The script builds them one time into a cache. If ESPHome's ESP-IDF is not in its usual cache, set
# MBEDTLS_DIR to a different mbedTLS 3.6 source tree.
set -e
here=$(cd "$(dirname "$0")" && pwd)
src="$here/.."
out=${TMPDIR:-/tmp}/flamekeeper_test.$$
mkdir -p "$out"
trap 'rm -rf "$out"' EXIT
cxx="c++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -g -DFLAMEKEEPER_TEST_SET_UP"
# Kept memory (kept_memory.h): one block, the history ring first. The next line compiles the
# static_asserts of its layout. No other RTC_NOINIT_ATTR variable can be in these components: a
# variable before the block moves the ring, and the next flash then loses the readings.
echo '#include "kept_memory.h"' | $cxx -fsyntax-only -I"$src" -x c++ -
others=$(grep -rln "RTC_NOINIT_ATTR [^#]" "$src/.." --include="*.cpp" --include="*.h" | grep -v "/flamekeeper/kept_memory.cpp$" || true)
if [ -n "$others" ]; then
  echo "kept memory: RTC_NOINIT_ATTR outside kept_memory.cpp, put it in kept::Block instead: $others"
  exit 1
fi
echo "kept memory: one block, history first"
$cxx "$here/test_controller.cpp" "$src/controller.cpp" "$src/tuning.cpp" "$src/thermostat.cpp" -o "$out/test_controller"
"$out/test_controller"
$cxx "$here/test_ble_protocol.cpp" "$src/ble_protocol.cpp" "$src/aux_io.cpp" "$src/history.cpp" "$src/automation.cpp" "$src/scheduler.cpp" "$src/burn_watch.cpp" "$src/maintenance.cpp" "$src/battery.cpp" "$src/checkup.cpp" "$src/ble_thermo.cpp" "$src/controller.cpp" "$src/tuning.cpp" "$src/thermostat.cpp" -o "$out/test_ble_protocol"
"$out/test_ble_protocol"
$cxx "$here/test_pairing.cpp" "$src/pairing.cpp" "$src/controller.cpp" "$src/tuning.cpp" "$src/thermostat.cpp" -o "$out/test_pairing"
"$out/test_pairing"
$cxx "$here/test_access.cpp" "$src/access.cpp" -o "$out/test_access"
"$out/test_access"
$cxx "$here/test_thermostat.cpp" "$src/thermostat.cpp" -o "$out/test_thermostat"
"$out/test_thermostat"
$cxx "$here/test_altitude.cpp" -o "$out/test_altitude"
"$out/test_altitude"
$cxx "$here/test_ble_thermo.cpp" "$src/ble_thermo.cpp" -o "$out/test_ble_thermo"
$cxx "$here/test_automation.cpp" "$src/automation.cpp" "$src/scheduler.cpp" "$src/burn_watch.cpp" "$src/maintenance.cpp" "$src/battery.cpp" "$src/checkup.cpp" "$src/ble_thermo.cpp" "$src/ble_protocol.cpp" "$src/aux_io.cpp" "$src/history.cpp" "$src/controller.cpp" "$src/tuning.cpp" "$src/thermostat.cpp" -o "$out/test_automation"
"$out/test_automation"
$cxx "$here/test_aux_io.cpp" "$src/aux_io.cpp" "$src/automation.cpp" "$src/scheduler.cpp" "$src/burn_watch.cpp" "$src/maintenance.cpp" "$src/battery.cpp" "$src/checkup.cpp" "$src/ble_thermo.cpp" "$src/ble_protocol.cpp" "$src/history.cpp" "$src/controller.cpp" "$src/tuning.cpp" "$src/thermostat.cpp" -o "$out/test_aux_io"
"$out/test_aux_io"
"$out/test_ble_thermo"
$cxx "$here/test_wired_sensor.cpp" "$src/wired_sensor.cpp" -o "$out/test_wired_sensor"
"$out/test_wired_sensor"
$cxx "$here/test_history.cpp" "$src/history.cpp" -o "$out/test_history"
"$out/test_history"
$cxx "$here/test_web_files.cpp" -o "$out/test_web_files"
"$out/test_web_files"
# The HTTP API and its OpenAPI description. The script writes the description from the table and
# compares it with the committed esp32/api/openapi.json, which must be current.
api_core="$src/http_api.cpp $src/access.cpp $src/automation.cpp $src/scheduler.cpp $src/burn_watch.cpp $src/maintenance.cpp $src/battery.cpp $src/checkup.cpp $src/ble_thermo.cpp $src/ble_protocol.cpp $src/aux_io.cpp $src/history.cpp $src/controller.cpp $src/tuning.cpp $src/thermostat.cpp"
$cxx "$here/test_http_api.cpp" $api_core -o "$out/test_http_api"
"$out/test_http_api"
$cxx -DFK_API_DOCS "$here/dump_api.cpp" $api_core -o "$out/dump_api"
"$out/dump_api" "$out/openapi.json" >/dev/null
if [ "$1" = "--write-api" ]; then
  cp "$out/openapi.json" "$here/../../../api/openapi.json"
  echo "openapi.json: written"
elif ! cmp -s "$out/openapi.json" "$here/../../../api/openapi.json"; then
  echo "FAIL esp32/api/openapi.json is stale: write it again with tests/run.sh --write-api"
  exit 1
else
  echo "openapi.json: up to date"
fi
# The link client against a simulated safety MCU (the shared C codec in ../../../../common/link/).
cc -std=c99 -Wall -Wextra -Werror -fsanitize=address,undefined -g -c "$src/link.c" -o "$out/link.o"
$cxx "$here/test_link_client.cpp" "$src/link_client.cpp" "$src/heater_log.cpp" "$src/controller.cpp" "$src/tuning.cpp" "$src/thermostat.cpp" "$out/link.o" -o "$out/test_link_client"
$cxx "$here/test_link_client_replies.cpp" "$src/link_client.cpp" "$out/link.o" -o "$out/test_link_client_replies"
"$out/test_link_client_replies"
# The safety-MCU updater against a simulated STM32 ROM bootloader.
$cxx "$here/test_mcu_update.cpp" "$src/mcu_update.cpp" "$src/stm32_boot.cpp" "$src/link_client.cpp" "$src/controller.cpp" \
  "$src/tuning.cpp" "$src/thermostat.cpp" "$out/link.o" -o "$out/test_mcu_update"
"$out/test_mcu_update"
"$out/test_link_client"

# mbedTLS for the Wi-Fi tests
if [ -z "$MBEDTLS_DIR" ]; then
  for d in "$HOME"/Library/Caches/esphome/idf/frameworks/*/components/mbedtls/mbedtls \
           "$HOME"/.cache/esphome/idf/frameworks/*/components/mbedtls/mbedtls; do
    [ -f "$d/include/mbedtls/build_info.h" ] && MBEDTLS_DIR=$d
  done
fi
if [ -z "$MBEDTLS_DIR" ]; then
  echo "wifi_session: SKIPPED (no mbedTLS sources; set MBEDTLS_DIR)"
  exit 1
fi
version=$(sed -n 's/^#define MBEDTLS_VERSION_STRING *"\(.*\)"/\1/p' "$MBEDTLS_DIR/include/mbedtls/build_info.h")
lib=${TMPDIR:-/tmp}/flamekeeper_mbedtls_$version/libmbedcrypto.a
if [ ! -f "$lib" ]; then
  echo "building mbedTLS $version for the host tests (once)"
  objs=$(dirname "$lib")/obj
  mkdir -p "$objs"
  for c in "$MBEDTLS_DIR"/library/*.c; do
    cc -O1 -w -I"$MBEDTLS_DIR/include" -I"$MBEDTLS_DIR/library" -c "$c" -o "$objs/$(basename "$c" .c).o"
  done
  ar rcs "$lib" "$objs"/*.o
fi
$cxx -I"$MBEDTLS_DIR/include" "$here/test_wifi_session.cpp" "$src/wifi_session.cpp" "$src/crypto.cpp" \
  "$src/access.cpp" "$lib" -o "$out/test_wifi_session"
"$out/test_wifi_session"
$cxx -I"$MBEDTLS_DIR/include" "$here/test_board_update.cpp" "$src/board_update.cpp" "$src/crypto.cpp" \
  "$src/controller.cpp" "$src/tuning.cpp" "$src/thermostat.cpp" "$lib" -o "$out/test_board_update"
"$out/test_board_update"
$cxx -I"$MBEDTLS_DIR/include" "$here/test_relay.cpp" "$src/relay.cpp" "$src/relay_client.cpp" "$src/access.cpp" "$src/crypto.cpp" "$lib" -o "$out/test_relay"
"$out/test_relay"
$cxx -I"$MBEDTLS_DIR/include" "$here/test_support.cpp" "$src/support.cpp" "$src/relay.cpp" "$src/relay_client.cpp" \
  "$src/access.cpp" "$src/crypto.cpp" "$lib" -o "$out/test_support"
"$out/test_support"
$cxx -I"$MBEDTLS_DIR/include" "$here/test_provision.cpp" "$src/pairing.cpp" "$src/crypto.cpp" "$src/controller.cpp" \
  "$src/tuning.cpp" "$src/thermostat.cpp" "$lib" -o "$out/test_provision"
"$out/test_provision"
$cxx -I"$MBEDTLS_DIR/include" "$here/test_push.cpp" "$src/push.cpp" "$src/relay.cpp" "$src/relay_client.cpp" \
  "$src/access.cpp" "$src/crypto.cpp" "$src/automation.cpp" "$src/scheduler.cpp" "$src/burn_watch.cpp" "$src/maintenance.cpp" "$src/battery.cpp" "$src/checkup.cpp" "$src/ble_protocol.cpp" "$src/aux_io.cpp" "$src/history.cpp" "$src/ble_thermo.cpp" "$src/controller.cpp" \
  "$src/tuning.cpp" "$src/thermostat.cpp" "$lib" -o "$out/test_push"
"$out/test_push"
