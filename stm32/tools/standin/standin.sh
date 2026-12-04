#!/bin/sh
# Builds the safety MCU stand-in (standin.cpp) and runs it on a serial port:
#
#   standin.sh PORT [--ambient C] [--supply V] [--quiet]
#
# The script builds into ${TMPDIR:-/tmp}/flamekeeper_standin, and builds again when a source is newer.
set -e
here=$(cd "$(dirname "$0")" && pwd)
stm32="$here/../.."
common="$stm32/../common"
fk="$stm32/../esp32/components/flamekeeper"
out=${TMPDIR:-/tmp}/flamekeeper_standin
bin="$out/standin"
srcs="$here/standin.cpp $stm32/tests/core_rig.h $stm32/tests/heater_model.c $stm32/core/*.c $stm32/core/*.h \
  $common/link/link.c $common/co/co_alarm.c $fk/link_client.cpp $fk/link_client.h"
stale=0
[ -x "$bin" ] || stale=1
for f in $srcs; do [ "$f" -nt "$bin" ] && stale=1; done
if [ $stale = 1 ]; then
  mkdir -p "$out"
  objs=""
  for f in "$stm32"/core/*.c "$common/link/link.c" "$common/co/co_alarm.c" "$stm32/tests/heater_model.c"; do
    o="$out/$(basename "$f" .c).o"
    cc -std=c99 -O2 -Wall -Wextra -Werror -c "$f" -o "$o"
    objs="$objs $o"
  done
  for f in "$fk/link_client.cpp" "$here/standin.cpp"; do
    o="$out/$(basename "$f" .cpp).o"
    c++ -std=c++17 -O2 -Wall -Wextra -Werror -c "$f" -o "$o"
    objs="$objs $o"
  done
  c++ $objs -lm -o "$bin"
fi
exec "$bin" "$@"
