#!/usr/bin/env bash
# Build and run the Contiki-NG build's host tests, with the host's cc:
#
# - platform: Contiki-NG's kernel (os/sys: the processes, the event,
#   callback and real-time timers) on the platform (contiki/platform: the
#   clock and its wake-up of the event timers, the idle wait, the real-time
#   timer, the master interrupt switch with Contiki-NG's generic mutexes and
#   atomic operations), on fakes of the Pico SDK's TIMER, alarms, PRIMASK
#   and WFI (contiki/tests/pico_fake; contiki/tests/platform).
# - console: the process "console" with its command line and commands
#   (contiki/app/usb-console/src) on the same kernel and platform, and on
#   fakes of stdio_usb and of the restarts (contiki/tests/console): the
#   prompt when the terminal opens the port, the echo, Backspace, Ctrl-C,
#   the commands' output, and "bootsel" and "reboot".
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing, as the
# firmware's build does (contiki/contiki-ng.cmake, with cmake -P).  The
# tests are built in a temporary directory.  A few seconds.
#
#   contiki/script/host_tests.sh        run them
#   contiki/script/host_tests.sh -v     also show the tests' output
set -euo pipefail
cd "$(dirname "$0")/.."

verbose=0
case "${1:-}" in
  "") ;;
  -v) verbose=1 ;;
  -h|--help) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cmake -P contiki-ng.cmake >/dev/null
os=contiki-ng/os
[[ -f $os/sys/process.c ]] || { printf 'host_tests.sh: %s is missing\n' "$os" >&2; exit 1; }

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

# As platform/contiki_ng.cmake builds them, with the application's
# project-conf.h; the fakes of the Pico SDK's headers come first.
defs=(-DCONTIKI=1 -DCONTIKI_TARGET_RP2040=1 '-DCONTIKI_TARGET_STRING="rp2040"'
      '-DPROJECT_CONF_PATH="project-conf.h"' -DNETSTACK_CONF_WITH_NULLNET=1
      -DMAC_CONF_WITH_NULLMAC=1 -DROUTING_CONF_NULLROUTING=1)
inc=(-Itests/pico_fake -Itests -Iplatform -Iapp/usb-console -Iapp/usb-console/src -I"$os"
     -Icontiki-ng)
# "version" shows a version of the test's (tests/console/main.c).
flags=(-std=gnu11 -O2 -g "${defs[@]}" '-DCONTIKI_VERSION_STRING="Contiki-NG-test"' "${inc[@]}")
strict=(-Wall -Wextra -Werror)

# Contiki-NG's files that the tests use, with the firmware's warnings
# (platform/contiki_ng.cmake: rtimer.c without -Wunused-parameter).
kernel=("$os"/sys/process.c "$os"/sys/etimer.c "$os"/sys/ctimer.c "$os"/sys/rtimer.c
        "$os"/sys/timer.c "$os"/sys/stimer.c "$os"/sys/autostart.c "$os"/sys/mutex.c
        "$os"/sys/atomic.c "$os"/lib/list.c)
platform=(platform/platform.c platform/clock.c platform/rtimer-arch.c platform/int-master.c
          platform/watchdog.c tests/pico_fake/fake_pico.c)

# build NAME SOURCE... : one test program from the sources.
build() {
    local name=$1 src obj extra objs=()
    shift
    mkdir -p "$out/$name"
    for src in "$@"; do
        obj="$out/$name/$(basename "$src" .c).o"
        extra=()
        [[ $src == */sys/rtimer.c ]] && extra=(-Wno-unused-parameter)
        cc "${flags[@]}" "${strict[@]}" "${extra[@]}" -c "$src" -o "$obj"
        objs+=("$obj")
    done
    cc "${objs[@]}" -o "$out/$name/test"
}

run() {
    local name=$1 log="$out/$1/log"
    if (( verbose )); then
        timeout 60 "$out/$name/test" | tee "$log"
    else
        timeout 60 "$out/$name/test" >"$log" 2>&1 || { cat "$log"; exit 1; }
    fi
    total=$(( total + $(grep -c '^ok ' "$log") ))
    printf 'ok  %s (%s)\n' "$name" "$(tail -n 1 "$log")"
}

total=0

build platform "${kernel[@]}" "${platform[@]}" tests/platform/main.c
run platform

build console "${kernel[@]}" "${platform[@]}" app/usb-console/src/console.c \
    app/usb-console/src/prompt.c app/usb-console/src/commands.c \
    tests/console/fake_usb.c tests/console/main.c
run console

printf '%d tests passed\n' "$total"
