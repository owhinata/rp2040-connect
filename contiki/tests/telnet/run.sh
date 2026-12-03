#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The Telnet shell's host tests (contiki/lib/telnet), with the host's cc,
# as contiki/tests/host_tests.cmake builds the others (its test "telnet"
# runs this script):
#
# - telnet_ref, telnet_contiki: the differential test.  The other builds'
#   Telnet shell (common/compat/shell_engine/shell_telnet.c, as it is, on
#   the stand-in headers of embassy/tools/telnet-ref/c/include) with its
#   two threads on a kernel of coroutines (tests/telnet/ref.c), and this
#   build's task and process (lib/telnet, compiled as the firmware compiles
#   it, on the platform's executors, level timers and wakers and the queued
#   lock; tests/telnet/contiki.c), on the same sockets and Telnet clients
#   (tests/telnet/model.c) with the same scenarios (tests/telnet/
#   scenarios.c: a line, the Telnet commands and a subnegotiation, the line
#   ends, the keys that echo off ignores, the longest line, long output, a
#   second client, a client that connects again at once, a client that
#   stops reading or reads slowly, a failing send, Wi-Fi's loss, the
#   listening socket's error and its restart, the failures of socket(),
#   bind(), accept() and poll(), a full input buffer, another context's
#   text and partial lines, then random ones): every socket call with its
#   time, arguments, bytes and result, the log lines and the lines run,
#   in their order, must be the same; the transcripts hold every
#   scenario, each to its end.
# - telnet_shell: lib/telnet with contiki/lib/shell's sessions and the
#   shell engine as the firmware builds them (tests/telnet/main.c): "sleep"
#   of a client that goes runs to its end and the next client's line runs
#   after it; the USB session and the Telnet one do not hold each other up;
#   Tab and the Telnet commands do nothing; the session's terminal number
#   changes as clients come and go; "reboot" restarts 100 ms after its
#   line reached the client.
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing.  The
# tests are built in a temporary directory.  A few seconds.
#
#   contiki/tests/telnet/run.sh        run them
#   contiki/tests/telnet/run.sh -v     also show the tests' output
set -euo pipefail
cd "$(dirname "$0")/../.."

verbose=0
case "${1:-}" in
  "") ;;
  -v) verbose=1 ;;
  -h|--help) sed -n '3,37p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cmake -P contiki-ng.cmake >/dev/null
os=contiki-ng/os
[[ -f $os/sys/process.c ]] || { printf 'run.sh: %s is missing\n' "$os" >&2; exit 1; }

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

# As host_tests.cmake builds the platform's tests.
defs=(-DCONTIKI=1 -DCONTIKI_TARGET_RP2040=1 '-DCONTIKI_TARGET_STRING="rp2040"'
      '-DPROJECT_CONF_PATH="project-conf.h"' -DNETSTACK_CONF_WITH_NULLNET=1
      -DMAC_CONF_WITH_NULLMAC=1 -DROUTING_CONF_NULLROUTING=1)
inc=(-Itests/pico_fake -Itests -Iplatform -Iapp/usb-console -Iapp/usb-console/src -I"$os"
     -Icontiki-ng)
flags=(-std=gnu11 -O2 -g "${defs[@]}" "${inc[@]}")
strict=(-Wall -Wextra -Werror)

common=../common
compat=$common/compat
nina=$common/drivers/nina
prelude=$compat/port/generic/common_prelude.h

opts=()
ldopts=()
build() {
    local name=$1 src obj extra objs=()
    shift
    mkdir -p "$out/$name"
    for src in "$@"; do
        obj="$out/$name/$(basename "$(dirname "$src")")_$(basename "$src" .c).o"
        extra=()
        case $src in
            */sys/rtimer.c) extra=(-Wno-unused-parameter) ;;
            # As host_tests.cmake builds the shared sources of the shell.
            */log/log_ram.c|*/log/log_ring.c|*/zshell.c|*/subcmd.c|*/fnmatch.c|*/getopt*.c|\
            */dmesg_shell.c) extra=(-include "$prelude") ;;
            */contiki_kernel_shell.c) extra=(-Wno-deprecated-declarations) ;;
        esac
        cc "${flags[@]}" "${opts[@]}" "${strict[@]}" "${extra[@]}" -c "$src" -o "$obj"
        objs+=("$obj")
    done
    cc "${objs[@]}" "${ldopts[@]}" -o "$out/$name/test"
}

total=0
run_transcript() {
    local name=$1 log="$out/$1/log"
    timeout 600 "$out/$name/test" "$out/$name/transcript" >"$log" 2>&1 || { cat "$log"; exit 1; }
    (( verbose )) && cat "$log"
    total=$(( total + $(grep -c '^ok ' "$log") ))
    printf 'ok  %s (%s)\n' "$name" "$(tail -n 1 "$log")"
}

# The include directories of lib/telnet/telnet.cmake, and the consoles'
# and the shell's headers of lib/compat/compat.cmake.
telnetinc=(-Ilib/sock/include -Ilib/nina -Ilib/nina/include -Ilib/fair-mutex
           -I$nina/include -I$nina/internal -I$nina/port -I$compat/libc_net/include
           -Ilib/shell/include -Ilib/compat -I$compat/port/pico_sdk -I$compat/port/generic
           -I$compat/include -I$compat/port -I$compat/internal)

# The reference: shell_telnet.c on embassy/tools/telnet-ref/c/include (its
# kernel's functions are ref.c's).
opts=(-I../embassy/tools/telnet-ref/c/include -I$compat/shell_engine -Itests/telnet)
build telnet_ref tests/telnet/ref.c tests/telnet/model.c tests/telnet/scenarios.c

# This build's: lib/telnet on the platform's levels, the model's sockets
# and the test's session.
opts=("${telnetinc[@]}" -Itests/telnet)
build telnet_contiki lib/telnet/telnet.c tests/telnet/contiki.c tests/telnet/model.c \
    tests/telnet/sock_model.c tests/telnet/scenarios.c platform/executor.c platform/wtimer.c \
    lib/fair-mutex/fair_mutex.c "$os"/sys/process.c tests/pico_fake/fake_pico.c

run_transcript telnet_ref
run_transcript telnet_contiki
# Each scenario ends with the model's "end" at its end.
source tests/check_scenarios.sh
check_scenarios "$out/telnet_ref/transcript" 400 '^Z [0-9]+ end$'
check_scenarios "$out/telnet_contiki/transcript" 400 '^Z [0-9]+ end$'
if ! cmp -s "$out/telnet_ref/transcript" "$out/telnet_contiki/transcript"; then
    printf 'FAIL: the Telnet transcripts differ (reference, Contiki-NG):\n' >&2
    diff "$out/telnet_ref/transcript" "$out/telnet_contiki/transcript" | head -n 40 >&2
    exit 1
fi
printf 'ok  telnet: the same transcript (%s scenarios, %s lines)\n' \
    "$(grep -c '^scenario ' "$out/telnet_ref/transcript")" "$(wc -l <"$out/telnet_ref/transcript")"
total=$(( total + 1 ))

# lib/telnet with the firmware's sessions (lib/shell), the shell engine and the consoles (as host_tests.cmake builds them for the
# console test), on the same kernel, platform and fakes, and the model's
# sockets.
kernel=("$os"/sys/process.c "$os"/sys/etimer.c "$os"/sys/ctimer.c "$os"/sys/rtimer.c
        "$os"/sys/timer.c "$os"/sys/stimer.c "$os"/sys/mutex.c "$os"/sys/atomic.c
        "$os"/sys/autostart.c "$os"/lib/list.c "$os"/sys/stack-check.c)
opts=("${telnetinc[@]}" -Itests/telnet -I$compat/lib/utils/getopt -Itests/console
      -I$common/shell/kernel/port -Ilib/shell
      -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -U_FORTIFY_SOURCE -ffunction-sections
      -fdata-sections)
ldopts=(-Wl,--gc-sections -Wl,--defsym=__StackLimit=0)
build telnet_shell "${kernel[@]}" platform/platform.c platform/executor.c platform/wtimer.c \
    platform/clock.c platform/rtimer-arch.c platform/int-master.c platform/watchdog.c \
    $compat/port/pico_sdk/idle.c tests/pico_fake/fake_pico.c \
    lib/compat/zephyr_kernel_os.c \
    $compat/kernel_generic/zephyr_kernel.c $compat/kernel_generic/zephyr_mutex.c \
    $compat/shell_engine/cli.c $compat/shell_engine/getopt_state.c \
    $compat/shell_engine/shell_console.c $compat/shell_engine/shell_engine.c \
    $compat/shell_engine/shell_argv.c $compat/shell_cmd/zshell.c $compat/shell_cmd/subcmd.c \
    $compat/subsys/portability/posix/c_lib_ext/fnmatch.c $compat/lib/utils/getopt/getopt.c \
    $compat/lib/utils/getopt/getopt_long.c lib/shell/shell_session.c \
    lib/shell/contiki_kernel_shell.c lib/shell/kernel_shell_restart.c \
    lib/fair-mutex/fair_mutex.c lib/telnet/telnet.c \
    tests/telnet/model.c tests/telnet/sock_model.c tests/telnet/main.c
log="$out/telnet_shell/log"
timeout 60 "$out/telnet_shell/test" >"$log" 2>&1 || { cat "$log"; exit 1; }
(( verbose )) && cat "$log"
total=$(( total + $(grep -c '^ok ' "$log") ))
printf 'ok  telnet_shell (%s)\n' "$(tail -n 1 "$log")"

printf '%d tests passed\n' "$total"
