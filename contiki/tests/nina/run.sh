#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The NINA-W102 driver's host tests (contiki/lib/nina), with the host's
# cc, as contiki/tests/host_tests.cmake builds the others (its test "nina"
# runs this script):
#
# - nina_ref, nina_contiki: the differential test.  The shared core with
#   its blocking waits as the Embassy build's differential tests build it
#   (embassy/tools/nina-ref/c/harness.c, as it is: common/drivers/nina's
#   nina_proto.c, nina_wait.c and nina_wifi.c; nina_sock.c and nina_dns.c
#   for the socket commands and the resolver's), and this build's
#   protothreads (lib/nina, compiled as the firmware compiles them) on the
#   platform's executors, level timers and wakers and the queued lock, on
#   the same simulated module (tests/nina/sim.c: embassy/tools/nina-ref's
#   sim.rs and module.rs in C) with the same scenarios (tests/nina/
#   scenarios.c: its proto.rs, wait.rs, wifi.rs and faults.rs, and the
#   socket and resolver commands): every SPI byte, line operation, sleep
#   and wait with its time, the callbacks and hooks, and each operation's
#   result and output must be the same; the transcripts hold every
#   scenario.  The Contiki-NG side runs the
#   operations in turn on the upper and middle executors and in a process.
# - nina_contiki also checks, outside the differential: requests from
#   three levels at once (the queued lock's order, the commands whole,
#   also when the module never answers) and the DMA threshold (64 bytes).
# - nina_os: the firmware's kernel services of the driver
#   (lib/nina/nina_os_contiki.c) on the platform's timers and the fakes'
#   TIMER: the sleeps' times, READY's and the IRQ line's edges and the
#   Wi-Fi task's post.
# - nina_board: the board side (lib/nina/nina_bus_board.c with
#   common/drivers/nina/port/pico_sdk/nina_bus_rp2040.c) on fakes of the
#   SDK's GPIO, SPI, DMA and resets (tests/nina/board/hardware): SPI1's and
#   the lines' start, the DMA threshold and the wake-up at DMA_IRQ_1, the
#   time limit and an overrun, READY's and the IRQ line's edges.
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing.  The
# tests are built in a temporary directory.  A few seconds.
#
#   contiki/tests/nina/run.sh        run them
#   contiki/tests/nina/run.sh -v     also show the tests' output
#
# With SIM_FULL=1 in the environment the transcripts hold every line (a
# difference is then shown); without it, each scenario's count and hash.
set -euo pipefail
cd "$(dirname "$0")/../.."

verbose=0
case "${1:-}" in
  "") ;;
  -v) verbose=1 ;;
  -h|--help) sed -n '3,42p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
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

opts=()
build() {
    local name=$1 src obj objs=()
    shift
    mkdir -p "$out/$name"
    for src in "$@"; do
        obj="$out/$name/$(basename "$(dirname "$src")")_$(basename "$src" .c).o"
        cc "${flags[@]}" "${opts[@]}" "${strict[@]}" -c "$src" -o "$obj"
        objs+=("$obj")
    done
    cc "${objs[@]}" -o "$out/$name/test"
}

total=0
run_transcript() {
    local name=$1 log="$out/$1/log"
    timeout 1200 "$out/$name/test" "$out/$name/transcript" >"$log" 2>&1 || { cat "$log"; exit 1; }
    (( verbose )) && cat "$log"
    total=$(( total + $(grep -c '^ok ' "$log") ))
    printf 'ok  %s (%s)\n' "$name" "$(tail -n 1 "$log")"
}

# The reference: harness.c (which includes the shared core) with the
# Embassy build's include directories (its socket headers the host's), the
# socket and resolver files as they are.
nina=../common/drivers/nina
embc=../embassy/tools/nina-ref/c
opts=(-I"$embc" -I$nina -I$nina/include -I$nina/internal -I$nina/port -Itests/nina)
build nina_ref "$embc"/harness.c tests/nina/ref_sock.c tests/nina/ref_dns.c tests/nina/ref.c \
    tests/nina/sim.c tests/nina/scenarios.c tests/pico_fake/fake_pico.c

# This build's driver as the firmware compiles it (lib/nina/nina.cmake's
# directories; the POSIX names of nina_sock.h from common/compat/libc_net).
opts=(-Ilib/nina -Ilib/nina/include -Ilib/fair-mutex -I$nina/include -I$nina/internal
      -I$nina/port -I../common/compat/libc_net/include -Ilib/compat -Itests/nina)
build nina_contiki lib/nina/nina_proto_pt.c lib/nina/nina_wait_pt.c lib/nina/nina_wifi_pt.c \
    lib/nina/nina_cmd.c tests/nina/contiki.c tests/nina/sim.c tests/nina/scenarios.c \
    platform/executor.c platform/wtimer.c lib/fair-mutex/fair_mutex.c "$os"/sys/process.c \
    tests/pico_fake/fake_pico.c

run_transcript nina_ref
run_transcript nina_contiki
# A scenario's line is written when it has run to its end.
source tests/check_scenarios.sh
check_scenarios "$out/nina_ref/transcript" 1047
check_scenarios "$out/nina_contiki/transcript" 1047
if ! cmp -s "$out/nina_ref/transcript" "$out/nina_contiki/transcript"; then
    printf 'FAIL: the NINA transcripts differ (reference, Contiki-NG):\n' >&2
    diff "$out/nina_ref/transcript" "$out/nina_contiki/transcript" | head -n 40 >&2
    exit 1
fi
printf 'ok  nina: the same transcript (%s scenarios)\n' \
    "$(grep -c '^scenario ' "$out/nina_ref/transcript")"

# The firmware's kernel services (lib/nina/nina_os_contiki.c).
opts=(-Ilib/nina -Ilib/nina/include -Ilib/fair-mutex -I$nina/include -I$nina/internal
      -I$nina/port -Ilib/compat)
build nina_os lib/nina/nina_os_contiki.c tests/nina/os.c platform/executor.c \
    platform/wtimer.c "$os"/sys/process.c tests/pico_fake/fake_pico.c
log="$out/nina_os/log"
timeout 60 "$out/nina_os/test" >"$log" 2>&1 || { cat "$log"; exit 1; }
(( verbose )) && cat "$log"
total=$(( total + $(grep -c '^ok ' "$log") ))
printf 'ok  nina_os (%s)\n' "$(tail -n 1 "$log")"

# The board side, as nina.cmake compiles it, on tests/nina/board's fakes
# (searched before tests/pico_fake for the quoted includes).
opts=(-iquote tests/nina/board -Ilib/nina -Ilib/nina/include -I$nina/include -I$nina/internal
      -I$nina/port -I$nina/port/pico_sdk -I../common/compat/include
      -I../common/compat/port/generic -Ilib/compat)
build nina_board lib/nina/nina_bus_board.c $nina/port/pico_sdk/nina_bus_rp2040.c \
    lib/nina/nina_os_contiki.c tests/nina/board.c platform/executor.c platform/wtimer.c \
    "$os"/sys/process.c tests/pico_fake/fake_pico.c
log="$out/nina_board/log"
timeout 60 "$out/nina_board/test" >"$log" 2>&1 || { cat "$log"; exit 1; }
(( verbose )) && cat "$log"
total=$(( total + $(grep -c '^ok ' "$log") ))
printf 'ok  nina_board (%s)\n' "$(tail -n 1 "$log")"

printf '%d tests passed\n' "$total"
