#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The socket layer's host tests (contiki/lib/sock), with the host's cc, in
# the form of contiki/script/host_tests.sh:
#
# - sock_ref, sock_contiki: the differential test.  The Zephyr and FreeRTOS
#   builds' socket offload (common/drivers/nina/port/zephyr/nina_socket.c
#   on nina_sock.c, and nina_dns.c) with its blocking waits, as the Embassy
#   build's differential tests build it (embassy/tools/nina-ref/c, as it
#   is: harness.c with the shared core, harness_sock.c, harness_socket.c,
#   harness_dns.c, harness_inet.c), and this build's protothreads
#   (lib/sock on lib/nina, compiled as the firmware compiles them) on the
#   platform's executors, level timers and wakers and the queued lock, on
#   the same simulated module (tests/sock/sim.c: tests/nina's with another
#   task's calls; tests/sock/sockmod.c: embassy/tools/nina-ref's sockmod.rs,
#   lwIP's sockets) with the same scenarios (tests/sock/scenarios.c: its
#   tests/sock.rs, and the Wi-Fi's loss): every SPI byte, line operation,
#   clock read, sleep and wait with its time, and each call's result and
#   output, the other task's calls' too, must be the same.  The Contiki-NG
#   side runs the calls in turn on the upper and middle executors and in a
#   process; another task's call on the next level.
# - sock_contiki also checks, outside the differential: calls from three
#   levels at once, and a close from a level above a waiting receive.
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing.  The
# tests are built in a temporary directory.  About ten seconds.
#
#   contiki/tests/sock/run.sh        run them
#   contiki/tests/sock/run.sh -v     also show the tests' output
#
# With SIM_FULL=1 in the environment the transcripts hold every line (a
# difference is then shown); without it, each scenario's count and hash.
set -euo pipefail
cd "$(dirname "$0")/../.."

verbose=0
case "${1:-}" in
  "") ;;
  -v) verbose=1 ;;
  -h|--help) sed -n '3,32p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cmake -P contiki-ng.cmake >/dev/null
os=contiki-ng/os
[[ -f $os/sys/process.c ]] || { printf 'run.sh: %s is missing\n' "$os" >&2; exit 1; }

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

# As host_tests.sh builds the platform's tests.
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
        case $src in
          lib/sock/*) cc "${flags[@]}" "${opts[@]}" "${strict[@]}" \
                         -include tests/sock/eopnotsupp.h -c "$src" -o "$obj" ;;
          *) cc "${flags[@]}" "${opts[@]}" "${strict[@]}" -c "$src" -o "$obj" ;;
        esac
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

# The reference: embassy/tools/nina-ref/c as its build.rs compiles it (the
# fakes of Zephyr, the host's socket headers, libc_net's inet.c).
nina=../common/drivers/nina
embc=../embassy/tools/nina-ref/c
libc_net=../common/compat/libc_net
opts=(-I"$embc" -I"$embc"/zephyr -I$nina -I$nina/include -I$nina/internal -I$nina/port
      -I$libc_net -Itests/sock)
build sock_ref "$embc"/harness.c "$embc"/harness_sock.c "$embc"/harness_socket.c \
    "$embc"/harness_dns.c "$embc"/harness_inet.c tests/sock/ref.c tests/sock/sim.c \
    tests/sock/sockmod.c tests/sock/scenarios.c tests/pico_fake/fake_pico.c

# This build's layer as the firmware compiles it (lib/sock/sock.cmake's and
# lib/nina/nina.cmake's directories, libc_net's headers and inet.c).
opts=(-Ilib/sock/include -Ilib/nina -Ilib/nina/include -Ilib/fair-mutex -I$nina/include
      -I$nina/internal -I$nina/port -I$libc_net/include -Ilib/compat -Itests/sock)
build sock_contiki lib/sock/nina_socket_pt.c lib/sock/nina_dns_pt.c lib/nina/nina_proto_pt.c \
    lib/nina/nina_wait_pt.c lib/nina/nina_wifi_pt.c lib/nina/nina_cmd.c $libc_net/inet.c \
    tests/sock/contiki.c tests/sock/sim.c tests/sock/sockmod.c tests/sock/scenarios.c \
    platform/executor.c platform/wtimer.c lib/fair-mutex/fair_mutex.c "$os"/sys/process.c \
    tests/pico_fake/fake_pico.c

run_transcript sock_ref
run_transcript sock_contiki
if ! cmp -s "$out/sock_ref/transcript" "$out/sock_contiki/transcript"; then
    printf 'FAIL: the socket transcripts differ (reference, Contiki-NG):\n' >&2
    diff "$out/sock_ref/transcript" "$out/sock_contiki/transcript" | head -n 40 >&2
    exit 1
fi
printf 'ok  sock: the same transcript (%s scenarios)\n' \
    "$(grep -c '^scenario ' "$out/sock_ref/transcript")"

printf '%d tests passed\n' "$total"
