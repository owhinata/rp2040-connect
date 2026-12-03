#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The time synchronization's host tests (contiki/lib/time-sync), with the
# host's cc, as contiki/tests/host_tests.cmake builds the others (its test
# "time_sync" runs this script):
#
# - ts_ref, ts_contiki: the differential test.  The other builds'
#   time_sync.c (common/services/time_sync) with its blocking thread, on the
#   Embassy build's fake headers of its differential test (embassy/tools/
#   time-sync-ref/c/include, as they are), run in virtual time (ref.c), and
#   this build's task (lib/time-sync, compiled as the firmware compiles it)
#   on the platform's executors and level timers (contiki.c), both on the
#   same model of the network and the NTP server (model.c: replies in time,
#   lost, late, malformed, from other senders, duplicated, refused; sends
#   and sockets that fail; the server's clock fast, slow, stepped and in
#   the era of 2036; the gateway missing or changing; the Wi-Fi connected,
#   lost and back, also within an exchange and while a reply is on its way;
#   hundreds of queries in a row;
#   the clock's wraps of 2^32 us and 2^32 ms within a lost request's wait)
#   with the same scenarios: every socket call with its time and bytes,
#   the network's events, and at each call and every 1.3 s the whole state
#   that time_sync.h gives (status, conversions, the realtime clock), must
#   be the same.  Each scenario ends with its task still waiting (with a
#   time limit unless the Wi-Fi is lost) after at least the scenario's
#   count of requests; the transcripts hold every scenario, each to its
#   end.  ts_ref_name, ts_contiki_name: the same with a server name
#   (CONFIG_NINA_NTP_SERVER) and the resolver.
# - ts_contiki also checks, outside the differential: readers on the
#   upper executor while the task updates, and a short send (the server
#   gets the part sent).
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing.  The
# tests are built in a temporary directory.  A few seconds.
#
#   contiki/tests/time_sync/run.sh        run them
#   contiki/tests/time_sync/run.sh -v     also show the tests' output
set -euo pipefail
cd "$(dirname "$0")/../.."

verbose=0
case "${1:-}" in
  "") ;;
  -v) verbose=1 ;;
  -h|--help) sed -n '3,35p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cmake -P contiki-ng.cmake >/dev/null
os=contiki-ng/os
[[ -f $os/sys/process.c ]] || { printf 'run.sh: %s is missing\n' "$os" >&2; exit 1; }

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

common=../common
compat=$common/compat
ts=$common/services/time_sync
nina=$common/drivers/nina
libc_net=$compat/libc_net
prelude=$compat/port/generic/common_prelude.h
embc=../embassy/tools/time-sync-ref/c

# As host_tests.cmake builds the platform's tests; tests/time_sync first (its
# rp2040_timer_us.h).
defs=(-DCONTIKI=1 -DCONTIKI_TARGET_RP2040=1 '-DCONTIKI_TARGET_STRING="rp2040"'
      '-DPROJECT_CONF_PATH="project-conf.h"' -DNETSTACK_CONF_WITH_NULLNET=1
      -DMAC_CONF_WITH_NULLMAC=1 -DROUTING_CONF_NULLROUTING=1)
inc=(-Itests/time_sync -Itests/pico_fake -Itests -Iplatform -Iapp/usb-console
     -Iapp/usb-console/src -I"$os" -Icontiki-ng)
flags=(-std=gnu11 -O2 -g "${defs[@]}" "${inc[@]}")
strict=(-Wall -Wextra -Werror)

opts=()
name_prelude=()
build() {
    local name=$1 src obj extra objs=()
    shift
    mkdir -p "$out/$name"
    for src in "$@"; do
        obj="$out/$name/$(basename "$(dirname "$src")")_$(basename "$src" .c).o"
        extra=()
        case $src in
            # As lib/time-sync/time_sync.cmake builds them.
            lib/time-sync/time_sync.c) extra=(-include "$prelude" "${name_prelude[@]}"
                                              -Ilib/time-sync -I$ts/internal) ;;
            lib/time-sync/time_sync_net.c) extra=(-include "$prelude" -Ilib/time-sync) ;;
            */internal/time_offset.c) extra=(-include "$prelude") ;;
        esac
        cc "${flags[@]}" "${opts[@]}" "${strict[@]}" "${extra[@]}" -c "$src" -o "$obj"
        objs+=("$obj")
    done
    cc "${objs[@]}" -o "$out/$name/test"
}

total=0
run_transcript() {
    local name=$1 log="$out/$1/log"
    timeout 600 "$out/$name/test" "$out/$name/transcript" >"$log" 2>&1 || { cat "$log"; exit 1; }
    (( verbose )) && cat "$log"
    total=$(( total + $(grep -c '^ok ' "$log") ))
    printf 'ok  %s (%s)\n' "$name" "$(tail -n 1 "$log")"
}

# compare REF MINE N: the same transcript, of N scenarios that each ran to
# their end (model_finish()'s "done").
source tests/check_scenarios.sh
compare() {
    local ref=$1 mine=$2 n=$3
    check_scenarios "$out/$ref/transcript" "$n" '^done$'
    check_scenarios "$out/$mine/transcript" "$n" '^done$'
    if ! cmp -s "$out/$ref/transcript" "$out/$mine/transcript"; then
        printf 'FAIL: the transcripts differ (%s, %s):\n' "$ref" "$mine" >&2
        diff "$out/$ref/transcript" "$out/$mine/transcript" | head -n 40 >&2
        exit 1
    fi
    printf 'ok  %s: the same transcript (%s scenarios, %s lines)\n' "$mine" \
        "$(grep -c '^scenario ' "$out/$ref/transcript")" "$(wc -l <"$out/$ref/transcript")"
}

# The reference: time_sync.c included by ref.c on the Embassy build's fake
# headers, as embassy/tools/time-sync-ref/build.rs compiles it (char
# unsigned, as on the RP2040).
opts=(-I"$embc"/include -I$ts -I$ts/include -I$ts/internal -funsigned-char -D_DEFAULT_SOURCE)
build ts_ref tests/time_sync/ref.c tests/time_sync/model.c $ts/internal/time_offset.c
opts+=(-DREF_NAME_SERVER)
build ts_ref_name tests/time_sync/ref.c tests/time_sync/model.c $ts/internal/time_offset.c

# This build's time synchronization as the firmware compiles it (lib/time-sync/
# time_sync.cmake's directories, lib/sock's header and its directories, the
# layer's headers with common/compat/net_offload first).
opts=(-Ilib/time-sync/include -I$ts/include -Ilib/sock/include -Ilib/nina -Ilib/nina/include
      -Ilib/fair-mutex -I$nina/include -I$nina/internal -I$nina/port -I$libc_net/include
      -I$compat/net_offload/include -Ilib/compat -I$compat/port/pico_sdk -I$compat/port/generic
      -I$compat/include -I$compat/port -I$compat/internal -I$common/chip/rp2040/include)
contiki=(lib/time-sync/time_sync.c lib/time-sync/time_sync_net.c $ts/internal/time_offset.c
         $compat/port/pico_sdk/zephyr_sys_clock.c lib/compat/zephyr_kernel_os.c
         platform/executor.c platform/wtimer.c "$os"/sys/process.c tests/pico_fake/fake_pico.c
         tests/time_sync/model.c tests/time_sync/contiki.c)
build ts_contiki "${contiki[@]}"
name_prelude=(-include tests/time_sync/name_prelude.h)
opts+=(-DCONTIKI_NAME_SERVER)
build ts_contiki_name "${contiki[@]}"

run_transcript ts_ref
run_transcript ts_contiki
compare ts_ref ts_contiki 15
run_transcript ts_ref_name
run_transcript ts_contiki_name
compare ts_ref_name ts_contiki_name 2

printf '%d tests passed\n' "$total"
