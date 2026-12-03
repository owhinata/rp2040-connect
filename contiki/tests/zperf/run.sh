#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The host tests of "zperf" (contiki/lib/zperf), with the host's cc, as
# contiki/tests/host_tests.cmake builds the others (its test "zperf" runs
# this script):
#
# - zperf_ref, zperf_contiki: the iperf3's differential test.  The other
#   builds' iperf3 (common/compat/zperf_iperf3.c, as it is) as the Embassy
#   build's tests run it (embassy/tools/zperf-ref/c/iperf3_harness.c: its
#   server's thread and a stop's thread as pthreads), and this build's
#   (lib/zperf/zperf_iperf3_pt.c, compiled as the firmware compiles it,
#   with the same file's JSON) in Contiki-NG's processes on the platform's
#   wakers and timers (tests/zperf/contiki.c), each on the same simulated
#   network (embassy/tools/zperf-ref/c/world.c) with the same scenarios
#   (tests/zperf/scenarios.c, those of embassy/tools/zperf-ref/tests:
#   uploads to servers that follow the protocol, refuse, end early, answer
#   late, in pieces or wrongly, sockets that fail or take little, 300
#   random ones; the server's scripts of whole tests, rejected parameters,
#   wrong cookies, a second client, idle tests, stops, failed sockets, the
#   limit of the reads at a test's end on a socket that gives one byte at
#   a time, 150 random ones): every socket call with its time and bytes, the yields,
#   the reports, the results and errors must be the same; the transcripts
#   hold every upload, script and command.
# - zperf_contiki also checks, outside the differential: other processes
#   run between the blocks of a test (it yields after each), a second test
#   is refused meanwhile, the command end to end, a cancel (the session's
#   terminal gone) of a test and of a stop's wait, the log line of a failed
#   listening socket, a second start and stop before the first stop's
#   process runs (both stops answered).
# - zperf_ref, zperf_contiki_shell: the command's differential test.
#   common/shell/zperf/zperf_shell.c on the reference's fake shell
#   (embassy/tools/zperf-ref/c/shell_harness.c) and lib/zperf/shell's copy
#   with its protothreads on the tests' session (tests/zperf/session.c),
#   each on a fake iperf3, both with the board's strtoul() and strtol():
#   for the words of the Embassy build's tests (fixed ones, 20000 random
#   uploads, 10000 random downloads, 5000 reports), the same output,
#   parameters and return values, and the same tree with the same help
#   texts.  zperf_contiki_shell also checks the commands without a session
#   and a cancelled test.
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing.  The
# tests are built in a temporary directory.  About ten seconds.
#
#   contiki/tests/zperf/run.sh        run them
#   contiki/tests/zperf/run.sh -v     also show the tests' output
#   contiki/tests/zperf/run.sh -k DIR keep the transcripts in DIR
set -euo pipefail
cd "$(dirname "$0")/../.."

verbose=0
keep=
while (( $# )); do
  case $1 in
    -v) verbose=1 ;;
    -k) keep=$(realpath -m "${2:?-k needs a directory}"); shift ;;
    -h|--help) sed -n '3,46p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

cmake -P contiki-ng.cmake >/dev/null
os=contiki-ng/os
[[ -f $os/sys/process.c ]] || { printf 'run.sh: %s is missing\n' "$os" >&2; exit 1; }

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

common=../common
compat=$common/compat
nina=$common/drivers/nina
zref=../embassy/tools/zperf-ref
prelude=$compat/port/generic/common_prelude.h

# As host_tests.cmake builds the platform's tests.
defs=(-DCONTIKI=1 -DCONTIKI_TARGET_RP2040=1 '-DCONTIKI_TARGET_STRING="rp2040"'
      '-DPROJECT_CONF_PATH="project-conf.h"' -DNETSTACK_CONF_WITH_NULLNET=1
      -DMAC_CONF_WITH_NULLMAC=1 -DROUTING_CONF_NULLROUTING=1)
strict=(-Wall -Wextra -Werror)

flags=()
opts=()
ldopts=()
build() {
    local name=$1 src obj extra objs=()
    shift
    mkdir -p "$out/$name"
    for src in "$@"; do
        obj="$out/$name/$(basename "$(dirname "$src")")_$(basename "$src" .c).o"
        extra=("${strict[@]}")
        case $name:$src in
            # As embassy/tools/zperf-ref/build.rs builds them.
            zperf_ref:*/libc_net/inet.c)
                extra=(-Dinet_pton=compat_inet_pton -Dinet_ntop=compat_inet_ntop
                       "-I$compat/libc_net/include") ;;
            # As lib/zperf/zperf.cmake builds them; the command's
            # differential test with the board's strtoul() and strtol().
            zperf_contiki_shell:lib/zperf/*)
                extra+=(-include "$prelude" -include tests/zperf/board_strtol.h) ;;
            zperf_contiki*:lib/zperf/*|zperf_contiki*:*/compat/zperf_iperf3.c)
                extra+=(-include "$prelude") ;;
        esac
        cc "${flags[@]}" "${opts[@]}" "${extra[@]}" -c "$src" -o "$obj"
        objs+=("$obj")
    done
    cc "${objs[@]}" "${ldopts[@]}" -o "$out/$name/test"
}

total=0
run_test() {
    local name=$1 log="$out/$1/log"
    shift
    timeout 600 "$out/$name/test" "$@" >"$log" 2>&1 || { cat "$log"; exit 1; }
    (( verbose )) && cat "$log"
    total=$(( total + $(grep -c '^ok ' "$log") ))
    printf 'ok  %s (%s)\n' "$name" "$(tail -n 1 "$log")"
}

# The reference: the Embassy build's harnesses of the C, with their fake
# headers, as its build.rs compiles them.
flags=(-std=gnu17 -funsigned-char -pthread -O1 -g -include "$zref/c/newlib_errno.h")
opts=("-I$zref/c/include" "-I$zref/c" "-I$compat" "-I$compat/internal" "-I$compat/include"
      "-I$common/shell/zperf" -Itests -Itests/zperf)
ldopts=(-pthread)
build zperf_ref "$zref/c/world.c" "$zref/c/iperf3_harness.c" "$zref/c/shell_harness.c" \
    $compat/libc_net/inet.c tests/zperf/ref.c tests/zperf/scenarios.c

# This build's iperf3 and command as the firmware compiles them
# (lib/zperf/zperf.cmake's, lib/sock/sock.cmake's and lib/shell's
# directories, the layer's network part before the layer's own), with
# unsigned char as on the board, on the platform and the layer's single
# thread (lib/compat); the reference's errno numbers.  The link leaves out
# what nothing calls, as the firmware's (common/compat/zperf_iperf3.c's own
# client and server).
flags=(-std=gnu11 -O2 -g -funsigned-char -ffunction-sections -fdata-sections
       -include tests/zperf/board_errno.h)
opts=("${defs[@]}" -Itests/pico_fake -Itests -Itests/zperf "-I$zref/c" -Iplatform
      -Iapp/usb-console -Iapp/usb-console/src -I"$os" -Icontiki-ng -Ilib/zperf/include
      -Ilib/shell/include -Ilib/sock/include -Ilib/nina -Ilib/nina/include -Ilib/fair-mutex
      "-I$nina/include" "-I$nina/internal" "-I$nina/port" "-I$compat/net_offload/include"
      "-I$compat/libc_net/include" -Ilib/compat "-I$compat/port/generic" "-I$compat/include"
      "-I$compat/port" "-I$compat/internal" -DZ_SHELL_CMD_ROOT_GLOBAL)
ldopts=(-Wl,--gc-sections -Wl,--wrap=waker_wake)
build zperf_contiki lib/zperf/zperf_iperf3_pt.c lib/zperf/shell/zperf_shell.c \
    $compat/zperf_iperf3.c $compat/libc_net/inet.c lib/compat/zephyr_kernel_os.c \
    $compat/kernel_generic/zephyr_kernel.c platform/executor.c platform/wtimer.c \
    lib/fair-mutex/fair_mutex.c "$os"/sys/process.c tests/pico_fake/fake_pico.c \
    "$zref/c/world.c" tests/zperf/contiki.c tests/zperf/scenarios.c tests/zperf/session.c

ldopts=(-Wl,--gc-sections)
build zperf_contiki_shell lib/zperf/shell/zperf_shell.c $compat/zperf_iperf3.c \
    $compat/libc_net/inet.c "$zref/c/world.c" tests/zperf/contiki_shell.c \
    tests/zperf/scenarios.c tests/zperf/session.c tests/zperf/board_strtol.c

run_test zperf_ref "$out/zperf_ref/iperf3" "$out/zperf_ref/shell"
run_test zperf_contiki "$out/zperf_contiki/iperf3"
run_test zperf_contiki_shell "$out/zperf_contiki_shell/shell"
if [[ -n $keep ]]; then
    mkdir -p "$keep"
    cp "$out/zperf_ref/iperf3" "$keep/ref_iperf3.txt"
    cp "$out/zperf_ref/shell" "$keep/ref_shell.txt"
    cp "$out/zperf_contiki/iperf3" "$keep/contiki_iperf3.txt"
    cp "$out/zperf_contiki_shell/shell" "$keep/contiki_shell.txt"
fi
# The uploads' results, the server's scripts and the commands, each with
# its output: the transcripts hold all of them.
source tests/check_scenarios.sh
for f in "$out/zperf_ref/iperf3" "$out/zperf_contiki/iperf3"; do
    check_count "$f" '^upload ' 350
    check_count "$f" '^server ' 195
done
for f in "$out/zperf_ref/shell" "$out/zperf_contiki_shell/shell"; do
    check_count "$f" '^shell' 35124
    check_count "$f" '^out ' 35124
done
for part in iperf3 shell; do
    ref="$out/zperf_ref/$part"
    if [[ $part == iperf3 ]]; then ours="$out/zperf_contiki/$part"; else ours="$out/zperf_contiki_shell/$part"; fi
    if ! cmp -s "$ref" "$ours"; then
        printf 'FAIL: the %s transcripts differ (reference, Contiki-NG):\n' "$part" >&2
        diff "$ref" "$ours" | head -n 40 >&2
        exit 1
    fi
done
printf 'ok  zperf: the same iperf3 transcript (%s uploads, %s scripts, %s lines)\n' \
    "$(grep -c '^upload ' "$out/zperf_ref/iperf3")" "$(grep -c '^server ' "$out/zperf_ref/iperf3")" \
    "$(wc -l <"$out/zperf_ref/iperf3")"
printf 'ok  zperf: the same command transcript (%s commands, %s lines)\n' \
    "$(grep -c '^shell' "$out/zperf_ref/shell")" "$(wc -l <"$out/zperf_ref/shell")"

total=$(( total + 2 ))
printf '%d tests passed\n' "$total"
