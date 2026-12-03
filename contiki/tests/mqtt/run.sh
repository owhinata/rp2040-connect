#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# The MQTT transport's host tests (contiki/lib/mqtt), with the host's cc, as
# contiki/tests/host_tests.cmake builds the others (its test "mqtt" runs
# this script):
#
# - mqtt_ref, mqtt_contiki: the differential test.  The other builds'
#   transport (common/services/imu/imu_raw_mqtt.c with the client
#   internal/mqtt_min.c and its socket layer internal/mqtt_min_sock.c, the
#   queue and the JSON, as they are) on a kernel of the Zephyr API made of
#   coroutines in simulated time (tests/mqtt/ref.c), and this build's
#   (lib/mqtt: the sender's task and the client's protothreads, with the
#   same shared files, compiled as the firmware compiles them) on the
#   platform's executors, level timers and wakers, on the same simulated
#   network (tests/mqtt/net.c: the link and its gateway, the sockets, a
#   broker that decodes the packets) with the same scenarios
#   (tests/mqtt/scenarios.c: batches, the status every second, congestion,
#   the broker's close, CONNACK refused, in two reads or missing, TCP
#   refused, Wi-Fi lost and back, no network at the start, a fixed server,
#   the start's checks, a stop while the module takes nothing, sends taken
#   in pieces, starts and stops in a row, also before the CONNACK): every
#   socket call with its arguments and times, the bytes the broker
#   decodes, the log lines, the driver's results and the counters must be
#   the same.  The transport opens a socket only with none open, and each
#   scenario ends with none open; the transcripts hold every scenario, each
#   to its end.
# - mqtt_contiki also checks, outside the differential: a batch put by the
#   upper executor's task while the sender takes one, and a PUBLISH taken
#   in more pieces than one API call has records for (-ENOBUFS).
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing.  The
# tests are built in a temporary directory.  A few seconds.
#
#   contiki/tests/mqtt/run.sh        run them
#   contiki/tests/mqtt/run.sh -v     also show the tests' output
#   contiki/tests/mqtt/run.sh -k DIR keep the transcripts in DIR
set -euo pipefail
cd "$(dirname "$0")/../.."

verbose=0
keep=
while (( $# )); do
  case $1 in
    -v) verbose=1 ;;
    -k) keep=$(realpath -m "${2:?-k needs a directory}"); shift ;;
    -h|--help) sed -n '3,36p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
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
imu=$common/services/imu
nina=$common/drivers/nina
prelude=$compat/port/generic/common_prelude.h

# As host_tests.cmake builds the platform's tests.
defs=(-DCONTIKI=1 -DCONTIKI_TARGET_RP2040=1 '-DCONTIKI_TARGET_STRING="rp2040"'
      '-DPROJECT_CONF_PATH="project-conf.h"' -DNETSTACK_CONF_WITH_NULLNET=1
      -DMAC_CONF_WITH_NULLMAC=1 -DROUTING_CONF_NULLROUTING=1)
flags=(-std=gnu11 -O2 -g)
strict=(-Wall -Wextra -Werror)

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
            # As common/services/imu/port/pico_sdk/imu.cmake and
            # lib/mqtt/mqtt.cmake build them.
            */internal/mqtt_min.c) extra=(-include "$prelude" -Wno-sign-compare) ;;
            $imu/*|lib/mqtt/*) extra=(-include "$prelude") ;;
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

# The reference: the shared transport on the fakes of the layer's types
# (common/tests/zephyr_fakes; the log's OS part of common/compat/port/generic)
# and ref.c's kernel, with the layer's network
# headers (net_offload, before the layer's own) and the POSIX names
# (libc_net), as the other builds on the Pico SDK compile it.
opts=(-Itests/mqtt -Itests "-I$common/tests/zephyr_fakes" "-I$compat/net_offload/include"
      "-I$compat/libc_net/include" "-I$compat/include" "-I$compat/port" "-I$imu/include"
      "-I$imu/internal" "-I$compat/port/generic")
ldopts=()
build mqtt_ref $imu/imu_raw_mqtt.c $imu/imu_raw_status.c $imu/internal/mqtt_min.c \
    $imu/internal/mqtt_min_sock.c $imu/internal/imu_raw_queue.c $compat/libc_net/inet.c \
    tests/mqtt/ref.c tests/mqtt/net.c tests/mqtt/drive.c tests/mqtt/scenarios.c

# This build's transport as the firmware compiles it (lib/mqtt/mqtt.cmake's,
# lib/sock/sock.cmake's and lib/wifi/wifi.cmake's directories), on the
# platform and the layer's single thread (lib/compat).
opts=("${defs[@]}" -Itests/pico_fake -Itests -Iplatform -Iapp/usb-console
      -Iapp/usb-console/src -I"$os" -Icontiki-ng -Itests/mqtt -Ilib/mqtt/include
      -Ilib/sock/include -Ilib/nina -Ilib/nina/include -Ilib/fair-mutex "-I$nina/include"
      "-I$nina/internal" "-I$nina/port" "-I$compat/net_offload/include" "-I$compat/libc_net/include"
      -Ilib/compat "-I$compat/port/generic" "-I$compat/include" "-I$compat/port" "-I$compat/internal"
      "-I$imu/include" "-I$imu/internal")
ldopts=("-Wl,--wrap=imu_raw_queue_take")
build mqtt_contiki lib/mqtt/imu_raw_mqtt.c lib/mqtt/mqtt_min_contiki.c $imu/imu_raw_status.c \
    $imu/internal/mqtt_min.c $imu/internal/imu_raw_queue.c $compat/libc_net/inet.c \
    lib/compat/zephyr_kernel_os.c $compat/kernel_generic/zephyr_kernel.c \
    $compat/kernel_generic/zephyr_mutex.c platform/executor.c platform/wtimer.c \
    "$os"/sys/process.c tests/pico_fake/fake_pico.c tests/mqtt/contiki.c tests/mqtt/net.c \
    tests/mqtt/drive.c tests/mqtt/scenarios.c

run_transcript mqtt_ref
run_transcript mqtt_contiki
# Each scenario ends with "end" (net_finish(): no socket left open).
source tests/check_scenarios.sh
check_scenarios "$out/mqtt_ref/transcript" 18 '^ *[0-9]+ end$'
check_scenarios "$out/mqtt_contiki/transcript" 18 '^ *[0-9]+ end$'
if [[ -n $keep ]]; then
    mkdir -p "$keep"
    cp "$out/mqtt_ref/transcript" "$keep/ref.txt"
    cp "$out/mqtt_contiki/transcript" "$keep/contiki.txt"
fi
if ! cmp -s "$out/mqtt_ref/transcript" "$out/mqtt_contiki/transcript"; then
    printf 'FAIL: the MQTT transcripts differ (reference, Contiki-NG):\n' >&2
    diff "$out/mqtt_ref/transcript" "$out/mqtt_contiki/transcript" | head -n 40 >&2
    exit 1
fi
printf 'ok  mqtt: the same transcript (%s scenarios, %s lines)\n' \
    "$(grep -c '^scenario ' "$out/mqtt_ref/transcript")" "$(wc -l <"$out/mqtt_ref/transcript")"

total=$(( total + 1 ))
printf '%d tests passed\n' "$total"
