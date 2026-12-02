#!/usr/bin/env bash
# Build and run the Contiki-NG build's host tests, with the host's cc:
#
# - platform: Contiki-NG's kernel (os/sys: the processes, the event,
#   callback and real-time timers) on the platform (contiki/platform: the
#   clock and its wake-up of the event timers, the idle wait, the real-time
#   timer, the master interrupt switch with Contiki-NG's generic mutexes and
#   atomic operations), on fakes of the Pico SDK's TIMER, alarms, PRIMASK
#   and WFI (contiki/tests/pico_fake; contiki/tests/platform), and the
#   start's check of the NINA passthrough mode's request.
# - executor: the levels above the main loop (contiki/platform: the
#   interrupt executors, the wakers, the level timers, the idle time) and
#   the queued lock (contiki/lib/fair-mutex) with the run times of "ps", on
#   the same kernel, platform
#   and fakes with the NVIC's priorities (contiki/tests/executor).
# - kv: the key-value store as the firmware builds it (contiki/tests/kv).
# - console: the shell (contiki/tests/console): the process "console" and
#   the table of commands (contiki/app/usb-console/src), the sessions and
#   the commands that wait (contiki/lib/shell), the commands of
#   common/shell and the part of the Zephyr compatibility layer that the
#   firmware builds (contiki/lib/compat with common/compat), as the
#   firmware compiles them, on the same kernel and platform, with fakes of
#   the Pico SDK's stdio and of stdio_usb, the restarts recorded
#   (tests/console/kernel_shell_os_impl.h): the same transcript as the
#   other builds' serial session (editing, Tab completion, history, Ctrl-C,
#   the longest line), each command's output ("kv" and "fault" among them,
#   on the fake flash), the banner of the last fault, "sleep" in two
#   sessions and its cancel, the layer's primitives for one thread, and the
#   fatal error exit's part of this build (the running process's name, the
#   stack's bottom), "i2c" and "i2c_dma" on the simulated chip of the I2C
#   tests, the LSM6DSOX's start and "imu" (the acquisition with its
#   counters, an overrun's recovery and I2C reads meanwhile) on that chip,
#   "nina", "wifi" and "ifconfig" on a module that does not answer, the
#   start's log in the FreeRTOS build's order, and the MQTT transport
#   (lib/mqtt) and the time synchronization (lib/time-sync) on the test's
#   sockets (tests/console/fake_sock.c: a broker and an NTP server): "ntp"
#   and "date" before and after the Wi-Fi's events, "imu start" to the
#   broker, "imu stop" and the counters; "sensor" (lib/sensor) on the
#   simulated chip with the FreeRTOS sensor test's inputs and expected
#   text, "sensor stream", "ps", and "nina passthrough" up to the restart;
#   the Telnet shell (lib/telnet) and the iperf3 server's process
#   (lib/zperf) start on the test's sockets, and "help" lists "zperf".
# - wifi: the Wi-Fi (contiki/tests/wifi): lib/wifi and the NINA driver's
#   Wi-Fi operations with the shared files the firmware adds, on a fake
#   module, with the FreeRTOS build's inputs and expected text: the start
#   with a module that does not answer, "wifi" and its refused options,
#   the stored credentials (the settings' name and layout), connect,
#   status, disconnect, scan (with the capability bits), the automatic
#   connection and its intervals, "nina version", "ifconfig".
# - i2c_ref, i2c_contiki: I2C0's differential test (contiki/tests/i2c_dw):
#   the shared core with blocking waits and this build's protothread
#   driver on the same simulated chip and scenarios; the transcripts must
#   be the same.
# - lsm6dso_ref, lsm6dso_contiki: the LSM6DSOX's differential test
#   (contiki/tests/lsm6dso): the same for the sensor's driver, with a
#   failure at each bus transfer of each scenario in turn.
# - nina_ref, nina_contiki, nina_os, nina_board: the NINA-W102's tests
#   (contiki/tests/nina/run.sh, which tells them).
# - sock_ref, sock_contiki: the sockets' differential test
#   (contiki/tests/sock/run.sh).
# - ts_ref, ts_contiki, ts_ref_name, ts_contiki_name: the time
#   synchronization's differential tests (contiki/tests/time_sync/run.sh).
# - mqtt_ref, mqtt_contiki: the MQTT transport's differential test
#   (contiki/tests/mqtt/run.sh).
# - telnet_ref, telnet_contiki, telnet_shell: the Telnet shell's tests
#   (contiki/tests/telnet/run.sh).
# - zperf_ref, zperf_contiki, zperf_contiki_shell: the iperf3's and
#   "zperf"'s differential tests (contiki/tests/zperf/run.sh).
#
# Contiki-NG is fetched into contiki/contiki-ng when it is missing, as the
# firmware's build does (contiki/contiki-ng.cmake, with cmake -P).  The
# tests are built in a temporary directory.  About a minute.
#
#   contiki/script/host_tests.sh        run them
#   contiki/script/host_tests.sh -v     also show the tests' output
set -euo pipefail
cd "$(dirname "$0")/.."

verbose=0
case "${1:-}" in
  "") ;;
  -v) verbose=1 ;;
  -h|--help) sed -n '2,75p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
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
flags=(-std=gnu11 -O2 -g "${defs[@]}" "${inc[@]}")
strict=(-Wall -Wextra -Werror)

# Contiki-NG's files that the tests use, with the firmware's warnings
# (platform/contiki_ng.cmake: rtimer.c without -Wunused-parameter).
kernel=("$os"/sys/process.c "$os"/sys/etimer.c "$os"/sys/ctimer.c "$os"/sys/rtimer.c
        "$os"/sys/timer.c "$os"/sys/stimer.c "$os"/sys/autostart.c "$os"/sys/mutex.c
        "$os"/sys/atomic.c "$os"/lib/list.c)
platform=(platform/platform.c platform/executor.c platform/wtimer.c platform/clock.c
          platform/rtimer-arch.c platform/int-master.c platform/watchdog.c
          ../common/compat/port/pico_sdk/idle.c tests/pico_fake/fake_pico.c)

# build NAME SOURCE... : one test program from the sources, with the
# options of the array opts (the compiler's) and ldopts (the linker's).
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
            # As common/compat/port/pico_sdk/kv.cmake builds the copies of
            # Zephyr's settings and NVS, and the store and its command.
            */subsys/kvss/nvs/nvs.c) extra=(-include "$prelude" "${kvconfig[@]}" -Wno-format
                                            -Wno-sign-compare -Wno-unused-parameter) ;;
            */subsys/settings/*|*/subsys/crc/*) extra=(-include "$prelude" "${kvconfig[@]}") ;;
            */compat/zephyr_flash_kv.c|*/services/kv/*|*/shell/kv/kv_shell.c|*/lib/utils/hex.c)
                extra=(-include "$prelude") ;;
            # With the prelude of the shared sources, as
            # lib/compat/compat.cmake and lib/shell/shell.cmake build them.
            */log/log_ram.c|*/log/log_ring.c|*/zshell.c|*/subcmd.c|*/fnmatch.c|*/getopt*.c|\
            */dmesg_shell.c|*/i2c_dma_shell.c) extra=(-include "$prelude") ;;
            */app/app_main.c) extra=(-include "$prelude" -include stddef.h) ;;
            # As lib/i2c-dw/i2c_dw.cmake builds the core, with the register
            # accessors to the simulation (tests/i2c_dw).  The core's MIN() of
            # an int and a uint32_t is the Pico SDK's on the board, from a
            # system header (no -Wsign-compare there); here common/compat's.
            */i2c_dw/contiki_core.c) extra=(-include "$prelude" -include i2c_dw_registers_hooked.h
                                            -Wno-unused-function -Wno-sign-compare) ;;
            # The reference (tests/i2c_dw/ref.c): the same MIN().
            */drivers/i2c_dw/i2c_dw.c) extra=(-Wno-sign-compare) ;;
            # ST's register driver, as the firmware builds it.
            */lsm6dso_STdC/lsm6dso_reg.c) extra=(-w) ;;
            # As lib/mqtt/mqtt.cmake builds the MQTT client.
            */services/imu/internal/mqtt_min.c) extra=(-include "$prelude" -Wno-sign-compare) ;;
            # With the prelude of the shared sources, as lib/lsm6dso/lsm6dso.cmake,
            # lib/imu/imu.cmake and lib/mqtt/mqtt.cmake build them.
            */drivers/lsm6dso/*|lib/lsm6dso/lsm6dso_board.c|lib/lsm6dso/lsm6dso_*pt.c|\
            */services/imu/*|*/libc_net/inet.c|lib/imu/*|lib/mqtt/*)
                extra=(-include "$prelude") ;;
            # As lib/time-sync/time_sync.cmake builds the time synchronization,
            # and common/shell/ntp/port/pico_sdk/ntp_shell.cmake "ntp".
            lib/time-sync/time_sync.c) extra=(-include "$prelude" -Ilib/time-sync
                                              -I$common/services/time_sync/internal) ;;
            lib/time-sync/time_sync_net.c) extra=(-include "$prelude" -Ilib/time-sync) ;;
            */time_sync/internal/time_offset.c|*/shell/ntp/ntp_shell.c) extra=(-include "$prelude") ;;
            # As lib/wifi/wifi.cmake builds Wi-Fi and the shared files it adds.
            lib/wifi/*|*/compat/zephyr_wifi_utils.c) extra=(-include "$prelude") ;;
            */compat/wifi_credentials.c) extra=(-include "$prelude" -Wno-type-limits) ;;
            */compat/wifi_credentials_backend_settings.c)
                extra=(-include "$prelude" -Wno-sign-compare) ;;
            */shell/wifi/wifi_credentials_shell.c)
                extra=(-include "$prelude" -Wno-format -Wno-unused-parameter) ;;
            # As lib/sensor/sensor.cmake builds the sensor API and "sensor",
            # and lib/nina/nina.cmake the passthrough mode's core.
            */compat/zephyr_device.c|*/compat/zephyr_sensor_clock.c|*/lsm6dso_decoder.c|\
            lib/sensor/lsm6dso_sensor_contiki.c|*/nina_passthrough.c)
                extra=(-include "$prelude") ;;
            */sensor_shell_stream.c) extra=(-include "$prelude" -Ilib/sensor/shell) ;;
            */compat/sensor_default_rtio.c|lib/sensor/sensor_read_contiki.c|\
            lib/sensor/shell/sensor_shell.c)
                extra=(-include "$prelude" -Ilib/sensor/shell -Wno-sign-compare
                       -Wno-unused-parameter) ;;
            # As lib/zperf/zperf.cmake builds "zperf" and its iperf3.
            lib/zperf/*|*/compat/zperf_iperf3.c) extra=(-include "$prelude") ;;
            # glibc's mallinfo() is deprecated; newlib's, on the board, is not.
            */contiki_kernel_shell.c|*/kernel_shell_pico_sdk.c) extra=(-Wno-deprecated-declarations) ;;
        esac
        cc "${flags[@]}" "${opts[@]}" "${strict[@]}" "${extra[@]}" -c "$src" -o "$obj"
        objs+=("$obj")
    done
    cc "${objs[@]}" "${ldopts[@]}" -o "$out/$name/test"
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
common=../common
compat=$common/compat
prelude=$compat/port/generic/common_prelude.h

# The RAM log's start, fault_boot() and the stack check are the test's
# (tests/platform/main.c); their headers from common/compat and lib/compat.
# The NINA passthrough mode's request and check are the shared core's
# (common/drivers/nina/nina_passthrough.c) on the test's watchdog words;
# the linker drops the relay's parts, which the test does not call.
opts=(-I../common/compat/include -I../common/compat/port/generic -I../common/compat/port
      -I../common/compat/internal -Ilib/compat -Ilib/fair-mutex -I../common/drivers/nina/include
      -I../common/drivers/nina/port -ffunction-sections -fdata-sections)
ldopts=(-Wl,--gc-sections)
build platform "${kernel[@]}" "${platform[@]}" ../common/drivers/nina/nina_passthrough.c \
    tests/platform/main.c
run platform

# The levels above the main loop (tests/executor/main.c): the executors,
# wakers and timers of the platform and the queued lock, on the same
# kernel, platform and fakes, with the same headers.
opts=(-I../common/compat/include -I../common/compat/port/generic -I../common/compat/port
      -I../common/compat/internal -Ilib/compat -Ilib/fair-mutex -I../common/drivers/nina/include)
ldopts=()
build executor "${kernel[@]}" "${platform[@]}" lib/fair-mutex/fair_mutex.c \
    tests/executor/main.c
run executor

# The key-value store: the files and options of
# common/compat/port/pico_sdk/kv.cmake and
# common/services/kv/port/pico_sdk/kv_store.cmake, which the firmware calls
# (contiki/lib/compat/compat.cmake: contiki_common()), on lib/compat's
# primitives and the fake flash; the area's bounds are the board's linker
# symbols.
kvconfig=(-include $compat/include/zephyr_kv_config.h -Wno-undef)
kvinc=(-Ilib/compat -I$compat/port/pico_sdk -I$compat/port/generic -I$compat/include
       -I$compat/port -I$compat/internal -I$common/chip/rp2040/include -I$common/chip/rp2040/port
       -I$compat/subsys/settings/include -I$compat/subsys/settings/src
       -I$common/services/kv/include -DPICO_FLASH_ASSUME_CORE1_SAFE=1)
kvld=(-no-pie -Wl,--defsym=__kv_start=0x10ffe000 -Wl,--defsym=__kv_end=0x11000000
      -Wl,--defsym=__flash_binary_end=0x10030000)
kvsrc=($common/chip/rp2040/rp2040_flash_kv.c $common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c
       $compat/zephyr_flash_kv.c $compat/subsys/settings/src/settings.c
       $compat/subsys/settings/src/settings_store.c $compat/subsys/settings/src/settings_init.c
       $compat/subsys/settings/src/settings_nvs.c $compat/subsys/crc/crc8_sw.c
       $compat/subsys/kvss/nvs/nvs.c $common/services/kv/kv_store.c
       $common/services/kv/port/generic/kv_store_wipe.c tests/pico_fake/fake_flash.c)
opts=("${kvinc[@]}")
ldopts=("${kvld[@]}")
build kv tests/pico_fake/fake_pico.c lib/compat/zephyr_kernel_os.c \
    $compat/kernel_generic/zephyr_kernel.c $compat/kernel_generic/zephyr_mutex.c "${kvsrc[@]}" \
    tests/kv/main.c
run kv

# The I2C core's register accessors in the host tests go to the simulated
# chip (tests/i2c_dw/sim.c): its register header with the two accesses
# replaced, as the Embassy build's embassy/tools/i2c-dw-ref/build.rs makes
# it.
dw=$common/drivers/i2c_dw
embc=../embassy/tools/i2c-dw-ref/c
mkdir -p "$out/hooked"
python3 - "$dw/internal/i2c_dw_registers.h" "$out/hooked/i2c_dw_registers_hooked.h" <<'PY'
import sys
text = open(sys.argv[1]).read()
read = "return *(volatile uint32_t *)addr;"
write = "*(volatile uint32_t *)addr = data;"
assert text.count(read) == 1 and text.count(write) == 1, sys.argv[1]
text = text.replace(read, "return harness_read32(addr);").replace(
    write, "harness_write32(data, addr);").replace(
    "#include <stdint.h>\n", "#include <stdint.h>\n\nuint32_t harness_read32(uintptr_t addr);\n"
    "void harness_write32(uint32_t data, uintptr_t addr);\n", 1)
open(sys.argv[2], "w").write(text)
PY

# The shell: the include directories and definitions of
# lib/compat/compat.cmake and lib/shell/shell.cmake (the board's
# per-source directories of kernel_shell.c and kernel_shell_pico_sdk.c for
# all: the test's kernel_shell_os_impl.h first), the TIMER's read of the
# fakes (tests/pico_fake/rp2040_timer_us.h) before common/chip's.  The
# output functions are wrapped as on the board: pico_stdio's
# (tests/pico_fake/fake_stdio.c) and newlib's stream functions
# (common/compat/port/pico_sdk/stdio_wrap.c).  The stack check's stack and
# malloc()'s bound are the test's (tests/console/main.c), and so is the
# fatal error exit's common part (fault.c, whose HardFault handler is the
# board's assembly), which the test stands in for; the key-value store is
# the kv test's, on the fake flash.  I2C0 is the firmware's
# (lib/i2c-dw, with "i2c" and "i2c_dma") on the simulated chip of the I2C
# tests (tests/i2c_dw), whose progress runs in the fakes' WFI, and so is
# the LSM6DSOX's start (lib/lsm6dso, with ST's register driver) and its
# acquisition (lib/imu: the task, "imu", with the shared parts of the IMU
# service); INT1's GPIO is the test's.  The NINA's
# driver (lib/nina, with "nina") and Wi-Fi (lib/wifi with the shared files
# of lib/wifi/wifi.cmake: "wifi", "wifi cred", "ifconfig", the stored
# credentials, the automatic connection) are the firmware's, on a board
# whose module never answers (tests/console/fake_nina.c).  The MQTT
# transport (lib/mqtt) and the time synchronization (lib/time-sync, with
# "ntp") are the firmware's, on the test's sockets
# (tests/console/fake_sock.c) in place of lib/sock, which tests/sock
# compares with the other builds'.
lsm=$common/drivers/lsm6dso
cmake -P $lsm/lsm6dso_STdC.cmake >/dev/null
st=$lsm/lsm6dso_STdC
imu=$common/services/imu
nina=$common/drivers/nina
wifiopts=(-I$compat/net_offload/include -Ilib/nina -Ilib/nina/include -I$nina/include
          -I$nina/internal -I$nina/port -Ilib/wifi/include
          -I$common/services/wifi_profile/include -DCONFIG_WIFI_CREDENTIALS=1
          -DCONFIG_WIFI_PROFILE=1)
wifisrc=(lib/nina/nina_proto_pt.c lib/nina/nina_wait_pt.c lib/nina/nina_wifi_pt.c
         lib/nina/nina_os_contiki.c lib/nina/shell/nina_shell.c lib/wifi/net_mgmt.c
         lib/wifi/nina_net.c lib/wifi/wifi_mgmt.c lib/wifi/wifi_profile.c
         lib/wifi/shell/wifi_shell.c $compat/net_offload/zephyr_net_if.c
         $compat/zephyr_wifi_utils.c $compat/wifi_credentials.c
         $compat/wifi_credentials_backend_settings.c $common/shell/wifi/wifi_credentials_shell.c
         $common/shell/net/ifconfig_shell.c)
opts=(-Itests/console "${wifiopts[@]}" -Ilib/i2c-dw -Ilib/i2c-dw/include -Ilib/fair-mutex -I"$out/hooked"
      -I$dw -I$dw/include -I$dw/internal -I$dw/port -Itests/i2c_dw
      -Ilib/lsm6dso -Ilib/lsm6dso/include -I$lsm/include -I$lsm/internal -I$lsm/port -I$st
      -Ilib/imu/include -I$imu/include -I$imu/internal -Ilib/mqtt/include -Ilib/sock/include
      -Ilib/time-sync/include -I$common/services/time_sync/include
      -I$compat/libc_net/include -DCONFIG_APP_IMU=1 -Ilib/sensor/include -I$lsm/port/zephyr
      -DCONFIG_APP_SENSOR=1 -Ilib/shell/include -Ilib/compat -I$compat/port/pico_sdk
      -I$compat/port/generic -I$compat/include -I$compat/port -I$compat/internal
      -I$compat/lib/utils/getopt -I$common/shell/kernel/port -I$common/shell/kernel/include
      -Ilib/shell -I$common/app -Ilib/zperf/include
      "${kvinc[@]}" -DCONFIG_KV_STORE=1
      -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -DPICO_STDOUT_MUTEX=0
      '-DCONTIKI_NG_RELEASE="test"' -U_FORTIFY_SOURCE -ffunction-sections -fdata-sections)
ldopts=(-Wl,--gc-sections -Wl,--defsym=_stack=test_stack
        -Wl,--defsym=_stack_origin=test_stack+256 -Wl,--defsym=__StackBottom=test_stack
        -Wl,--defsym=__StackLimit=test_heap+1000 "${kvld[@]}")
for f in printf vprintf puts putchar fputs fwrite fputc putc fprintf vfprintf fflush; do
    ldopts+=("-Wl,--wrap=$f")
done
build console "${kernel[@]}" "$os"/sys/stack-check.c "${platform[@]}" \
    tests/pico_fake/fake_stdio.c lib/compat/zephyr_kernel_os.c \
    $compat/kernel_generic/zephyr_kernel.c $compat/kernel_generic/zephyr_mutex.c \
    $compat/port/pico_sdk/zephyr_sys_clock.c $compat/port/pico_sdk/zephyr_hwinfo.c \
    $compat/shell_engine/cli.c $compat/shell_engine/getopt_state.c \
    $compat/shell_engine/shell_console.c $compat/shell_engine/shell_engine.c \
    $compat/shell_engine/shell_argv.c $compat/port/pico_sdk/shell_stdio.c \
    $compat/port/pico_sdk/stdio_wrap.c $compat/log/log_ram.c $compat/log/log_ring.c \
    $compat/log/fault_record.c lib/compat/fault_os.c "${kvsrc[@]}" $common/shell/kv/kv_shell.c \
    $compat/lib/utils/hex.c \
    $compat/shell_cmd/zshell.c $compat/shell_cmd/subcmd.c \
    $compat/subsys/portability/posix/c_lib_ext/fnmatch.c $compat/lib/utils/getopt/getopt.c \
    $compat/lib/utils/getopt/getopt_long.c lib/shell/shell_session.c \
    lib/shell/contiki_kernel_shell.c lib/shell/kernel_shell_restart.c \
    lib/shell/kernel_shell_pico_sdk_os.c $common/shell/kernel/kernel_shell.c $common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c \
    $common/shell/dmesg/dmesg_shell.c $common/app/app_main.c app/usb-console/src/console.c \
    app/usb-console/src/commands.c tests/i2c_dw/contiki_core.c $embc/harness.c \
    tests/i2c_dw/sim.c lib/fair-mutex/fair_mutex.c lib/i2c-dw/shell/i2c_shell.c \
    $common/shell/i2c_dma/i2c_dma_shell.c $lsm/lsm6dso.c $lsm/lsm6dso_fifo.c $lsm/lsm6dso_cal.c \
    $lsm/lsm6dso_stream.c $st/lsm6dso_reg.c lib/lsm6dso/lsm6dso_board.c lib/lsm6dso/lsm6dso_bus.c \
    lib/lsm6dso/lsm6dso_pt.c lib/lsm6dso/lsm6dso_fifo_pt.c lib/lsm6dso/lsm6dso_stream_pt.c \
    $imu/internal/imu_raw_batch.c $imu/internal/imu_raw_packet.c $imu/imu_raw_time.c \
    $imu/internal/imu_tick_clock.c $imu/internal/imu_raw_queue.c $imu/imu_cal_codec.c \
    $compat/libc_net/inet.c lib/imu/imu_stream.c lib/imu/imu_cal.c lib/imu/shell/imu_shell.c \
    lib/mqtt/imu_raw_mqtt.c lib/mqtt/mqtt_min_contiki.c $imu/imu_raw_status.c \
    $imu/internal/mqtt_min.c lib/time-sync/time_sync.c lib/time-sync/time_sync_net.c \
    $common/services/time_sync/internal/time_offset.c $common/shell/ntp/ntp_shell.c \
    $compat/zephyr_device.c $compat/sensor_default_rtio.c $compat/zephyr_sensor_clock.c \
    $lsm/port/zephyr/lsm6dso_decoder.c lib/sensor/lsm6dso_sensor_contiki.c \
    lib/sensor/sensor_read_contiki.c lib/sensor/shell/sensor_shell.c \
    lib/sensor/shell/sensor_shell_stream.c $nina/nina_passthrough.c lib/telnet/telnet.c \
    lib/zperf/zperf_iperf3_pt.c lib/zperf/shell/zperf_shell.c $compat/zperf_iperf3.c \
    "${wifisrc[@]}" tests/console/fake_nina.c tests/console/fake_sock.c tests/console/fake_usb.c \
    tests/console/main.c
run console

# Wi-Fi (contiki/tests/wifi): lib/wifi and the NINA driver's Wi-Fi
# operations (lib/nina/nina_wifi_pt.c, nina_os_contiki.c, "nina") with the
# shared files of lib/wifi/wifi.cmake, as the firmware compiles them, on
# the store over the fake flash, the platform's executors and timers, a
# shell session, and a fake module (the test's nina_proto_request_pt() and
# the rest of nina_proto_pt.c), with the inputs and the expected text of
# the FreeRTOS build's test (freertos/tests/wifi).  A scan that never ends
# gives up after 1 s here, as there (10 s on the board).  The output
# functions are wrapped as in the console test.
wifitest=()
for src in "${wifisrc[@]}"; do
    case $src in
        lib/nina/nina_proto_pt.c|lib/nina/nina_wait_pt.c) ;;
        *) wifitest+=("$src") ;;
    esac
done
opts=(-Itests/wifi "${wifiopts[@]}" -Ilib/fair-mutex -Ilib/shell/include -Ilib/shell
      -I$compat/libc_net/include -I$compat/lib/utils/getopt "${kvinc[@]}"
      -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -DNINA_SCAN_WAIT_MS=1000
      -U_FORTIFY_SOURCE -ffunction-sections -fdata-sections)
ldopts=(-Wl,--gc-sections "${kvld[@]}")
for f in printf vprintf puts putchar fputs fwrite fputc putc fprintf vfprintf fflush; do
    ldopts+=("-Wl,--wrap=$f")
done
build wifi "${kernel[@]}" platform/executor.c platform/wtimer.c platform/clock.c \
    platform/int-master.c tests/pico_fake/fake_pico.c tests/pico_fake/fake_stdio.c \
    $compat/port/pico_sdk/shell_stdio.c $compat/port/pico_sdk/stdio_wrap.c \
    lib/compat/zephyr_kernel_os.c \
    $compat/kernel_generic/zephyr_kernel.c $compat/kernel_generic/zephyr_mutex.c \
    $compat/shell_engine/cli.c $compat/shell_engine/getopt_state.c \
    $compat/shell_engine/shell_console.c $compat/shell_engine/shell_engine.c \
    $compat/shell_engine/shell_argv.c $compat/shell_cmd/zshell.c $compat/shell_cmd/subcmd.c \
    $compat/subsys/portability/posix/c_lib_ext/fnmatch.c $compat/lib/utils/getopt/getopt.c \
    $compat/lib/utils/getopt/getopt_long.c lib/shell/shell_session.c "${kvsrc[@]}" \
    lib/fair-mutex/fair_mutex.c $compat/libc_net/inet.c "${wifitest[@]}" tests/wifi/main.c
run wifi

# I2C0 (contiki/tests/i2c_dw): the firmware's driver (lib/i2c-dw: the
# shared core with this build's boundary and protothreads, on the
# platform's executors, timers and wakers and the queued lock) against the
# shared core with blocking waits as the Embassy build's differential
# tests build it (embassy/tools/i2c-dw-ref/c, as it is), on the same
# simulated chip (tests/i2c_dw/sim.c, a C port of that tool's sim.rs) with
# the same scenarios: the two transcripts (every register access and DMA
# call with its time, the bus, the results, the bytes read, the DMA
# counters, the quarantine, the log) must be the same.
opts=(-I$embc/include -I"$out/hooked" -I$dw/include -I$dw/internal -I$dw/port -Itests/i2c_dw)
ldopts=()
build i2c_ref $dw/i2c_dw.c $embc/harness.c tests/i2c_dw/sim.c tests/i2c_dw/scenarios.c \
    tests/i2c_dw/ref.c tests/pico_fake/fake_pico.c
opts=(-Ilib/i2c-dw -Ilib/i2c-dw/include -Ilib/fair-mutex -I$embc/include -I"$out/hooked"
      -I$dw -I$dw/include -I$dw/internal -I$dw/port -I$compat/include -I$compat/port/generic
      -Ilib/compat -Itests/i2c_dw)
build i2c_contiki tests/i2c_dw/contiki_core.c $embc/harness.c tests/i2c_dw/sim.c \
    tests/i2c_dw/scenarios.c tests/i2c_dw/contiki.c platform/executor.c platform/wtimer.c \
    lib/fair-mutex/fair_mutex.c "$os"/sys/process.c tests/pico_fake/fake_pico.c
run_transcript() {
    local name=$1 log="$out/$1/log"
    timeout 600 "$out/$name/test" "$out/$name/transcript" >"$log" 2>&1 || { cat "$log"; exit 1; }
    (( verbose )) && cat "$log"
    total=$(( total + $(grep -c '^ok ' "$log") ))
    printf 'ok  %s (%s)\n' "$name" "$(tail -n 1 "$log")"
}
run_transcript i2c_ref
run_transcript i2c_contiki
if ! cmp -s "$out/i2c_ref/transcript" "$out/i2c_contiki/transcript"; then
    printf 'FAIL: the I2C transcripts differ (reference, Contiki-NG):\n' >&2
    diff "$out/i2c_ref/transcript" "$out/i2c_contiki/transcript" | head -n 40 >&2
    exit 1
fi
printf 'ok  i2c: the same transcript (%s lines)\n' "$(wc -l <"$out/i2c_ref/transcript")"

# The LSM6DSOX (contiki/tests/lsm6dso): the firmware's driver (lib/lsm6dso:
# the shared core and stream with this build's protothreads and the bus
# that replays ST's functions, on the queued lock), with the test's
# boundary (tests/lsm6dso/contiki/lsm6dso_os_impl.h) and an I2C0 that does
# each transfer at once, against the shared core and stream with blocking
# waits as the Embassy build's bus traffic test builds them
# (embassy/tools/lsm6dso-ref/c/traffic_harness.c and c/traffic, as they
# are), on the same simulated chip (tests/lsm6dso/chip.c, a C port of that
# tool's chip.rs) with the same scenarios: the two transcripts (every bus
# transfer with its bank, register, bytes and result, the waits, the
# clocks, INT1, the calibration's lookups, the batches and ends, the
# results) must be the same.
embl=../embassy/tools/lsm6dso-ref/c
opts=(-Itests/lsm6dso -I$embl/traffic -I$lsm -I$lsm/include -I$lsm/internal -I$lsm/port -I$st)
ldopts=()
build lsm6dso_ref $embl/traffic_harness.c $lsm/lsm6dso_fifo.c $lsm/lsm6dso_cal.c \
    $st/lsm6dso_reg.c tests/lsm6dso/chip.c tests/lsm6dso/scenarios.c tests/lsm6dso/ref.c
opts=(-Itests/lsm6dso/contiki -Itests/lsm6dso -Ilib/lsm6dso -Ilib/lsm6dso/include
      -I$lsm/include -I$lsm/internal -I$lsm/port -I$st -Ilib/i2c-dw/include -Ilib/fair-mutex
      -I$compat/include -I$compat/port/generic -I$compat/port -I$compat/internal -Ilib/compat)
build lsm6dso_contiki $lsm/lsm6dso.c $lsm/lsm6dso_fifo.c $lsm/lsm6dso_cal.c \
    $lsm/lsm6dso_stream.c $st/lsm6dso_reg.c lib/lsm6dso/lsm6dso_bus.c lib/lsm6dso/lsm6dso_pt.c \
    lib/lsm6dso/lsm6dso_fifo_pt.c lib/lsm6dso/lsm6dso_stream_pt.c lib/fair-mutex/fair_mutex.c \
    platform/executor.c platform/wtimer.c "$os"/sys/process.c tests/pico_fake/fake_pico.c \
    tests/lsm6dso/chip.c tests/lsm6dso/scenarios.c tests/lsm6dso/contiki.c
run_transcript lsm6dso_ref
run_transcript lsm6dso_contiki
if ! cmp -s "$out/lsm6dso_ref/transcript" "$out/lsm6dso_contiki/transcript"; then
    printf 'FAIL: the LSM6DSOX transcripts differ (reference, Contiki-NG):\n' >&2
    diff "$out/lsm6dso_ref/transcript" "$out/lsm6dso_contiki/transcript" | head -n 40 >&2
    exit 1
fi
printf 'ok  lsm6dso: the same transcript (%s lines)\n' "$(wc -l <"$out/lsm6dso_ref/transcript")"

# The NINA-W102, the sockets, the time synchronization, the MQTT
# transport, Telnet and zperf (contiki/tests/*/run.sh, their own scripts):
# their lines and counts.
for part in nina sock time_sync mqtt telnet zperf; do
    log="$out/$part.log"
    tests/$part/run.sh $( (( verbose )) && echo -v) >"$log" 2>&1 || { cat "$log"; exit 1; }
    grep -v ' tests passed$' "$log"
    total=$(( total + $(tail -n 1 "$log" | cut -d' ' -f1) ))
done

printf '%d tests passed\n' "$total"
