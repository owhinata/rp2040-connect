#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build and run the host tests of the sources shared by the four builds (common/)
# and of the OS-independent parts that the builds other than Zephyr's share: the Zephyr
# compatibility layer (common/compat) with the shell's subcommand dispatch
# (common/compat/shell_cmd), the interval arithmetic of "ps" (common/shell/kernel) and the
# RAM log (common/compat/log).  They use the fake headers of tests/fakes, the fake kernel of
# tests/zephyr_fakes or (the NINA core) fakes of its boundary defined by the tests, and need no
# board and no Zephyr tree (the checks that the copies of Zephyr's files are unchanged, that
# the I2C core matches the Zephyr build's patched driver and that the sensor shell and the I2C
# shell are the files of the patched tree run when the tree is there).  tests/app_threads.py checks the
# application's table of threads against the sources and the build files.
# zephyr/script/host_tests.sh and nuttx/script/host_tests.sh run this before their own
# tests; the host tests of freertos/ and threadx/ run it as their test "common"
# (common/tests/host_tests.cmake).
set -euo pipefail
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
imu=services/imu
ts=services/time_sync
lsm=drivers/lsm6dso
flags=(-std=c17 -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
link="-Wl,--gc-sections"
# The LSM6DSO driver's headers: its public ones (include/), its core's (internal/, the boundary
# in port/) and its Zephyr binding's (port/zephyr), which the NuttX and FreeRTOS builds compile too.
# The IMU service's headers (services/imu: include/ and internal/) and the time synchronization's
# estimate (services/time_sync/internal: time_offset.h), which the tests of their inside read.
inc=(-Itests/fakes -I"$imu/include" -I"$imu/internal" -I"$ts/internal" -I"$lsm/include"
     -I"$lsm/internal" -I"$lsm/port" -I"$lsm/port/zephyr")

run() {
    local name=$1
    shift
    cc "$@" "$link" -o "$out/$name"
    "$out/$name" >/dev/null
    printf 'ok  %s\n' "$name"
}

# The IMU service's batches, packets, queue, messages and clocks, the time synchronization's
# estimate (time_offset.c), the FIFO word parser (lsm6dso_fifo.c) and the stream's buffers
# (port/zephyr/lsm6dso_decoder.c).
lib=("$imu/internal/imu_raw_queue.c" "$imu/internal/imu_raw_packet.c"
     "$imu/internal/imu_raw_batch.c" "$imu/imu_raw_status.c" "$imu/imu_raw_time.c"
     "$imu/internal/imu_tick_clock.c"
     "$ts/internal/time_offset.c" "$lsm/lsm6dso_fifo.c" "$lsm/port/zephyr/lsm6dso_decoder.c")
for test in fifo_words imu_raw_packet imu_raw_batch imu_raw_queue imu_raw_status imu_raw_time \
            imu_tick_clock time_offset; do
    run "$test" "${flags[@]}" "${inc[@]}" "tests/$test.c" "${lib[@]}"
done
# The table of the threads that the builds other than Zephyr's start (app/app_init.c) names each
# K_THREAD_DEFINE() of the sources once, under the option of its module that each build sets
# exactly when it compiles the source (tests/app_threads.py).
python3 tests/app_threads.py > "$out/app_threads.log" || { cat "$out/app_threads.log"; exit 1; }
printf 'ok  app_threads (%s)\n' "$(sed -n 's/^ok  FreeRTOS starts \([0-9]*\), NuttX \([0-9]*\),.*/FreeRTOS \1, NuttX \2/p' \
    "$out/app_threads.log")"

# The LSM6DSO driver's decoder of the stream's buffers (port/zephyr/lsm6dso_decoder.c).  The
# chip's registers (lsm6dso.c) are tested with the driver in nuttx/tests/lsm6dso_driver.c.
run fifo_decoder "${flags[@]}" "${inc[@]}" tests/fifo_decoder.c \
    "$lsm/port/zephyr/lsm6dso_decoder.c" "$lsm/lsm6dso_fifo.c" "$lsm/lsm6dso_cal.c"
# Conversion to physical units and the stored calibration format (lsm6dso_cal.c).
run lsm6dso_cal "${flags[@]}" "${inc[@]}" tests/lsm6dso_cal.c \
    "$lsm/lsm6dso_cal.c" "$imu/imu_cal_codec.c" -lm
# Gyro bias tracking at rest (the lsm6dso_zero_*() functions of lsm6dso_cal.c).
run lsm6dso_zero "${flags[@]}" "${inc[@]}" tests/lsm6dso_zero.c "$lsm/lsm6dso_cal.c"
# The FIFO stream's state machine (lsm6dso_stream.c) on the host's part of its boundaries
# (tests/lsm6dso_os_host: the OS's and the user's) with a fake core (the FIFO calls of
# lsm6dso_core.h, defined by the test) and the fake ST header of tests/fakes.
run lsm6dso_stream "${flags[@]}" -Itests/lsm6dso_os_host -I"$lsm/include" -I"$lsm/internal" \
    -I"$lsm/port" -Itests/fakes tests/lsm6dso_stream.c "$lsm/lsm6dso_stream.c" \
    "$lsm/lsm6dso_fifo.c" "$lsm/lsm6dso_cal.c"

# The LSM6DSO's core has no OS of its own: each of its files (the .c files at the top of
# drivers/lsm6dso, include/ but lsm6dso.h, the extended API on Zephyr's sensor API, internal/ and
# the boundaries of port/; the OS bindings are in port/'s subdirectories) compiles with the host's
# C library, its own headers, ST's register driver lsm6dso_reg.h (OS-independent; fetched when
# missing by drivers/lsm6dso/lsm6dso_STdC.cmake, as the builds do, and copied alone into a
# directory) and the host's parts of the boundaries
# (tests/lsm6dso_os_host: the OS's, lsm6dso_os_impl.h, and the stream's user's,
# lsm6dso_stream_req_impl.h).
if cmake -P "$lsm/lsm6dso_STdC.cmake"; then
    mkdir -p "$out/st"
    cp "$lsm/lsm6dso_STdC/lsm6dso_reg.h" "$out/st/"
    lsm_core=("$lsm"/*.c "$lsm"/include/lsm6dso_*.h "$lsm"/internal/*.h "$lsm"/port/*.h)
    for f in "${lsm_core[@]}"; do
        printf '#include "%s"\n' "$f" | cc "${flags[@]}" -I. -I"$lsm/include" -I"$lsm/internal" \
            -I"$lsm/port" -Itests/lsm6dso_os_host -I"$out/st" -fsyntax-only -x c -
    done
    printf 'ok  lsm6dso_core_independent (%d files)\n' "${#lsm_core[@]}"
else
    printf 'skip lsm6dso_core_independent (lsm6dso_reg.h could not be fetched: see the message above)\n'
fi
# The headers for the driver's users (include/) compile with that directory alone; lsm6dso.h
# (<zephyr/drivers/sensor/lsm6dso.h>) with the fakes of the sensor API and RTIO it reads
# (tests/fakes).
lsm_public=("$lsm"/include/*.h)
for f in "${lsm_public[@]}"; do
    fakes=()
    [[ ${f##*/} == lsm6dso.h ]] && fakes=(-Itests/fakes)
    printf '#include "%s"\n' "${f##*/}" | cc "${flags[@]}" -I"$lsm/include" "${fakes[@]}" \
        -fsyntax-only -x c -
done
printf 'ok  lsm6dso_public_headers (%d files)\n' "${#lsm_public[@]}"

# The I2C core's definitions (drivers/i2c_dw/internal/i2c_dw.h): SCL counts, speeds and the
# IC_DATA_CMD words of whole transfers against the Zephyr build's, and the NuttX build's
# message flags.
run i2c_dw "${flags[@]}" -Idrivers/i2c_dw/internal tests/i2c_dw.c
# The headers for the I2C driver's users (drivers/i2c_dw/include) compile with that directory
# alone: none of them reads internal/ or port/.
i2c_dw_public=(drivers/i2c_dw/include/*.h)
for f in "${i2c_dw_public[@]}"; do
    printf '#include "%s"\n' "${f##*/}" | cc "${flags[@]}" -Idrivers/i2c_dw/include \
        -fsyntax-only -x c -
done
printf 'ok  i2c_dw_public_headers (%d files)\n' "${#i2c_dw_public[@]}"

# The compatibility layer on the fake kernel (tests/zephyr_fakes: the OS part, zephyr_os*.h, and
# its functions): RTIO (pool, completions, multishot, cancellation, work queue), work items
# (submit, schedule, reschedule, cancel), and the minimal MQTT client
# (services/imu/internal/mqtt_min.c, the copied part of Zephyr's MQTT library; its text
# compares signed with unsigned, as in the Zephyr build) on a fake socket.
# nuttx/script/host_tests.sh also runs the MQTT test on Zephyr's own library when the Zephyr tree
# is there.
compat=(compat/zephyr_work.c compat/zephyr_rtio.c compat/zephyr_mem_blocks.c
        compat/zephyr_rtio_workq.c tests/zephyr_fakes/zephyr_kernel_host.c)
zinc=(-D_DEFAULT_SOURCE -Itests/zephyr_fakes -Icompat/include -Icompat/port)
run zephyr_rtio "${flags[@]}" "${zinc[@]}" tests/zephyr_rtio.c "${compat[@]}"
run zephyr_work "${flags[@]}" "${zinc[@]}" tests/zephyr_work.c "${compat[@]}"
run mqtt_min "${flags[@]}" -Wno-sign-compare "${zinc[@]}" -I"$imu/internal" tests/mqtt_min.c \
    "$imu/internal/mqtt_min.c" "${compat[@]}"

# The kernel tick's catch-up for an OS with a periodic tick (compat/include/tick_catchup.h,
# of the generic kernel part; the tick hooks of the builds on the Pico SDK): the step alone and on a model
# of SysTick, its pending bit and masked interrupts.  The LED's blink from the idle pass of the
# builds on the Pico SDK (compat/internal/idle_blink.h): its schedule.  No kernel.
run tick_catchup "${flags[@]}" -Icompat/include tests/tick_catchup.c
run idle_blink "${flags[@]}" -Icompat/internal tests/idle_blink.c

# The layer's headers are in one set (compat/include, compat/internal, compat/port and, for an
# OS without its own, compat/port/generic), but its parts are chosen independently: the
# generic kernel part (compat/kernel_generic), the network part (compat/net_offload), the POSIX
# network headers (compat/libc_net), the shell's command handling (compat/shell_cmd, which every
# build but Zephyr's has), the shell engine (compat/shell_engine, for an OS without a shell of
# its own; its backends of the command handling are compat/port/generic/zshell_os_impl.h) and
# the RAM log (compat/log).  Each header of the set belongs to the layer as a whole or to one part (the
# lists below; a header that is in none, or in two, fails), and a part's sources are checked to
# resolve no header of the parts they must not need (cc -M), as when each part had its own
# include directory.
part_kernel_generic=(compat/include/zephyr_compat_os.h compat/include/tick_catchup.h
                     compat/port/zephyr_kernel_os.h compat/internal/zephyr_os_internal.h
                     compat/port/generic/zephyr_os.h compat/port/generic/zephyr_os_spinlock.h
                     compat/port/generic/zephyr_os_atomic.h)
part_generic=(compat/port/generic/zephyr/drivers/i2c.h compat/port/generic/zephyr/sys/clock.h
              compat/port/generic/zephyr/sys/__assert.h compat/port/generic/app_log_os.h
              compat/port/generic/common_prelude.h)
part_log=(compat/include/app_log.h compat/include/log_ram.h compat/include/fault_record.h
          compat/internal/log_ring.h compat/port/log_ram_os.h)
part_shell_cmd=(compat/include/subcmd.h compat/port/zshell_os.h)
part_shell_engine=(compat/include/shell_console.h compat/include/shell_engine.h
                   compat/include/shell_serial.h compat/include/shell_telnet.h
                   compat/internal/cli.h compat/internal/shell_argv.h compat/port/shell_serial_os.h
                   compat/port/generic/zephyr_os_shell.h compat/port/generic/zshell_os_impl.h)
part_layer=(compat/include/zephyr_compat.h compat/include/zephyr_heap.h compat/include/priorities.h
            compat/include/flash_kv.h compat/include/zephyr_kv_config.h
            compat/include/sensor_shell.h compat/include/idle.h compat/include/irq_stack.h
            compat/port/gpio_os.h compat/port/flash_kv_os.h compat/port/cpu_load.h
            compat/port/fault.h compat/internal/idle_blink.h
            compat/internal/wifi_credentials_internal.h compat/internal/zperf_iperf3.h)
listed=$(printf '%s\n' "${part_kernel_generic[@]}" "${part_generic[@]}" "${part_log[@]}" \
             "${part_shell_cmd[@]}" "${part_shell_engine[@]}" "${part_layer[@]}" | sort)
# existing: the lines of stdin that name a file (a tracked file deleted from the working tree is
# no longer one).
existing() {
    local f
    while IFS= read -r f; do [[ ! -e $f ]] || printf '%s\n' "$f"; done
}
present=$(git ls-files --cached --others --exclude-standard 'compat/include/*' 'compat/internal/*' \
              'compat/port/*' | grep -v '^compat/include/zephyr/' | grep -v '^compat/port/[^/]*/[^/]' |
          cat - <(git ls-files --cached --others --exclude-standard 'compat/port/generic/*') |
          existing | sort -u)
if [[ $listed != "$(sort -u <<<"$listed")" || $listed != "$present" ]]; then
    printf 'compat: the headers of compat/{include,internal,port} and the lists of run.sh differ:\n'
    diff <(printf '%s\n' "$listed") <(printf '%s\n' "$present") || true
    exit 1
fi
# The application (common/app: its start and the USB console's steps on the Pico SDK) is built on
# the parts and not the other way round: no file of the drivers, of chip/, of the layer, of the
# services or of the shell includes a header of common/app (by name; a header of the same name
# elsewhere is not one of them).
app_headers=$(git ls-files --cached --others --exclude-standard 'app/*.h' | existing)
other_names=$(git ls-files --cached --others --exclude-standard '*.h' | existing | grep -v '^app/' |
              sed 's,.*/,,' | sort -u)
for h in $app_headers; do
    name=${h##*/}
    grep -qx "$name" <<<"$other_names" && continue
    if git grep -n -E "#[[:space:]]*include[[:space:]]*[\"<]([^\">]*/)?$name[\">]" -- \
           drivers chip compat services shell; then
        printf 'app: a part includes %s, a header of common/app\n' "$h"
        exit 1
    fi
done
printf 'ok  app_headers (%d files, none read by the parts)\n' "$(wc -w <<<"$app_headers")"
# common/shell holds only the commands, one directory each (common/shell/<command>); the
# shell's mechanism (the command handling and the shell engine) is the layer's, which registers
# no command but the engine's "help": no .c file of compat/ starts a line with a registration of
# Zephyr's shell (SHELL_*_REGISTER(), SHELL_SUBCMD_ADD()) but that one, and no NuttX build rule
# there adds an application.
shell_files=$(git ls-files --cached --others --exclude-standard 'shell/*' | existing |
              grep -v '^shell/[^/]*/' || true)
if [[ -n $shell_files ]]; then
    printf 'shell: files directly under common/shell, which holds only command directories:\n%s\n' \
        "$shell_files"
    exit 1
fi
compat_cmds=$(git grep -n -E '^[[:space:]]*(SHELL_[A-Z_]*REGISTER|SHELL_SUBCMD_ADD)[[:space:]]*\(' \
                  -- 'compat/*.c' |
              grep -v -x 'compat/shell_engine/shell_engine.c:[0-9]*:SHELL_CMD_ARG_REGISTER(help, .*' ||
              true)
compat_apps=$(git grep -n 'nuttx_add_application' -- 'compat/*CMakeLists.txt' 'compat/*.cmake' ||
              true)
if [[ -n $compat_cmds || -n $compat_apps ]]; then
    printf 'compat: the layer registers a command (commands belong in common/shell/<command>):\n'
    printf '%s\n' "$compat_cmds" "$compat_apps"
    exit 1
fi
printf 'ok  shell_commands_only (%d command directories; the layer registers only "help")\n' \
    "$(git ls-files 'shell/*' | cut -d/ -f2 | sort -u | wc -l)"
# The shell's headers (common/shell) belong to one command each, in the command's directory
# (shell/<command>: its include/ for the other parts, its boundary in port/ and the OS parts in
# port/<OS>); a header in none of the lists, or in two, fails.  The commands are built on the
# features' public headers and not the other way round: no file of the drivers, of the services
# or of chip/ includes a header of the shell (any name with "shell" in it), and no file of the
# drivers, of chip/, of the layer, of the services or of common/app includes a header of a
# command, except the sensor command's OS boundary in the copy of Zephyr's sensor_shell_stream.c,
# which is the command's processing thread (compat/sensor_shell_stream.c, built with the
# command).
part_shell_kernel=(shell/kernel/include/ps_interval.h shell/kernel/port/kernel_shell_os.h
                   shell/kernel/port/kernel_shell_pico_sdk_os.h
                   shell/kernel/port/freertos/kernel_shell_os_impl.h
                   shell/kernel/port/threadx/kernel_shell_os_impl.h)
part_shell_sensor=(shell/sensor/port/generic/sensor_shell_os.h
                   shell/sensor/port/nuttx/sensor_shell_os.h
                   shell/sensor/port/nuttx/sensor_shell_nuttx.h)
part_shell_commands=("${part_shell_kernel[@]}" "${part_shell_sensor[@]}")
shell_listed=$(printf '%s\n' "${part_shell_commands[@]}" | sort)
shell_present=$(git ls-files --cached --others --exclude-standard 'shell/*.h' | existing | sort -u)
if [[ $shell_listed != "$(sort -u <<<"$shell_listed")" || $shell_listed != "$shell_present" ]]; then
    printf 'shell: the headers of shell/ and the lists of run.sh differ:\n'
    diff <(printf '%s\n' "$shell_listed") <(printf '%s\n' "$shell_present") || true
    exit 1
fi
for h in "${part_shell_kernel[@]}"; do
    [[ $h == shell/kernel/* ]] || { printf 'shell: %s is not in shell/kernel\n' "$h"; exit 1; }
done
for h in "${part_shell_sensor[@]}"; do
    [[ $h == shell/sensor/* ]] || { printf 'shell: %s is not in shell/sensor\n' "$h"; exit 1; }
done
if git grep -n -E '#[[:space:]]*include[[:space:]]*["<]([^">]*/)?[^">/]*shell[^">/]*[">]' -- \
       drivers services chip; then
    printf 'shell: a file of drivers/, services/ or chip/ includes a header of the shell\n'
    exit 1
fi
for h in "${part_shell_commands[@]}"; do
    name=${h##*/}
    users=$(git grep -l -E "#[[:space:]]*include[[:space:]]*[\"<]([^\">]*/)?$name[\">]" -- \
                drivers chip compat services app | grep -v -x 'compat/sensor_shell_stream.c' || true)
    if [[ -n $users ]]; then
        printf 'shell: %s includes %s, a header of the command %s\n' "$users" "$name" \
            "$(cut -d/ -f2 <<<"$h")"
        exit 1
    fi
done
printf 'ok  shell_headers (%d files; %d of commands, none read by the features)\n' \
    "$(wc -l <<<"$shell_listed")" "${#part_shell_commands[@]}"
# The commands are built on the layer's public headers (compat/include, and the boundary of
# compat/port that an OS implements): no file of common/shell includes a header of the layer's
# inside, compat/internal (by name; a header of the same name elsewhere is not one of them).
compat_internal=$(git ls-files --cached --others --exclude-standard 'compat/internal/*.h' |
                  existing)
outside_names=$(git ls-files --cached --others --exclude-standard '*.h' | existing |
                grep -v '^compat/internal/' | sed 's,.*/,,' | sort -u)
for h in $compat_internal; do
    name=${h##*/}
    grep -qx "$name" <<<"$outside_names" && continue
    if git grep -n -E "#[[:space:]]*include[[:space:]]*[\"<]([^\">]*/)?$name[\">]" -- shell; then
        printf 'shell: a command includes %s, a header inside the layer\n' "$h"
        exit 1
    fi
done
printf 'ok  shell_compat_public (%d headers of compat/internal, none read by the commands)\n' \
    "$(wc -w <<<"$compat_internal")"
# The services (services/<service>) are used through their public headers (include/) alone: no
# file outside a service includes a header of its internal/ or port/ (by name; a header of the
# same name elsewhere is not one of them), except the host tests (tests/), which test the inside,
# and the public headers compile with their directory alone; those of the IMU service also with
# the public headers they read of the LSM6DSO driver (<zephyr/drivers/sensor/lsm6dso.h>, its fake
# of tests/fakes) and of the layer (<zephyr/net/net_ip.h>, compat/include).
svc_private=$(git ls-files --cached --others --exclude-standard 'services/*.h' | existing |
              grep -v '^services/[^/]*/include/' || true)
for h in $svc_private; do
    name=${h##*/}
    svc=$(cut -d/ -f1-2 <<<"$h")
    grep -qx "$name" <<<"$(git ls-files --cached --others --exclude-standard '*.h' | existing |
                           grep -v "^$svc/" | sed 's,.*/,,')" && continue
    users=$(git grep -l -E "#[[:space:]]*include[[:space:]]*[\"<]([^\">]*/)?$name[\">]" -- . \
                ":!$svc" ':!tests' || true)
    if [[ -n $users ]]; then
        printf 'services: %s includes %s, a header inside %s\n' "$users" "$name" "$svc"
        exit 1
    fi
done
svc_public=($(git ls-files --cached --others --exclude-standard 'services/*/include/*.h' | existing))
for f in "${svc_public[@]}"; do
    deps=()
    [[ $f == services/imu/* ]] && deps=(-Itests/fakes -Icompat/include)
    printf '#include "%s"\n' "${f##*/}" | cc "${flags[@]}" -I"${f%/*}" "${deps[@]}" -fsyntax-only -x c -
done
# The "kv" command (shell/kv/kv_shell.c) compiles on the layer's shell (the fake kernel,
# tests/zephyr_fakes), also with the stored Wi-Fi credentials (CONFIG_WIFI_CREDENTIALS, the
# builds on the Pico SDK's network headers), and reads nothing of the key-value store but its
# public header.
kvsh_inc=(-D_DEFAULT_SOURCE -I. -Itests/zephyr_fakes -Icompat/port/generic -Icompat/include
          -Icompat/port -Iservices/kv/include)
kvsh_wifi=(-DCONFIG_WIFI_CREDENTIALS=1 -Icompat/net_offload/include)
printf '#include "shell/kv/kv_shell.c"\n' | cc "${flags[@]}" "${kvsh_inc[@]}" -fsyntax-only -x c -
printf '#include "shell/kv/kv_shell.c"\n' |
    cc "${flags[@]}" "${kvsh_wifi[@]}" "${kvsh_inc[@]}" -fsyntax-only -x c -
kvsh_svc=$(for w in "" "${kvsh_wifi[*]}"; do
               printf '#include "shell/kv/kv_shell.c"\n' |
                   cc "${flags[@]}" $w "${kvsh_inc[@]}" -M -x c - |
                   tr ' \\' '\n\n' | grep -v -e '^$' -e ':$' |
                   xargs -r -d '\n' realpath -m --relative-to=. | grep '^services/' || true
           done | sort -u)
if [[ $kvsh_svc != services/kv/include/kv_store.h ]]; then
    printf 'services: shell/kv/kv_shell.c reads %s, not the public header of services/kv alone\n' \
        "$(tr '\n' ' ' <<<"$kvsh_svc")"
    exit 1
fi
# The "ntp" command (shell/ntp/ntp_shell.c, with the prelude of the builds on the layer for the
# CONFIG_NINA_NTP_* values) likewise reads nothing of the time synchronization but its public
# header.
ntpsh_inc=(-D_DEFAULT_SOURCE -I. -Itests/zephyr_fakes -Icompat/port/generic -Icompat/include
           -Icompat/port -Iservices/time_sync/include
           -include compat/port/generic/common_prelude.h)
printf '#include "shell/ntp/ntp_shell.c"\n' | cc "${flags[@]}" "${ntpsh_inc[@]}" -fsyntax-only -x c -
ntpsh_svc=$(printf '#include "shell/ntp/ntp_shell.c"\n' | cc "${flags[@]}" "${ntpsh_inc[@]}" -M -x c - |
            tr ' \\' '\n\n' | grep -v -e '^$' -e ':$' | xargs -r -d '\n' realpath -m --relative-to=. |
            grep '^services/' || true)
if [[ $ntpsh_svc != services/time_sync/include/time_sync.h ]]; then
    printf 'services: shell/ntp/ntp_shell.c reads %s, not the public header of services/time_sync alone\n' \
        "$(tr '\n' ' ' <<<"$ntpsh_svc")"
    exit 1
fi
# The "imu" command (shell/imu/imu_shell.c, with the prelude of the builds on the layer) reads
# nothing of the IMU service but its public headers, and nothing of the time synchronization but
# its public header.
imush_inc=(-D_DEFAULT_SOURCE -I. -Itests/zephyr_fakes -Icompat/port/generic
           -Icompat/net_offload/include -Icompat/include -Icompat/port -Itests/fakes
           -Iservices/imu/include -Iservices/time_sync/include
           -include compat/port/generic/common_prelude.h)
printf '#include "shell/imu/imu_shell.c"\n' | cc "${flags[@]}" "${imush_inc[@]}" -fsyntax-only -x c -
imush_svc=$(printf '#include "shell/imu/imu_shell.c"\n' | cc "${flags[@]}" "${imush_inc[@]}" -M -x c - |
            tr ' \\' '\n\n' | grep -v -e '^$' -e ':$' | xargs -r -d '\n' realpath -m --relative-to=. |
            grep '^services/' | sort -u || true)
if [[ -z $imush_svc ]] || grep -v -x -e 'services/imu/include/[^/]*\.h' \
       -e services/time_sync/include/time_sync.h <<<"$imush_svc"; then
    printf 'services: shell/imu/imu_shell.c reads %s, not the public headers of services/imu and\n' \
        "$(tr '\n' ' ' <<<"$imush_svc")"
    printf '  services/time_sync alone\n'
    exit 1
fi
printf 'ok  services_headers (%d public, %d inside, none read from outside; %s)\n' \
    "${#svc_public[@]}" "$(wc -w <<<"$svc_private")" "kv_shell.c, ntp_shell.c, imu_shell.c"
# resolves_none NAME FILE CC-ARGS... -- FORBIDDEN...: FILE (an #include argument) compiles with
# CC-ARGS and resolves none of FORBIDDEN (files, or directories ending in /).
resolves_none() {
    local name=$1 f=$2 args=() deps h
    shift 2
    while [[ $1 != -- ]]; do args+=("$1"); shift; done
    shift
    deps=$(printf '#include %s\n' "$f" | cc "${args[@]}" -M -x c - | tr ' \\' '\n\n' |
           grep -v -e '^$' -e ':$' | xargs -r -d '\n' realpath -m --relative-to=. | sort -u)
    for h in "$@"; do
        if [[ $h == */ ]] && grep -q "^$h" <<<"$deps" || grep -qx "$h" <<<"$deps"; then
            printf '%s: %s resolves %s\n' "$name" "$f" "$h"
            exit 1
        fi
    done
}
# The generic kernel part compiles with the layer's headers, an OS's primitives
# (tests/kernel_generic_host: zephyr_kernel_os_impl.h and priorities_os.h; zephyr_os_atomic.h
# is the generic part's default, <zephyr/sys/clock.h> and <zephyr/sys/__assert.h> the layer's
# for an OS without its own, compat/port/generic) and nothing of the network part
# (compat/net_offload/include) or of the POSIX network headers (compat/libc_net/include) on the
# include path: <zephyr/kernel.h> (k_heap included), its sources, and the OS-independent
# sources on it; they resolve no header of the RAM log or of the shell (its command handling
# and its engine).
kgen_inc=(-D_DEFAULT_SOURCE -Itests/kernel_generic_host -Icompat/port/generic -Icompat/include
          -Icompat/port -Icompat/internal)
kgen_files=("<zephyr/kernel.h>" "<zephyr/spinlock.h>" '"zephyr_compat_os.h"'
            '"compat/kernel_generic/zephyr_kernel.c"' '"compat/kernel_generic/zephyr_mutex.c"'
            '"compat/zephyr_heap.c"' '"compat/zephyr_work.c"' '"compat/zephyr_init.c"')
for f in "${kgen_files[@]}"; do
    printf '#include %s\n' "$f" | cc "${flags[@]}" -I. "${kgen_inc[@]}" -fsyntax-only -x c -
    resolves_none kernel_generic_independent "$f" "${flags[@]}" -I. "${kgen_inc[@]}" -- \
        "${part_log[@]}" "${part_shell_cmd[@]}" "${part_shell_engine[@]}" compat/net_offload/ \
        compat/libc_net/
done
printf 'ok  kernel_generic_independent (%d files; %d headers in the parts)\n' "${#kgen_files[@]}" \
    "$(wc -l <<<"$listed")"
# The network part (compat/net_offload) compiles on a kernel part written directly on an OS
# (the fake kernel, tests/zephyr_fakes, as the NuttX build's common/compat/port/nuttx) without
# compat/kernel_generic, with the C library's POSIX network headers (the host's) in place of
# compat/libc_net: each of its headers and sources (its reduced copies of Zephyr's files compare
# signed with unsigned, as Zephyr's, -Wno-sign-compare).  They resolve no header of the generic
# kernel part, of compat/port/generic, of the RAM log or of the shell (its command handling and
# its engine).
noff_inc=(-D_DEFAULT_SOURCE -Itests/zephyr_fakes -Icompat/net_offload/include -Icompat/include
          -Icompat/port -Icompat/internal)
noff_files=($(git ls-files --cached --others --exclude-standard 'compat/net_offload/*.[ch]' | existing))
for f in "${noff_files[@]}"; do
    printf '#include "%s"\n' "$f" | cc "${flags[@]}" -Wno-sign-compare -I. "${noff_inc[@]}" \
        -fsyntax-only -x c -
    resolves_none net_offload_independent "\"$f\"" "${flags[@]}" -Wno-sign-compare -I. \
        "${noff_inc[@]}" -- "${part_kernel_generic[@]}" "${part_generic[@]}" "${part_log[@]}" \
        "${part_shell_cmd[@]}" "${part_shell_engine[@]}" compat/libc_net/
done
printf 'ok  net_offload_independent (%d files)\n' "${#noff_files[@]}"
# The RAM log (compat/log) compiles on its OS part alone (the host's, tests/log_ram_os_host, as
# each OS's compat/port/<OS>/log_ram_os_impl.h and app_log_os.h; the Zephyr build's part is
# checked by zephyr/script/host_tests.sh): its sources resolve no header of the other parts, of
# the layer as a whole, of compat/port/generic or of the layer's substitutes of Zephyr's headers.
log_inc=(-Itests/log_ram_os_host -Icompat/include -Icompat/internal -Icompat/port)
log_files=(compat/log/log_ram.c compat/log/log_ring.c compat/log/fault_record.c)
for f in "${log_files[@]}"; do
    resolves_none log_independent "\"$f\"" "${flags[@]}" -DLOG_RAM_TEST_SIZE=4096 -I. \
        "${log_inc[@]}" -- "${part_kernel_generic[@]}" "${part_generic[@]}" \
        "${part_shell_cmd[@]}" "${part_shell_engine[@]}" "${part_layer[@]}" compat/include/zephyr/ \
        compat/net_offload/ compat/libc_net/
done
printf 'ok  log_independent (%d files)\n' "${#log_files[@]}"

# The NINA-W102 core (drivers/nina) on fakes of its boundary (nina_bus.h: the SPI bus and the
# module's lines; nina_os.h: locks, requests, sleeps, clock), defined by the tests.
nina=drivers/nina
nina_inc=(-I"$nina/include" -I"$nina/internal" -I"$nina/port")
# The core has no OS of its own: each of its files (the top of drivers/nina, include/,
# internal/ and the boundary headers of port/; the OS bindings are in port/'s subdirectories)
# compiles with the C library and POSIX socket types of the host and its own headers only.
nina_core=("$nina"/*.c "$nina"/include/*.h "$nina"/internal/*.c "$nina"/internal/*.h
           "$nina"/port/*.h)
for f in "${nina_core[@]}"; do
    printf '#include "%s"\n' "$f" | cc "${flags[@]}" -D_DEFAULT_SOURCE -I. "${nina_inc[@]}" \
        -fsyntax-only -x c -
done
printf 'ok  nina_core_independent (%d files)\n' "${#nina_core[@]}"
# The headers for the driver's users (include/) compile with that directory alone: none of them
# reads internal/ or port/.
nina_public=("$nina"/include/*.h)
for f in "${nina_public[@]}"; do
    printf '#include "%s"\n' "${f##*/}" | cc "${flags[@]}" -D_DEFAULT_SOURCE -I"$nina/include" \
        -fsyntax-only -x c -
done
printf 'ok  nina_public_headers (%d files)\n' "${#nina_public[@]}"
# SPI link (nina_proto.c, which the test includes): framing, answers, READY timeouts, reset
# sequence, CS order (fake board and clock); each case with READY sampled (the OS's
# nina_os_ready_start() fails) and with the OS's waits for READY (fake waits).
run nina_proto "${flags[@]}" "${nina_inc[@]}" tests/nina_proto.c
# The waits of the socket loops (nina_wait.c): the poll intervals (before the start, or after
# nina_os_event_start() fails), or the IRQ line's edges with their timeout, deadline and
# back-off (fake clock and line).
run nina_wait "${flags[@]}" "${nina_inc[@]}" tests/nina_wait.c "$nina/internal/nina_wait.c"
# Sockets: the table, the socket commands and the data calls of the Zephyr build's
# nina_socket.c (fake nina_proto_request() and clock).
run nina_sock "${flags[@]}" -D_DEFAULT_SOURCE "${nina_inc[@]}" tests/nina_sock.c "$nina/nina_sock.c"
# The Wi-Fi operations (nina_wifi.c, which the test includes): connect, its thread and its ends,
# disconnect, the monitor, the scans of 3.0.2 and of the patched firmware, status (fake module,
# kernel services and binding).
run nina_wifi "${flags[@]}" "${nina_inc[@]}" tests/nina_wifi.c
# Name resolution: hints, service, numeric addresses, the resolver commands (fake module).
run nina_dns "${flags[@]}" -D_DEFAULT_SOURCE "${nina_inc[@]}" tests/nina_dns.c "$nina/nina_dns.c"
# The same with the results on the OS's heap and the registration (NINA_OS_DNS_OFFLOAD, as the
# Zephyr build compiles it).
run nina_dns_offload "${flags[@]}" -D_DEFAULT_SOURCE -DNINA_OS_DNS_OFFLOAD "${nina_inc[@]}" tests/nina_dns.c \
    "$nina/nina_dns.c"

# The NINA passthrough mode (nina_passthrough.c, which the test includes) on fakes of its two
# boundaries (nina_passthrough_bus.h: the scratch registers, the module's lines, the UART, the LED;
# nina_passthrough_os.h: the clock, the host's writes, the log): the request against the fatal
# error record of the same registers (compat/log/fault_record.c), DTR and RTS on the module's
# lines, the rate and the way out, the buffer from the UART's interrupt (also on two threads), the
# start, the data both ways with their counts, the tick and the way out's sequence.
run nina_passthrough "${flags[@]}" "${nina_inc[@]}" -Icompat/include tests/nina_passthrough.c \
    compat/log/fault_record.c

# The shell's subcommand dispatch with the Zephyr shell's output (compat/shell_cmd/subcmd.c: the
# kv, nina, ... tables of the NuttX build).
run subcmd "${flags[@]}" -Icompat/include tests/subcmd.c compat/shell_cmd/subcmd.c
# The same with the copy of Zephyr's fnmatch() (compat/subsys/portability, which the FreeRTOS
# build links: newlib has none) instead of the host's.
run subcmd_fnmatch "${flags[@]}" -Icompat/include tests/subcmd.c compat/shell_cmd/subcmd.c \
    compat/subsys/portability/posix/c_lib_ext/fnmatch.c
# The copies of Zephyr's getopt (compat/lib/utils/getopt, for the FreeRTOS build): short and long
# options, permutation, errors, and two states parsing two command lines interleaved, as two
# shell sessions do.
run sys_getopt "${flags[@]}" -D_DEFAULT_SOURCE -DCONFIG_GETOPT_LONG=1 -Itests/kv_fakes \
    -Itests/zephyr_fakes -Icompat/include -Icompat/lib/utils/getopt tests/sys_getopt.c \
    compat/lib/utils/getopt/getopt.c compat/lib/utils/getopt/getopt_long.c
# The shell engine's line editor (compat/shell_engine/cli.c, for the builds on the Pico SDK) on a
# model of an 80-column VT100 terminal: the bytes of each key, Tab with a fake source of
# candidates, lines over several rows and a full one, and random keys against the screen.
run cli "${flags[@]}" -Icompat/internal tests/cli.c compat/shell_engine/cli.c
# The RAM log's ring (compat/log/log_ring.c): the retained ring, dmesg pieces, line prefix and
# rate limit.  Then the RAM log on the ring (compat/log/log_ram.c, shared by the builds
# other than Zephyr's) on the host's part of its boundary (tests/log_ram_os_host): the lines of the
# LOG_* macros, the OS's raw bytes, the check at the start, the rate limit and the lock around the
# ring.  Each with the ring's size of the FreeRTOS and ThreadX builds (4096) and of the NuttX build (8192).
for size in 4096 8192; do
    run "log_ring_$size" "${flags[@]}" -DLOG_RAM_TEST_SIZE=$size -Itests/log_ram_os_host \
        -Icompat/include -Icompat/internal tests/log_ring.c compat/log/log_ring.c
    run "log_ram_$size" "${flags[@]}" -DLOG_RAM_TEST_SIZE=$size -Itests/log_ram_os_host \
        -Icompat/include -Icompat/internal -Icompat/port tests/log_ram.c compat/log/log_ram.c \
        compat/log/log_ring.c
done
# The CPU load arithmetic of the idle loop (compat/port/cpu_load.h).
run cpu_load "${flags[@]}" -Icompat/port tests/cpu_load.c
# The read of the RP2040's TIMER (chip/rp2040: rp2040_timer_us()) on scripted registers.
run rp2040_timer_us "${flags[@]}" -Ichip/rp2040/include tests/rp2040_timer_us.c
# The CPU column of "ps" (FreeRTOS) and "kernel ps" (Zephyr): each task's share since the
# previous list (shell/kernel/include/ps_interval.h).
run ps_interval "${flags[@]}" -Ishell/kernel/include tests/ps_interval.c
# The record of a fatal error that the FreeRTOS build keeps across its restart
# (compat/log/fault_record.c): the check, the watchdog scratch copy and the lines, the range
# check and the HardFault's exception frame (synthetic frames at both ends of a "RAM" followed by an
# unmapped page), the choice of the record at the next start.
run fault_record "${flags[@]}" -Icompat/include tests/fault_record.c compat/log/fault_record.c

# The hexadecimal conversions of the "kv" command (compat/lib/utils/hex.c, the copy of Zephyr's
# lib/utils/hex.c).
run hex "${flags[@]}" -Icompat/include tests/hex.c compat/lib/utils/hex.c
# The key-value area's helpers (compat/include/flash_kv.h): range checks, page writes, the check of
# what the area holds (Zephyr's NVS, the NuttX build's earlier format, erased, other).
run flash_kv "${flags[@]}" -Icompat/include tests/flash_kv.c
# The RP2040's part of the area's flash that the NuttX and FreeRTOS builds share
# (chip/rp2040/rp2040_flash_kv.c) on a fake of the build's flash operations (port/rp2040_flash_kv_os.h)
# and 8 KiB mapped at the area's uncached XIP address: the start and the linker script's bounds,
# every program and erase offset around the area, the reads, the messages.
run rp2040_flash_kv "${flags[@]}" -D_GNU_SOURCE -Itests/kv_fakes -Icompat/include -Icompat/port \
    -Ichip/rp2040/include -Ichip/rp2040/port tests/rp2040_flash_kv.c chip/rp2040/rp2040_flash_kv.c
# The key-value store (services/kv/kv_store.c, the Zephyr build's, with kv_store_wipe() of
# services/kv/port/generic/kv_store_wipe.c) on the copies of Zephyr's settings and NVS
# (compat/subsys, built as they are, without warnings, with the Zephyr build's Kconfig values
# of compat/include/zephyr_kv_config.h), the flash device and map of the area (compat/zephyr_flash_kv.c),
# on a fake flash (tests/kv_flash_fake.c) and the fake kernel: the bytes on the flash, reads,
# writes, limits, the keys a user may use, garbage collection, foreign data and the wipe, the
# device's refusals, a power loss at every flash operation of a sequence.  Its log and
# app_log_os.h are tests/kv_fakes and the test's own.
kvinc=(-D_GNU_SOURCE -Itests/kv_fakes -Itests/zephyr_fakes -Icompat/include
       -Icompat/port
       -Iservices/kv/include -Icompat/subsys/settings/include -Icompat/subsys/settings/src
       -Icompat/subsys/kvss/nvs -Itests)
kvobjs=()
for f in compat/subsys/kvss/nvs/nvs.c compat/subsys/settings/src/settings.c \
         compat/subsys/settings/src/settings_store.c compat/subsys/settings/src/settings_init.c \
         compat/subsys/settings/src/settings_nvs.c compat/subsys/crc/crc8_sw.c; do
    o="$out/kv_$(basename "$f" .c).o"
    cc -std=gnu17 -w -ffunction-sections -fdata-sections -include compat/include/zephyr_kv_config.h \
        "${kvinc[@]}" -c "$f" -o "$o"
    kvobjs+=("$o")
done
run kv_settings "${flags[@]}" -include compat/include/zephyr_kv_config.h "${kvinc[@]}" tests/kv_settings.c \
    tests/kv_flash_fake.c compat/zephyr_flash_kv.c services/kv/port/generic/kv_store_wipe.c \
    services/kv/kv_store.c \
    tests/zephyr_fakes/zephyr_kernel_host.c "${kvobjs[@]}"
# The Zephyr build's kv_store_wipe() (services/kv/port/zephyr/kv_store_wipe.c) on the same
# settings, NVS and fake flash, with flash_area_flatten() of Zephyr's flash map in the test:
# the whole partition, an empty store after it and after a restart, a failed erase, a partition
# that does not open.
run kv_store_wipe_zephyr "${flags[@]}" -include compat/include/zephyr_kv_config.h "${kvinc[@]}" \
    -I. tests/kv_store_wipe_zephyr.c tests/kv_flash_fake.c compat/zephyr_flash_kv.c \
    services/kv/kv_store.c tests/zephyr_fakes/zephyr_kernel_host.c "${kvobjs[@]}"

# The copies of Zephyr's files (v4.5.0) are unchanged: compared with the Zephyr tree when it is
# there (zephyr/zephyr, "west update").  wifi_credentials.c and
# wifi_credentials_backend_settings.c are copies with changes (see their headers);
# settings_nvs.c, getopt_long.c and wifi_credentials_shell.c are compared below with the
# tree's files and their local patches; the reduced copies of compat/net_offload are checked
# function by function below.
ztree=../zephyr/zephyr
if [[ -f $ztree/VERSION ]]; then
    grep -q '^VERSION_MAJOR = 4$' "$ztree/VERSION"
    grep -q '^VERSION_MINOR = 5$' "$ztree/VERSION"
    grep -q '^PATCHLEVEL = 0$' "$ztree/VERSION"
    for pair in \
        compat/subsys/kvss/nvs/nvs.c:subsys/kvss/nvs/nvs.c \
        compat/subsys/kvss/nvs/nvs_priv.h:subsys/kvss/nvs/nvs_priv.h \
        compat/subsys/settings/src/settings.c:subsys/settings/src/settings.c \
        compat/subsys/settings/src/settings_store.c:subsys/settings/src/settings_store.c \
        compat/subsys/settings/src/settings_init.c:subsys/settings/src/settings_init.c \
        compat/subsys/settings/src/settings_priv.h:subsys/settings/src/settings_priv.h \
        compat/subsys/settings/include/settings/settings_nvs.h:subsys/settings/include/settings/settings_nvs.h \
        compat/subsys/settings/include/settings/settings_file.h:subsys/settings/include/settings/settings_file.h \
        compat/subsys/crc/crc8_sw.c:subsys/crc/crc8_sw.c \
        compat/lib/utils/hex.c:lib/utils/hex.c \
        compat/include/zephyr/kvss/nvs.h:include/zephyr/kvss/nvs.h \
        compat/include/zephyr/settings/settings.h:include/zephyr/settings/settings.h \
        compat/include/zephyr/sys/slist.h:include/zephyr/sys/slist.h \
        compat/include/zephyr/sys/list_gen.h:include/zephyr/sys/list_gen.h \
        compat/subsys/portability/posix/c_lib_ext/fnmatch.c:subsys/portability/posix/c_lib_ext/fnmatch.c \
        compat/include/zephyr/posix/fnmatch.h:include/zephyr/posix/fnmatch.h \
        compat/lib/utils/getopt/getopt.c:lib/utils/getopt/getopt.c \
        compat/lib/utils/getopt/getopt_common.h:lib/utils/getopt/getopt_common.h \
        compat/lib/utils/getopt/README:lib/utils/getopt/README \
        compat/include/zephyr/sys/sys_getopt.h:include/zephyr/sys/sys_getopt.h; do
        cmp "${pair%%:*}" "$ztree/${pair#*:}"
    done
    # The reduced copies of the socket layer and descriptor table (compat/net_offload) against
    # Zephyr's files with the local patch 0011, applied here to the tree's HEAD in a scratch
    # directory as script/setup.sh applies it to the tree: each function of a copy is that text
    # but for those tests/net_offload_sync.py lists with their reasons.
    ztmp=$out/zephyr_net_offload
    mkdir -p "$ztmp"
    git -C "$ztree" archive HEAD include/zephyr/sys/fdtable.h lib/os/zvfs/zvfs_fdtable.c \
        lib/os/zvfs/zvfs_poll.c subsys/net/lib/sockets/sockets.c | tar -x -C "$ztmp"
    (cd "$ztmp" && git apply "$OLDPWD"/../zephyr/manifest/zephyr/patches/zephyr/0011-zvfs-*.patch)
    python3 tests/net_offload_sync.py "$ztmp" compat/net_offload > "$out/net_offload_sync.log" ||
        { cat "$out/net_offload_sync.log"; exit 1; }
    printf 'ok  zephyr_copies (20 files; net_offload: %d checks with patch 0011; Zephyr v4.5.0)\n' \
        "$(grep -c '^ok' "$out/net_offload_sync.log")"

    # The I2C core (drivers/i2c_dw) against the Zephyr build's driver, Zephyr's with the local
    # patch 0003 (made from the tree's HEAD and the patch): the definitions and values both
    # take, and the pairs of functions, whose differences must be those of
    # tests/i2c_dw_sync.expected (tests/i2c_dw_sync.py; --update rewrites it after an intended
    # change).  The Kconfig values and devicetree properties are checked too when the Zephyr
    # build is there.
    sync=(tests/i2c_dw_sync.py "$ztree" ../zephyr/manifest/zephyr/patches/zephyr/0003-i2c-dw-rp2040-fifo-and-dma.patch)
    zbuild=../zephyr/build/usb-console
    if [[ -f $zbuild/zephyr/.config && -f $zbuild/zephyr/zephyr.dts ]]; then
        sync+=(--build "$zbuild")
    fi
    python3 "${sync[@]}" > "$out/i2c_dw_sync.log"
    printf 'ok  i2c_dw_sync (%d checks; %s)\n' "$(grep -c '^ok' "$out/i2c_dw_sync.log")" \
        "$(grep -q '^skip' "$out/i2c_dw_sync.log" && printf 'no Zephyr build' || printf 'with the Zephyr build')"

    # The sensor shell is the file of the Zephyr build's patched tree: Zephyr's
    # drivers/sensor/sensor_shell.c with the local patches 0006 and 0021 (a value past the range
    # of long refused), applied here to the tree's HEAD in a scratch directory, as
    # script/setup.sh applies them to the tree, is byte for byte shell/sensor/sensor_shell.c (its
    # sensor_shell_os.h is per build).  The patch 0006 also names the processing thread of
    # sensor_shell_stream.c, which the patches 0018, 0019 and 0020 change further: that file with
    # the four applied is compat/sensor_shell_stream.c without its port note and with the OS's
    # processing callback.
    zpatches=../zephyr/manifest/zephyr/patches/zephyr
    ztmp=$out/zephyr_sensor_shell
    mkdir -p "$ztmp"
    git -C "$ztree" archive HEAD drivers/sensor/sensor_shell.c drivers/sensor/sensor_shell_stream.c |
        tar -x -C "$ztmp"
    (cd "$ztmp" && git apply --include='drivers/sensor/*' \
        "$OLDPWD/$zpatches"/0006-sensor-shell-*.patch \
        "$OLDPWD/$zpatches"/0018-sensor-shell-stream-*.patch \
        "$OLDPWD/$zpatches"/0019-shell-telnet-sensor-stream-*.patch \
        "$OLDPWD/$zpatches"/0020-sensor-shell-stream-*.patch \
        "$OLDPWD/$zpatches"/0021-sensor-shell-*.patch)
    cmp shell/sensor/sensor_shell.c "$ztmp/drivers/sensor/sensor_shell.c"
    sed -e '/^\/\* Port: a copy/,/^ \*\/$/d' \
        -e 's/sensor_shell_os_processing_callback(result/sensor_shell_processing_callback(result/' \
        compat/sensor_shell_stream.c | cmp - "$ztmp/drivers/sensor/sensor_shell_stream.c"
    printf 'ok  zephyr_sensor_shell_patched (patches 0006, 0018-0021)\n'

    # The I2C shell of the FreeRTOS build is the file of the Zephyr build's patched tree too:
    # Zephyr's drivers/i2c/i2c_shell.c with the local patches 0004 ("i2c scan" probes with
    # one-byte reads on a controller that cannot send a write of no bytes) and 0024 (a read
    # count below 1 or not a number refused), applied to the tree's HEAD in a scratch
    # directory, is byte for byte shell/i2c/i2c_shell.c.
    ztmp=$out/zephyr_i2c_shell
    mkdir -p "$ztmp"
    git -C "$ztree" archive HEAD drivers/i2c/i2c_shell.c | tar -x -C "$ztmp"
    (cd "$ztmp" && git apply --include='drivers/i2c/i2c_shell.c' \
        "$OLDPWD/$zpatches"/0004-i2c-shell-*.patch \
        "$OLDPWD/$zpatches"/0024-i2c-shell-*.patch)
    cmp shell/i2c/i2c_shell.c "$ztmp/drivers/i2c/i2c_shell.c"
    printf 'ok  zephyr_i2c_shell_patched (patches 0004, 0024)\n'

    # The settings on NVS: Zephyr's subsys/settings/src/settings_nvs.c with the local patch 0012
    # (the largest name ID in use checked, written once per load), applied to the tree's HEAD in a
    # scratch directory, is byte for byte compat/subsys/settings/src/settings_nvs.c.
    ztmp=$out/zephyr_settings_nvs
    mkdir -p "$ztmp"
    git -C "$ztree" archive HEAD subsys/settings/src/settings_nvs.c | tar -x -C "$ztmp"
    (cd "$ztmp" && git apply "$OLDPWD/$zpatches"/0012-settings-nvs-*.patch)
    cmp compat/subsys/settings/src/settings_nvs.c "$ztmp/subsys/settings/src/settings_nvs.c"
    printf 'ok  zephyr_settings_nvs_patched (patch 0012)\n'

    # getopt and "wifi cred": Zephyr's lib/utils/getopt/getopt_long.c and
    # subsys/net/lib/wifi_credentials/wifi_credentials_shell.c with the local patches 0013 (an
    # unknown long option named without its value), 0014 ("wifi cred add" checks the enterprise
    # fields against their arrays, -t sets the timeout), 0015 (SSIDs printed as text) and 0023 (a
    # passphrase warned about by the last -k), applied in that order to the tree's HEAD in a
    # scratch directory, are byte for byte the copies
    # compat/lib/utils/getopt/getopt_long.c and shell/wifi/wifi_credentials_shell.c; the
    # reduced "wifi" command shell/wifi/wifi_shell.c has the SSID function of the patched
    # subsys/net/l2/wifi/wifi_shell.c.
    ztmp=$out/zephyr_wifi_shell
    mkdir -p "$ztmp"
    git -C "$ztree" archive HEAD lib/utils/getopt/getopt_long.c subsys/net/l2/wifi/wifi_shell.c \
        subsys/net/lib/wifi_credentials/wifi_credentials_shell.c | tar -x -C "$ztmp"
    (cd "$ztmp" && for p in 0013-getopt-wifi-* 0014-wifi-credentials-shell-* 0015-wifi-shell-* \
        0023-wifi-shell-*; do
        git apply "$OLDPWD/$zpatches"/$p.patch
    done)
    cmp compat/lib/utils/getopt/getopt_long.c "$ztmp/lib/utils/getopt/getopt_long.c"
    cmp shell/wifi/wifi_credentials_shell.c \
        "$ztmp/subsys/net/lib/wifi_credentials/wifi_credentials_shell.c"
    ssid_txt='/^\/\* An SSID as text/,/^}/p'
    cmp <(sed -n "$ssid_txt" shell/wifi/wifi_shell.c) \
        <(sed -n "$ssid_txt" "$ztmp/subsys/net/l2/wifi/wifi_shell.c")
    [[ -n $(sed -n "$ssid_txt" shell/wifi/wifi_shell.c) ]]
    printf 'ok  zephyr_wifi_shell_patched (patches 0013, 0014, 0015, 0023)\n'
else
    printf 'skip zephyr_copies (no zephyr/zephyr: run west update)\n'
    printf 'skip i2c_dw_sync (no zephyr/zephyr: run west update)\n'
    printf 'skip zephyr_sensor_shell_patched (no zephyr/zephyr: run west update)\n'
    printf 'skip zephyr_i2c_shell_patched (no zephyr/zephyr: run west update)\n'
    printf 'skip zephyr_settings_nvs_patched (no zephyr/zephyr: run west update)\n'
    printf 'skip zephyr_wifi_shell_patched (no zephyr/zephyr: run west update)\n'
fi
