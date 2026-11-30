#!/usr/bin/env bash
# Build and run the host tests of the FreeRTOS build.  They need no board.
#
# - The tests of the sources shared with the Zephyr and NuttX builds
#   (common/tests/run.sh).
# - The test of the Zephyr compatibility layer's kernel part (the generic
#   one, common/compat/kernel_generic, on the FreeRTOS primitives;
#   common/tests/zephyr_kernel/zephyr_kernel_test.c on its
#   kernel_generic/zephyr_kernel_test_os.h and
#   freertos/tests/compat/zephyr_kernel_test_os_impl.h) on the FreeRTOS
#   POSIX port, which is in the kernel's tree (freertos/tests/compat).  Needs freertos/FreeRTOS-Kernel
#   (freertos/script/setup.sh) and the host's cc with POSIX threads.
# - On the same port: the shell (freertos/tests/shell) and the key-value
#   store with the board's flash boundary on fakes of the Pico SDK's flash
#   functions (freertos/tests/kv), and the NINA link's boundaries
#   (nina_bus_rp2040.c with nina_bus_dma_rp2040.c, and nina_os.c of the
#   core's FreeRTOS binding, common/drivers/nina/port/freertos) with the
#   shared core on fakes of the Pico SDK's GPIO, SPI, DMA, GPIO interrupt
#   and TIMER functions, at two
#   ticks (freertos/tests/nina), and I2C0's and I2C1's boundaries (the
#   core's FreeRTOS binding, common/drivers/i2c_dw/port/freertos, and the
#   layer's <zephyr/drivers/i2c.h>) with the shared core on fakes of the
#   Pico SDK's GPIO, reset, IRQ, sync, DMA and TIMER functions and of the
#   controllers' registers (freertos/tests/i2c_dw), and GPIO bank
#   0's boundary (common/compat/port/pico_sdk/gpio_os_rp2040.c) under the
#   layer's gpio0 and the LSM6DSO's FIFO interrupt on fakes of the Pico SDK's
#   GPIO and IRQ functions (freertos/tests/gpio), and the IMU service's
#   parts of the build (address conversions, hwinfo: freertos/tests/imu),
#   and the MQTT transport (common/services/imu/imu_raw_mqtt.c with the port's MQTT
#   client and its socket layer, the thread, on fake sockets and a fake
#   broker, about 20 s; then against the host's receiver, host/imu_host's
#   "imu-host check" on 127.0.0.1, about 30 s, skipped without
#   host/.venv: freertos/tests/mqtt), and the time synchronization
#   (common/services/time_sync/time_sync.c on the build's realtime clock, TIMER read and
#   thread, with fake sockets and a fake NTP server: freertos/tests/time_sync), and the
#   layer's socket part (the reduced copies of Zephyr's socket layer and descriptor table)
#   and k_heap on fake implementations (freertos/tests/sockets), and the sockets: the zsock_*()
#   calls on the NINA's Zephyr binding (common/drivers/nina/port/zephyr/nina_socket.c) and the
#   shared NINA core, a fake module and a fake clock (freertos/tests/socket), and Wi-Fi: the
#   interface, the net_mgmt events, the stored credentials (settings "wifi_cred/<n>"), the
#   reconnection, the "wifi" and "ifconfig" commands on a fake module (freertos/tests/wifi), and the
#   Telnet shell (common/compat/shell_engine/shell_telnet.c) and "zperf" (common/compat/zperf_iperf3.c) on the
#   host's sockets with the NINA's behaviour, driven over TCP on 127.0.0.1 by
#   freertos/tests/telnet/client.py (python3; with the host's iperf3, which is skipped when
#   missing) (freertos/tests/telnet, about 60 s), and the "sensor" command
#   (common/shell/sensor: sensor_shell.c with its OS part port/generic/sensor_shell_os.c, its processing thread and
#   "imu cal") on the shared LSM6DSO driver and a fake sensor, from two sessions
#   (freertos/tests/sensor_shell).  The gpio and sensor_shell tests use ST's register driver,
#   fetched when missing by common/drivers/lsm6dso/lsm6dso_STdC.cmake (skipped when it cannot be).
#   The tests of the shared code that needs no kernel, among them the tick's catch-up and the
#   idle pass's blink of the builds on the Pico SDK, are common/tests/run.sh's.
#
#   freertos/script/host_tests.sh        run them
#   freertos/script/host_tests.sh -v     also show the tests' output
set -euo pipefail
cd "$(dirname "$0")/.."

verbose=0
case "${1:-}" in
  "") ;;
  -v) verbose=1 ;;
  -h|--help) sed -n '2,53p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

../common/tests/run.sh

kernel=FreeRTOS-Kernel
posix=$kernel/portable/ThirdParty/GCC/Posix
[[ -f $posix/port.c ]] || { printf 'host_tests.sh: %s is missing; run freertos/script/setup.sh\n' "$posix" >&2; exit 1; }

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

# The test's FreeRTOSConfig.h and port header first, then the layer (FreeRTOS's part with the
# board's priorities_os.h, common/compat/port/freertos, the parts for an OS
# without its own and the generic kernel part's headers in common/compat/port/generic, its
# network part for an OS without a network stack, common/compat/net_offload/include, before
# the layer's headers common/compat/include, port and internal, as on the board) and the
# kernel.  The
# RP2040's TIMER read is common/chip's under tests/compat/rp2040_timer_us.h.
# common/compat/libc_net/include (the POSIX network headers newlib lacks) is added by the tests
# that need it, before the host's.  The shell's tests add the shell engine's backend
# (common/compat/port/generic) after their own directory (a test's OS parts first), and the
# shell's headers (common/shell: include/, the boundary in port/ and the part for an OS without
# its own in port/generic, zshell_os_impl.h); a test of a command adds the command's directories
# (common/shell/<command>: its include/, its boundary in port/ and its OS part).
shinc_dirs=(-I../common/shell/include -I../common/shell/port -I../common/shell/port/generic)
noff=../common/compat/net_offload
lnet=../common/compat/libc_net
seng=../common/compat/shell_engine
kgen=../common/compat/kernel_generic
inc=(-Itests/compat -I../common/compat/port/freertos -I../common/compat/port/generic -I"$noff/include"
     -I../common/compat/include -I../common/compat/port -I../common/compat/internal -I"$kernel/include" -I"$posix" -I"$posix/utils")
flags=(-std=gnu11 -O2 -g -pthread)
strict=(-Wall -Wextra -Werror)

# The kernel and its POSIX port, as they are (no warnings checked).
objs=()
for src in "$kernel/tasks.c" "$kernel/list.c" "$kernel/queue.c" "$kernel/portable/MemMang/heap_3.c" \
           "$posix/port.c" "$posix/utils/wait_for_event.c"; do
    obj="$out/kernel_$(basename "$src" .c).o"
    cc "${flags[@]}" -w "${inc[@]}" -c "$src" -o "$obj"
    objs+=("$obj")
done

# The shared sources with their prelude, as the board's build compiles them.
for src in ../common/compat/zephyr_init.c ../common/compat/zephyr_work.c \
           ../common/compat/zephyr_rtio_workq.c; do
    obj="$out/common_$(basename "$src" .c).o"
    cc "${flags[@]}" "${strict[@]}" "${inc[@]}" -include ../common/compat/port/generic/common_prelude.h \
        -c "$src" -o "$obj"
    objs+=("$obj")
done

for src in $kgen/zephyr_kernel.c $kgen/zephyr_mutex.c \
           ../common/tests/zephyr_kernel/zephyr_kernel_test.c tests/compat/main.c; do
    obj="$out/$(basename "$src" .c).o"
    cc "${flags[@]}" "${strict[@]}" "${inc[@]}" -I../common/tests/zephyr_kernel \
        -I../common/tests/zephyr_kernel/kernel_generic -c "$src" -o "$obj"
    objs+=("$obj")
done
cc "${flags[@]}" "${strict[@]}" "${inc[@]}" -DvApplicationTickHook=app_tick_hook \
    -c port/tick.c -o "$out/tick.o"
objs+=("$out/tick.o")

cc "${flags[@]}" "${objs[@]}" -o "$out/zephyr_kernel_test"
if (( verbose )); then
    timeout 120 "$out/zephyr_kernel_test"
else
    timeout 120 "$out/zephyr_kernel_test" >"$out/log" || { cat "$out/log"; exit 1; }
fi
printf 'ok  zephyr_kernel_test (the layer kernel, FreeRTOS POSIX port)\n'

# The shell (freertos/tests/shell): Tab completion of the commands on the line editor, two
# sessions at once on two consoles
# (each task's stdout, the shared zshell.c and subcmd.c, the copies of Zephyr's fnmatch() and
# getopt), the engine's "help" and the generic commands (common/shell/kernel/kernel_shell.c, with the
# test's kernel_shell_os_impl.h before the command's boundary common/shell/kernel/port) and the
# serial session (shell_serial.c, on the test's console transport), on the same kernel and layer
# objects.
shinc=(-Itests/shell -I../common/compat/port/generic "${shinc_dirs[@]}" -I../common/shell/kernel/port
       -I../common/compat/lib/utils/getopt
       -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -U_FORTIFY_SOURCE -ffunction-sections
       -fdata-sections)
shobjs=()
for src in $seng/cli.c $seng/getopt_state.c $seng/shell_console.c \
           $seng/shell_engine.c $seng/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c \
           tests/shell/main.c ../common/shell/zshell.c ../common/shell/subcmd.c \
           ../common/shell/kernel/kernel_shell.c ../common/compat/log/fault_record.c \
           ../common/compat/port/pico_sdk/zephyr_sys_clock.c $seng/shell_serial.c \
           ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c \
           ../common/compat/lib/utils/getopt/getopt.c ../common/compat/lib/utils/getopt/getopt_long.c; do
    obj="$out/shell_$(basename "$src" .c).o"
    alloc=()
    case $src in
        *zshell.c|*shell_console.c|*shell_engine.c) alloc=(-Dcalloc=test_calloc -Dmalloc=test_malloc -Dfree=test_free) ;;
    esac
    cc "${flags[@]}" "${strict[@]}" "${shinc[@]}" "${inc[@]}" "${alloc[@]}" -c "$src" -o "$obj"
    shobjs+=("$obj")
done
wraps=()
for f in printf vprintf puts putchar fputs fwrite fputc putc fprintf vfprintf fflush; do
    wraps+=("-Wl,--wrap=$f")
done
kernobjs=()
for o in "${objs[@]}"; do
    [[ $(basename "$o") == zephyr_kernel_test.o || $(basename "$o") == main.o ]] || kernobjs+=("$o")
done
cc "${flags[@]}" -Wl,--gc-sections "${wraps[@]}" "${kernobjs[@]}" "${shobjs[@]}" -o "$out/shell"
if (( verbose )); then
    timeout 60 "$out/shell"
else
    timeout 60 "$out/shell" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  shell (Tab completion, two sessions, generic commands, serial session, FreeRTOS POSIX port)\n'

# The key-value store (freertos/tests/kv): the board's flash boundary (the RP2040's shared part,
# common/chip/rp2040/rp2040_flash_kv.c, on common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c) on fakes of the Pico
# SDK's flash functions (tests/kv/pico_fake), under the shared store as the
# board builds it (common/services/kv: kv_store.c, port/generic/kv_store_wipe.c,
# common/services/kv/port/pico_sdk/kv_store.cmake; zephyr_flash_kv.c, the copies of Zephyr's
# settings and NVS with their options, common/compat/port/pico_sdk/kv.cmake; the RP2040's part
# without the prelude, as the board builds it) and its "kv" command (common/shell/kv/kv_shell.c
# with hex.c, common/shell/kv/port/pico_sdk/kv_shell.cmake), on the same kernel and layer
# objects.
kvinc=(-D_GNU_SOURCE -DPICO_FLASH_ASSUME_CORE1_SAFE=1 -DZ_SHELL_CMD_ROOT_GLOBAL -Itests/kv/pico_fake
       -I../common/chip/rp2040/include -I../common/chip/rp2040/port -I../common/compat/port/generic
       -I../common/services/kv/include -I../common/shell/kv/port/generic
       -I../common/compat/subsys/settings/include
       -I../common/compat/subsys/settings/src -ffunction-sections -fdata-sections)
kvconfig=(-include ../common/compat/include/zephyr_kv_config.h -Wno-undef)
kvobjs=()
for src in ../common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c ../common/chip/rp2040/rp2040_flash_kv.c tests/kv/main.c \
           ../common/services/kv/kv_store.c ../common/services/kv/port/generic/kv_store_wipe.c \
           ../common/shell/kv/kv_shell.c ../common/compat/zephyr_flash_kv.c \
           ../common/compat/lib/utils/hex.c ../common/compat/subsys/settings/src/settings.c \
           ../common/compat/subsys/settings/src/settings_store.c \
           ../common/compat/subsys/settings/src/settings_init.c \
           ../common/compat/subsys/settings/src/settings_nvs.c \
           ../common/compat/subsys/crc/crc8_sw.c ../common/compat/subsys/kvss/nvs/nvs.c; do
    obj="$out/kv_$(basename "$src" .c).o"
    extra=()
    case $src in
        ../common/chip/*) ;;
        ../common/*/port/pico_sdk/*) ;;
        ../common/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
    esac
    case $src in
        */subsys/*) extra+=("${kvconfig[@]}") ;;
    esac
    case $src in
        */nvs.c) extra+=(-Wno-format -Wno-sign-compare -Wno-unused-parameter) ;;
    esac
    cc "${flags[@]}" "${strict[@]}" "${kvinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
    kvobjs+=("$obj")
done
cc "${flags[@]}" -Wl,--gc-sections "${kernobjs[@]}" "${kvobjs[@]}" -o "$out/kv"
if (( verbose )); then
    timeout 120 "$out/kv"
else
    timeout 120 "$out/kv" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  kv (flash boundary and store, FreeRTOS POSIX port)\n'

# The NINA link (freertos/tests/nina: main.c, which threadx/script/host_tests.sh builds too, on
# FreeRTOS's part of the test, nina_test_os.c): the board's boundaries of the shared core (the core's
# FreeRTOS binding in common/drivers/nina/port/freertos: nina_bus_rp2040.c with its long
# transfers by DMA, nina_bus_dma_rp2040.c, whose messages go to the test (tests/nina/log_fake),
# and nina_os.c with its waits on READY's and the IRQ line's edge interrupts and its own raw
# handler of IO_IRQ_BANK0) on fakes of the Pico SDK's DMA, GPIO, GPIO interrupt, IRQ, reset,
# SPI and TIMER functions (tests/nina/pico_fake), under the shared core (nina_proto.c and nina_wait.c of
# common/drivers/nina/internal, with the prelude, as common/drivers/nina/port/pico_sdk/nina.cmake builds them), on a
# kernel of its own and no
# compatibility layer (of its include directories only FreeRTOS's part, for the board's
# priorities_os.h that the test's FreeRTOSConfig.h reads).  Twice: with the board's 1 ms
# tick, and with a 4 ms one (configTICK_RATE_HZ 250); both times the tick count starts 5 s before
# it wraps (configINITIAL_TICK_COUNT) and the fake TIMER 4.5 s before its low word wraps.
ninainc=(-Itests/nina/pico_fake -Itests/nina/log_fake -I../common/drivers/nina/include
         -I../common/drivers/nina/internal -I../common/drivers/nina/port
         -I../common/drivers/nina/port/freertos -I../common/drivers/nina/port/pico_sdk
         -Itests/compat -I../common/compat/port/freertos -I"$kernel/include" -I"$posix" -I"$posix/utils")
for hz in 1000 250; do
    ninadefs=(-DconfigTICK_RATE_HZ=$hz "-DconfigINITIAL_TICK_COUNT=((TickType_t)0 - 5 * $hz)"
              "-DTEST_TIMER_START_US=((UINT64_C(1) << 32) - 4500000)")
    ninaobjs=()
    for src in "$kernel/tasks.c" "$kernel/list.c" "$kernel/queue.c" \
               "$kernel/portable/MemMang/heap_3.c" "$posix/port.c" "$posix/utils/wait_for_event.c"; do
        obj="$out/nina${hz}_kernel_$(basename "$src" .c).o"
        cc "${flags[@]}" -w "${ninainc[@]}" "${ninadefs[@]}" -c "$src" -o "$obj"
        ninaobjs+=("$obj")
    done
    for src in ../common/drivers/nina/port/pico_sdk/nina_bus_rp2040.c \
               ../common/drivers/nina/port/pico_sdk/nina_bus_dma_rp2040.c \
               ../common/drivers/nina/port/freertos/nina_os.c tests/nina/main.c tests/nina/nina_test_os.c \
               ../common/drivers/nina/internal/nina_proto.c ../common/drivers/nina/internal/nina_wait.c; do
        obj="$out/nina${hz}_$(basename "$src" .c).o"
        extra=()
        case $src in
            ../common/drivers/nina/internal/nina_*.c) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
        esac
        cc "${flags[@]}" "${strict[@]}" "${ninainc[@]}" "${ninadefs[@]}" \
            "${extra[@]}" -c "$src" -o "$obj"
        ninaobjs+=("$obj")
    done
    # The windows before the waits' blocks (tests/nina/nina_test_os.c).
    cc "${flags[@]}" -Wl,--wrap=ulTaskGenericNotifyTake -Wl,--wrap=xQueueSemaphoreTake \
        "${ninaobjs[@]}" -o "$out/nina$hz"
    if (( verbose )); then
        timeout 60 "$out/nina$hz"
    else
        timeout 60 "$out/nina$hz" >"$out/log" || { cat "$out/log"; exit 1; }
    fi
    printf 'ok  nina (SPI and line boundary with its DMA, FreeRTOS binding: READY and event interrupts, locks, sleeps, clock; %s Hz tick, FreeRTOS POSIX port)\n' "$hz"
done

# I2C0 and I2C1 (freertos/tests/i2c_dw: main.c, which threadx/script/host_tests.sh builds too,
# on FreeRTOS's part of the test, i2c_dw_test_os.c): the shared core's FreeRTOS binding
# (common/drivers/i2c_dw/port/freertos: i2c_dw_os_impl.h, i2c_dw_instance.h with the devices
# i2c0 and i2c1 and their Zephyr I2C API, i2c_dw_dma_os_rp2040.c with the DMA reads' channels;
# common/compat/port/generic/zephyr/drivers/i2c.h) on fakes of the Pico SDK's GPIO, reset, IRQ, sync, DMA
# and TIMER functions and of the controllers' and the DMA's registers (tests/i2c_dw/pico_fake),
# under the shared core (common/drivers/i2c_dw/i2c_dw.c, through tests/i2c_dw/i2c_dw_core.c,
# which gives the test the core's static command words, with the prelude, as
# common/drivers/i2c_dw/port/pico_sdk/i2c_dw.cmake builds it), with the "i2c" command on it (the copy of Zephyr's
# I2C shell, common/shell/i2c/i2c_shell.c, with its options and warnings as
# common/shell/i2c/port/pico_sdk/i2c_shell.cmake builds it, on the shared zshell.c, subcmd.c, the layer's
# devices zephyr_device.c and the test's shell backend tests/i2c_dw/zshell_os_impl.h), on the
# same kernel and layer objects.  Twice: as the
# default build (i2c0 only, CONFIG_I2C_DW_I2C0), and with CONFIG_I2C_DW_I2C1 too
# (-DI2C_DW_I2C1=ON), whose run adds the tests of i2c1.  The host's cc reports -Wsign-compare
# for two MIN()s of i2c_dw.c (an int count and a uint32_t one, as in Zephyr's i2c_dw.c; the
# board's arm-none-eabi-gcc 15.2 with the same -Wextra does not).
i2cdir=../common/drivers/i2c_dw
i2cinc=(-Itests/i2c_dw/pico_fake -I"$i2cdir" -I"$i2cdir/include" -I"$i2cdir/internal"
        -I"$i2cdir/port" -I"$i2cdir/port/freertos"
        -I"$i2cdir/port/pico_sdk")
for variant in i2c0 i2c1; do
    i2cdefs=(-DCONFIG_I2C_DW_I2C0=1)
    [[ $variant == i2c1 ]] && i2cdefs+=(-DCONFIG_I2C_DW_I2C1=1)
    i2cobjs=()
    for src in "$i2cdir/port/pico_sdk/i2c_dw_dma_os_rp2040.c" tests/i2c_dw/main.c \
               tests/i2c_dw/i2c_dw_test_os.c tests/i2c_dw/i2c_dw_core.c ../common/shell/i2c/i2c_shell.c \
               ../common/shell/zshell.c ../common/shell/subcmd.c ../common/compat/zephyr_device.c \
               ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c; do
        obj="$out/i2c_${variant}_$(basename "$src" .c).o"
        extra=()
        case $src in
            */i2c_dw_core.c) extra=(-include ../common/compat/port/generic/common_prelude.h -Wno-sign-compare) ;;
            */i2c_shell.c) extra=(-include ../common/compat/port/generic/common_prelude.h -Wno-sign-compare
                                  -Wno-unused-parameter -DCONFIG_I2C_SHELL_BUFFER_SIZE=64
                                  -DCONFIG_LOG_DEFAULT_LEVEL=3) ;;
            */zshell.c) extra=(-Dcalloc=test_calloc -Dfree=test_free) ;;
        esac
        cc "${flags[@]}" "${strict[@]}" "${i2cdefs[@]}" -Itests/i2c_dw -I../common/compat/port/generic "${shinc_dirs[@]}" \
            -DZ_SHELL_CMD_ROOT_GLOBAL "${i2cinc[@]}" "${inc[@]}" "${extra[@]}" \
            -c "$src" -o "$obj"
        i2cobjs+=("$obj")
    done
    # The test keeps each write of CHAN_ABORT through the stop of the DMA part (main.c), and
    # gives a semaphore between a wait's look at its count and its block through the tick
    # count's read there (i2c_dw_test_os.c).
    cc "${flags[@]}" -Wl,--wrap=i2c_dw_dma_os_stop -Wl,--wrap=xTaskGetTickCount \
        "${kernobjs[@]}" "${i2cobjs[@]}" \
        -o "$out/i2c_dw_$variant"
    if (( verbose )); then
        timeout 60 "$out/i2c_dw_$variant"
    else
        timeout 60 "$out/i2c_dw_$variant" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
    fi
done
printf 'ok  i2c_dw (I2C0 and I2C1 boundaries and devices, DMA reads on the Pico SDK DMA, Zephyr I2C API, "i2c" command, FreeRTOS POSIX port)\n'

# GPIO bank 0 (freertos/tests/gpio): the board's boundary of the layer's gpio0
# (common/compat/port/pico_sdk/gpio_os_rp2040.c) on fakes of the Pico SDK's GPIO and IRQ functions
# (tests/gpio/pico_fake), under common/compat/zephyr_gpio.c and zephyr_device.c and the LSM6DSO's
# INT1 line (the driver's OS part on Zephyr, common/drivers/lsm6dso/port/zephyr/lsm6dso_os.c,
# which the test includes; with ST's lsm6dso_reg.h for the driver's headers;
# the stream's work queue, which the test does not start, is left out by --gc-sections), with
# the prelude and CONFIG_LSM6DSO_STREAM as common/drivers/lsm6dso/port/pico_sdk/lsm6dso.cmake builds them; the
# layer's start (common/compat/zephyr_init.c) again with that option (zephyr_compat_initialize()
# starts gpio0), on the same kernel objects.
# ST's register driver (lsm6dso_reg.c, lsm6dso_reg.h) for this test and sensor_shell below:
# fetched into common/drivers/lsm6dso/lsm6dso_STdC when missing, as the build does.
stdc=../common/drivers/lsm6dso/lsm6dso_STdC
if cmake -P ../common/drivers/lsm6dso/lsm6dso_STdC.cmake; then
    have_stdc=1
else
    have_stdc=0
fi
if (( have_stdc )); then
    lsm=../common/drivers/lsm6dso
    gpioinc=(-Itests/gpio/pico_fake -I$lsm/include -I$lsm/internal -I$lsm/port -I$lsm/port/pico_sdk
             -I$lsm/port/zephyr -I../common/drivers/stmemsc -I$stdc
             -DCONFIG_LSM6DSO_STREAM=1 -ffunction-sections -fdata-sections)
    gpioobjs=()
    for src in ../common/compat/port/pico_sdk/gpio_os_rp2040.c ../common/compat/zephyr_init.c tests/gpio/main.c \
               ../common/compat/zephyr_gpio.c ../common/compat/zephyr_device.c; do
        obj="$out/gpio_$(basename "$src" .c).o"
        extra=()
        case $src in
            ../common/*/port/pico_sdk/*) ;;
            ../common/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
            tests/gpio/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
        esac
        cc "${flags[@]}" "${strict[@]}" "${gpioinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
        gpioobjs+=("$obj")
    done
    gpiokern=()
    for o in "${kernobjs[@]}"; do
        [[ $(basename "$o") == common_zephyr_init.o ]] || gpiokern+=("$o")
    done
    cc "${flags[@]}" -Wl,--gc-sections "${gpiokern[@]}" "${gpioobjs[@]}" -o "$out/gpio"
    if (( verbose )); then
        timeout 60 "$out/gpio"
    else
        timeout 60 "$out/gpio" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
    fi
    printf 'ok  gpio (GPIO bank 0 boundary, gpio0, FIFO interrupt, FreeRTOS POSIX port)\n'
else
    printf 'skip gpio (lsm6dso_reg.h could not be fetched: see the message above)\n'
fi

# The IMU service's FreeRTOS parts (freertos/tests/imu): the address conversions
# (common/compat/libc_net/inet.c, the layer's <zephyr/net/socket.h> on
# common/compat/libc_net/include) and
# hwinfo_get_device_id() (common/compat/port/pico_sdk/zephyr_hwinfo.c) on a fake of
# pico_get_unique_board_id(), on the same kernel and layer objects.  tests/imu/fake
# (pico/unique_id.h) comes first.
imuinc=(-Itests/imu/fake -I$lnet/include)
imuobjs=()
for src in $lnet/inet.c ../common/compat/port/pico_sdk/zephyr_hwinfo.c tests/imu/main.c; do
    obj="$out/imu_$(basename "$src" .c).o"
    cc "${flags[@]}" "${strict[@]}" "${imuinc[@]}" "${inc[@]}" -c "$src" -o "$obj"
    imuobjs+=("$obj")
done
cc "${flags[@]}" "${kernobjs[@]}" "${imuobjs[@]}" -o "$out/imu"
if (( verbose )); then
    timeout 60 "$out/imu"
else
    timeout 60 "$out/imu" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  imu (address conversions, hwinfo, FreeRTOS POSIX port)\n'

# The MQTT transport (freertos/tests/mqtt): the shared common/services/imu/imu_raw_mqtt.c with its
# JSON messages (imu_raw_status.c), the port's MQTT client (internal/mqtt_min.c, with
# -Wno-sign-compare) and its socket layer (internal/mqtt_min_sock.c), the queue and the
# packets (internal/imu_raw_queue.c, internal/imu_raw_packet.c), with the prelude, as
# common/services/imu/port/pico_sdk/imu.cmake builds them, on the build's
# interface (common/compat/net_offload/zephyr_net_if.c), fake zsock_*() calls with the NINA's
# waits and a fake broker (tests/mqtt/main.c), on the same kernel and layer objects: the thread, the
# connection, the messages, the intervals, congestion, failures, CONNACK, the stop.  It waits
# for the real intervals: about 20 s.
cimu=../common/services/imu
mqttsrcs=($noff/zephyr_net_if.c $cimu/imu_raw_mqtt.c $cimu/imu_raw_status.c
          $cimu/internal/mqtt_min.c $cimu/internal/mqtt_min_sock.c
          $cimu/internal/imu_raw_queue.c $cimu/internal/imu_raw_packet.c)
imuinc_svc=(-I$cimu/include -I$cimu/internal)
mqttinc=(-I$lnet/include "${imuinc_svc[@]}")
mqttobjs=()
for src in tests/mqtt/main.c $lnet/inet.c "${mqttsrcs[@]}"; do
    obj="$out/mqtt_$(basename "$src" .c).o"
    extra=()
    case $src in
        $noff/*|$lnet/*) ;;
        ../common/*/port/pico_sdk/*) ;;
        ../common/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
    esac
    case $src in
        */mqtt_min.c) extra+=(-Wno-sign-compare) ;;
    esac
    cc "${flags[@]}" "${strict[@]}" "${mqttinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
    mqttobjs+=("$obj")
done
cc "${flags[@]}" "${kernobjs[@]}" "${mqttobjs[@]}" -o "$out/mqtt"
if (( verbose )); then
    timeout 90 "$out/mqtt"
else
    timeout 90 "$out/mqtt" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  mqtt (thread, connection, messages, congestion, failures, stop, FreeRTOS POSIX port)\n'

# The same transport against the host's receiver (tests/mqtt/live.c, live.py): the sources
# above on the zsock_*() calls of tests/telnet/host_sock.c (the host's sockets with the NINA's
# limits and waits) and the host's network headers, sending to "imu-host check"
# (host/.venv/bin/imu-host, host/README.md) on 127.0.0.1 and a free port other than 18830: all
# batches, a receiver that stops reading (the board's queue fills and drops, the receiver's
# missing batches are the dropped ones), a receiver that drops the connection (reconnection).
# About 30 s.  Skipped without host/.venv or python3.
imuhost=../host/.venv/bin/imu-host
if [[ -x $imuhost ]] && command -v python3 >/dev/null; then
    liveinc=(-D_GNU_SOURCE -Itests/telnet "${imuinc_svc[@]}")
    liveobjs=()
    for src in tests/mqtt/live.c tests/telnet/host_sock.c "${mqttsrcs[@]}"; do
        obj="$out/live_$(basename "$src" .c).o"
        extra=()
        case $src in
            $noff/*) ;;
            ../common/*/port/pico_sdk/*) ;;
            ../common/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
        esac
        case $src in
            */mqtt_min.c) extra+=(-Wno-sign-compare) ;;
        esac
        cc "${flags[@]}" "${strict[@]}" "${liveinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
        liveobjs+=("$obj")
    done
    cc "${flags[@]}" "${kernobjs[@]}" "${liveobjs[@]}" -o "$out/mqtt_live"
    if (( verbose )); then
        timeout 180 python3 tests/mqtt/live.py "$out/mqtt_live" "$imuhost" -v
    else
        timeout 180 python3 tests/mqtt/live.py "$out/mqtt_live" "$imuhost" >"$out/log" 2>&1 ||
            { cat "$out/log"; exit 1; }
    fi
    printf 'ok  mqtt live (against imu-host check on 127.0.0.1: all batches, stall, drop)\n'
else
    printf 'skip mqtt live (no host/.venv/bin/imu-host or python3)\n'
fi

# The time synchronization (freertos/tests/time_sync): the shared
# common/services/time_sync/time_sync.c and internal/time_offset.c with the prelude, as its
# port/pico_sdk/time_sync.cmake builds them, and the "ntp" command (common/shell/ntp/ntp_shell.c),
# on the build's realtime
# clock (common/compat/port/pico_sdk/zephyr_sys_clock.c), interface (common/compat/net_offload/zephyr_net_if.c)
# and net_mgmt events (common/compat/zephyr_net_mgmt.c with the "net_mgmt" thread), the build's
# shell on a console that captures, fake zsock_*() calls with a fake NTP server, and the TIMER's
# registers on the test port's clock (tests/compat/rp2040_timer_us.h, under common/chip's
# read), on the same kernel and layer objects.  It waits for the real intervals (2 s): about 12 s.
tsinc=(-DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -U_FORTIFY_SOURCE
       -Itests/shell -I../common/compat/port/generic -I$lnet/include "${shinc_dirs[@]}"
       -I../common/compat/lib/utils/getopt -I../common/services/time_sync/include
       -I../common/services/time_sync/internal -ffunction-sections -fdata-sections)
tsobjs=()
for src in tests/time_sync/main.c ../common/compat/port/pico_sdk/zephyr_sys_clock.c $noff/zephyr_net_if.c \
           $lnet/inet.c $seng/getopt_state.c $seng/shell_console.c \
           $seng/shell_engine.c $seng/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c \
           ../common/shell/zshell.c ../common/shell/subcmd.c \
           ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c \
           ../common/compat/lib/utils/getopt/getopt.c ../common/compat/lib/utils/getopt/getopt_long.c \
           ../common/services/time_sync/time_sync.c ../common/services/time_sync/internal/time_offset.c \
           ../common/shell/ntp/ntp_shell.c ../common/compat/zephyr_net_mgmt.c; do
    obj="$out/time_sync_$(basename "$src" .c).o"
    extra=()
    case $src in
        ../common/shell/ntp/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
        ../common/shell/*|*/fnmatch.c|*/getopt*.c|$noff/*|$lnet/*) ;;
        ../common/*/port/pico_sdk/*) ;;
        ../common/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
    esac
    case $src in
        *zshell.c|*shell_console.c|*shell_engine.c) extra+=(-Dcalloc=test_calloc -Dmalloc=test_malloc -Dfree=test_free) ;;
    esac
    cc "${flags[@]}" "${strict[@]}" "${tsinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
    tsobjs+=("$obj")
done
cc "${flags[@]}" -Wl,--gc-sections "${wraps[@]}" "${kernobjs[@]}" "${tsobjs[@]}" -o "$out/time_sync"
if (( verbose )); then
    timeout 60 "$out/time_sync"
else
    timeout 60 "$out/time_sync" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  time_sync (realtime clock, TIMER read, thread, NTP exchanges, ntp status, FreeRTOS POSIX port)\n'

# The layer's socket part (freertos/tests/sockets): the reduced copies of Zephyr's socket layer
# and descriptor table (common/compat/net_offload: subsys/net/lib/sockets, lib/os/zvfs, with
# -Wno-sign-compare as common/compat/port/pico_sdk/compat.cmake builds them) and k_heap
# (common/compat/zephyr_heap.c, with the prelude, as on the board), on fake socket implementations registered with
# NET_SOCKET_REGISTER() and NET_SOCKET_OFFLOAD_REGISTER() and the host linker's section of them
# (tests/sockets/net_socket_register.ld), on the same kernel and layer objects: the descriptor
# table, the list of implementations, the dispatch of every call, fcntl, poll, the resolver.
socksrcs=($noff/subsys/net/lib/sockets/sockets.c $noff/subsys/net/lib/sockets/getaddrinfo.c
          $noff/subsys/net/lib/sockets/socket_offload.c $noff/lib/os/zvfs/zvfs_fdtable.c
          $noff/lib/os/zvfs/zvfs_poll.c ../common/compat/zephyr_heap.c)
sockld=(-Wl,-T,tests/sockets/net_socket_register.ld)
layerobjs=()
for src in tests/sockets/main.c "${socksrcs[@]}"; do
    obj="$out/sockets_$(basename "$src" .c).o"
    extra=()
    case $src in
        */subsys/*|*/lib/os/*) extra=(-Wno-sign-compare) ;;
        ../common/compat/zephyr_heap.c) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
    esac
    cc "${flags[@]}" "${strict[@]}" -I$lnet/include "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
    layerobjs+=("$obj")
done
cc "${flags[@]}" "${sockld[@]}" "${kernobjs[@]}" "${layerobjs[@]}" -o "$out/sockets"
if (( verbose )); then
    timeout 60 "$out/sockets"
else
    timeout 60 "$out/sockets" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  sockets (descriptor table, implementations, dispatch, fcntl, poll, resolver, k_heap, FreeRTOS POSIX port)\n'

# The sockets (freertos/tests/socket): the NINA's Zephyr binding
# (../common/drivers/nina/port/zephyr/nina_socket.c: the offload, its wait loops, its resolver on its
# k_heap) on the layer's socket part as above and on the shared core
# (common/drivers/nina/nina_sock.c, nina_dns.c, internal/nina_wait.c), with the prelude and
# NINA_OS_DNS_OFFLOAD, as common/drivers/nina/port/pico_sdk/nina.cmake builds them, and the address conversions
# (common/compat/libc_net/inet.c), on a fake module and a fake clock (the test's
# nina_proto_request(), nina_os.h, and the binding's k_uptime_get() and k_sleep() through
# -Wl,--wrap), on the same kernel and layer objects.  common/compat/libc_net/include (newlib's
# missing network headers) comes before the host's.
sockinc=(-I$lnet/include -I../common/drivers/nina/include -I../common/drivers/nina/internal
         -I../common/drivers/nina/port)
sockobjs=()
for src in ../common/drivers/nina/port/zephyr/nina_socket.c $lnet/inet.c tests/socket/main.c \
           ../common/drivers/nina/nina_sock.c ../common/drivers/nina/nina_dns.c \
           ../common/drivers/nina/internal/nina_wait.c "${socksrcs[@]}"; do
    obj="$out/socket_$(basename "$src" .c).o"
    extra=()
    case $src in
        $noff/subsys/*|$noff/lib/os/*) extra=(-Wno-sign-compare) ;;
        $noff/*|$lnet/*) ;;
        ../common/*/port/pico_sdk/*) ;;
        ../common/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
    esac
    case $src in
        */nina_socket.c|*/nina_sock.c|*/nina_dns.c) extra+=(-DNINA_OS_DNS_OFFLOAD) ;;
    esac
    cc "${flags[@]}" "${strict[@]}" "${sockinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
    sockobjs+=("$obj")
done
cc "${flags[@]}" "${sockld[@]}" -Wl,--wrap=k_uptime_get -Wl,--wrap=k_sleep "${kernobjs[@]}" \
    "${sockobjs[@]}" -o "$out/socket"
if (( verbose )); then
    timeout 60 "$out/socket"
else
    timeout 60 "$out/socket" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  socket (descriptors, wait loops, options, poll, resolver, FreeRTOS POSIX port)\n'

# Wi-Fi (freertos/tests/wifi): the build's network parts (common/compat/net_offload/
# zephyr_net_if.c, zephyr_net_init.c) under the shared ones as
# common/compat/port/pico_sdk/wifi.cmake builds them (the NINA core's Wi-Fi operations common/drivers/nina/
# nina_wifi.c and its Zephyr binding common/drivers/nina/port/zephyr/nina_net.c, the
# layer's net_mgmt and Wi-Fi requests, the stored credentials and their settings backend, the
# "wifi" command and the copy of Zephyr's wifi_credentials_shell.c, with the prelude,
# CONFIG_WIFI_CREDENTIALS and the same per-file options), the Wi-Fi profile as
# common/services/wifi_profile/port/pico_sdk/wifi_profile.cmake builds it, and the "ifconfig"
# command (common/shell/net/ifconfig_shell.c), on the store and the
# copies of Zephyr's settings and NVS over the shared fake flash (common/tests/kv_flash_fake.c),
# the build's shell on a console that captures, and a fake module (the test's nina_proto_request());
# on the same kernel and layer objects.  It waits for the driver's and the profile's real
# delays (the link monitor's 2 s, the reconnection's 4 s): about 45 s.  The scans with the
# firmware's capability bits (a fake nina_proto_probe_capabilities()): the link kept, the asynchronous
# scan and its failures, a loss of the link during the scan.
wifiinc=(-D_GNU_SOURCE -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -DCONFIG_WIFI_CREDENTIALS=1
         -U_FORTIFY_SOURCE -Itests/shell -I../common/compat/port/generic
         "${shinc_dirs[@]}" -I../common/compat/lib/utils/getopt -I../common/drivers/nina/include
         -I../common/drivers/nina/internal -I../common/drivers/nina/port
         -I../common/services/wifi_profile/include -I../common/services/wifi_profile/port/generic
         -I../common/services/kv/include
         -I../common/tests -I../common/compat/subsys/settings/include
         -I../common/compat/subsys/settings/src -ffunction-sections -fdata-sections)
wifiobjs=()
for src in $noff/zephyr_net_if.c $noff/zephyr_net_init.c ../common/shell/net/ifconfig_shell.c \
           tests/wifi/main.c \
           $seng/cli.c $seng/getopt_state.c $seng/shell_console.c \
           $seng/shell_engine.c $seng/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c \
           ../common/shell/zshell.c ../common/shell/subcmd.c \
           ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c \
           ../common/compat/lib/utils/getopt/getopt.c ../common/compat/lib/utils/getopt/getopt_long.c \
           ../common/drivers/nina/nina_wifi.c ../common/drivers/nina/port/zephyr/nina_net.c \
           ../common/compat/zephyr_net_mgmt.c \
           ../common/compat/zephyr_wifi_mgmt.c ../common/compat/zephyr_wifi_utils.c \
           ../common/compat/wifi_credentials.c ../common/compat/wifi_credentials_backend_settings.c \
           ../common/services/wifi_profile/wifi_profile.c ../common/compat/zephyr_wifi_shell.c \
           ../common/compat/subsys/net/lib/wifi_credentials/wifi_credentials_shell.c \
           ../common/tests/kv_flash_fake.c ../common/services/kv/kv_store.c \
           ../common/services/kv/port/generic/kv_store_wipe.c ../common/compat/zephyr_flash_kv.c \
           ../common/compat/subsys/settings/src/settings.c \
           ../common/compat/subsys/settings/src/settings_store.c \
           ../common/compat/subsys/settings/src/settings_init.c \
           ../common/compat/subsys/settings/src/settings_nvs.c \
           ../common/compat/subsys/crc/crc8_sw.c ../common/compat/subsys/kvss/nvs/nvs.c; do
    obj="$out/wifi_$(basename "$src" .c).o"
    extra=()
    case $src in
        ../common/tests/*) ;;
        ../common/shell/*|*/fnmatch.c|*/getopt*.c|$noff/*|$lnet/*) ;;
        ../common/*/port/pico_sdk/*) ;;
        ../common/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
    esac
    case $src in
        */subsys/settings/*|*/subsys/crc/*|*/subsys/kvss/*) extra+=("${kvconfig[@]}") ;;
    esac
    case $src in
        */nvs.c) extra+=(-Wno-format -Wno-sign-compare -Wno-unused-parameter) ;;
        */wifi_credentials_shell.c) extra+=(-Wno-format -Wno-unused-parameter) ;;
        */wifi_credentials.c) extra+=(-Wno-type-limits) ;;
        */wifi_credentials_backend_settings.c) extra+=(-Wno-sign-compare) ;;
        *zshell.c|*shell_console.c|*shell_engine.c) extra+=(-Dcalloc=test_calloc -Dmalloc=test_malloc -Dfree=test_free) ;;
        # A scan that never ends gives up after 1 s here (10 s on the board).
        */nina_wifi.c) extra+=(-DNINA_SCAN_WAIT_MS=1000) ;;
    esac
    cc "${flags[@]}" "${strict[@]}" "${wifiinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
    wifiobjs+=("$obj")
done
cc "${flags[@]}" -Wl,--gc-sections "${wraps[@]}" "${kernobjs[@]}" "${wifiobjs[@]}" -o "$out/wifi"
if (( verbose )); then
    timeout 120 "$out/wifi"
else
    timeout 120 "$out/wifi" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
fi
printf 'ok  wifi (interface, events, credentials, reconnection, wifi and ifconfig commands, FreeRTOS POSIX port)\n'

# The Telnet shell and "zperf" (freertos/tests/telnet): the shell engine's Telnet backend
# (common/compat/shell_engine/shell_telnet.c, its port a variable here) and shell, the port's
# iperf3 and the
# "zperf" command (common/compat/zperf_iperf3.c, zephyr_zperf_shell.c, with the prelude, as
# common/compat/port/pico_sdk/zperf.cmake builds them), on the zsock_*() calls over the host's sockets with
# the NINA's behaviour (tests/telnet/host_sock.c), on the same kernel and layer objects.  The
# program is the board; tests/telnet/client.py starts it and is the client: the Telnet
# protocol and line ends, a second client refused, 140 connections and disconnections, the
# USB session's output kept apart, a failed connection, a client that stops reading, and with
# the host's iperf3 (127.0.0.1 only; skipped without it) "zperf tcp upload" to "iperf3 -s" and
# "iperf3 -c" to "zperf tcp download", with zperf's buffers from malloc() counted (none left
# after a test) and their allocation failing; without it too, "zperf tcp upload" to a server that
# stops reading the data and to one whose results come slowly (each ends within 10 s).
if command -v python3 >/dev/null; then
    tninc=(-D_GNU_SOURCE -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -U_FORTIFY_SOURCE
           -Itests/telnet -Itests/shell -I../common/compat/port/generic "${shinc_dirs[@]}"
           -I../common/compat/lib/utils/getopt -ffunction-sections -fdata-sections)
    tnobjs=()
    for src in $seng/shell_telnet.c tests/telnet/main.c tests/telnet/host_sock.c \
               $seng/getopt_state.c $seng/shell_console.c $seng/shell_engine.c \
               $seng/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c ../common/shell/zshell.c \
               ../common/shell/subcmd.c ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c \
               ../common/compat/lib/utils/getopt/getopt.c ../common/compat/lib/utils/getopt/getopt_long.c \
               ../common/compat/zperf_iperf3.c ../common/compat/zephyr_zperf_shell.c; do
        obj="$out/telnet_$(basename "$src" .c).o"
        extra=()
        case $src in
            */zperf_iperf3.c) extra=(-include ../common/compat/port/generic/common_prelude.h
                                     -Dmalloc=zperf_test_malloc -Dfree=zperf_test_free) ;;
            */zephyr_zperf_shell.c) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
            */shell_telnet.c) extra=(-DCONFIG_SHELL_TELNET_PORT=test_telnet_port
                                    "-include" tests/telnet/port.h) ;;
            *zshell.c|*shell_console.c|*shell_engine.c) extra=(-Dcalloc=test_calloc -Dmalloc=test_malloc -Dfree=test_free) ;;
        esac
        cc "${flags[@]}" "${strict[@]}" "${tninc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
        tnobjs+=("$obj")
    done
    cc "${flags[@]}" -Wl,--gc-sections "${wraps[@]}" "${kernobjs[@]}" "${tnobjs[@]}" -o "$out/telnet_test"
    if (( verbose )); then
        timeout 300 python3 tests/telnet/client.py "$out/telnet_test" -v
    else
        timeout 300 python3 tests/telnet/client.py "$out/telnet_test" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
        tail -n 1 "$out/log"
    fi
    printf 'ok  telnet (protocol, one client, reconnections, stalls, zperf, FreeRTOS POSIX port)\n'
else
    printf 'skip telnet (no python3)\n'
fi

# The "sensor" command (freertos/tests/sensor_shell): the shared common/shell/sensor/
# sensor_shell.c, the copy of Zephyr's sensor_shell_stream.c with its processing thread and the
# build's part (port/generic/sensor_shell_os.c there), and the "imu" command
# (common/shell/imu/imu_shell.c) on the IMU service (common/services/imu: imu_stream.c with its
# thread, the batches, the calibration imu_cal.c and imu_cal_codec.c, the transport's null
# implementation imu_raw_mqtt_null.c; a fake key-value store, a fake time synchronization), on
# the shared LSM6DSO driver with its FIFO stream
# and ST's lsm6dso_reg.c (fetched above), the layer's devices, gpio0, RTIO and its work queue
# and the default sensor iodev and decoder, with the prelude, CONFIG_LSM6DSO_STREAM and the
# per-file options of common/drivers/lsm6dso/port/pico_sdk/lsm6dso.cmake and
# common/shell/sensor/port/pico_sdk/sensor_shell.cmake;
# the layer's start (common/compat/zephyr_init.c) again with that option (gpio0); the build's
# shell with two sessions on consoles that capture; a fake LSM6DSOX behind a fake i2c0 and a fake INT1 on the layer's GPIO
# boundary.  On the same kernel objects.  The results on the session that asked, the wait of
# "sensor get", the calibration in the printed values, "sensor stream" from one session and "off"
# from the other, a session whose terminal is gone, the FIFO taken by another stream; "imu
# start", "imu stop" and "imu status" (a start waits 3 s for the transport, which never
# connects).  About 6 s.
if (( have_stdc )); then
    ssinc=(-D_GNU_SOURCE -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -DCONFIG_LSM6DSO_STREAM=1
           -U_FORTIFY_SOURCE -Itests/shell -I../common/compat/port/generic
           "${shinc_dirs[@]}" -I../common/shell/sensor/port/generic -I../common/compat/lib/utils/getopt
           -I../common/drivers/lsm6dso/port/pico_sdk
           -I../common/drivers/lsm6dso/port/zephyr -I../common/drivers/lsm6dso/include
           -I../common/drivers/lsm6dso/internal -I../common/drivers/lsm6dso/port
           -I../common/drivers/stmemsc -I$stdc -I../common/services/imu/include
           -I../common/services/kv/include -I../common/services/time_sync/include
           -ffunction-sections -fdata-sections)
    cc "${flags[@]}" -w -I$stdc -c $stdc/lsm6dso_reg.c -o "$out/sensor_lsm6dso_reg.o"
    ssobjs=("$out/sensor_lsm6dso_reg.o")
    for src in tests/sensor_shell/main.c ../common/compat/zephyr_init.c \
               ../common/shell/sensor/port/generic/sensor_shell_os.c \
               $seng/cli.c $seng/getopt_state.c $seng/shell_console.c \
               $seng/shell_engine.c $seng/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c \
               ../common/shell/zshell.c ../common/shell/subcmd.c \
               ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c \
               ../common/compat/lib/utils/getopt/getopt.c ../common/compat/lib/utils/getopt/getopt_long.c \
               ../common/shell/sensor/sensor_shell.c ../common/compat/sensor_shell_stream.c \
               ../common/shell/imu/imu_shell.c ../common/services/imu/imu_stream.c \
               ../common/services/imu/imu_cal.c ../common/services/imu/imu_cal_codec.c \
               ../common/services/imu/internal/imu_raw_batch.c \
               ../common/services/imu/internal/imu_raw_packet.c \
               ../common/services/imu/imu_raw_time.c \
               ../common/services/imu/internal/imu_tick_clock.c \
               ../common/services/imu/internal/imu_raw_queue.c \
               ../common/services/imu/imu_raw_mqtt_null.c \
               ../common/drivers/lsm6dso/lsm6dso.c ../common/drivers/lsm6dso/lsm6dso_cal.c \
               ../common/drivers/lsm6dso/lsm6dso_fifo.c ../common/drivers/lsm6dso/lsm6dso_stream.c \
               ../common/drivers/lsm6dso/port/zephyr/lsm6dso_sensor.c \
               ../common/drivers/lsm6dso/port/zephyr/lsm6dso_rtio_stream.c \
               ../common/drivers/lsm6dso/port/zephyr/lsm6dso_rtio.c \
               ../common/drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c \
               ../common/drivers/lsm6dso/port/zephyr/lsm6dso_os.c \
               ../common/drivers/stmemsc/stmemsc_i2c.c ../common/drivers/stmemsc/stmemsc_mdelay.c \
               ../common/compat/zephyr_device.c ../common/compat/zephyr_gpio.c \
               ../common/compat/sensor_default_rtio.c ../common/compat/zephyr_rtio.c \
               ../common/compat/zephyr_mem_blocks.c ../common/compat/zephyr_sensor_clock.c; do
        obj="$out/sensor_$(basename "$src" .c).o"
        extra=()
        case $src in
            ../common/shell/sensor/sensor_shell.c|*/sensor_shell_os.c|*/imu_shell.c)
                extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
            ../common/shell/*|*/fnmatch.c|*/getopt*.c) ;;
            ../common/*/port/pico_sdk/*) ;;
            ../common/*|tests/sensor_shell/*) extra=(-include ../common/compat/port/generic/common_prelude.h) ;;
        esac
        case $src in
            */imu_stream.c|*/imu_raw_mqtt_null.c) extra+=(-I../common/services/imu/internal) ;;
        esac
        case $src in
            */lsm6dso_sensor.c) extra+=(-Wno-unused-parameter -Wno-sign-compare -Wno-cast-function-type) ;;
            */lsm6dso_rtio.c|*/sensor_default_rtio.c) extra+=(-Wno-unused-parameter -Wno-sign-compare) ;;
            */sensor_shell.c) extra+=(-Wno-sign-compare -Wno-unused-parameter) ;;
            *zshell.c|*shell_console.c|*shell_engine.c) extra+=(-Dcalloc=test_calloc -Dmalloc=test_malloc -Dfree=test_free) ;;
        esac
        cc "${flags[@]}" "${strict[@]}" "${ssinc[@]}" "${inc[@]}" "${extra[@]}" -c "$src" -o "$obj"
        ssobjs+=("$obj")
    done
    sskern=()
    for o in "${kernobjs[@]}"; do
        [[ $(basename "$o") == common_zephyr_init.o ]] || sskern+=("$o")
    done
    cc "${flags[@]}" -Wl,--gc-sections "${wraps[@]}" "${sskern[@]}" "${ssobjs[@]}" -lm -o "$out/sensor_shell"
    if (( verbose )); then
        timeout 120 "$out/sensor_shell"
    else
        timeout 120 "$out/sensor_shell" >"$out/log" 2>&1 || { cat "$out/log"; exit 1; }
    fi
    printf 'ok  sensor_shell (sessions, get, Tab, calibration, stream, imu, FreeRTOS POSIX port)\n'
else
    printf 'skip sensor_shell (lsm6dso_reg.c could not be fetched: see the message above)\n'
fi
