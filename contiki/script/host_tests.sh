#!/usr/bin/env bash
# Build and run the Contiki-NG build's host tests, with the host's cc:
#
# - platform: Contiki-NG's kernel (os/sys: the processes, the event,
#   callback and real-time timers) on the platform (contiki/platform: the
#   clock and its wake-up of the event timers, the idle wait, the real-time
#   timer, the master interrupt switch with Contiki-NG's generic mutexes and
#   atomic operations), on fakes of the Pico SDK's TIMER, alarms, PRIMASK
#   and WFI (contiki/tests/pico_fake; contiki/tests/platform).
# - console: the shell (contiki/tests/console): the process "console" and
#   the table of commands (contiki/app/usb-console/src), the sessions and
#   the commands that wait (contiki/lib/shell), the commands of
#   common/shell and the part of the Zephyr compatibility layer that the
#   firmware builds (contiki/lib/compat with common/compat), as the
#   firmware compiles them, on the same kernel and platform, with fakes of
#   the Pico SDK's stdio and of stdio_usb, the restarts recorded
#   (tests/console/kernel_shell_os_impl.h): the same transcript as the
#   other builds' serial session (editing, Tab completion, history, Ctrl-C,
#   the longest line), each command's output, "sleep" in two sessions and
#   its cancel, and the layer's primitives for one thread.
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
  -h|--help) sed -n '2,27p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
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
platform=(platform/platform.c platform/clock.c platform/rtimer-arch.c platform/int-master.c
          platform/watchdog.c tests/pico_fake/fake_pico.c)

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
            # With the prelude of the shared sources, as
            # lib/compat/compat.cmake and lib/shell/shell.cmake build them.
            */log/log_ram.c|*/log/log_ring.c|*/zshell.c|*/subcmd.c|*/fnmatch.c|*/getopt*.c|\
            */dmesg_shell.c) extra=(-include "$prelude") ;;
            */app/app_main.c) extra=(-include "$prelude" -include stddef.h) ;;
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

# The RAM log's start is the test's (tests/platform/main.c); its header
# from common/compat.
opts=(-I../common/compat/include -I../common/compat/port/generic)
build platform "${kernel[@]}" "${platform[@]}" tests/platform/main.c
run platform

# The shell: the include directories and definitions of
# lib/compat/compat.cmake and lib/shell/shell.cmake (the board's
# per-source directories of kernel_shell.c and kernel_shell_pico_sdk.c for
# all: the test's kernel_shell_os_impl.h first), the TIMER's read of the
# fakes (tests/pico_fake/rp2040_timer_us.h) before common/chip's.  The
# output functions are wrapped as on the board: pico_stdio's
# (tests/pico_fake/fake_stdio.c) and newlib's stream functions
# (common/compat/port/pico_sdk/stdio_wrap.c).  The stack check's stack and
# malloc()'s bound are the test's (tests/console/main.c).
common=../common
compat=$common/compat
prelude=$compat/port/generic/common_prelude.h
opts=(-Itests/console -Ilib/shell/include -Ilib/compat -I$compat/port/pico_sdk
      -I$compat/port/generic -I$compat/include -I$compat/port -I$compat/internal
      -I$compat/lib/utils/getopt -I$common/shell/kernel/port -Ilib/shell -I$common/app
      -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -DPICO_STDOUT_MUTEX=0
      '-DCONTIKI_NG_RELEASE="test"' -U_FORTIFY_SOURCE -ffunction-sections -fdata-sections)
ldopts=(-Wl,--gc-sections -Wl,--defsym=_stack=test_stack
        -Wl,--defsym=_stack_origin=test_stack+256 -Wl,--defsym=__StackLimit=test_heap+1000)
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
    $compat/shell_cmd/zshell.c $compat/shell_cmd/subcmd.c \
    $compat/subsys/portability/posix/c_lib_ext/fnmatch.c $compat/lib/utils/getopt/getopt.c \
    $compat/lib/utils/getopt/getopt_long.c lib/shell/shell_session.c \
    lib/shell/contiki_kernel_shell.c lib/shell/kernel_shell_pico_sdk_os.c \
    $common/shell/kernel/kernel_shell.c $common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c \
    $common/shell/dmesg/dmesg_shell.c $common/app/app_main.c app/usb-console/src/console.c \
    app/usb-console/src/commands.c tests/console/fake_usb.c tests/console/main.c
run console

printf '%d tests passed\n' "$total"
