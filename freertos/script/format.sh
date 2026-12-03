#!/usr/bin/env bash
# Format the C sources under freertos/app/, freertos/port/, freertos/tests/,
# common/*/port/freertos/, common/drivers/*/port/freertos/,
# common/services/*/port/freertos/ and common/shell/*/port/freertos/
# (FreeRTOS's part of the layer, the shared drivers' FreeRTOS bindings, the
# services' and the shell commands' FreeRTOS parts),
# common/*/port/pico_sdk/, common/drivers/*/port/pico_sdk/,
# common/services/*/port/pico_sdk/ and common/shell/*/port/pico_sdk/ (the
# parts shared by the builds on the Pico SDK), common/compat/net_offload/ and common/compat/libc_net/
# (the layer's network part and the POSIX network headers, which only the
# FreeRTOS build uses), common/tests/zephyr_kernel/ (the host test of the layer's kernel),
# common/compat/shell_engine/ (the shell for an OS without one) and
# common/compat/kernel_generic/ (the kernel part for an OS that offers only
# basic primitives) with their headers in common/compat/include, internal
# and port (with those of the OS's foundation on the Pico SDK: fault.h,
# idle.h, irq_stack.h, idle_blink.h), the boundary of the kernel commands
# of the Pico SDK (common/shell/kernel/port/kernel_shell_pico_sdk_os.h),
# common/*/port/generic/, common/services/*/port/generic/ and
# common/shell/*/port/generic/ (the parts for an OS without its own),
# which only the FreeRTOS build compiles,
# with k_heap (common/compat/zephyr_heap.c, include/zephyr_heap.h) and the
# host check's OS part of that kernel part (common/tests/kernel_generic_host/),
# the layer's shared parts that every OS but Zephyr compiles: devices,
# GPIO, init levels, memory blocks, network and Wi-Fi management, RTIO and
# its work queue, work queues (common/compat/zephyr_*.c of that list), the
# RAM log (common/compat/log/), the command handling
# (common/compat/shell_cmd/) and their headers (flash_kv.h, cpu_load.h and
# the reduced Zephyr headers drivers/flash.h, drivers/sensor.h, net/mqtt.h,
# rtio/rtio.h, shell/shell.h, sys/atomic.h, sys/mpsc_lockfree.h,
# sys/util.h of common/compat/include/zephyr), and
# common/chip/ (the RP2040's code that no OS owns, which all three builds
# compile; not its NuttX part, port/nuttx/, in NuttX's style), with clang-format and
# freertos/.clang-format (the Zephyr project's style).  Run
# it from anywhere; it sources freertos/script/setup.sh itself, which
# installs clang-format.
#
#   freertos/script/format.sh            rewrite the files that differ
#   freertos/script/format.sh --check    only report them (exit status 1)
#
# FreeRTOSConfig.h (of the application and of the host test) is left out: it
# keeps the layout of a table of settings.  So are the reduced copies of
# Zephyr's files in the layer's network part (common/compat/net_offload: lib,
# subsys, include/zephyr/sys/fdtable.h, include/zephyr/net/socket_offload.h):
# they keep Zephyr's text.

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  -h|--help) sed -n '2,44p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

# setup.sh is written for interactive shells; relax the strict mode around it.
set +eu
# shellcheck source=/dev/null
source "${root}/script/setup.sh" >/dev/null
setup_status=$?
set -eu
(( setup_status == 0 )) || { printf 'format.sh: freertos/script/setup.sh failed\n' >&2; exit 1; }

compat="${root}/../common/compat"
net_offload="${compat}/net_offload"
# The port directories that exist (a part without one is left out).
shopt -s nullglob
mapfile -t files < <(find "${root}/app" "${root}/port" "${root}/tests" \
  "${root}"/../common/{*,drivers/*,services/*,shell/*}/port/{freertos,pico_sdk} \
  "${root}"/../common/{*,services/*,shell/*}/port/generic \
  "${net_offload}" \
  "${root}/../common/compat/libc_net" "${root}/../common/tests/zephyr_kernel" \
  "${root}/../common/compat/shell_engine" "${root}/../common/compat/kernel_generic" \
  "${compat}"/include/{zephyr_compat_os,tick_catchup,zephyr_heap,idle,irq_stack}.h \
  "${compat}"/include/shell_{console,engine,serial,telnet}.h \
  "${compat}"/internal/{zephyr_os_internal,cli,shell_argv,idle_blink}.h \
  "${compat}"/port/{zephyr_kernel_os,shell_serial_os,fault}.h \
  "${root}/../common/shell/kernel/port/kernel_shell_pico_sdk_os.h" \
  "${compat}/zephyr_heap.c" \
  "${compat}"/zephyr_{device,gpio,init,mem_blocks,net_mgmt,rtio,rtio_workq,wifi_mgmt,work}.c \
  "${compat}/log" "${compat}/shell_cmd" "${compat}/include/flash_kv.h" \
  "${compat}"/include/zephyr/{drivers/flash,drivers/sensor,net/mqtt,rtio/rtio,shell/shell}.h \
  "${compat}"/include/zephyr/sys/{atomic,mpsc_lockfree,util}.h "${compat}/port/cpu_load.h" \
  "${root}/../common/tests/kernel_generic_host" "${root}/../common/chip" -type f \
  \( -name '*.c' -o -name '*.h' \) ! -name FreeRTOSConfig.h ! -path '*/port/nuttx/*' \
  ! -path "${net_offload}/lib/*" ! -path "${net_offload}/subsys/*" \
  ! -path "${net_offload}/include/zephyr/sys/fdtable.h" \
  ! -path "${net_offload}/include/zephyr/net/socket_offload.h" | sort)
(( ${#files[@]} )) || { printf 'format.sh: no sources under %s\n' "${root}" >&2; exit 1; }

if (( check )); then
  clang-format --style="file:${root}/.clang-format" --dry-run --Werror "${files[@]}"
else
  clang-format --style="file:${root}/.clang-format" -i "${files[@]}"
fi
