#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build and run the host tests. They use fake Zephyr headers and need no board.
# The tests of the sources shared with the NuttX build run first (common/tests/run.sh).
set -euo pipefail
cd "$(dirname "$0")/.."
../common/tests/run.sh
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
app=app/usb-console
flags=(-std=c17 -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
link="-Wl,--gc-sections"

run() {
    local name=$1
    shift
    cc "$@" "$link" -o "$out/$name"
    "$out/$name" >/dev/null
    printf 'ok  %s\n' "$name"
}

# The shared NINA SPI link (common/drivers/nina/internal/nina_proto.c) on this build's boundary
# (common/drivers/nina/port/zephyr/nina_bus.c: the devicetree's lines and SPI calls; its
# nina_os.c: the kernel's, the Wi-Fi operations' lock and wake-up, and the READY and IRQ edge
# interrupts; the socket loops' waits, internal/nina_wait.c), on fakes of the Zephyr
# calls: framing, reset, READY waits (sampled when the READY callback cannot be added, else on the
# edge interrupt), the socket events' waits and their start, failed and successful.  With
# CONFIG_NINA_PASSTHROUGH as well (the build's default), the NINA passthrough mode's gate:
# no bus, no line touched while the mode is active (common/drivers/nina/include/nina_passthrough.h).
nina_boundary=(-std=gnu17 -Wall -Wextra -Werror -I"$app/tests/nina_fakes" -I../common/drivers/nina/include
               -I../common/drivers/nina/internal -I../common/drivers/nina/port
               "$app/tests/nina_boundary.c" ../common/drivers/nina/port/zephyr/nina_bus.c
               ../common/drivers/nina/port/zephyr/nina_os.c ../common/drivers/nina/internal/nina_wait.c)
run nina_boundary_passthrough -DCONFIG_NINA_PASSTHROUGH "${nina_boundary[@]}"
run nina_boundary "${nina_boundary[@]}"
# The same in the bus's configuration of prj.conf: the PL022 driver's DMA mode with its
# threshold (CONFIG_SPI_PL022_DMA_MIN_LEN of the local patch 0007).  nina_bus.c does not build in
# that mode without a threshold, where nina_bus_select()'s transfer of no bytes would start a DMA
# instead of only taking the bus lock.
run nina_boundary_spi_dma -DCONFIG_SPI_PL022_DMA -DCONFIG_SPI_PL022_DMA_MIN_LEN=64 \
    "${nina_boundary[@]}"
if cc -std=gnu17 -fsyntax-only -I"$app/tests/nina_fakes" -I../common/drivers/nina/include \
      -I../common/drivers/nina/internal -I../common/drivers/nina/port \
      -DCONFIG_SPI_PL022_DMA -DCONFIG_SPI_PL022_DMA_MIN_LEN=0 \
      ../common/drivers/nina/port/zephyr/nina_bus.c 2>/dev/null; then
    printf 'nina_bus.c builds in the PL022 DMA mode without a threshold\n' >&2
    exit 1
fi
printf 'ok  %s\n' nina_bus_spi_dma_threshold
# The NINA passthrough mode's Zephyr binding (common/drivers/nina/port/zephyr/nina_passthrough_os.c)
# and "nina passthrough" (common/shell/nina/nina_shell.c), which the test includes, with the shared
# core (common/drivers/nina/nina_passthrough.c) on fakes of the Zephyr calls and of the module's
# side (nina_passthrough_bus.h): the request at the start, the lines and the rate on the USB
# stack's messages and the tick, both data paths with their interrupts and handovers, the way
# out, the command.  The core itself is common/tests/nina_passthrough.c's.
run passthrough -std=gnu17 -Wall -Wextra -Werror -I"$app/tests/passthrough_fakes" \
    -I../common/drivers/nina/include -I../common/drivers/nina/internal -I../common/drivers/nina/port \
    "$app/tests/passthrough.c" ../common/drivers/nina/nina_passthrough.c
# The socket offload (common/drivers/nina/port/zephyr/nina_socket.c) on the shared core (nina_sock.c,
# nina_dns.c with NINA_OS_DNS_OFFLOAD, as CMakeLists.txt builds them), on fakes of zvfs, the kernel and the
# module: descriptors, the wait loops and their sleeps, options, accept, sendmsg, datagrams,
# poll, a close during a wait (EINTR) and a send that does not wait while another waits for
# room (EAGAIN), the resolver's registration.
# The waits between the passes are nina_wait.c's: the poll intervals after a start of the events
# that failed, then the IRQ line's edges once they are started (fakes in the test).
nina_socket=(-std=gnu17 -Wall -Wextra -Werror -D_DEFAULT_SOURCE -DNINA_OS_DNS_OFFLOAD
             -DCONFIG_NINA_TCP_MAX_IO=3584 -I"$app/tests/socket_fakes" -I../common/drivers/nina/include
             -I../common/drivers/nina/internal -I../common/drivers/nina/port
             "$app/tests/nina_socket.c" ../common/drivers/nina/port/zephyr/nina_socket.c
             ../common/drivers/nina/nina_sock.c ../common/drivers/nina/nina_dns.c
             ../common/drivers/nina/internal/nina_wait.c)
run nina_socket "${nina_socket[@]}"
# The core's Zephyr binding (common/drivers/nina/port/zephyr/nina_net.c, which the test includes) on
# fakes of the Zephyr declarations it uses and of the core's Wi-Fi functions: the device and its
# interface's init, Zephyr's scan, connect and status parameters and results, the core's
# operations on the interface and as Zephyr's events, the Wi-Fi profile's hooks, the thread.
# The operations themselves are common/tests/nina_wifi.c's; the binding on the FreeRTOS build's
# compatibility layer with the core, end to end, is freertos/tests/wifi.
run nina_net -std=gnu17 -Wall -Wextra -Werror -I"$app/tests/net_fakes" -I../common/drivers/nina/include \
    -I../common/drivers/nina/internal -I../common/drivers/nina/port "$app/tests/nina_net.c"

# The RAM log's Zephyr part (common/compat/port/zephyr: the log backend log_ram_backend.c on
# log_ram_os_impl.h and app_log_os.h there) with the shared ring and front end
# (common/compat/log/log_ram.c, log_ring.c) and "dmesg" (common/shell/dmesg/dmesg_shell.c), with the
# layer's directories for "" includes only, as log_ram.cmake there and dmesg_shell.cmake
# (common/shell/dmesg/port/zephyr) build them, on fakes of the
# Zephyr calls (tests/log_fakes): the backend's init, the lines with the shared time stamp as
# log_output's custom one, printk strings, a fatal error's message with interrupts disabled,
# the ring kept at a restart, "dmesg" (up to the log's end at its start) and "No logs.".  Then
# each of these sources resolves no header of the layer outside the RAM log's
# (common/compat/include/app_log.h, log_ram.h, internal/log_ring.h, port/log_ram_os.h,
# port/zephyr/), and none of the layer's substitutes of Zephyr's headers
# (common/compat/include/zephyr).
compat=../common/compat
log_ram_quote=(-iquote"$compat/port/zephyr" -iquote"$compat/include" -iquote"$compat/internal"
               -iquote"$compat/port")
log_ram_sources=("$compat/log/log_ram.c" "$compat/log/log_ring.c"
                 "$compat/port/zephyr/log_ram_backend.c" ../common/shell/dmesg/dmesg_shell.c)
run log_ram_backend -std=gnu17 -Wall -Wextra -Werror -I"$app/tests/log_fakes" "${log_ram_quote[@]}" \
    "$app/tests/log_ram_backend.c" "${log_ram_sources[@]}"
log_ram_allowed=("$compat/include/app_log.h" "$compat/include/log_ram.h"
                 "$compat/internal/log_ring.h" "$compat/port/log_ram_os.h")
for f in "${log_ram_sources[@]}"; do
    while IFS= read -r h; do
        case $h in
        "$(realpath "$f")" | "$(realpath "$compat")"/port/zephyr/*) ;;
        "$(realpath "$compat")"/*)
            if ! printf '%s\n' "${log_ram_allowed[@]}" | xargs realpath | grep -qx "$h"; then
                printf 'FAIL %s resolves %s\n' "$f" "$h" >&2
                exit 1
            fi ;;
        esac
    done < <(cc -std=gnu17 -I"$app/tests/log_fakes" "${log_ram_quote[@]}" -M "$f" |
             tr ' \\' '\n\n' | grep -v -e '^$' -e ':$' | xargs realpath -m | sort -u)
done
printf 'ok  %s\n' log_ram_zephyr_headers

# The local patches (manifest/zephyr/patches.yml, applied by script/setup.sh): every patch file
# is listed once, and the sha256sum of each entry is that of its file ("west patch" refuses the
# patch otherwise).
patch_yml=manifest/zephyr/patches.yml
patch_dir=manifest/zephyr/patches
mapfile -t patch_paths < <(sed -n 's/^  - path: //p' "$patch_yml")
mapfile -t patch_sums < <(sed -n 's/^    sha256sum: //p' "$patch_yml")
if (( ${#patch_paths[@]} != ${#patch_sums[@]} )); then
    printf 'FAIL %s: %d paths, %d sha256sums\n' "$patch_yml" "${#patch_paths[@]}" "${#patch_sums[@]}" >&2
    exit 1
fi
for i in "${!patch_paths[@]}"; do
    sum=$(sha256sum < "$patch_dir/${patch_paths[i]}" | cut -d' ' -f1)
    if [[ "$sum" != "${patch_sums[i]}" ]]; then
        printf 'FAIL %s: sha256sum of %s is %s\n' "$patch_yml" "${patch_paths[i]}" "$sum" >&2
        exit 1
    fi
done
listed=$(printf '%s\n' "${patch_paths[@]}" | sort)
present=$(cd "$patch_dir" && find . -name '*.patch' -printf '%P\n' | sort)
if [[ "$listed" != "$present" ]]; then
    printf 'FAIL %s does not list exactly the files of %s\n' "$patch_yml" "$patch_dir" >&2
    exit 1
fi
printf 'ok  local patches (%d in %s)\n' "${#patch_paths[@]}" "$patch_yml"

for f in ../host/imu_host/*.py; do
    python3 -c 'import sys; compile(open(sys.argv[1]).read(), sys.argv[1], "exec")' "$f"
done
printf 'ok  host/imu_host (syntax)\n'
