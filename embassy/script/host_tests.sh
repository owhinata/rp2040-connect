#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build and run the host tests of the Embassy build. They need no board.
#
# - crates/shell: the shell's parts (the split into words, fnmatch, the
#   help layout, the console's line ends and formatting, strtoul, the
#   command tree, getopt as common/tests/sys_getopt.c).
# - tools/shell-ref: the shell against the RTOS builds' C shell engine
#   (common/compat/shell_engine, shell_cmd), which its build script
#   compiles with the host's C compiler: the bytes written for the same
#   keys (line editing, history, Tab completion, help, errors, wildcards,
#   random keys) must be the same.
# - tools/getopt-ref: the shell's getopt against the RTOS builds' copies
#   of Zephyr's getopt (common/compat/lib/utils/getopt), which its build
#   script compiles: the same results call by call, the same words after
#   the permutation and the same log lines, for the options of "wifi
#   connect" and "wifi cred add", the corners and random command lines.
# - crates/kv: the key-value store's parts (the area's checks, the page
#   split, the layout check, the bytes NVS and the settings write, the
#   RP2040's bounds from the linker script).
# - tools/kv-ref: the store against the RTOS builds' C store, settings and
#   NVS (common/services/kv, common/compat/subsys, zephyr_flash_kv.c),
#   which its build script compiles: the same results, flash images, flash
#   operations and log lines for random operations, garbage collections,
#   power cuts, failed operations, foreign and corrupted areas.
# - crates/wifi-credentials with tools/wifi-credentials-ref: the stored
#   Wi-Fi credentials against the RTOS builds' C (common/compat:
#   wifi_credentials.c, wifi_credentials_backend_settings.c,
#   zephyr_wifi_utils.c on the settings and NVS), which its build script
#   compiles as a 32-bit program with the RP2040's layout of the entry:
#   the same results, outputs, log lines and flash areas for two entries,
#   the third, deletes, restarts, areas written by the other side,
#   corrupted entries, odd names, failing flash operations and random
#   sequences; Zephyr's Wi-Fi helpers.
# - crates/log-ram: the RAM log's ring, lines, levels and rate limit.
# - tools/log-ram-ref: the RAM log against the RTOS builds' C
#   (common/compat/log: log_ring.c, log_ram.c): the same ring contents,
#   time stamps, lines and "dmesg" output.
# - crates/i2c-dw: the I2C core's definitions (SCL counts, command words,
#   RESTART on a change of direction, register layout), as
#   common/tests/i2c_dw.c.
# - tools/i2c-dw-ref: the I2C core against the RTOS builds' C core
#   (common/drivers/i2c_dw/i2c_dw.c), which its build script compiles,
#   both on one simulated I2C0 and DMA: the same register accesses in the
#   same order and at the same times, bus traffic, results, bytes, DMA
#   counters, quarantine and log lines for the transfers, faults (NACKs,
#   timeouts, aborts that do not finish, stuck or failing DMA channels,
#   late completions) and random scenarios; a transfer dropped while it
#   runs (Rust only); the RP2040 DMA part's register writes and the
#   register constants against rp-pac; the "i2c" command's pure parts.
# - tools/nina-ref: the NINA driver's core (crates/nina: the protocol,
#   the socket loops' waits, the Wi-Fi operations, the sockets with their
#   wait loops, the resolver) against the RTOS builds' C
#   (common/drivers/nina: nina_proto.c, nina_wait.c, nina_wifi.c,
#   nina_sock.c, port/zephyr/nina_socket.c, nina_dns.c), which its build
#   script compiles, both on one simulated module: the same SPI bytes and
#   transfers, line operations, sleeps, READY and event waits at the same
#   times, results, outputs, Wi-Fi callbacks and reconnection hooks for
#   the module's reset, every command, wide parameters and replies,
#   missing READY, bad replies, a failure at each transfer, connections,
#   the link monitor, scans, disconnections, TCP and UDP sockets
#   (connects, sends without room, peer closes, servers, poll, a close
#   or another call during a wait), names, and random replies and
#   operations.
# - crates/cpu-load: the CPU load's arithmetic and the idle LED's blink,
#   as common/tests/cpu_load.c and idle_blink.c.
# - crates/lsm6dso, crates/imu, crates/time-sync with tools/lsm6dso-ref,
#   tools/imu-ref, tools/imu-mqtt-ref and tools/time-sync-ref: the logic
#   of the streaming path (FIFO words, calibration, gyro bias, batches,
#   payload, queue, tick clock, status JSON, the asynchronous MQTT client,
#   also with socket calls that wait, the NTP estimate) against the C of common/drivers/lsm6dso, common/services/imu
#   and common/services/time_sync: the same values and bytes; and the
#   LSM6DSO's device part (start, settings, FIFO, INT1's routing, the bias
#   reading, the stream's steps, with ST's register functions) against
#   the C with ST's lsm6dso_reg.c, both on one simulated chip: the same
#   bus transfers in the same order, waits, results and batches, also
#   with a failure at each transfer. ST's register driver is fetched
#   first, as the RTOS builds' tests do.
# - tools/elf2uf2: the UF2 blocks (magic numbers, flags, addresses, block
#   numbers and count, family ID, padding), the refusals, the sizes, and
#   that the boot2 embassy-rp links is the FreeRTOS build's (skipped
#   without freertos/build/usb-console).
# - tools/ram-check: the checks after the link (build.sh) on small
#   synthetic images: the Thumb decoder, the lists' formats, and an image
#   that passes and one change for each violation.
#
# The firmware itself (app/usb-console) builds only for the RP2040 and has
# no host tests. Run it from anywhere.

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

case "${1:-}" in
  "") ;;
  -h|--help) sed -n '3,88p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cd "$root"
host="$(rustc -vV | sed -n 's/^host: //p')"
[[ -n "$host" ]] || { printf 'host_tests.sh: cannot tell the host target from rustc -vV\n' >&2; exit 1; }
cmake -P "${root}/../common/drivers/lsm6dso/lsm6dso_STdC.cmake"
export CARGO_TARGET_DIR="${root}/build/target"
cargo test --locked --target "$host" --workspace --exclude usb-console
