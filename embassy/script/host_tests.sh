#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build and run the host tests of the Embassy build. They need no board.
#
# - crates/shell: the shell's parts (the split into words, fnmatch, the
#   help layout, the console's line ends and formatting, strtoul, the
#   command tree).
# - tools/shell-ref: the shell against the RTOS builds' C shell engine
#   (common/compat/shell_engine, shell_cmd), which its build script
#   compiles with the host's C compiler: the bytes written for the same
#   keys (line editing, history, Tab completion, help, errors, wildcards,
#   random keys) must be the same.
# - tools/elf2uf2: the UF2 blocks (magic numbers, flags, addresses, block
#   numbers and count, family ID, padding), the refusals, the sizes, and
#   that the boot2 embassy-rp links is the FreeRTOS build's (skipped
#   without freertos/build/usb-console).
#
# The firmware itself (app/usb-console) builds only for the RP2040 and has
# no host tests. Run it from anywhere.

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

case "${1:-}" in
  "") ;;
  -h|--help) sed -n '3,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cd "$root"
host="$(rustc -vV | sed -n 's/^host: //p')"
[[ -n "$host" ]] || { printf 'host_tests.sh: cannot tell the host target from rustc -vV\n' >&2; exit 1; }
export CARGO_TARGET_DIR="${root}/build/target"
cargo test --locked --target "$host" -p shell -p shell-ref -p elf2uf2
