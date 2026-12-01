#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build and run the host tests of the Embassy build. They need no board.
#
# - crates/console-line: the console's line reader (echo, backspace,
#   Ctrl-C, escape sequences).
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
  -h|--help) sed -n '3,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cd "$root"
host="$(rustc -vV | sed -n 's/^host: //p')"
[[ -n "$host" ]] || { printf 'host_tests.sh: cannot tell the host target from rustc -vV\n' >&2; exit 1; }
export CARGO_TARGET_DIR="${root}/build/target"
cargo test --locked --target "$host" -p console-line -p elf2uf2
