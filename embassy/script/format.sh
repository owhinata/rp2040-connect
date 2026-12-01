#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Format the Rust sources of the Embassy build (the whole workspace under
# embassy/) with rustfmt's default style. Run it from anywhere.
#
#   embassy/script/format.sh            rewrite the files that differ
#   embassy/script/format.sh --check    only report them, and run clippy
#                                       on the firmware (thumbv6m-none-eabi)
#                                       and on the host crates with their
#                                       tests, with -D warnings (exit
#                                       status 1 on either)

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  -h|--help) sed -n '3,11p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

cd "$root"
if (( !check )); then
  cargo fmt --all
  exit 0
fi

status=0
cargo fmt --all --check || status=1
host="$(rustc -vV | sed -n 's/^host: //p')"
export CARGO_TARGET_DIR="${root}/build/target"
cargo clippy --locked --release -p usb-console -- -D warnings || status=1
cargo clippy --locked --target "$host" --all-targets -p shell -p shell-ref -p kv -p kv-ref -p log-ram \
  -p log-ram-ref -p elf2uf2 -- -D warnings || status=1
exit "$status"
