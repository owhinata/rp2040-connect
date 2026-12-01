#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build the Embassy (Rust) firmware for the Arduino Nano RP2040 Connect.
# Run it from anywhere.
#
#   embassy/script/build.sh            build embassy/app/usb-console
#   embassy/script/build.sh --clean    remove embassy/build first
#
# Cargo's target directory is embassy/build/target. The firmware's ELF and
# UF2 are copied to embassy/build/usb-console/; the UF2 is made by the
# workspace's own tool, embassy/tools/elf2uf2, built for the host. Before
# it, embassy/tools/ram-check checks the ELF and fails the build (no UF2)
# when the code of app/usb-console/ram_code.x or of the hot path
# (hot_path.txt) is not in RAM, something runs from RAM before the copy,
# the RAM left or the stack's estimate is short, boot2 is not embassy-rp's
# W25Q080 one, or the image reaches the key-value area.

set -euo pipefail

usage() {
  cat <<'EOF_USAGE'
Usage: embassy/script/build.sh [options]

  --clean       Remove embassy/build first.
  -j N          Parallel jobs (default: number of CPUs).
  -v            Verbose cargo output.
  -h, --help    Show this help.

The result is embassy/build/usb-console/usb-console.uf2 (and .elf).
EOF_USAGE
}

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

app=usb-console
clean=0
jobs=""
verbose=0
while (( $# )); do
  case "$1" in
    --clean) clean=1 ;;
    -j) shift; jobs="${1:?-j needs a number}" ;;
    -j*) jobs="${1#-j}" ;;
    -v) verbose=1 ;;
    -h|--help) usage; exit 0 ;;
    *) printf 'Unknown option: %s\n' "$1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done
[[ -n "$jobs" ]] || jobs="$(nproc 2>/dev/null || echo 4)"

die() { printf 'build.sh: %s\n' "$*" >&2; exit 1; }
step() { printf '\n== %s\n' "$*"; }

command -v cargo >/dev/null || die "cargo not found (install Rust with rustup)"
build_root="${root}/build"
target_dir="${build_root}/target"
out_dir="${build_root}/${app}"
host="$(cd "$root" && rustc -vV | sed -n 's/^host: //p')"
[[ -n "$host" ]] || die "cannot tell the host's target from rustc -vV"

cargo_args=(--locked -j "$jobs")
(( verbose )) && cargo_args+=(-v)
export CARGO_TARGET_DIR="$target_dir"

# Build --------------------------------------------------------------------------
if (( clean )); then
  step "clean"
  rm -rf -- "$build_root"
fi

cd "$root"
step "cargo build ${app} (thumbv6m-none-eabi, release)"
cargo build "${cargo_args[@]}" --release -p "$app"

step "cargo build elf2uf2 and ram-check (${host})"
cargo build "${cargo_args[@]}" --release -p elf2uf2 -p ram-check --target "$host"

# Output -------------------------------------------------------------------------
step "Output"
elf_in="${target_dir}/thumbv6m-none-eabi/release/${app}"
[[ -f "$elf_in" ]] || die "${elf_in} is missing after the build"
mkdir -p "$out_dir"
elf="${out_dir}/${app}.elf"
uf2="${out_dir}/${app}.uf2"
cp -- "$elf_in" "$elf"
rm -f -- "$uf2"

step "Checks after the link (tools/ram-check)"
"${target_dir}/${host}/release/ram-check" "$elf" \
  "${root}/app/${app}/ram_code.x" "${root}/app/${app}/hot_path.txt" \
  || die "the checks after the link failed (above); no UF2 was made"

step "UF2"
"${target_dir}/${host}/release/elf2uf2" "$elf" "$uf2"

# text, data and bss as arm-none-eabi-size (Berkeley format) counts them:
# the allocated sections that are executable or read-only, that are
# writable and loaded, and that are writable and not loaded.
"${target_dir}/${host}/release/elf2uf2" --size "$elf"
printf '\nUF2: %s (%d bytes)\n' "$uf2" "$(stat -c %s "$uf2")"
