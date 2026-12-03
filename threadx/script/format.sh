#!/usr/bin/env bash
# Format the C sources under threadx/app/, threadx/port/, threadx/tests/,
# common/*/port/threadx/, common/drivers/*/port/threadx/,
# common/services/*/port/threadx/ and common/shell/*/port/threadx/ (ThreadX's
# part of the layer, the shared drivers' ThreadX bindings, the services' and
# the shell commands' ThreadX parts), which only the ThreadX build compiles, with clang-format and threadx/.clang-format (the
# Zephyr project's style).  The shared sources the ThreadX build compiles
# with the FreeRTOS build (common/*/port/pico_sdk, common/drivers/*/port/pico_sdk,
# common/compat/kernel_generic, ...) are freertos/script/format.sh's.  Run
# it from anywhere; clang-format (threadx/.venv) is installed when
# missing by threadx/pico-sdk.cmake.
#
#   threadx/script/format.sh            rewrite the files that differ
#   threadx/script/format.sh --check    only report them (exit status 1)

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  -h|--help) sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

# clang-format of the pinned version in threadx/.venv, made when missing.
cmake -DFETCH=clang-format -P "${root}/pico-sdk.cmake" ||
  { printf 'format.sh: no clang-format (threadx/pico-sdk.cmake)\n' >&2; exit 1; }
clang_format="${root}/.venv/bin/clang-format"

# The port directories that exist (a part without one is left out).
shopt -s nullglob
mapfile -t files < <(find "${root}/app" "${root}/port" "${root}/tests" \
  "${root}"/../common/{*,drivers/*,services/*,shell/*}/port/threadx -type f \
  \( -name '*.c' -o -name '*.h' \) | sort)
(( ${#files[@]} )) || { printf 'format.sh: no sources under %s\n' "${root}" >&2; exit 1; }

if (( check )); then
  "$clang_format" --style="file:${root}/.clang-format" --dry-run --Werror "${files[@]}"
else
  "$clang_format" --style="file:${root}/.clang-format" -i "${files[@]}"
fi
