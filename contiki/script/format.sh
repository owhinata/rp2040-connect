#!/usr/bin/env bash
# Format the C sources under contiki/app/, contiki/lib/, contiki/platform/
# and contiki/tests/ with clang-format and contiki/.clang-format (the Zephyr
# project's style, as the ThreadX and FreeRTOS builds).  Contiki-NG's own
# files (contiki/contiki-ng) and the Pico SDK are not touched.  Run it from
# anywhere; clang-format (contiki/.venv) is installed when missing by
# contiki/pico-sdk.cmake.
#
#   contiki/script/format.sh            rewrite the files that differ
#   contiki/script/format.sh --check    only report them (exit status 1)

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  -h|--help) sed -n '2,10p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac

# clang-format of the pinned version in contiki/.venv, made when missing.
cmake -DFETCH=clang-format -P "${root}/pico-sdk.cmake" ||
  { printf 'format.sh: no clang-format (contiki/pico-sdk.cmake)\n' >&2; exit 1; }
clang_format="${root}/.venv/bin/clang-format"

mapfile -t files < <(find "${root}/app" "${root}/lib" "${root}/platform" "${root}/tests" -type f \
  \( -name '*.c' -o -name '*.h' \) | sort)
(( ${#files[@]} )) || { printf 'format.sh: no sources under %s\n' "${root}" >&2; exit 1; }

if (( check )); then
  "$clang_format" --style="file:${root}/.clang-format" --dry-run --Werror "${files[@]}"
else
  "$clang_format" --style="file:${root}/.clang-format" -i "${files[@]}"
fi
