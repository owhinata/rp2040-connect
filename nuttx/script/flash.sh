#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Write a UF2 image to the Arduino Nano RP2040 Connect through the RP2040
# USB bootloader (BOOTSEL, the RPI-RP2 drive).  No sudo.  Whichever of the
# builds is running, its "bootsel" command is sent to enter BOOTSEL.
#
#   nuttx/script/flash.sh              write nuttx/build/nuttx.uf2
#   nuttx/script/flash.sh --build      run build.sh first
#   nuttx/script/flash.sh other.uf2    write another UF2
#   nuttx/script/flash.sh --dry-run    only show what would be done
#
# The work is done by script/flash_uf2.sh (shared by all the builds).

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "${root}/script/flash_uf2.sh" --target nuttx "$@"
