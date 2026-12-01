#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Write a UF2 image to the Arduino Nano RP2040 Connect through the RP2040
# USB bootloader (BOOTSEL, the RPI-RP2 drive). No sudo. Whichever of the
# builds is running, its "bootsel" command is sent to enter BOOTSEL.
#
#   embassy/script/flash.sh              write embassy/build/usb-console/usb-console.uf2
#   embassy/script/flash.sh --build      run build.sh first
#   embassy/script/flash.sh other.uf2    write another UF2
#   embassy/script/flash.sh --dry-run    only show what would be done
#
# The work is done by script/flash_uf2.sh (shared by the builds).

set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "${root}/script/flash_uf2.sh" --target embassy "$@"
