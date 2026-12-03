# SPDX-License-Identifier: MIT
# The FreeRTOS kernel, with its version.  It is not in Git: this file
# fetches it into FreeRTOS-Kernel/ next to it (pico_sdk_fetch_git() of
# common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake; no submodule is
# needed: the RP2040 port, portable/ThirdParty/GCC/RP2040, and the POSIX
# port of the host tests, portable/ThirdParty/GCC/Posix, are in the
# kernel's own tree) and sets
#
#   FREERTOS_KERNEL_PATH   that directory
#
# It is included at configure time by the firmware's build
# (freertos/port/freertos_kernel.cmake) and by the host tests
# (freertos/tests/host_tests.cmake).  With the tree in place no network is
# needed.

include(${CMAKE_CURRENT_LIST_DIR}/../common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake)

set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel)
pico_sdk_fetch_git(${FREERTOS_KERNEL_PATH}
  URL https://github.com/FreeRTOS/FreeRTOS-Kernel.git
  TAG V11.3.3
  COMMIT 89592801dd8b73329a7583719b7e3567b50910e5
  FILES portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake
        portable/ThirdParty/GCC/Posix/port.c
)
