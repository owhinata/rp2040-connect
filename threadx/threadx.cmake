# SPDX-License-Identifier: MIT
# Eclipse ThreadX (MIT), with its version.  It is not in Git: this file
# fetches it into threadx/ next to it (pico_sdk_fetch_git() of
# common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake; no submodule is
# needed: of its tree only the kernel is used, common/ and the ports
# ports/cortex_m0/gnu and, for the host tests, ports/linux/gnu) and sets
#
#   THREADX_PATH   that directory
#
# It is included at configure time by the firmware's build
# (threadx/port/threadx_kernel.cmake) and by the host tests
# (threadx/tests/host_tests.cmake).  With the tree in place no network is
# needed.

include(${CMAKE_CURRENT_LIST_DIR}/../common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake)

set(THREADX_PATH ${CMAKE_CURRENT_LIST_DIR}/threadx)
pico_sdk_fetch_git(${THREADX_PATH}
  URL https://github.com/eclipse-threadx/threadx.git
  TAG v6.5.2.202603b_rel
  COMMIT b2868c3d2849aab95d04cedcf8885d3f81798c86
  FILES common/inc/tx_api.h
        ports/cortex_m0/gnu/inc/tx_port.h
        ports/linux/gnu/inc/tx_port.h
)
