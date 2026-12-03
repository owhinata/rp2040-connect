# SPDX-License-Identifier: MIT
# The firmware on the Raspberry Pi Pico SDK and the Eclipse ThreadX kernel,
# for the Arduino Nano RP2040 Connect: the top of the build.
# CMakePresets.json has a preset per firmware (APP: a directory of app/ or
# tests/), built into threadx/build/APP:
#
#   cd threadx
#   cmake --preset usb-console
#   cmake --build --preset usb-console    (threadx/build/usb-console/usb-console.uf2)
#   cmake --build --preset usb-console --target flash         write it to the board
#   cmake --build --preset usb-console --target format-check  check the formatting
#   cmake --build --preset usb-console --target format        rewrite it
#   cmake --preset board_kernel           the kernel test firmware
#   cmake --build --preset board_kernel   (tests/board_kernel)
#   cmake --workflow --preset host-tests  the host tests (tests/host_tests.cmake)
#
# The Pico SDK, the toolchain and ThreadX are fetched at the first
# configuration (pico-sdk.cmake, threadx.cmake).  The firmware's own part
# is app/APP/CMakeLists.txt or tests/APP/CMakeLists.txt.

cmake_minimum_required(VERSION 3.13)

# The host tests (HOST_TESTS, the preset host-tests): a project of their
# own with the host's compiler, without the Pico SDK and its toolchain.
if(HOST_TESTS)
  cmake_minimum_required(VERSION 3.25)
  project(threadx_host_tests C)
  enable_testing()
  include(${CMAKE_CURRENT_LIST_DIR}/tests/host_tests.cmake)
  return()
endif()

set(PICO_BOARD arduino_nano_rp2040_connect)

# Before project(): the Pico SDK and the toolchain (pico-sdk.cmake fetches
# them when missing and sets PICO_SDK_PATH and PICO_TOOLCHAIN_PATH), then
# the SDK's import, which sets up the toolchain.
include(${CMAKE_CURRENT_LIST_DIR}/pico-sdk.cmake)
include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(threadx C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

# app/APP or tests/APP, with its outputs at the top of the build directory
# (common/app/port/pico_sdk/pico_sdk_app.cmake).
include(${CMAKE_CURRENT_LIST_DIR}/../common/app/port/pico_sdk/pico_sdk_app.cmake)
pico_sdk_app()

# The targets format and format-check: the build's list of sources to
# format (format.cmake, common/app/port/pico_sdk/pico_sdk_format.cmake).
include(${CMAKE_CURRENT_LIST_DIR}/format.cmake)
