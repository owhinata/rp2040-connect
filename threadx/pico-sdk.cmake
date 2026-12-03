# SPDX-License-Identifier: MIT
# The Raspberry Pi Pico SDK, the Arm GNU Toolchain and clang-format of the
# ThreadX build, with their versions.  They are not in Git: this file
# fetches them next to it (threadx/pico-sdk, threadx/toolchain,
# threadx/.venv) with pico_sdk_fetch() of
# common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake, which describes
# the two ways to use it:
#
#   include(<this file>)   at the top of threadx/app/usb-console/
#                          CMakeLists.txt and threadx/tests/board_kernel/
#                          CMakeLists.txt, before pico_sdk_import.cmake and
#                          project(): fetches the SDK and the toolchain when
#                          missing and sets PICO_SDK_PATH and
#                          PICO_TOOLCHAIN_PATH
#   cmake -DFETCH=clang-format -P <this file>
#                          from threadx/script/format.sh
#
# The ThreadX kernel is fetched by threadx/threadx.cmake.  The versions
# are those of the FreeRTOS and Contiki-NG builds (freertos/pico-sdk.cmake,
# contiki/pico-sdk.cmake).

include(${CMAKE_CURRENT_LIST_DIR}/../common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake)

pico_sdk_fetch(
  # Pico SDK 2.3.1.  Of its submodules only TinyUSB (the USB console) is
  # fetched.
  SDK_TAG 2.3.1
  SDK_COMMIT 079c6f39023649b154152db30f1d781e884879bc
  SDK_SUBMODULES lib/tinyusb
  # Arm GNU Toolchain (GCC 15.2).  The SHA-256 is the one Arm publishes
  # next to the archive (.sha256asc).
  ARM_GNU_VERSION 15.2.rel1
  ARM_GNU_SHA256 597893282ac8c6ab1a4073977f2362990184599643b4c5ee34870a8215783a16
  # clang-format, the formatter of threadx/script/format.sh (PyPI's build
  # of LLVM's clang-format, in a Python venv).
  CLANG_FORMAT_VERSION 18.1.3
)
