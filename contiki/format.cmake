# SPDX-License-Identifier: Apache-2.0
# The C sources the Contiki-NG build formats with clang-format and
# contiki/.clang-format (the Zephyr project's style, as the ThreadX and
# FreeRTOS builds), with pico_sdk_format() of
# common/app/port/pico_sdk/pico_sdk_format.cmake, which describes the two
# ways to use this file:
#
#   cmake --build --preset usb-console --target format-check   (in contiki/)
#   cmake --build --preset usb-console --target format
#   cmake [-DFORMAT=check|list] -P contiki/format.cmake        (no build needed)
#
# Only the build's own sources: Contiki-NG's own files (contiki/contiki-ng)
# and the Pico SDK are not touched.

include(${CMAKE_CURRENT_LIST_DIR}/../common/app/port/pico_sdk/pico_sdk_format.cmake)

pico_sdk_format(
  SOURCES
    contiki/app
    contiki/lib
    contiki/platform
    contiki/tests
)
