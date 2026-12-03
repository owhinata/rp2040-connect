# SPDX-License-Identifier: MIT
# The C sources the ThreadX build formats with clang-format and
# threadx/.clang-format (the Zephyr project's style), with
# pico_sdk_format() of common/app/port/pico_sdk/pico_sdk_format.cmake,
# which describes the two ways to use this file:
#
#   cmake --build --preset usb-console --target format-check   (in threadx/)
#   cmake --build --preset usb-console --target format
#   cmake [-DFORMAT=check|list] -P threadx/format.cmake        (no build needed)
#
# Only what the ThreadX build alone compiles.  The shared sources it
# compiles with the FreeRTOS build (common/*/port/pico_sdk,
# common/drivers/*/port/pico_sdk, common/compat/kernel_generic, ...) are
# in freertos/format.cmake.

include(${CMAKE_CURRENT_LIST_DIR}/../common/app/port/pico_sdk/pico_sdk_format.cmake)

pico_sdk_format(
  SOURCES
    # The ThreadX build's own: application, port, tests.
    threadx/app
    threadx/port
    threadx/tests
    # ThreadX's part of the layer, the shared drivers' ThreadX bindings,
    # the services' and the shell commands' ThreadX parts.
    common/*/port/threadx
    common/drivers/*/port/threadx
    common/services/*/port/threadx
    common/shell/*/port/threadx
)
