# SPDX-License-Identifier: MIT
# The USB console on the Raspberry Pi Pico SDK and the FreeRTOS kernel, for
# the Arduino Nano RP2040 Connect.  Built by freertos/script/build.sh, which
# sets PICO_SDK_PATH, FREERTOS_KERNEL_PATH and PICO_TOOLCHAIN_PATH
# (freertos/script/setup.sh).  What the builds on the Pico SDK share is
# common/imu/port/pico_sdk/usb-console.cmake; this file gives it the
# FreeRTOS parts.

cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD arduino_nano_rp2040_connect)

# Before project(): it sets up the toolchain.
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(usb_console C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

# The FreeRTOS kernel with its RP2040 port and the board's part of it, the
# tick hook (freertos/port/freertos_kernel.cmake).
include(${CMAKE_CURRENT_LIST_DIR}/../../port/freertos_kernel.cmake)

# The sources shared with the Zephyr and NuttX builds (common/ at the root of
# the repository), with the parts shared by the builds on the Pico SDK (the
# port/pico_sdk directories of common/), and the FreeRTOS parts that run
# them, found after PICO_SDK_OS: the Zephyr compatibility layer's
# (common/compat/port/freertos: zephyr_kernel_os_impl.h, the primitives of
# the generic kernel part, priorities_os.h, and rp2040/zephyr_os_port.h),
# the shell's (common/shell/kernel/port/freertos: kernel_shell_os_impl.h, the
# generic commands' OS part) and the drivers' bindings
# (common/drivers/<driver>/port/freertos).
get_filename_component(COMMON_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../common ABSOLUTE)
set(PICO_SDK_OS freertos)
# FreeRTOSConfig.h and the FreeRTOS parts of the application's boundaries
# (src/).
set(PICO_SDK_OS_APP_DIRS ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/src)
# The name under /dev/serial/by-id (freertos/script/flash.sh looks for it).
set(PICO_SDK_USB_PRODUCT "FreeRTOS USB Console")
# The NINA core's FreeRTOS binding (its locks, waits and READY's interrupt)
# runs from RAM with the shared code (ram_code.cmake).
set(RAM_CODE_OS_SOURCES
  common/drivers/nina/port/freertos/nina_os.c
)
include(${COMMON_DIR}/imu/port/pico_sdk/usb-console.cmake)

# The FreeRTOS parts of the application: main() with the task "main" and
# the scheduler, which calls the shared steps of the start
# (common/imu/port/pico_sdk/usb_console.h); "ps", the run time counters'
# clock and the kernel's part of "version" (commands_os.c); the running
# task's name and the stack overflow hook (fault_os.c).
# freertos_kernel() adds the kernel and its tick hook,
# pico_sdk_usb_console() the rest.
add_executable(usb-console
  src/main.c
  src/commands_os.c
  src/fault_os.c
)

freertos_kernel(usb-console)
pico_sdk_usb_console(usb-console)
