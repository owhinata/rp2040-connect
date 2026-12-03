# SPDX-License-Identifier: MIT
# The USB console on the Raspberry Pi Pico SDK and the Eclipse ThreadX
# kernel, for the Arduino Nano RP2040 Connect.  Built by
# threadx/script/build.sh or by cmake directly; the Pico SDK, the
# toolchain and ThreadX are fetched at the configuration
# (threadx/pico-sdk.cmake, threadx/threadx.cmake).  What the builds on the
# Pico SDK share is common/app/port/pico_sdk/usb-console.cmake; this
# file gives it the ThreadX parts.

cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD arduino_nano_rp2040_connect)

# Before project(): the Pico SDK and the toolchain (threadx/pico-sdk.cmake
# fetches them when missing and sets PICO_SDK_PATH and PICO_TOOLCHAIN_PATH),
# then the SDK's import, which sets up the toolchain.
include(${CMAKE_CURRENT_LIST_DIR}/../../pico-sdk.cmake)
include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(usb_console C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

# ThreadX's kernel and the board's part of it: the low-level
# initialization, the tick, the vectors, the Pico SDK's locks and sleeps on
# ThreadX, the running thread's name and the stack check's handler of the
# fatal error exit, the idle wait's hooks and the threads' run time
# (threadx/port/threadx_kernel.cmake), with tx_user.h of this directory.
set(THREADX_USER_DIR ${CMAKE_CURRENT_LIST_DIR})
include(${CMAKE_CURRENT_LIST_DIR}/../../port/threadx_kernel.cmake)

# The sources shared with the Zephyr and NuttX builds (common/ at the root of
# the repository), with the parts shared by the builds on the Pico SDK (the
# port/pico_sdk directories of common/), and the ThreadX parts that run
# them, found after PICO_SDK_OS: the Zephyr compatibility layer's
# (common/compat/port/threadx: zephyr_kernel_os_impl.h, the primitives of
# the generic kernel part, with its variables in zephyr_kernel_os.c,
# priorities_os.h, and rp2040/zephyr_os_port.h), the shell's
# (common/shell/kernel/port/threadx: kernel_shell_os_impl.h, the generic commands'
# OS part) and the drivers' bindings (common/drivers/<driver>/port/threadx).
get_filename_component(COMMON_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../common ABSOLUTE)
set(PICO_SDK_OS threadx)
# No directory of the application's for the include path: tx_user.h comes
# with the kernel (threadx_kernel()).
set(PICO_SDK_OS_APP_DIRS)
# The name under /dev/serial/by-id (threadx/script/flash.sh looks for it).
set(PICO_SDK_USB_PRODUCT "ThreadX USB Console")
# The NINA core's binding (its locks, waits and READY's interrupt) runs from
# RAM with the shared code (ram_code.cmake), as in the FreeRTOS build.  The
# kernel stays in the flash, as in the other builds.
set(RAM_CODE_OS_SOURCES
  common/drivers/nina/port/threadx/nina_os.c
)
include(${COMMON_DIR}/app/port/pico_sdk/usb-console.cmake)

# The ThreadX part of the application: main() with ThreadX's set-up, the
# thread "main" and the scheduler, which calls the shared steps of the
# start (common/app/port/pico_sdk/usb_console.h).  threadx_kernel() adds
# ThreadX with the board's part of it (threadx/port),
# pico_sdk_usb_console() the rest ("ps" and the kernel's part of "version"
# are common/shell/kernel/port/threadx/kernel_shell_pico_sdk_os.c).
add_executable(usb-console
  src/main.c
)

threadx_kernel(usb-console)
pico_sdk_usb_console(usb-console)
