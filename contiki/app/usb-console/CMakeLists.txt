# SPDX-License-Identifier: Apache-2.0
# The USB console on the Raspberry Pi Pico SDK and Contiki-NG, for the
# Arduino Nano RP2040 Connect.  Built by contiki/script/build.sh or by
# cmake directly; the Pico SDK, the toolchain and Contiki-NG are fetched
# at the configuration (contiki/pico-sdk.cmake, contiki/contiki-ng.cmake).
#
# Contiki-NG's main() (os/contiki-main.c) starts the platform
# (contiki/platform) and runs this directory's process "console"
# (src/console.c): the shell's session on the USB CDC ACM port
# (contiki/lib/shell) with the commands of src/commands.c, on the part of
# the Zephyr compatibility layer that needs no thread (contiki/lib/compat:
# the shell engine, the consoles, the RAM log, the fatal error exit), the
# key-value store of the other builds on the Pico SDK, I2C0 with the
# commands "i2c" and "i2c_dma" (contiki/lib/i2c-dw), the LSM6DSOX and the
# IMU acquisition (contiki/lib/lsm6dso, contiki/lib/imu), the NINA-W102
# with Wi-Fi and the commands "nina", "wifi" and "ifconfig"
# (contiki/lib/nina, contiki/lib/wifi), its sockets (contiki/lib/sock), the
# time synchronization with "ntp" (contiki/lib/time-sync), the IMU's
# MQTT transport (contiki/lib/mqtt), the sensor API with "sensor"
# (contiki/lib/sensor), the Telnet shell (contiki/lib/telnet) and the
# iperf3 of "zperf" (contiki/lib/zperf).

cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD arduino_nano_rp2040_connect)

# Before project(): the Pico SDK and the toolchain (contiki/pico-sdk.cmake
# fetches them when missing and sets PICO_SDK_PATH and PICO_TOOLCHAIN_PATH),
# then the SDK's import, which sets up the toolchain.
include(${CMAKE_CURRENT_LIST_DIR}/../../pico-sdk.cmake)
include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(usb_console C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

get_filename_component(COMMON_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../common ABSOLUTE)

# Contiki-NG's kernel and the RP2040 platform (contiki/platform), the part
# of the Zephyr compatibility layer the build uses (contiki/lib/compat) and
# the shell (contiki/lib/shell).
include(${CMAKE_CURRENT_LIST_DIR}/../../platform/contiki_ng.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/compat/compat.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/shell/shell.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/i2c-dw/i2c_dw.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/lsm6dso/lsm6dso.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/imu/imu.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/nina/nina.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/wifi/wifi.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/sock/sock.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/time-sync/time_sync.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/mqtt/mqtt.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/sensor/sensor.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/telnet/telnet.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../lib/zperf/zperf.cmake)

# The key-value store, as the other builds on the Pico SDK have it
# (common/app/port/pico_sdk/usb-console.cmake): the settings on the last
# 8 KiB of the flash, which the linker script keeps the image out of
# (common/compat/port/pico_sdk/kv.cmake: the copies of Zephyr's settings and
# NVS, the RP2040's flash operations on the Pico SDK, the linker script's
# parts), the store on them
# (common/services/kv/port/pico_sdk/kv_store.cmake) and the "kv" command
# (common/shell/kv/port/pico_sdk/kv_shell.cmake).  The area and its format
# are the other builds': what they stored stays, the Wi-Fi credentials
# among it (contiki/lib/wifi).
include(${COMMON_DIR}/compat/port/pico_sdk/kv.cmake)
include(${COMMON_DIR}/services/kv/port/pico_sdk/kv_store.cmake)
include(${COMMON_DIR}/shell/kv/port/pico_sdk/kv_shell.cmake)
# "ntp" (common/shell/ntp/ntp_shell.c, which does not wait), as the other
# builds on the Pico SDK add it, on contiki/lib/time-sync's time_sync.h.
include(${COMMON_DIR}/shell/ntp/port/pico_sdk/ntp_shell.cmake)

set(app_sources
  src/console.c
  src/commands.c
)
# The application's start shared by the builds (common/app/app_main.h):
# app_main() logs its first line, mounts the store, sets the IMU's
# calibration and starts the automatic Wi-Fi connection (CONFIG_KV_STORE,
# CONFIG_APP_IMU, CONFIG_WIFI_PROFILE).
set(common_app_sources
  ${COMMON_DIR}/app/app_main.c
)
add_executable(usb-console ${app_sources} ${common_app_sources})

contiki_ng(usb-console ${CMAKE_CURRENT_LIST_DIR})
contiki_compat(usb-console)
contiki_shell(usb-console)
contiki_common(usb-console pico_sdk_kv)
contiki_common(usb-console pico_sdk_kv_store)
contiki_common(usb-console pico_sdk_kv_shell)
contiki_i2c_dw(usb-console)
contiki_lsm6dso(usb-console)
contiki_imu(usb-console)
contiki_nina(usb-console)
contiki_wifi(usb-console)
contiki_sock(usb-console)
contiki_time_sync(usb-console)
contiki_common(usb-console pico_sdk_ntp_shell)
contiki_mqtt(usb-console)
contiki_sensor(usb-console)
contiki_telnet(usb-console)
contiki_zperf(usb-console)

target_include_directories(usb-console PRIVATE
  ${COMMON_DIR}/app
)

set_property(SOURCE ${app_sources} ${common_app_sources}
  APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
)
set_property(SOURCE ${common_app_sources}
  APPEND PROPERTY COMPILE_OPTIONS -include ${CONTIKI_COMMON_PRELUDE}
)

# The boot stage 2 is the board's (the Pico SDK's board header
# arduino_nano_rp2040_connect.h: W25Q080 with PICO_FLASH_SPI_CLKDIV 2), as
# in the FreeRTOS and ThreadX builds.

# The one stack (Contiki-NG's processes, and the interrupts' handlers on
# top of them): 8 KiB instead of the Pico SDK's 2 KiB, at its default
# place, crt0's .stack at the top of SCRATCH_Y.  The 4 KiB of SCRATCH_Y
# cannot hold it: the region is made to span both banks of the scratch
# RAM, SCRATCH_X (core 1's stack, which this build never starts) included,
# and SCRATCH_X has no room left.  The linker fails if anything is put
# there.
target_compile_definitions(usb-console PRIVATE
  PICO_STACK_SIZE=0x2000
)
pico_set_linker_script_var(usb-console SCRATCH_X_LENGTH 0)
pico_set_linker_script_var(usb-console SCRATCH_Y_ORIGIN 0x20040000)
pico_set_linker_script_var(usb-console SCRATCH_Y_LENGTH 0x2000)

# The name under /dev/serial/by-id (contiki/script/flash.sh looks for it).
# The Pico SDK cuts USB strings to USBD_DESC_STR_MAX - 1 characters (19 by
# default).
target_compile_definitions(usb-console PRIVATE
  USBD_PRODUCT="Contiki-NG USB Console"
  USBD_DESC_STR_MAX=32
)

target_link_libraries(usb-console
  pico_stdlib
)

# The console is the USB CDC ACM port; UART0 (GPIO0/1) is left alone.
pico_enable_stdio_usb(usb-console 1)
pico_enable_stdio_uart(usb-console 0)

# usb-console.uf2, .bin, .hex, .dis and .map
pico_add_extra_outputs(usb-console)

# The code on the acquisition's and the sending's paths in RAM, checked
# after the link (ram_code.cmake).
include(${CMAKE_CURRENT_LIST_DIR}/ram_code.cmake)
contiki_ram_code(usb-console)
