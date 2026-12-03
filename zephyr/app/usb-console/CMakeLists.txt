# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.28.0)
# The parts of common/ that the application links: each is a Zephyr module with its own build
# rules and options (zephyr/module.yml, CMakeLists.txt and Kconfig in its directory): the
# RP2040's divider, the NINA-W102 driver with its devicetree binding, the LSM6DSO driver, and
# the application's start with the options of its modules (common/app).
set(COMMON_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../common)
cmake_path(NORMAL_PATH COMMON_DIR)
list(APPEND ZEPHYR_EXTRA_MODULES ${COMMON_DIR}/chip/rp2040/port/zephyr
  ${COMMON_DIR}/drivers/nina/port/zephyr ${COMMON_DIR}/drivers/lsm6dso/port/zephyr
  ${COMMON_DIR}/app/port/zephyr)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(usb_console)

# main(): the start of the application's modules (common/app/app_main.h), the NINA passthrough
# mode on request (nina_passthrough.h), and "kernel ps" on the interval arithmetic shared with
# the other builds' "ps" (common/shell/kernel/include/ps_interval.h) and the kernel's internal headers
# for the interrupt stack (z_stack_space_get(), as Thread Analyzer).
target_sources(app PRIVATE src/main.c)
target_include_directories(app PRIVATE ${COMMON_DIR}/app ${COMMON_DIR}/drivers/nina/include)
set_property(SOURCE src/main.c APPEND PROPERTY INCLUDE_DIRECTORIES ${COMMON_DIR}/shell/kernel/include
  ${ZEPHYR_BASE}/kernel/include ${ZEPHYR_BASE}/arch/${ARCH}/include)

# The parts that only add sources: the "i2c_dma" command, the RAM log, the services (the
# key-value store, the IMU acquisition service, the time synchronization and the Wi-Fi profile:
# common/services/<service>, port/zephyr) and the "dmesg", "nina", "kv", "imu" and "ntp"
# commands (each command's build rules are in its directory of common/shell, port/zephyr).
include(${COMMON_DIR}/shell/i2c_dma/port/zephyr/i2c_dma_shell.cmake)
include(${COMMON_DIR}/compat/port/zephyr/log_ram.cmake)
include(${COMMON_DIR}/services/kv/port/zephyr/kv_store.cmake)
include(${COMMON_DIR}/services/imu/port/zephyr/imu.cmake)
include(${COMMON_DIR}/services/time_sync/port/zephyr/time_sync.cmake)
include(${COMMON_DIR}/services/wifi_profile/port/zephyr/wifi_profile.cmake)
include(${COMMON_DIR}/shell/dmesg/port/zephyr/dmesg_shell.cmake)
include(${COMMON_DIR}/shell/nina/port/zephyr/nina_shell.cmake)
include(${COMMON_DIR}/shell/kv/port/zephyr/kv_shell.cmake)
include(${COMMON_DIR}/shell/imu/port/zephyr/imu_shell.cmake)
include(${COMMON_DIR}/shell/ntp/port/zephyr/ntp_shell.cmake)

# The code of the sensor's and the send's paths runs from RAM: the list and the check after the
# link are in ram_code.cmake.
include(ram_code.cmake)
