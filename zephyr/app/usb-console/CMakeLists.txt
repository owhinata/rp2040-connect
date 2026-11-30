cmake_minimum_required(VERSION 3.28.0)
# The parts of common/ that the application links: each is a Zephyr module with its own build
# rules and options (zephyr/module.yml, CMakeLists.txt and Kconfig in its directory): the
# RP2040's divider, the NINA-W102 driver with its "nina" command and devicetree binding, the
# LSM6DSO driver, and the measurement application's modules (common/imu).
set(COMMON_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../common)
cmake_path(NORMAL_PATH COMMON_DIR)
list(APPEND ZEPHYR_EXTRA_MODULES ${COMMON_DIR}/chip/rp2040/port/zephyr
  ${COMMON_DIR}/drivers/nina/port/zephyr ${COMMON_DIR}/drivers/lsm6dso/port/zephyr
  ${COMMON_DIR}/imu/port/zephyr)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(usb_console)

# main(): the start of the application's modules (common/imu/app_main.h), the NINA passthrough
# mode on request (nina_passthrough.h), and "kernel ps" on the interval arithmetic shared with
# the other builds' "ps" (common/shell/include/ps_interval.h) and the kernel's internal headers
# for the interrupt stack (z_stack_space_get(), as Thread Analyzer).
target_sources(app PRIVATE src/main.c)
target_include_directories(app PRIVATE ${COMMON_DIR}/imu ${COMMON_DIR}/drivers/nina/include)
set_property(SOURCE src/main.c APPEND PROPERTY INCLUDE_DIRECTORIES ${COMMON_DIR}/shell/include
  ${ZEPHYR_BASE}/kernel/include ${ZEPHYR_BASE}/arch/${ARCH}/include)

# The parts that only add sources: the "i2c_dma" command, and the RAM log with "dmesg".
include(${COMMON_DIR}/shell/port/zephyr/i2c_dma_shell.cmake)
include(${COMMON_DIR}/compat/port/zephyr/log_ram.cmake)

# The code of the sensor's and the send's paths runs from RAM: the list and the check after the
# link are in ram_code.cmake.
include(ram_code.cmake)
