# ##############################################################################
# boards/arduino-nano-rp2040-connect/src/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

# Derived from boards/arm/rp2040/raspberrypi-pico/src/CMakeLists.txt (NuttX
# 13.1.0).  The board's code, in libboard.a (the linker script's RAM list
# names it) with the RP2040 boards' common code.  No LED or button code: the
# LED pin is shared with D13/SCK and the board has no buttons.

get_filename_component(COMMON ${NUTTX_DIR}/../../common ABSOLUTE)

# The board's own sources ------------------------------------------------------

set(SRCS rp2040_boardinitialize.c rp2040_bringup.c rp2040_chipid.c
         rp2040_restart.c)

if(CONFIG_BOARD_USBDEV_SERIALSTR)
  list(APPEND SRCS rp2040_usbserial.c)
endif()

# The tickless system timer (TIMER ALARM0) and the idle loop with the CPU load
# measurement, in place of the in-tree rp2040_timerisr.c and rp2040_idle.c,
# which nuttx/patches/nuttx/0004 leaves out.

if(CONFIG_RP2040_TICKLESS)
  list(APPEND SRCS rp2040_oneshot.c rp2040_timerisr_alarm.c)
endif()

if(CONFIG_ARCH_IDLE_CUSTOM)
  list(APPEND SRCS rp2040_idle_cpuload.c)
endif()

# The perf counter on the TIMER (the CPU column of ps).

if(CONFIG_RP2040_PERF)
  list(APPEND SRCS rp2040_perf.c)
endif()

# The i2c0 and lsm6dsox devices of the Zephyr compatibility layer.

if(CONFIG_LSM6DSO_LOCAL)
  list(APPEND SRCS rp2040_lsm6dso.c)
endif()

# The stack sentinel in the scheduler's switch hook.

if(CONFIG_RP2040_STACK_SENTINEL)
  list(APPEND SRCS rp2040_stackcheck.c)
endif()

# Shared sources that need the chip's private headers --------------------------

# The key-value area's flash (the last 8 KiB): the RP2040's part shared with
# the FreeRTOS build and the boot ROM's flash operations of its NuttX part.

if(CONFIG_RP2040_FLASH_KV)
  list(APPEND SRCS ${COMMON}/chip/rp2040/rp2040_flash_kv.c
       ${COMMON}/chip/rp2040/port/nuttx/rp2040_flash_kv_os.c)
  target_include_directories(board PRIVATE ${COMMON}/chip/rp2040/port)
endif()

# GPIO bank 0 for the compatibility layer's gpio0 (the LSM6DSOX's INT1).

if(CONFIG_LSM6DSO_STREAM)
  list(APPEND SRCS ${COMMON}/compat/port/nuttx/rp2040_gpio_os.c)
endif()

# Integer division on the SIO divider ------------------------------------------
# The Pico SDK's divider_hardware.S, assembled with the SDK's headers and, for
# the two that the SDK's own build generates, the stand-ins in ./pico_sdk.
# cmake/Toolchain.cmake wraps libgcc's division helpers to its routines.

if(CONFIG_RP2040_PICO_DIVIDER)
  set(PICO_SDK_SRC $ENV{PICO_SDK_PATH}/src)
  set(DIVIDER ${PICO_SDK_SRC}/rp2_common/pico_divider/divider_hardware.S)
  set(DIVIDER_INCLUDES ${CMAKE_CURRENT_LIST_DIR}/pico_sdk)
  foreach(
    dir
    rp2040/hardware_regs
    rp2040/pico_platform
    rp2_common/hardware_base
    rp2_common/hardware_divider
    rp2_common/pico_platform_common
    rp2_common/pico_platform_compiler
    rp2_common/pico_platform_sections
    rp2_common/pico_platform_panic
    common/pico_base_headers)
    list(APPEND DIVIDER_INCLUDES ${PICO_SDK_SRC}/${dir}/include)
  endforeach()
  list(APPEND SRCS ${DIVIDER})
  set_source_files_properties(
    ${DIVIDER} TARGET_DIRECTORY board PROPERTIES INCLUDE_DIRECTORIES
                                                 "${DIVIDER_INCLUDES}")
endif()

target_sources(board PRIVATE ${SRCS})

# Include directories ----------------------------------------------------------
# This directory; rp2040_bringup.c starts the I2C controllers of the I2C
# driver's NuttX binding; the compatibility layer (its NuttX part first) and
# the NINA driver's headers for its users.

if(CONFIG_I2C_DW_I2C0 OR CONFIG_I2C_DW_I2C1)
  target_include_directories(board
                             PRIVATE ${COMMON}/drivers/i2c_dw/port/nuttx)
endif()

target_include_directories(
  board
  PRIVATE ${CMAKE_CURRENT_LIST_DIR}
          ${COMMON}/compat/port/nuttx
          ${COMMON}/drivers/nina/include
          ${COMMON}/drivers/nina/port/nuttx
          ${COMMON}/compat/include
          ${COMMON}/compat/port)

# The linker script.  Flash boot only (CONFIG_RP2040_FLASH_BOOT, which
# nuttx/script/build.sh checks).

set_property(
  GLOBAL PROPERTY LD_SCRIPT
                  "${NUTTX_BOARD_DIR}/scripts/arduino-nano-rp2040-connect-flash.ld")
