# ##############################################################################
# boards/arduino-nano-rp2040-connect/cmake/Toolchain.cmake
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

# The board's flags for the whole build.  NuttX's top-level CMakeLists.txt
# includes this file before it adds arch/ and the other directories.  The
# linker script is set in src/CMakeLists.txt.

# boot2 (boot2_at25sf128a.S): run the flash at clk_sys / 2 (62.5 MHz) instead of
# that file's default clk_sys / 4, as the Zephyr build and the Pico SDK boards
# do.  arch/arm/src/rp2040/boot2/rp2040_boot_stage2.cmake adds these to its own
# flags (nuttx/patches/nuttx/0014).

list(APPEND BOOT2CFLAGS -DPICO_FLASH_SPI_CLKDIV=2)

# Integer division on the SIO divider: every call of libgcc's division helpers
# goes to the Pico SDK's routines (divider_hardware.S, src/CMakeLists.txt),
# which define them as __wrap_<name>.  nuttx/script/build.sh checks that
# libgcc's are not linked.

if(CONFIG_RP2040_PICO_DIVIDER)
  add_link_options(
    -Wl,--wrap=__aeabi_idiv -Wl,--wrap=__aeabi_idivmod
    -Wl,--wrap=__aeabi_uidiv -Wl,--wrap=__aeabi_uidivmod
    -Wl,--wrap=__aeabi_ldivmod -Wl,--wrap=__aeabi_uldivmod)
endif()

# The RP2040's code that no OS owns, shared with the Zephyr and FreeRTOS builds
# (common/chip/rp2040/include), for the board, the drivers and the
# applications.

include_directories(${NUTTX_DIR}/../../common/chip/rp2040/include)
