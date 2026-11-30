# ##############################################################################
# boards/arduino-nano-rp2040-connect/CMakeLists.txt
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

# Derived from boards/arm/rp2040/raspberrypi-pico/CMakeLists.txt (NuttX
# 13.1.0).  The board's flags for the whole build are in cmake/Toolchain.cmake,
# its linker script in scripts/; nuttx/script/build.sh checks the image and
# writes the UF2 (in place of the Pico board's picotool step).

add_subdirectory(src)

# The RP2040 boards' common code (CONFIG_ARCH_BOARD_COMMON), which NuttX's
# CMake build adds by itself only for a board in boards/arm/rp2040/.

add_subdirectory(${NUTTX_DIR}/boards/arm/rp2040/common rp2040_common)
