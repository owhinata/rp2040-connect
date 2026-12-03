# ##############################################################################
# nuttx/drivers/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# Kernel-side code of the port: the board's platform drivers.  NuttX's CMake
# build adds a board's ../drivers (here nuttx/boards/drivers, a symlink to this
# directory made by script/setup.sh) and sources its Kconfig as
# drivers/platform/Kconfig.  The code is one kernel library,
# libdrivers_platform.a (the linker script's RAM list names it); each
# subdirectory adds its sources and include directories to it.
# ##############################################################################

get_filename_component(COMMON ${NUTTX_DIR}/../../common ABSOLUTE)

nuttx_add_kernel_library(drivers_platform)

# The sources shared with the Zephyr build and the compatibility layer's
# OS-independent ones (common/) are compiled with the layer's prelude, as the
# Zephyr build reads its configuration into every file.

set(PRELUDE -include ${COMMON}/compat/port/nuttx/common_prelude.h)

function(drivers_sources_with_prelude)
  target_sources(drivers_platform PRIVATE ${ARGN})
  set_source_files_properties(${ARGN} TARGET_DIRECTORY drivers_platform
                              PROPERTIES COMPILE_OPTIONS "${PRELUDE}")
endfunction()

add_subdirectory(log)
add_subdirectory(nina)
add_subdirectory(i2c_dw)
add_subdirectory(compat)
add_subdirectory(lsm6dso)

# The chip's private headers (arm_internal.h, rp2040_gpio.h, hardware/...) for
# the RP2040 parts of the drivers, as the board's sources get them.

target_include_directories(
  drivers_platform PRIVATE $<TARGET_PROPERTY:arch,INCLUDE_DIRECTORIES>
                           ${COMMON}/compat/include ${COMMON}/compat/port
                           ${COMMON}/compat/internal)
