# ##############################################################################
# nuttx/apps/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# Applications of the port.  nuttx/nuttx-apps/external is a symlink to this
# directory (made by script/setup.sh), which nuttx-apps' CMakeLists.txt adds.
# First the services of common/services whose NuttX build rules are in their
# port/nuttx (APPS_SERVICES), in the order of the list, each with its binary
# directory services/<name>.  Then the applications: the subdirectories here
# with a CMakeLists.txt and the shell commands of common/shell whose NuttX
# build rules are in their port/nuttx (APPS_SHELL_COMMANDS), added in the
# order of their names (the order of their archives on the link line), each
# with its binary directory named after it.  Last, the Zephyr compatibility
# layer's part in the applications' libraries (common/compat/port/nuttx/apps:
# the shell's command handling and the stored Wi-Fi credentials), with its
# binary directory compat.  The Kconfig files are sourced in the same order in
# the menu below.
# ##############################################################################

get_filename_component(COMMON ${NUTTX_DIR}/../../common ABSOLUTE)

# The sources shared with the Zephyr build (common/) are compiled with the
# compatibility layer's prelude, as the Zephyr build reads its configuration
# into every file; the port's own sources include NuttX's headers themselves.

set(PRELUDE -include ${COMMON}/compat/port/nuttx/common_prelude.h)

# The headers of the Zephyr compatibility layer (its NuttX part first).

set(COMPAT_INCLUDES ${COMMON}/compat/port/nuttx ${COMMON}/compat/include
                    ${COMMON}/compat/port)

# The services of common/services built here: common/services/<name>/port/nuttx.

set(APPS_SERVICES kv imu time_sync wifi_profile)

# The shell commands of common/shell built here: an entry <command> is
# common/shell/<command>/port/nuttx, named <command>; an entry
# <command>/<name> is common/shell/<command>/port/nuttx/<name>, named <name>,
# for a command directory with several applications (the kernel commands).

set(APPS_SHELL_COMMANDS
    dmesg
    i2c
    i2c_dma
    imu
    kernel/bootsel
    kernel/irqstack
    kv
    nina
    ntp
    sensor
    wifi)

file(
  GLOB apps_local
  LIST_DIRECTORIES false
  RELATIVE ${CMAKE_CURRENT_LIST_DIR}
  ${CMAKE_CURRENT_LIST_DIR}/*/CMakeLists.txt)
list(TRANSFORM apps_local REPLACE "/CMakeLists.txt$" "")
set(apps_names ${apps_local})
foreach(command ${APPS_SHELL_COMMANDS})
  get_filename_component(apps_name ${command} NAME)
  string(REGEX REPLACE "^([^/]+)" "\\1/port/nuttx" apps_dir ${command})
  list(APPEND apps_names ${apps_name})
  set(apps_shell_dir_${apps_name} ${COMMON}/shell/${apps_dir})
endforeach()
list(SORT apps_names)

set(apps_dirs)
foreach(service ${APPS_SERVICES})
  set(apps_dir ${COMMON}/services/${service}/port/nuttx)
  list(APPEND apps_dirs ${apps_dir})
  add_subdirectory(${apps_dir} ${CMAKE_CURRENT_BINARY_DIR}/services/${service})
endforeach()

foreach(apps_name ${apps_names})
  if(DEFINED apps_shell_dir_${apps_name})
    set(apps_dir ${apps_shell_dir_${apps_name}})
  else()
    set(apps_dir ${CMAKE_CURRENT_LIST_DIR}/${apps_name})
  endif()
  list(APPEND apps_dirs ${apps_dir})
  add_subdirectory(${apps_dir} ${CMAKE_CURRENT_BINARY_DIR}/${apps_name})
endforeach()

set(apps_dir ${COMMON}/compat/port/nuttx/apps)
list(APPEND apps_dirs ${apps_dir})
add_subdirectory(${apps_dir} ${CMAKE_CURRENT_BINARY_DIR}/compat)

# The menu of the applications' options, written as nuttx_generate_kconfig()
# writes it (nuttx/cmake/nuttx_kconfig.cmake: the file that nuttx-apps' own
# generated Kconfig sources for this directory, once, before the
# configuration), with the Kconfig files in the order above.

if(NOT EXISTS ${NUTTX_APPS_BINDIR}/Kconfig)
  string(REPLACE "/" "_" apps_kconfig_prefix ${CMAKE_CURRENT_LIST_DIR})
  set(apps_kconfig ${NUTTX_APPS_BINDIR}/${apps_kconfig_prefix}_Kconfig)
  file(WRITE ${apps_kconfig} "menu \"Nano RP2040 Connect apps\"\n")
  foreach(apps_dir ${apps_dirs})
    if(EXISTS ${apps_dir}/Kconfig)
      file(APPEND ${apps_kconfig} "source \"${apps_dir}/Kconfig\"\n")
    endif()
  endforeach()
  file(APPEND ${apps_kconfig} "endmenu # Nano RP2040 Connect apps\n")
endif()
