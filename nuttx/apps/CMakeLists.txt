# ##############################################################################
# nuttx/apps/CMakeLists.txt
#
# Applications of the port.  nuttx/nuttx-apps/external is a symlink to this
# directory (made by script/setup.sh), which nuttx-apps' CMakeLists.txt adds.
# Each subdirectory with a CMakeLists.txt is added, and its Kconfig is sourced
# in the menu below.
# ##############################################################################

get_filename_component(COMMON ${NUTTX_DIR}/../../common ABSOLUTE)

# The sources shared with the Zephyr build (common/) are compiled with the
# compatibility layer's prelude, as the Zephyr build reads its configuration
# into every file; the port's own sources include NuttX's headers themselves.

set(PRELUDE -include ${COMMON}/compat/port/nuttx/common_prelude.h)

# The headers of the Zephyr compatibility layer (its NuttX part first).

set(COMPAT_INCLUDES ${COMMON}/compat/port/nuttx ${COMMON}/compat/include
                    ${COMMON}/compat/port)

nuttx_add_subdirectory()

nuttx_generate_kconfig(MENUDESC "Nano RP2040 Connect apps")
