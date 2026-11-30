# SPDX-License-Identifier: MIT
# The "dmesg" command of the Zephyr build: the shared
# common/shell/dmesg/dmesg_shell.c, on the RAM log of
# common/compat/port/zephyr/log_ram.cmake (log_ram.h).  include() this file
# from the application's CMakeLists.txt with COMMON_DIR set to the
# repository's common/; it adds the source to the application.
#
# The layer's directories are on the include path of the source for ""
# includes only (-iquote), as in log_ram.cmake: common/compat/include also
# holds the layer's substitutes of Zephyr's headers (its zephyr/), which must
# never replace Zephyr's <zephyr/...>.
set(dmesg_shell_source ${COMMON_DIR}/shell/dmesg/dmesg_shell.c)
target_sources(app PRIVATE ${dmesg_shell_source})
set_property(SOURCE ${dmesg_shell_source} APPEND PROPERTY COMPILE_OPTIONS
  -iquote${COMMON_DIR}/compat/port/zephyr -iquote${COMMON_DIR}/compat/include
  -iquote${COMMON_DIR}/compat/internal -iquote${COMMON_DIR}/compat/port)
