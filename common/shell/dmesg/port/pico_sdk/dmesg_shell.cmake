# SPDX-License-Identifier: MIT
# The "dmesg" command of the builds on the Pico SDK: the stored text of the
# RAM log (common/shell/dmesg/dmesg_shell.c, shared with the Zephyr build).
# include() this file from the application's CMakeLists.txt, then call
#
#   pico_sdk_dmesg_shell(<target>)
#
# after pico_sdk_zephyr_compat() (common/compat/port/pico_sdk/compat.cmake:
# the layer with its shell and the RAM log, log_ram.h).  It adds the
# command's source, compiled with the prelude of the shared sources
# (common_prelude.h), as in compat.cmake; its SHELL_CMD_REGISTER() makes the
# root z_shell_root_dmesg for the application's table.

function(pico_sdk_dmesg_shell target)
  set(dmesg_shell_source ${PICO_SDK_COMMON_DIR}/shell/dmesg/dmesg_shell.c)

  target_sources(${target} PRIVATE ${dmesg_shell_source})

  set_source_files_properties(${dmesg_shell_source} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
endfunction()
