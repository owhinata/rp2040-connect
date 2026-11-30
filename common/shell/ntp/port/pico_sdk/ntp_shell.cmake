# SPDX-License-Identifier: MIT
# The "ntp" command of the builds on the Pico SDK: "ntp status"
# (common/shell/ntp/ntp_shell.c, shared with the Zephyr and NuttX builds).
# include() this file from the application's CMakeLists.txt, then call
#
#   pico_sdk_ntp_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_time_sync()
# (common/compat/port/pico_sdk/compat.cmake, common/services/time_sync/port/
# pico_sdk/time_sync.cmake: the layer with its shell, the service's public
# header time_sync.h).  It adds the command's source, compiled with the
# prelude of the shared sources (common_prelude.h: the CONFIG_NINA_NTP_*
# values it shows), as in compat.cmake.  Its SHELL_CMD_REGISTER() makes the
# root z_shell_root_ntp for the application's table.

function(pico_sdk_ntp_shell target)
  set(ntp_shell_source ${PICO_SDK_COMMON_DIR}/shell/ntp/ntp_shell.c)

  target_sources(${target} PRIVATE ${ntp_shell_source})

  set_source_files_properties(${ntp_shell_source} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
endfunction()
