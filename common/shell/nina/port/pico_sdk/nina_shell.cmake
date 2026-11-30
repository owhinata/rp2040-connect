# SPDX-License-Identifier: MIT
# The "nina" command of the builds on the Pico SDK: "nina version" and, with
# the NINA passthrough mode (CONFIG_NINA_PASSTHROUGH of the prelude), "nina
# passthrough confirm" (common/shell/nina/nina_shell.c, shared with the Zephyr
# build).  include() this file from the application's CMakeLists.txt, then
# call
#
#   pico_sdk_nina_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_nina()
# (common/compat/port/pico_sdk/compat.cmake, common/drivers/nina/port/
# pico_sdk/nina.cmake: the layer with its shell, the driver's public headers
# nina_wifi.h and nina_passthrough.h).  It adds the command's source,
# compiled with the prelude of the shared sources (common_prelude.h), as in
# compat.cmake; its SHELL_CMD_REGISTER() makes the root z_shell_root_nina for
# the application's table.

function(pico_sdk_nina_shell target)
  set(nina_shell_source ${PICO_SDK_COMMON_DIR}/shell/nina/nina_shell.c)

  target_sources(${target} PRIVATE ${nina_shell_source})

  set_source_files_properties(${nina_shell_source} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
endfunction()
