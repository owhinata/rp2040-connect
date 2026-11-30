# SPDX-License-Identifier: MIT
# The "kv" command of the builds on the Pico SDK: set, sethex, get, delete
# and wipe (common/shell/kv/kv_shell.c, shared with the Zephyr and NuttX
# builds; "kv wipe" of port/generic/kv_shell_os.h).  include() this file from
# the application's CMakeLists.txt, then call
#
#   pico_sdk_kv_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_kv_store()
# (common/compat/port/pico_sdk/compat.cmake, common/services/kv/port/
# pico_sdk/kv_store.cmake: the layer with its shell, the store's public
# header kv_store.h).  It adds the command's source and the hex conversions
# it uses (hex2bin(), bin2hex() of <zephyr/sys/util.h>: the copy of Zephyr's
# lib/utils/hex.c in common/compat), compiled with the prelude of the shared
# sources (common_prelude.h), as in compat.cmake; the command's source also
# reads its OS part (port/generic).  Its SHELL_CMD_REGISTER() makes the root
# z_shell_root_kv for the application's table.

function(pico_sdk_kv_shell target)
  set(kv_shell_source ${PICO_SDK_COMMON_DIR}/shell/kv/kv_shell.c)
  set(kv_shell_sources
    ${kv_shell_source}
    ${PICO_SDK_COMMON_DIR}/compat/lib/utils/hex.c
  )

  target_sources(${target} PRIVATE ${kv_shell_sources})

  set_source_files_properties(${kv_shell_sources} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
  set_property(SOURCE ${kv_shell_source} APPEND PROPERTY
    INCLUDE_DIRECTORIES ${PICO_SDK_COMMON_DIR}/shell/kv/port/generic
  )
endfunction()
