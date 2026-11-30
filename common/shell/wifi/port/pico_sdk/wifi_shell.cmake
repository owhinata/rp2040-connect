# SPDX-License-Identifier: MIT
# The "wifi" command of the builds on the Pico SDK: connect, disconnect, scan
# and status (common/shell/wifi/wifi_shell.c, the part of Zephyr's
# wifi_shell.c the NINA-W102 driver serves; wifi_shell_init() at boot) and
# "wifi cred" (common/shell/wifi/wifi_credentials_shell.c, the unchanged
# copy of Zephyr's subsys/net/lib/wifi_credentials/wifi_credentials_shell.c
# of v4.5.0; common/tests/run.sh compares it with the Zephyr tree).  The
# Zephyr build has Zephyr's own; the NuttX build's "wifi" (only "wifi cred")
# is port/nuttx.  include() this file from the application's
# CMakeLists.txt, then call
#
#   pico_sdk_wifi_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_wifi()
# (common/compat/port/pico_sdk/compat.cmake, wifi.cmake there: the layer with
# its shell, its network part and the stored credentials).  The
# application calls wifi_shell_init() in its task "main" (see
# usb_console.c) and lists the command in its table
# (SHELL_ENGINE_CMD(wifi)).
#
# Both sources are compiled with the prelude of the shared sources
# (common_prelude.h), as in compat.cmake.  The copy of Zephyr's
# wifi_credentials_shell.c is compiled unchanged, so the warnings of the
# application's -Wall -Wextra that its code gives are turned off for that
# file only: it prints size_t and uint32_t values with %d (-Wno-format;
# the values are small, and size_t, uint32_t and int are all 32 bits and
# passed alike on this target) and its list handler ignores its arguments
# (-Wno-unused-parameter).  Zephyr's build does not enable -Wextra.

function(pico_sdk_wifi_shell target)
  set(wifi_shell_source ${PICO_SDK_COMMON_DIR}/shell/wifi/wifi_shell.c)
  set(wifi_cred_shell_source ${PICO_SDK_COMMON_DIR}/shell/wifi/wifi_credentials_shell.c)

  target_sources(${target} PRIVATE
    ${wifi_shell_source}
    ${wifi_cred_shell_source}
  )

  set(prelude "-include;${PICO_SDK_PRELUDE}")
  set_source_files_properties(${wifi_shell_source} PROPERTIES
    COMPILE_OPTIONS "${prelude}"
  )
  set_source_files_properties(${wifi_cred_shell_source} PROPERTIES
    COMPILE_OPTIONS "${prelude};-Wno-format;-Wno-unused-parameter"
  )
endfunction()
