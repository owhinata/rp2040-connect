# SPDX-License-Identifier: MIT
# The "ifconfig" command of the builds on the Pico SDK: the NuttX build's
# lines for wlan0, on the state of the layer's network interface
# (common/shell/net/ifconfig_shell.c).  include() this file from the
# application's CMakeLists.txt, then call
#
#   pico_sdk_ifconfig_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_wifi()
# (common/compat/port/pico_sdk/compat.cmake, wifi.cmake there: the layer with
# its shell and its network part, <zephyr/net/net_if.h>).  It adds the
# command's source, which is written without the prelude of the shared
# sources and is compiled without it; its SHELL_CMD_REGISTER() makes the
# root z_shell_root_ifconfig for the application's table.

function(pico_sdk_ifconfig_shell target)
  target_sources(${target} PRIVATE
    ${PICO_SDK_COMMON_DIR}/shell/net/ifconfig_shell.c
  )
endfunction()
