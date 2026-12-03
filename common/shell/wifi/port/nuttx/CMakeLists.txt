# ##############################################################################
# common/shell/wifi/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "wifi" command (wifi_credentials_shell.c here, the NuttX build's copy of
# Zephyr's wifi_credentials_shell.c on subcmd.c), on the stored Wi-Fi
# credentials (WIFI_CREDENTIALS, common/compat/port/nuttx/apps): a builtin
# application of the NuttX build, added by nuttx/apps/CMakeLists.txt.
# ##############################################################################

if(CONFIG_APP_WIFI)
  nuttx_add_application(
    NAME wifi
    SRCS wifi_credentials_shell.c
    STACKSIZE ${CONFIG_APP_WIFI_STACKSIZE}
    PRIORITY ${CONFIG_APP_WIFI_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES}
                        ${COMMON}/drivers/nina/include ${COMMON}/services/kv/include)
endif()
