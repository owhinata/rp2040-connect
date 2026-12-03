# ##############################################################################
# common/compat/port/nuttx/apps/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The Zephyr compatibility layer's part in the applications of the NuttX build
# (added by nuttx/apps/CMakeLists.txt; its kernel side is nuttx/drivers/compat):
#
# - the shell's command handling (SUBCMD): subcmd_main()
#   (common/compat/shell_cmd/subcmd.c) and z_shell_cmd_main()
#   (common/compat/shell_cmd/zshell.c, the Zephyr shell's command handling)
#   for the commands, with the NuttX shell backends
#   (common/compat/port/nuttx/zshell_os_impl.h);
# - the stored Wi-Fi credentials (WIFI_CREDENTIALS): the copies of Zephyr's
#   wifi_credentials.c and its settings backend (common/compat), on the
#   settings of the key-value store (KV_STORE,
#   common/services/kv/port/nuttx), with the prelude.  The "wifi" command
#   is common/shell/wifi/port/nuttx; the Wi-Fi profile with its
#   reconnection thread (WIFI_PROFILE) is
#   common/services/wifi_profile/port/nuttx.
# ##############################################################################

if(CONFIG_SUBCMD)
  nuttx_add_library(subcmd)
  target_sources(subcmd PRIVATE ${COMMON}/compat/shell_cmd/subcmd.c
                                ${COMMON}/compat/shell_cmd/zshell.c)
  target_include_directories(subcmd PRIVATE ${COMPAT_INCLUDES})
endif()

if(CONFIG_WIFI_CREDENTIALS)
  nuttx_add_library(wifi_credentials)
  target_sources(
    wifi_credentials
    PRIVATE ${COMMON}/compat/wifi_credentials.c
            ${COMMON}/compat/wifi_credentials_backend_settings.c)
  target_include_directories(
    wifi_credentials PRIVATE ${COMPAT_INCLUDES} ${COMMON}/compat/internal
                             ${COMMON}/drivers/nina/include
                             ${COMMON}/services/kv/include)
  target_compile_options(wifi_credentials PRIVATE ${PRELUDE})
endif()
