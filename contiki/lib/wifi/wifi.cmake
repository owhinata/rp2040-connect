# SPDX-License-Identifier: Apache-2.0
# The Wi-Fi of the Contiki-NG build (include/wifi_contiki.h).  include()
# this file from the application's CMakeLists.txt, after
# contiki/lib/nina/nina.cmake, then call
#
#   contiki_wifi(<target>)
#
# It adds:
#
# - the network events, the NINA's interface and its task, the requests
#   and the automatic connection (net_mgmt.c, nina_net.c, wifi_mgmt.c,
#   wifi_profile.c: the other builds' common/compat/zephyr_net_mgmt.c,
#   common/drivers/nina/port/zephyr/nina_net.c, common/compat/
#   zephyr_wifi_mgmt.c and common/services/wifi_profile/wifi_profile.c with
#   their threads and waits as processes and protothreads);
# - "wifi" (shell/wifi_shell.c, a protothread copy of common/shell/wifi/
#   wifi_shell.c);
# - from common/ as they are: the layer's interface
#   (compat/net_offload/zephyr_net_if.c), the Wi-Fi texts
#   (compat/zephyr_wifi_utils.c), the stored credentials
#   (compat/wifi_credentials.c and its settings backend), "wifi cred"
#   (shell/wifi/wifi_credentials_shell.c) and "ifconfig"
#   (shell/net/ifconfig_shell.c), with the options of the other builds on
#   the Pico SDK (common/compat/port/pico_sdk/wifi.cmake and
#   common/shell/wifi/port/pico_sdk/wifi_shell.cmake);
# - CONFIG_WIFI_CREDENTIALS for the whole target (so "kv wipe confirm"
#   also empties the credentials' cache, common/shell/kv/kv_shell.c) and
#   CONFIG_WIFI_PROFILE (app_main() starts the automatic connection);
# - the include directories of the layer's network part
#   (compat/net_offload/include, before compat/include: its net_ip.h) and
#   of wifi_profile.h.
#
# This directory's sources are compiled with -Wall -Wextra -Werror, the
# shared ones as the other builds compile them, with -Wall -Wextra -Werror
# added.

get_filename_component(CONTIKI_WIFI_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_wifi target)
  set(compat ${CONTIKI_COMMON_DIR}/compat)
  set(sources
    ${CONTIKI_WIFI_DIR}/net_mgmt.c
    ${CONTIKI_WIFI_DIR}/nina_net.c
    ${CONTIKI_WIFI_DIR}/wifi_mgmt.c
    ${CONTIKI_WIFI_DIR}/wifi_profile.c
    ${CONTIKI_WIFI_DIR}/shell/wifi_shell.c
  )
  set(prelude_sources
    ${compat}/zephyr_wifi_utils.c
  )
  set(cred_source ${compat}/wifi_credentials.c)
  set(backend_source ${compat}/wifi_credentials_backend_settings.c)
  set(cred_shell_source ${CONTIKI_COMMON_DIR}/shell/wifi/wifi_credentials_shell.c)
  set(plain_sources
    ${compat}/net_offload/zephyr_net_if.c
    ${CONTIKI_COMMON_DIR}/shell/net/ifconfig_shell.c
  )
  target_sources(${target} PRIVATE
    ${sources} ${prelude_sources} ${cred_source} ${backend_source} ${cred_shell_source}
    ${plain_sources}
  )

  target_include_directories(${target} BEFORE PRIVATE
    ${compat}/net_offload/include
  )
  target_include_directories(${target} PRIVATE
    ${CONTIKI_WIFI_DIR}/include
    ${CONTIKI_COMMON_DIR}/services/wifi_profile/include
    ${compat}/libc_net/include
  )

  target_compile_definitions(${target} PRIVATE
    CONFIG_WIFI_CREDENTIALS=1
    CONFIG_WIFI_PROFILE=1
  )

  set_property(SOURCE ${sources} ${prelude_sources} ${cred_source} ${backend_source}
    ${cred_shell_source} ${plain_sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
  set_property(SOURCE ${sources} ${prelude_sources} ${cred_source} ${backend_source}
    ${cred_shell_source}
    APPEND PROPERTY COMPILE_OPTIONS -include ${CONTIKI_COMMON_PRELUDE}
  )
  set_property(SOURCE ${cred_source} APPEND PROPERTY COMPILE_OPTIONS -Wno-type-limits)
  set_property(SOURCE ${backend_source} APPEND PROPERTY COMPILE_OPTIONS -Wno-sign-compare)
  set_property(SOURCE ${cred_shell_source}
    APPEND PROPERTY COMPILE_OPTIONS -Wno-format -Wno-unused-parameter
  )
endfunction()
