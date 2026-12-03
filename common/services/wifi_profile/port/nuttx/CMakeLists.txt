# ##############################################################################
# common/services/wifi_profile/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The Wi-Fi profile of the NuttX build (WIFI_PROFILE, added by
# nuttx/apps/CMakeLists.txt): the Zephyr build's
# common/services/wifi_profile/wifi_profile.c with its NuttX part
# (port/nuttx/wifi_profile_os.h: the reconnection thread's ID), with the
# prelude, in one library on the stored Wi-Fi credentials
# (WIFI_CREDENTIALS, common/compat/port/nuttx/apps) and the key-value store
# (KV_STORE, common/services/kv/port/nuttx), which the init task uses.  Its include
# path has the service's public headers (include/: wifi_profile.h).
# ##############################################################################

if(CONFIG_WIFI_PROFILE)
  set(WIFI_PROFILE_DIR ${COMMON}/services/wifi_profile)

  nuttx_add_library(wifi_profile)
  target_sources(wifi_profile PRIVATE ${WIFI_PROFILE_DIR}/wifi_profile.c)
  target_include_directories(
    wifi_profile
    PRIVATE ${COMPAT_INCLUDES} ${COMMON}/drivers/nina/include
            ${COMMON}/services/kv/include ${WIFI_PROFILE_DIR}/include
            ${WIFI_PROFILE_DIR}/port/nuttx)
  target_compile_options(wifi_profile PRIVATE ${PRELUDE})
endif()
