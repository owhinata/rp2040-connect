# ##############################################################################
# nuttx/apps/wifi/CMakeLists.txt
#
# The stored Wi-Fi credentials (the copy of Zephyr's wifi_credentials in
# common/compat, on the settings of the key-value store,
# common/services/kv/port/nuttx), the Wi-Fi profile with its
# reconnection thread (common/imu/wifi_profile.c; its NuttX part is
# common/imu/port/nuttx/wifi_profile_os.h), all three with the prelude, and
# the "wifi" command.
# ##############################################################################

set(WIFI_INCLUDES
    ${COMPAT_INCLUDES}
    ${COMMON}/compat/internal
    ${COMMON}/shell/include
    ${COMMON}/drivers/nina/include
    ${COMMON}/imu/port/nuttx
    ${COMMON}/imu
    ${COMMON}/services/kv/include)

if(CONFIG_WIFI_CREDENTIALS)
  nuttx_add_library(wifi_credentials)
  target_sources(
    wifi_credentials
    PRIVATE ${COMMON}/compat/wifi_credentials.c
            ${COMMON}/compat/wifi_credentials_backend_settings.c)
  if(CONFIG_WIFI_PROFILE)
    target_sources(wifi_credentials PRIVATE ${COMMON}/imu/wifi_profile.c)
  endif()
  target_include_directories(wifi_credentials PRIVATE ${WIFI_INCLUDES})
  target_compile_options(wifi_credentials PRIVATE ${PRELUDE})
endif()

if(CONFIG_APP_WIFI)
  nuttx_add_application(
    NAME wifi
    SRCS wifi_credentials_shell.c
    STACKSIZE ${CONFIG_APP_WIFI_STACKSIZE}
    PRIORITY ${CONFIG_APP_WIFI_PRIORITY}
    INCLUDE_DIRECTORIES ${WIFI_INCLUDES})
endif()
