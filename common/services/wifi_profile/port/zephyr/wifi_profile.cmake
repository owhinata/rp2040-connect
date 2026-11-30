# SPDX-License-Identifier: MIT
# The Wi-Fi profile of the Zephyr build: the shared
# common/services/wifi_profile/wifi_profile.c on Zephyr's wifi_credentials.
# include() this file from the application's CMakeLists.txt with COMMON_DIR
# set to the repository's common/; with CONFIG_WIFI_PROFILE (the
# application's option, common/imu/port/zephyr/Kconfig) it adds the source
# to the application and the service's public headers (include/:
# wifi_profile.h) to the application's include path.  The source also reads
# this directory (wifi_profile_os.h: the reconnection thread's ID), the
# key-value store's kv_store.h and the NINA driver's nina_wifi.h.  The
# application's modules that use the service (common/imu/port/zephyr) add
# include/ to their own library.
if(CONFIG_WIFI_PROFILE)
  set(wifi_profile_dir ${COMMON_DIR}/services/wifi_profile)
  target_sources(app PRIVATE ${wifi_profile_dir}/wifi_profile.c)
  target_include_directories(app PRIVATE ${wifi_profile_dir}/include)
  set_property(SOURCE ${wifi_profile_dir}/wifi_profile.c APPEND PROPERTY INCLUDE_DIRECTORIES
    ${wifi_profile_dir}/port/zephyr ${COMMON_DIR}/services/kv/include
    ${COMMON_DIR}/drivers/nina/include)
endif()
