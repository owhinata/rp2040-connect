# SPDX-License-Identifier: MIT
# The Wi-Fi profile of the builds on the Pico SDK
# (common/services/wifi_profile/wifi_profile.c, shared with the Zephyr and
# NuttX builds: the migration of the old profile to the stored credentials,
# the automatic connection and the thread wifi_reconnect_tid).  include()
# this file from the application's CMakeLists.txt, then call
#
#   pico_sdk_wifi_profile(<target>)
#
# after pico_sdk_kv_store(), pico_sdk_nina() and pico_sdk_wifi()
# (common/services/kv/port/pico_sdk/kv_store.cmake,
# common/drivers/nina/port/pico_sdk/nina.cmake,
# common/compat/port/pico_sdk/wifi.cmake: the key-value store's kv_store.h,
# the NINA's nina_wifi.h, the stored credentials and the net_mgmt events).
# It adds to the target:
#
# - the source, compiled with the prelude of the shared sources
#   (common_prelude.h), as in compat.cmake, with its part for the OSes on
#   the layer's generic kernel part (port/generic/wifi_profile_os.h: the
#   thread's ID, which the application's K_THREAD_DEFINE_START() sets);
# - the include directory of the service's users (include/:
#   wifi_profile.h);
# - CONFIG_WIFI_PROFILE=1 for every source of the target, the NuttX build's
#   option of the service, which the application's start
#   (common/app/app_main.c, app_init.c) reads.
#
# The application calls wifi_profile_init() after kv_store_init(), in the
# order of the Zephyr build's boot (see usb_console.c).

function(pico_sdk_wifi_profile target)
  set(wifi_profile_dir ${PICO_SDK_COMMON_DIR}/services/wifi_profile)
  set(wifi_profile_source ${wifi_profile_dir}/wifi_profile.c)

  target_sources(${target} PRIVATE ${wifi_profile_source})

  target_include_directories(${target} PRIVATE
    ${wifi_profile_dir}/include
  )

  target_compile_definitions(${target} PRIVATE
    CONFIG_WIFI_PROFILE=1
  )

  set_source_files_properties(${wifi_profile_source} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
  set_property(SOURCE ${wifi_profile_source} APPEND PROPERTY
    INCLUDE_DIRECTORIES ${wifi_profile_dir}/port/generic
  )
endfunction()
