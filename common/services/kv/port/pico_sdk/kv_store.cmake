# SPDX-License-Identifier: MIT
# The key-value store of the builds on the Pico SDK (common/services/kv:
# kv_store.c, shared with the Zephyr and NuttX builds, and kv_store_wipe() of
# port/generic/kv_store_wipe.c), on the copies of Zephyr's settings and NVS
# in the key-value area.  include() this file from the application's
# CMakeLists.txt, then call
#
#   pico_sdk_kv_store(<target>)
#
# after pico_sdk_kv(<target>) (common/compat/port/pico_sdk/kv.cmake: the
# settings on the area).  It adds to the target:
#
# - the store's sources, compiled with the prelude of the shared sources
#   (common_prelude.h), as in compat.cmake; kv_store_wipe.c also reads the
#   settings' private header (settings_priv.h, its lock);
# - the include directory of the store's users (common/services/kv/include:
#   kv_store.h);
# - CONFIG_KV_STORE=1 for every source of the target, the NuttX build's
#   option of the store, which the application's start
#   (common/imu/app_main.c) reads.

function(pico_sdk_kv_store target)
  set(kv_store_dir ${PICO_SDK_COMMON_DIR}/services/kv)
  set(kv_store_sources
    ${kv_store_dir}/kv_store.c
    ${kv_store_dir}/port/generic/kv_store_wipe.c
  )

  target_sources(${target} PRIVATE ${kv_store_sources})

  target_include_directories(${target} PRIVATE
    ${kv_store_dir}/include
  )

  target_compile_definitions(${target} PRIVATE
    CONFIG_KV_STORE=1
  )

  set_source_files_properties(${kv_store_sources} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
  set_property(SOURCE ${kv_store_dir}/port/generic/kv_store_wipe.c APPEND PROPERTY
    INCLUDE_DIRECTORIES ${PICO_SDK_COMMON_DIR}/compat/subsys/settings/src
  )
endfunction()
