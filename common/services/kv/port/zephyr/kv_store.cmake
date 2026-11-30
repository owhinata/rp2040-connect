# SPDX-License-Identifier: MIT
# The key-value store of the Zephyr build: the shared
# common/services/kv/kv_store.c on Zephyr's settings (CONFIG_SETTINGS on NVS)
# and kv_store_wipe() of this directory's kv_store_wipe.c.  include() this
# file from the application's CMakeLists.txt with COMMON_DIR set to the
# repository's common/; with CONFIG_KV_STORE (the application's option,
# common/app/port/zephyr/Kconfig) it adds the sources to the application and
# the store's public headers (include/: kv_store.h) to the application's
# include path.  kv_store_wipe.c also reads the settings' private header
# (settings_priv.h of Zephyr's subsys/settings/src: the settings' lock).
# The application's modules that use the store (common/app/port/zephyr) add
# include/ to their own library.
if(CONFIG_KV_STORE)
  set(kv_store_wipe_source ${COMMON_DIR}/services/kv/port/zephyr/kv_store_wipe.c)
  target_sources(app PRIVATE ${COMMON_DIR}/services/kv/kv_store.c ${kv_store_wipe_source})
  target_include_directories(app PRIVATE ${COMMON_DIR}/services/kv/include)
  set_property(SOURCE ${kv_store_wipe_source} APPEND PROPERTY INCLUDE_DIRECTORIES
    ${ZEPHYR_BASE}/subsys/settings/src)
endif()
