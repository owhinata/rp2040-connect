# SPDX-License-Identifier: MIT
# The key-value store of the Zephyr build: the shared
# common/services/kv/kv_store.c on Zephyr's settings (CONFIG_SETTINGS on NVS;
# the Zephyr build has no kv_store_wipe()).  include() this file from the
# application's CMakeLists.txt with COMMON_DIR set to the repository's
# common/; with CONFIG_KV_STORE (the application's option,
# common/imu/port/zephyr/Kconfig) it adds the source to the application and
# the store's public headers (include/: kv_store.h) to the application's
# include path.  The application's modules that use the store
# (common/imu/port/zephyr) add include/ to their own library.
if(CONFIG_KV_STORE)
  target_sources(app PRIVATE ${COMMON_DIR}/services/kv/kv_store.c)
  target_include_directories(app PRIVATE ${COMMON_DIR}/services/kv/include)
endif()
