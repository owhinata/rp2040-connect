# ##############################################################################
# common/services/kv/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The key-value store of the NuttX build (KV_STORE, added by
# nuttx/apps/CMakeLists.txt): the Zephyr build's store
# (common/services/kv/kv_store.c) with kv_store_wipe()
# (port/generic/kv_store_wipe.c) on the copies of Zephyr's settings and NVS
# and the flash device of the key-value area (common/compat), all with the
# prelude, in one library that the init task, the IMU service (APP_IMU), the
# Wi-Fi credentials (WIFI_CREDENTIALS) and the "kv" command (APP_KV) use.
# Their include path has the store's public headers (include/: kv_store.h).
# ##############################################################################

if(CONFIG_KV_STORE)
  set(KV_STORE_DIR ${COMMON}/services/kv)
  set(SUBSYS ${COMMON}/compat/subsys)
  set(ZEPHYR_KV_SRCS
      ${SUBSYS}/settings/src/settings.c
      ${SUBSYS}/settings/src/settings_store.c
      ${SUBSYS}/settings/src/settings_init.c
      ${SUBSYS}/settings/src/settings_nvs.c
      ${SUBSYS}/kvss/nvs/nvs.c
      ${SUBSYS}/crc/crc8_sw.c)

  nuttx_add_library(kv_store)
  target_sources(
    kv_store
    PRIVATE ${KV_STORE_DIR}/kv_store.c ${KV_STORE_DIR}/port/generic/kv_store_wipe.c
            ${COMMON}/compat/zephyr_flash_kv.c ${ZEPHYR_KV_SRCS})
  target_include_directories(
    kv_store PRIVATE ${COMPAT_INCLUDES} ${SUBSYS}/settings/include
                     ${SUBSYS}/settings/src ${KV_STORE_DIR}/include)
  target_compile_options(kv_store PRIVATE ${PRELUDE})

  # The copies of Zephyr's code read the Zephyr build's Kconfig values, and
  # test unset options with #if as Zephyr does (no -Wundef).
  set_source_files_properties(
    ${ZEPHYR_KV_SRCS}
    PROPERTIES COMPILE_OPTIONS
               "-include;${COMMON}/compat/include/zephyr_kv_config.h;-Wno-undef")

  # nvs.c prints uint32_t values with %d, %u and %x: Zephyr's uint32_t is
  # unsigned int, NuttX's unsigned long (the same 32 bits).
  set_property(
    SOURCE ${SUBSYS}/kvss/nvs/nvs.c
    APPEND
    PROPERTY COMPILE_OPTIONS -Wno-format)
endif()
