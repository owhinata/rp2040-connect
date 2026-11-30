# ##############################################################################
# nuttx/apps/imu/CMakeLists.txt
#
# The application's modules, all from common/ and compiled with the prelude:
# the key-value store (KV_STORE) and the IMU acquisition service with its "imu"
# command (APP_IMU).
# ##############################################################################

set(IMU ${COMMON}/imu)
set(SUBSYS ${COMMON}/compat/subsys)

set(IMU_INCLUDES ${COMPAT_INCLUDES} ${SUBSYS}/settings/include
                 ${SUBSYS}/settings/src ${IMU})

# The key-value store ----------------------------------------------------------
# The Zephyr build's store (kv_store.c, with the "kv" command's subcommands) on
# the copies of Zephyr's settings and NVS, the flash device of the key-value
# area and the hex conversions of the "kv" command.

if(CONFIG_KV_STORE)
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
    PRIVATE ${IMU}/kv_store.c ${COMMON}/compat/kv_store_wipe.c
            ${COMMON}/compat/zephyr_flash_kv.c
            ${COMMON}/compat/lib/utils/hex.c ${ZEPHYR_KV_SRCS})
  target_include_directories(kv_store PRIVATE ${IMU_INCLUDES})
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

  # Its SHELL_CMD_REGISTER(kv, ...) makes z_shell_main_kv(), which ../kv's
  # main() calls, instead of a main().
  set_source_files_properties(
    ${IMU}/kv_store.c PROPERTIES COMPILE_DEFINITIONS Z_SHELL_CMD_NAMED_MAIN)
endif()

# The IMU service and the "imu" command ----------------------------------------
# One application, libapps_imu.a (the linker script's RAM list names its
# objects).  The first source, imu_stream.c, has the command's main().

if(CONFIG_APP_IMU)
  set(SRCS
      ${IMU}/imu_stream.c
      ${IMU}/imu_raw_batch.c
      ${IMU}/imu_raw_packet.c
      ${IMU}/imu_raw_time.c
      ${IMU}/imu_tick_clock.c
      ${IMU}/imu_raw_queue.c
      ${IMU}/imu_cal.c
      ${IMU}/imu_cal_codec.c)

  # The MQTT transport, or its null implementation.
  if(CONFIG_IMU_RAW_MQTT)
    list(APPEND SRCS ${IMU}/imu_raw_mqtt.c ${IMU}/imu_raw_status.c
         ${IMU}/mqtt_min.c ${IMU}/mqtt_min_sock.c)
  else()
    list(APPEND SRCS ${IMU}/imu_raw_mqtt_null.c)
  endif()

  # The time synchronization, or its null implementation.  time_sync.c's
  # SHELL_CMD_REGISTER(ntp, ...) makes z_shell_main_ntp() for ../ntp.
  if(CONFIG_TIME_SYNC)
    list(APPEND SRCS ${IMU}/time_sync.c ${IMU}/time_offset.c)
    set_source_files_properties(
      ${IMU}/time_sync.c PROPERTIES COMPILE_DEFINITIONS Z_SHELL_CMD_NAMED_MAIN)
  else()
    list(APPEND SRCS ${IMU}/time_sync_null.c)
  endif()

  nuttx_add_application(
    NAME imu
    SRCS ${SRCS}
    STACKSIZE ${CONFIG_APP_IMU_STACKSIZE}
    PRIORITY ${CONFIG_APP_IMU_PRIORITY}
    INCLUDE_DIRECTORIES ${IMU_INCLUDES} ${COMMON}/drivers/nina/include
    COMPILE_FLAGS ${PRELUDE})
endif()
