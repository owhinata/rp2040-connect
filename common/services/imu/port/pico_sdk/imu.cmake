# SPDX-License-Identifier: MIT
# The IMU acquisition service of the builds on the Pico SDK
# (common/services/imu, shared with the Zephyr and NuttX builds).
# include() this file from the application's CMakeLists.txt, then call
#
#   pico_sdk_imu(<target>)
#
# after pico_sdk_zephyr_compat(), pico_sdk_kv_store() and pico_sdk_lsm6dso()
# (common/compat/port/pico_sdk/compat.cmake,
# common/services/kv/port/pico_sdk/kv_store.cmake,
# common/drivers/lsm6dso/port/pico_sdk/lsm6dso.cmake: the layer, the key-value store and
# the device lsm6dsox with its FIFO stream), with pico_sdk_nina(),
# pico_sdk_wifi() and pico_sdk_time_sync() in the same target (the sockets
# of the MQTT transport, the default gateway of the interface; the time
# synchronization of common/services/time_sync/port/pico_sdk/time_sync.cmake,
# whose time_sync.h the service reads).  Its "imu" command is
# common/shell/imu/port/pico_sdk/imu_shell.cmake.  It adds to the target the
# NuttX build's sources of CONFIG_APP_IMU with CONFIG_IMU_RAW_MQTT
# (common/services/imu/port/nuttx/CMakeLists.txt), in its order:
#
# - the service (imu_stream.c: the thread imu_stream_tid, which the
#   application starts with K_THREAD_DEFINE_START(), and imu_stream.h's
#   start, stop and status; the batches internal/imu_raw_batch.c,
#   internal/imu_raw_packet.c, imu_raw_time.c, internal/imu_tick_clock.c,
#   internal/imu_raw_queue.c), and the calibration (imu_cal.c, the lookup of
#   the stored values for the driver, imu_cal_init(), and the driver's
#   calibration for "imu cal"; imu_cal_codec.c), each with the prelude of
#   the shared sources (common_prelude.h, -include), as on NuttX;
# - the MQTT transport (imu_raw_mqtt.c: the thread imu_raw_mqtt_tid, which
#   the application starts with K_THREAD_DEFINE_START(); its JSON messages,
#   imu_raw_status.c), on the port's minimal MQTT client
#   (internal/mqtt_min.c, the part of Zephyr's MQTT library the
#   transport uses, with the Zephyr build's settings, mqtt_min.h) and the
#   client's socket layer on the layer's zsock_*() calls
#   (internal/mqtt_min_sock.c, the NuttX build's file; the NINA's
#   common/drivers/nina/port/zephyr/nina_socket.c).  mqtt_min.c is Zephyr's
#   text, which compares signed with unsigned (13 places under -Wextra, e.g.
#   "(end - cur) < sizeof(uint8_t)"), as Zephyr's library does: the file is
#   compiled with -Wno-sign-compare, as in the host tests of the NuttX build
#   and of common/tests;
# - the part of the layer they need: hwinfo_get_device_id()
#   (common/compat/port/pico_sdk/zephyr_hwinfo.c, on pico_unique_id);
#   the address conversions of <zephyr/net/socket.h> and newlib's missing
#   network headers are the layer's (compat.cmake);
# - the include directory of the service's users (include/: imu_stream.h,
#   imu_cal.h, imu_raw_mqtt.h with the headers it reads); the service's own
#   sources also read internal/ (the LSM6DSO driver's
#   <zephyr/drivers/sensor/lsm6dso.h>, which the service reads, is
#   common/compat's).
#
# The service needs the transport's API in every build: without the MQTT
# transport, imu_raw_mqtt_null.c takes the place of imu_raw_mqtt.c,
# imu_raw_status.c, mqtt_min.c and mqtt_min_sock.c (and CONFIG_IMU_RAW_MQTT
# is not defined), as in the NuttX build.  This file builds the transport.
#
# Besides mqtt_min.c's -Wno-sign-compare, the shared sources build without
# warnings under the application's -Wall -Wextra.

function(pico_sdk_imu target)
  set(imu_dir ${PICO_SDK_COMMON_DIR}/services/imu)
  set(imu_common_sources
    ${imu_dir}/imu_stream.c
    ${imu_dir}/internal/imu_raw_batch.c
    ${imu_dir}/internal/imu_raw_packet.c
    ${imu_dir}/imu_raw_time.c
    ${imu_dir}/internal/imu_tick_clock.c
    ${imu_dir}/internal/imu_raw_queue.c
    ${imu_dir}/imu_cal.c
    ${imu_dir}/imu_cal_codec.c
    ${imu_dir}/imu_raw_mqtt.c
    ${imu_dir}/imu_raw_status.c
    ${imu_dir}/internal/mqtt_min.c
    ${imu_dir}/internal/mqtt_min_sock.c
  )

  target_sources(${target} PRIVATE
    ${imu_common_sources}
    ${PICO_SDK_COMPAT_PORT_DIR}/zephyr_hwinfo.c
  )

  target_include_directories(${target} PRIVATE
    ${imu_dir}/include
  )

  # The NuttX build's options of the service, which the application's
  # start (common/imu/app_main.c, app_init.c) reads.
  target_compile_definitions(${target} PRIVATE
    CONFIG_APP_IMU=1
    CONFIG_IMU_RAW_MQTT=1
  )

  target_link_libraries(${target}
    pico_unique_id
  )

  set_source_files_properties(${imu_common_sources} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
  set_source_files_properties(${imu_dir}/internal/mqtt_min.c PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE};-Wno-sign-compare"
  )
  set_property(SOURCE ${imu_dir}/imu_stream.c ${imu_dir}/imu_raw_mqtt.c APPEND PROPERTY
    INCLUDE_DIRECTORIES ${imu_dir}/internal
  )
endfunction()
