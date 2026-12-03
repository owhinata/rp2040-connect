# ##############################################################################
# common/services/imu/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The IMU acquisition service of the NuttX build (APP_IMU, added by
# nuttx/apps/CMakeLists.txt): the Zephyr build's service (common/services/imu:
# imu_stream.c with the thread imu_stream_tid, the batches, the calibration
# imu_cal.c) on the key-value store (KV_STORE, common/services/kv/port/nuttx)
# and the time synchronization (common/services/time_sync/port/nuttx:
# time_sync.c with TIME_SYNC, its null implementation without), with the MQTT
# transport (IMU_RAW_MQTT: imu_raw_mqtt.c on the port's minimal MQTT client,
# internal/mqtt_min.c and its socket layer mqtt_min_sock.c) or its null
# implementation (imu_raw_mqtt_null.c).  With the prelude, in one library,
# libimu.a (the linker script's RAM list names its objects), that the init
# task and the "imu" command (common/shell/imu/port/nuttx) use.  Their
# include path has the service's public headers (include/: imu_stream.h,
# imu_cal.h, imu_raw_mqtt.h with the headers it reads).
# ##############################################################################

if(CONFIG_APP_IMU)
  set(IMU_DIR ${COMMON}/services/imu)
  set(IMU_SRCS
      ${IMU_DIR}/imu_stream.c
      ${IMU_DIR}/internal/imu_raw_batch.c
      ${IMU_DIR}/internal/imu_raw_packet.c
      ${IMU_DIR}/imu_raw_time.c
      ${IMU_DIR}/internal/imu_tick_clock.c
      ${IMU_DIR}/internal/imu_raw_queue.c
      ${IMU_DIR}/imu_cal.c
      ${IMU_DIR}/imu_cal_codec.c)

  # The MQTT transport, or its null implementation.
  if(CONFIG_IMU_RAW_MQTT)
    list(APPEND IMU_SRCS ${IMU_DIR}/imu_raw_mqtt.c ${IMU_DIR}/imu_raw_status.c
         ${IMU_DIR}/internal/mqtt_min.c ${IMU_DIR}/internal/mqtt_min_sock.c)
  else()
    list(APPEND IMU_SRCS ${IMU_DIR}/imu_raw_mqtt_null.c)
  endif()

  nuttx_add_library(imu)
  target_sources(imu PRIVATE ${IMU_SRCS})
  target_include_directories(
    imu PRIVATE ${COMPAT_INCLUDES} ${COMMON}/services/kv/include
                ${COMMON}/services/time_sync/include ${COMMON}/drivers/nina/include
                ${IMU_DIR}/include ${IMU_DIR}/internal)
  target_compile_options(imu PRIVATE ${PRELUDE})
endif()
