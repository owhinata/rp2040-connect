# ##############################################################################
# nuttx/apps/imu/CMakeLists.txt
#
# The application's module, from common/ and compiled with the prelude: the
# IMU acquisition service with its "imu" command (APP_IMU), on the key-value
# store (KV_STORE, common/services/kv/port/nuttx) and the time
# synchronization (common/services/time_sync/port/nuttx: time_sync.c with
# TIME_SYNC, its null implementation without).
# ##############################################################################

set(IMU ${COMMON}/imu)

set(IMU_INCLUDES ${COMPAT_INCLUDES} ${COMMON}/services/kv/include
                 ${COMMON}/services/time_sync/include ${IMU})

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

  nuttx_add_application(
    NAME imu
    SRCS ${SRCS}
    STACKSIZE ${CONFIG_APP_IMU_STACKSIZE}
    PRIORITY ${CONFIG_APP_IMU_PRIORITY}
    INCLUDE_DIRECTORIES ${IMU_INCLUDES} ${COMMON}/drivers/nina/include
    COMPILE_FLAGS ${PRELUDE})
endif()
