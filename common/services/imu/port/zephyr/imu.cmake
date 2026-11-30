# SPDX-License-Identifier: MIT
# The IMU acquisition service of the Zephyr build: the shared
# common/services/imu (imu_stream.c with the thread imu_stream_tid, the
# batches, the calibration and the MQTT transport on Zephyr's MQTT library,
# imu_raw_mqtt.c; the port's minimal client, internal/mqtt_min.c, is for the
# other builds).  include() this file from the application's CMakeLists.txt with
# COMMON_DIR set to the repository's common/; with CONFIG_APP_IMU (the
# application's option, common/app/port/zephyr/Kconfig) it adds the sources
# to the application and the service's public headers (include/:
# imu_stream.h, imu_cal.h, imu_raw_mqtt.h with the headers it reads) to the
# application's include path.  imu_stream.c and imu_raw_mqtt.c also read
# internal/.  The service reads the public headers of the key-value store
# (kv_store.h) and of the time synchronization (time_sync.h); its "imu"
# command is common/shell/imu/port/zephyr/imu_shell.cmake.  The
# application's modules that use the service (common/app/port/zephyr) add
# include/ to their own library.
if(CONFIG_APP_IMU)
  set(imu_dir ${COMMON_DIR}/services/imu)
  target_sources(app PRIVATE ${imu_dir}/imu_cal.c ${imu_dir}/imu_cal_codec.c
    ${imu_dir}/imu_stream.c ${imu_dir}/internal/imu_raw_batch.c
    ${imu_dir}/internal/imu_raw_packet.c ${imu_dir}/imu_raw_time.c
    ${imu_dir}/internal/imu_tick_clock.c ${imu_dir}/internal/imu_raw_queue.c
    ${imu_dir}/imu_raw_mqtt.c ${imu_dir}/imu_raw_status.c)
  target_include_directories(app PRIVATE ${imu_dir}/include
    ${COMMON_DIR}/services/kv/include ${COMMON_DIR}/services/time_sync/include)
  set_property(SOURCE ${imu_dir}/imu_stream.c ${imu_dir}/imu_raw_mqtt.c APPEND PROPERTY
    INCLUDE_DIRECTORIES ${imu_dir}/internal)
endif()
