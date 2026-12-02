# SPDX-License-Identifier: Apache-2.0
# The IMU service of the Contiki-NG build (include/imu_contiki.h) and the
# command "imu".  include() this file from the application's
# CMakeLists.txt, then call
#
#   contiki_imu(<target>)
#
# after contiki_lsm6dso() (contiki/lib/lsm6dso/lsm6dso.cmake) and the
# key-value store's.  It adds:
#
# - the service's parts that are the same in every build, as they are
#   (common/services/imu: the RAW batches, their packets, their time, the
#   tick clock, the transport's queue, the calibration's codec; with the
#   prelude of the shared sources, as
#   common/services/imu/port/pico_sdk/imu.cmake compiles them), and the
#   time synchronization's null implementation (common/services/time_sync/
#   time_sync_null.c: no network yet);
# - this directory's acquisition (imu_stream.c), calibration (imu_cal.c)
#   and null transport (imu_raw_mqtt_null.c), and "imu"
#   (shell/imu_shell.c: the commands of common/shell/imu/imu_shell.c with
#   the start and the gyro bias at rest as protothreads);
# - the layer's inet_pton() and inet_ntop() (common/compat/libc_net/
#   inet.c), with the headers newlib does not have;
# - CONFIG_APP_IMU, with which the application's start
#   (common/app/app_main.c) sets up the calibration's lookup.
#
# The application starts the acquisition's task (imu_stream_task_start())
# once, after the sensor's start.  Every source is compiled with -Wall
# -Wextra -Werror.

get_filename_component(CONTIKI_IMU_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_imu target)
  set(imu_dir ${CONTIKI_COMMON_DIR}/services/imu)
  set(shared_sources
    ${imu_dir}/internal/imu_raw_batch.c
    ${imu_dir}/internal/imu_raw_packet.c
    ${imu_dir}/imu_raw_time.c
    ${imu_dir}/internal/imu_tick_clock.c
    ${imu_dir}/internal/imu_raw_queue.c
    ${imu_dir}/imu_cal_codec.c
    ${CONTIKI_COMMON_DIR}/services/time_sync/time_sync_null.c
    ${CONTIKI_COMMON_DIR}/compat/libc_net/inet.c
  )
  set(sources
    ${CONTIKI_IMU_DIR}/imu_stream.c
    ${CONTIKI_IMU_DIR}/imu_cal.c
    ${CONTIKI_IMU_DIR}/imu_raw_mqtt_null.c
    ${CONTIKI_IMU_DIR}/shell/imu_shell.c
  )
  target_sources(${target} PRIVATE ${shared_sources} ${sources})

  target_include_directories(${target} PRIVATE
    ${CONTIKI_IMU_DIR}/include
    ${imu_dir}/include
    ${imu_dir}/internal
    ${CONTIKI_COMMON_DIR}/services/time_sync/include
    ${CONTIKI_COMMON_DIR}/compat/libc_net/include
  )

  target_compile_definitions(${target} PRIVATE
    CONFIG_APP_IMU=1
  )

  set_property(SOURCE ${shared_sources} ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror -include ${CONTIKI_COMMON_PRELUDE}
  )

  target_link_libraries(${target}
    pico_unique_id
  )
endfunction()
