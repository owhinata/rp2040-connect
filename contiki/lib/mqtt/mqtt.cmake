# SPDX-License-Identifier: Apache-2.0
# The MQTT transport of the IMU's RAW batches in the Contiki-NG build
# (include/imu_raw_mqtt_contiki.h).  include() this file from the
# application's CMakeLists.txt, then call
#
#   contiki_mqtt(<target>)
#
# after contiki_imu() (contiki/lib/imu/imu.cmake: the queue and the
# packets of common/services/imu), contiki_sock() (contiki/lib/sock/
# sock.cmake) and contiki_wifi() (contiki/lib/wifi/wifi.cmake: the layer's
# interface, net_if_get_default() and net_if_ipv4_get_gw(), and its include
# directory before common/compat/include).  It adds:
#
# - from common/services/imu, as they are: the JSON of the status and the
#   info (imu_raw_status.c) and the minimal MQTT client
#   (internal/mqtt_min.c: Zephyr's MQTT library cut down; -Wno-sign-compare
#   as the other builds on the Pico SDK compile it), with the prelude of the
#   shared sources;
# - the client's socket layer and its API calls as protothreads
#   (mqtt_min_contiki.c, in place of internal/mqtt_min_sock.c) and the
#   transport with its sender's task (imu_raw_mqtt.c: a protothread copy
#   of common/services/imu/imu_raw_mqtt.c, in place of contiki/lib/imu's
#   null transport).
#
# The application starts the sender's task (imu_raw_mqtt_task_start())
# once, at the start.  Every source is compiled with -Wall -Wextra -Werror.

get_filename_component(CONTIKI_MQTT_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_mqtt target)
  set(imu_dir ${CONTIKI_COMMON_DIR}/services/imu)
  set(shared_sources
    ${imu_dir}/imu_raw_status.c
    ${imu_dir}/internal/mqtt_min.c
  )
  set(sources
    ${CONTIKI_MQTT_DIR}/mqtt_min_contiki.c
    ${CONTIKI_MQTT_DIR}/imu_raw_mqtt.c
  )
  target_sources(${target} PRIVATE ${shared_sources} ${sources})

  target_include_directories(${target} PRIVATE
    ${CONTIKI_MQTT_DIR}/include
    ${imu_dir}/include
    ${imu_dir}/internal
    ${CONTIKI_COMMON_DIR}/compat/libc_net/include
  )

  set_property(SOURCE ${shared_sources} ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror -include ${CONTIKI_COMMON_PRELUDE}
  )
  set_property(SOURCE ${imu_dir}/internal/mqtt_min.c
    APPEND PROPERTY COMPILE_OPTIONS -Wno-sign-compare
  )
endfunction()
