# SPDX-License-Identifier: Apache-2.0
# The time synchronization of the Contiki-NG build (include/
# time_sync_contiki.h, common/services/time_sync/include/time_sync.h): the
# NTP exchanges as a task of the middle executor.  include() this file from
# the application's CMakeLists.txt, then call
#
#   contiki_time_sync(<target>)
#
# after contiki_sock() (contiki/lib/sock/sock.cmake: the UDP socket and the
# resolver, with their include directories) and the Wi-Fi's (the network
# events and the interface of <zephyr/net/net_mgmt.h> and
# <zephyr/net/net_if.h>, with common/compat/net_offload/include).  It adds:
#
# - the estimate as it is (common/services/time_sync/internal/
#   time_offset.c), with the prelude of the shared sources, as
#   common/services/time_sync/port/pico_sdk/time_sync.cmake compiles it;
# - this directory's task, conversions and status (time_sync.c: the C's
#   time_sync.c with its thread as protothreads; the CONFIG_NINA_NTP_*
#   values of the prelude) and its side of the network (time_sync_net.c);
# - the include directories of the service's users (include/,
#   common/services/time_sync/include).
#
# It replaces the null implementation (common/services/time_sync/
# time_sync_null.c), which the application then leaves out.  The
# application starts the task (time_sync_task_start()) once, after
# time_sync_init() (app_main()).  "ntp" is common/shell/ntp's, as it is
# (pico_sdk_ntp_shell(), through contiki_common()).  Every source is
# compiled with -Wall -Wextra -Werror.

get_filename_component(CONTIKI_TIME_SYNC_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_time_sync target)
  set(time_sync_dir ${CONTIKI_COMMON_DIR}/services/time_sync)
  set(sources
    ${time_sync_dir}/internal/time_offset.c
    ${CONTIKI_TIME_SYNC_DIR}/time_sync.c
    ${CONTIKI_TIME_SYNC_DIR}/time_sync_net.c
  )
  target_sources(${target} PRIVATE ${sources})

  target_include_directories(${target} PRIVATE
    ${CONTIKI_TIME_SYNC_DIR}/include
    ${time_sync_dir}/include
  )

  set_property(SOURCE ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror -include ${CONTIKI_COMMON_PRELUDE}
  )
  set_property(SOURCE ${CONTIKI_TIME_SYNC_DIR}/time_sync.c APPEND PROPERTY
    INCLUDE_DIRECTORIES ${CONTIKI_TIME_SYNC_DIR} ${time_sync_dir}/internal
  )
  set_property(SOURCE ${CONTIKI_TIME_SYNC_DIR}/time_sync_net.c APPEND PROPERTY
    INCLUDE_DIRECTORIES ${CONTIKI_TIME_SYNC_DIR}
  )
endfunction()
