# ##############################################################################
# common/services/time_sync/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The time synchronization of the NuttX build (added by
# nuttx/apps/CMakeLists.txt): with TIME_SYNC the Zephyr build's
# common/services/time_sync/time_sync.c with its estimate
# (internal/time_offset.c); without it, for the IMU service (APP_IMU), which
# needs the API in every build, the null implementation (time_sync_null.c:
# the monotonic clock only).  With the prelude, in one library,
# libtime_sync.a (the linker script's RAM list names time_offset.c.o), that
# the IMU service, the init task and the "ntp" command (APP_NTP) use.
# Their include path has the service's public headers (include/:
# time_sync.h).
# ##############################################################################

set(TIME_SYNC_DIR ${COMMON}/services/time_sync)

if(CONFIG_TIME_SYNC)
  set(TIME_SYNC_SRCS ${TIME_SYNC_DIR}/time_sync.c
                     ${TIME_SYNC_DIR}/internal/time_offset.c)
elseif(CONFIG_APP_IMU)
  set(TIME_SYNC_SRCS ${TIME_SYNC_DIR}/time_sync_null.c)
endif()

if(TIME_SYNC_SRCS)
  nuttx_add_library(time_sync)
  target_sources(time_sync PRIVATE ${TIME_SYNC_SRCS})
  target_include_directories(
    time_sync PRIVATE ${COMPAT_INCLUDES} ${COMMON}/drivers/nina/include
                      ${TIME_SYNC_DIR}/include ${TIME_SYNC_DIR}/internal)
  target_compile_options(time_sync PRIVATE ${PRELUDE})
endif()
