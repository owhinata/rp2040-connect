# SPDX-License-Identifier: MIT
# The time synchronization of the Zephyr build: the shared
# common/services/time_sync/time_sync.c with its estimate
# (internal/time_offset.c).  include() this file from the application's
# CMakeLists.txt with COMMON_DIR set to the repository's common/; with
# CONFIG_TIME_SYNC (the application's option, common/imu/port/zephyr/Kconfig,
# with the server's CONFIG_NINA_NTP_*) it adds the sources to the application
# and the service's public headers (include/: time_sync.h) to the
# application's include path.  time_sync.c also reads internal/
# (time_offset.h) and common/chip/rp2040/include (rp2040_timer_us.h).  The
# application's modules that use the service (common/imu/port/zephyr) add
# include/ to their own library.
if(CONFIG_TIME_SYNC)
  set(time_sync_dir ${COMMON_DIR}/services/time_sync)
  target_sources(app PRIVATE ${time_sync_dir}/time_sync.c
    ${time_sync_dir}/internal/time_offset.c)
  target_include_directories(app PRIVATE ${time_sync_dir}/include)
  set_property(SOURCE ${time_sync_dir}/time_sync.c APPEND PROPERTY INCLUDE_DIRECTORIES
    ${time_sync_dir}/internal ${COMMON_DIR}/chip/rp2040/include)
endif()
