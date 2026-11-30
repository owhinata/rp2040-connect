# SPDX-License-Identifier: MIT
# The time synchronization of the builds on the Pico SDK
# (common/services/time_sync: time_sync.c with its estimate,
# internal/time_offset.c; shared with the Zephyr and NuttX builds).
# include() this file from the application's CMakeLists.txt, then call
#
#   pico_sdk_time_sync(<target>)
#
# after pico_sdk_zephyr_compat() (common/compat/port/pico_sdk/compat.cmake:
# the layer), with pico_sdk_nina() and pico_sdk_wifi() in the same target
# (the socket of the exchanges, the default gateway of the interface, the
# Wi-Fi events).  It adds to the target:
#
# - the thread time_sync_tid, which the application starts with
#   K_THREAD_DEFINE_START() and whose Wi-Fi events time_sync_init() asks
#   for.  It reads the RP2040 TIMER with rp2040_timer_us()
#   (common/chip/rp2040, on the application's include path), the realtime
#   clock of the layer's <zephyr/sys/clock.h>
#   (common/compat/port/pico_sdk/zephyr_sys_clock.c) and the
#   CONFIG_NINA_NTP_* values of the prelude.  Both sources are compiled
#   with the prelude of the shared sources (common_prelude.h), as in
#   compat.cmake; time_sync.c also reads internal/ (time_offset.h);
# - the include directory of the service's users (include/: time_sync.h);
# - CONFIG_TIME_SYNC=1 for every source of the target, the NuttX build's
#   option of the service, which the application's start
#   (common/imu/app_init.c) reads.

function(pico_sdk_time_sync target)
  set(time_sync_dir ${PICO_SDK_COMMON_DIR}/services/time_sync)
  set(time_sync_sources
    ${time_sync_dir}/time_sync.c
    ${time_sync_dir}/internal/time_offset.c
  )

  target_sources(${target} PRIVATE ${time_sync_sources})

  target_include_directories(${target} PRIVATE
    ${time_sync_dir}/include
  )

  target_compile_definitions(${target} PRIVATE
    CONFIG_TIME_SYNC=1
  )

  set_source_files_properties(${time_sync_sources} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
  set_property(SOURCE ${time_sync_dir}/time_sync.c APPEND PROPERTY
    INCLUDE_DIRECTORIES ${time_sync_dir}/internal
  )
endfunction()
