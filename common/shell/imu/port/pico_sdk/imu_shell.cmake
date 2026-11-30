# SPDX-License-Identifier: MIT
# The "imu" command of the builds on the Pico SDK: start, stop, status and cal
# (common/shell/imu/imu_shell.c, shared with the Zephyr and NuttX builds).
# include() this file from the application's CMakeLists.txt, then call
#
#   pico_sdk_imu_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_imu()
# (common/compat/port/pico_sdk/compat.cmake, common/services/imu/port/
# pico_sdk/imu.cmake: the layer with its shell, the service's public headers
# imu_stream.h, imu_cal.h and imu_raw_mqtt.h), with pico_sdk_time_sync() in
# the same target (time_sync.h, "synchronized").  It adds the command's
# source, compiled with the prelude of the shared sources (common_prelude.h),
# as in compat.cmake.  Its SHELL_CMD_REGISTER() makes the root
# z_shell_root_imu for the application's table.

function(pico_sdk_imu_shell target)
  set(imu_shell_source ${PICO_SDK_COMMON_DIR}/shell/imu/imu_shell.c)

  target_sources(${target} PRIVATE ${imu_shell_source})

  set_source_files_properties(${imu_shell_source} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
endfunction()
