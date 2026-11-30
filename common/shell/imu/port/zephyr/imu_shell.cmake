# SPDX-License-Identifier: MIT
# The "imu" command of the Zephyr build: the shared
# common/shell/imu/imu_shell.c (start, stop, status, cal) on the public
# headers of the IMU service (common/services/imu/include: imu_stream.h,
# imu_cal.h, imu_raw_mqtt.h; common/services/imu/port/zephyr/imu.cmake) and of
# the time synchronization (time_sync.h).  include() this file from the
# application's CMakeLists.txt with COMMON_DIR set to the repository's
# common/; it adds the source to the application with the service
# (CONFIG_APP_IMU) and the shell.
if(CONFIG_APP_IMU AND CONFIG_SHELL)
  target_sources(app PRIVATE ${COMMON_DIR}/shell/imu/imu_shell.c)
  target_include_directories(app PRIVATE ${COMMON_DIR}/services/imu/include
    ${COMMON_DIR}/services/time_sync/include)
endif()
