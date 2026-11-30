# SPDX-License-Identifier: MIT
# The measurement application's modules (common/imu, shared with the NuttX build and the builds
# on the Pico SDK) on Zephyr: a Zephyr module (zephyr/module.yml, which the application lists
# in ZEPHYR_EXTRA_MODULES) built as a library of its own, with the options of Kconfig here:
#
# - the start of the modules, app_main() (app_main.c), which the application's main() calls;
# - the option of the key-value store (CONFIG_KV_STORE, Kconfig here; the store and its "kv"
#   command are common/services/kv/port/zephyr/kv_store.cmake and
#   common/shell/kv/port/zephyr/kv_shell.cmake, which the application includes);
# - the option of the IMU acquisition service (CONFIG_APP_IMU, Kconfig here): the service and its
#   "imu" command are common/services/imu/port/zephyr/imu.cmake and
#   common/shell/imu/port/zephyr/imu_shell.cmake, which the application includes;
# - the options of the time synchronization and of the Wi-Fi profile (CONFIG_TIME_SYNC with
#   CONFIG_NINA_NTP_*, CONFIG_WIFI_PROFILE; Kconfig here): the services are
#   common/services/time_sync/port/zephyr/time_sync.cmake and
#   common/services/wifi_profile/port/zephyr/wifi_profile.cmake, the "ntp" command
#   common/shell/ntp/port/zephyr/ntp_shell.cmake, which the application includes.
#
# Its include paths: common/imu and the public headers of the services it uses (include/ of
# common/services/kv: kv_store.h; imu: imu_cal.h; time_sync: time_sync.h; wifi_profile:
# wifi_profile.h).
set(imu_dir ${CMAKE_CURRENT_LIST_DIR}/../..)
cmake_path(NORMAL_PATH imu_dir)
set(imu_common_dir ${imu_dir}/..)
cmake_path(NORMAL_PATH imu_common_dir)

zephyr_library_named(imu)
zephyr_library_sources(${imu_dir}/app_main.c)
zephyr_library_include_directories(${imu_dir} ${imu_common_dir}/services/kv/include
  ${imu_common_dir}/services/imu/include ${imu_common_dir}/services/time_sync/include
  ${imu_common_dir}/services/wifi_profile/include)
